//! Native compute device for the scalar grid. Geometry lives in cad-geom.
use cad_geom::structures::voxel;
use std::{
    sync::{Arc, Mutex, OnceLock},
    time::Duration,
};
use wgpu::{BufferUsages as Use, util::DeviceExt as _};

/// Reuse the active native device. No adapter request or window is needed.
pub fn register(device: &wgpu::Device, queue: &wgpu::Queue) {
    let limits = device.limits();
    if limits.max_storage_buffers_per_shader_stage < 4
        || limits.max_compute_invocations_per_workgroup < 128
        || limits.max_compute_workgroup_size_x < 128
    {
        voxel::install(None);
        return;
    }
    let worker = Worker { device: device.clone(), queue: queue.clone(), pipeline: OnceLock::new(), busy: Mutex::new(()) };
    voxel::install(Some(Arc::new(move |h, a, b, out| worker.compute(h, a, b, out))));
}

#[cfg(test)]
pub(crate) fn test_worker(d: &wgpu::Device, q: &wgpu::Queue) -> Arc<voxel::Dispatch> {
    let worker = Worker { device: d.clone(), queue: q.clone(), pipeline: OnceLock::new(), busy: Mutex::new(()) };
    Arc::new(move |h, a, b, out| worker.compute(h, a, b, out))
}
struct Worker {
    device: wgpu::Device,
    queue: wgpu::Queue,
    pipeline: OnceLock<Option<wgpu::ComputePipeline>>,
    busy: Mutex<()>,
}
impl Worker {
    fn pipeline(&self) -> Option<wgpu::ComputePipeline> {
        let scope = self.device.push_error_scope(wgpu::ErrorFilter::Validation);
        let shader = self.device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("Grid scalar fields"),
            source: wgpu::ShaderSource::Wgsl(voxel::PROGRAM.into()),
        });
        let pipeline = self.device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("Grid scalar fields"),
            layout: None,
            module: &shader,
            entry_point: Some("main"),
            compilation_options: Default::default(),
            cache: None,
        });
        if let Some(e) = pollster::block_on(scope.pop()) {
            log::warn!("Voxel compute unavailable: {e}");
            return None;
        }
        Some(pipeline)
    }
    fn compute(&self, h: &[f32], a: &[f32], b: &[f32], out: &mut [f64]) -> bool {
        let Ok(_guard) = self.busy.try_lock() else { return false };
        let Some(pipe) = self.pipeline.get_or_init(|| self.pipeline()).as_ref() else {
            return false;
        };
        let d = &self.device;
        let limits = d.limits();
        let max = (limits.max_storage_buffer_binding_size as u64).min(limits.max_buffer_size).min(64 << 20) as usize / 4;
        let chunk = voxel::compute::settings().1 as usize * (1 << 18);
        // BVH traversal may visit many more nodes per thread than a primitive.
        let budget = if h.get(6) == Some(&30.) { chunk.min(1 << 17) } else { chunk };
        let limit = max.min(limits.max_compute_workgroups_per_dimension as usize * 128).min(budget);
        // Keep the previous two-buffer byte budget even with two mappings
        // in flight. Offset alignment keeps u32 sample offsets exact in the
        // f32 shader header. A single dispatch needs no spare.
        let cap = if out.len() > limit { (limit / 2) & !255 } else { limit };
        if a.len() > max || b.len() > max || cap == 0 || out.len() > u32::MAX as usize {
            return false;
        }
        let started = std::time::Instant::now();
        let chunks = out.len().div_ceil(cap);
        let upload = |values: &[f32]| {
            let mut data = Vec::new();
            data.try_reserve_exact(values.len().checked_mul(4)?).ok()?;
            for value in values {
                data.extend_from_slice(&value.to_le_bytes());
            }
            Some(d.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: Some("voxel inputs"), contents: &data, usage: Use::STORAGE }))
        };
        let alloc = d.push_error_scope(wgpu::ErrorFilter::OutOfMemory);
        let buffers = (upload(a), upload(b));
        if pollster::block_on(alloc.pop()).is_some() {
            return false;
        }
        let (Some(left), Some(right)) = buffers else {
            return false;
        };
        let mut header = h.to_vec();
        // Queue order protects the shared storage buffer. Two staging buffers
        // overlap dispatch N with mapping and conversion of N-1.
        let mut storage_pool: Option<wgpu::Buffer> = None;
        let mut spare: Option<wgpu::Buffer> = None;
        let mut pending = None;
        let finish = |(read, index, rx, dst): (
            wgpu::Buffer,
            wgpu::SubmissionIndex,
            std::sync::mpsc::Receiver<Result<(), wgpu::BufferAsyncError>>,
            &mut [f64],
        )| {
            if d.poll(wgpu::PollType::Wait { submission_index: Some(index), timeout: Some(Duration::from_secs(15)) }).is_err()
                || !matches!(rx.recv_timeout(Duration::from_secs(2)), Ok(Ok(())))
            {
                return None;
            }
            let mapped = read.slice(..).get_mapped_range().ok()?;
            for (v, bytes) in dst.iter_mut().zip(mapped.as_chunks::<4>().0) {
                *v = f64::from(f32::from_le_bytes(*bytes));
            }
            drop(mapped);
            read.unmap();
            Some(read)
        };
        for (n, chunk) in out.chunks_mut(cap).enumerate() {
            let Some(offset) = header.first_mut() else {
                return false;
            };
            *offset = (n * cap) as f32;
            let size = (chunk.len() * 4) as u64;
            let oom = d.push_error_scope(wgpu::ErrorFilter::OutOfMemory);
            let validation = d.push_error_scope(wgpu::ErrorFilter::Validation);
            let create = |usage| d.create_buffer(&wgpu::BufferDescriptor { label: Some("voxel slab"), size, usage, mapped_at_creation: false });
            // The shader uses arrayLength, so the tail must bind its actual size.
            let storage = storage_pool.take().filter(|b| b.size() == size).unwrap_or_else(|| create(Use::STORAGE | Use::COPY_SRC));
            let read = spare.take().filter(|b| b.size() == size).unwrap_or_else(|| create(Use::MAP_READ | Use::COPY_DST));
            let parameters = upload(&header);
            let valid = pollster::block_on(validation.pop()).is_none();
            if pollster::block_on(oom.pop()).is_some() || !valid {
                return false;
            }
            let Some(params) = parameters else {
                return false;
            };
            let validation = d.push_error_scope(wgpu::ErrorFilter::Validation);
            let group = d.create_bind_group(&wgpu::BindGroupDescriptor {
                label: None,
                layout: &pipe.get_bind_group_layout(0),
                entries: &[(0, &params), (1, &left), (2, &right), (3, &storage)]
                    .map(|(binding, buf)| wgpu::BindGroupEntry { binding, resource: buf.as_entire_binding() }),
            });
            let mut encoder = d.create_command_encoder(&Default::default());
            {
                let mut pass = encoder.begin_compute_pass(&Default::default());
                pass.set_pipeline(pipe);
                pass.set_bind_group(0, &group, &[]);
                pass.dispatch_workgroups((chunk.len() as u32).div_ceil(128), 1, 1);
            }
            encoder.copy_buffer_to_buffer(&storage, 0, &read, 0, size);
            let commands = encoder.finish();
            if pollster::block_on(validation.pop()).is_some() {
                return false;
            }
            let index = self.queue.submit([commands]);
            let slice = read.slice(..);
            let (tx, rx) = std::sync::mpsc::channel();
            slice.map_async(wgpu::MapMode::Read, move |r| {
                let _ = tx.send(r);
            });
            storage_pool = Some(storage);
            if let Some(previous) = pending.replace((read, index, rx, chunk)) {
                let Some(buffer) = finish(previous) else { return false };
                spare = Some(buffer);
            }
        }
        let completed = pending.is_none_or(|last| finish(last).is_some());
        log::debug!(
            "Voxel GPU samples={} dispatches={} inputs_bytes={} output_buffer_limit={} host_output_bytes={} completed={} elapsed_us={}",
            out.len(),
            chunks,
            (a.len() + b.len()) * 4,
            cap.min(out.len()) * 4,
            std::mem::size_of_val(out),
            completed,
            started.elapsed().as_micros()
        );
        completed
    }
}
