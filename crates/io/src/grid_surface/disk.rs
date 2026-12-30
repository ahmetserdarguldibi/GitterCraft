//! Fixed-resolution PLY export. The host owns two anonymous files. Once the
//! vertex section is published its scratch space is released before writing faces.
use cad_geom::structures::{
    Layer, stop,
    voxel::{SurfaceStore, generate_to_store},
};
use cad_values::Vec3;
use sha2::{Digest, Sha256};
use std::{
    fs::File,
    io::{self, Read, Seek, SeekFrom, Write},
    path::Path,
};

const FULL: &str = "Cannot write mesh scratch file. Check temporary disk space";
const BAD: &str = "Incomplete or damaged mesh scratch record";
const MEMORY: &str = "Insufficient memory for a mesh slab";
struct Record {
    at: u64,
    len: usize,
    digest: [u8; 32],
}
struct Records {
    file: File,
    records: Vec<Record>,
}
impl Records {
    fn new() -> io::Result<Self> {
        Ok(Self { file: tempfile::tempfile()?, records: Vec::new() })
    }
    fn push(&mut self, bytes: &[u8]) -> Result<(), &'static str> {
        self.records.try_reserve(1).map_err(|_| MEMORY)?;
        let at = self.file.seek(SeekFrom::End(0)).map_err(|_| FULL)?;
        self.file.write_all(bytes).map_err(|_| FULL)?;
        self.records.push(Record { at, len: bytes.len(), digest: Sha256::digest(bytes).into() });
        Ok(())
    }
    fn load(&mut self, k: usize) -> Result<Vec<u8>, &'static str> {
        let r = self.records.get(k).ok_or(BAD)?;
        let mut bytes = Vec::new();
        bytes.try_reserve_exact(r.len).map_err(|_| MEMORY)?;
        bytes.resize(r.len, 0);
        self.file.seek(SeekFrom::Start(r.at)).map_err(|_| BAD)?;
        self.file.read_exact(&mut bytes).map_err(|_| BAD)?;
        if <[u8; 32]>::from(Sha256::digest(&bytes)) != r.digest {
            return Err(BAD);
        }
        Ok(bytes)
    }
}
struct Disk {
    points: Records,
    faces: Records,
}
impl SurfaceStore for Disk {
    fn reset(&mut self) -> Result<(), &'static str> {
        for s in [&mut self.points, &mut self.faces] {
            s.file.set_len(0).map_err(|_| FULL)?;
            s.records.clear();
        }
        Ok(())
    }
    fn append(&mut self, points: &[Vec3], faces: &[[u32; 3]]) -> Result<(), &'static str> {
        let mut buf = Vec::new();
        buf.try_reserve_exact((points.len().saturating_mul(24)).max(faces.len().saturating_mul(12))).map_err(|_| MEMORY)?;
        for p in points {
            for x in [p.x, p.y, p.z] {
                buf.extend_from_slice(&x.to_le_bytes())
            }
        }
        self.points.push(&buf)?;
        buf.clear();
        for i in faces.iter().flatten() {
            buf.extend_from_slice(&i.to_le_bytes())
        }
        self.faces.push(&buf)
    }
    fn count(&self) -> usize {
        self.points.records.len()
    }
    fn read(&mut self, k: usize) -> Result<(Vec<Vec3>, Vec<[u32; 3]>), &'static str> {
        let mut points = Vec::new();
        let mut faces = Vec::new();
        let raw = self.points.load(k)?;
        points.try_reserve_exact(raw.len() / 24).map_err(|_| MEMORY)?;
        for p in raw.as_chunks::<24>().0 {
            let [a, b, c] = p.as_chunks::<8>().0 else { return Err(BAD) };
            points.push(Vec3::from([*a, *b, *c].map(f64::from_le_bytes)));
        }
        drop(raw);
        let raw = self.faces.load(k)?;
        faces.try_reserve_exact(raw.len() / 12).map_err(|_| MEMORY)?;
        for f in raw.as_chunks::<12>().0 {
            let [a, b, c] = f.as_chunks::<4>().0 else { return Err(BAD) };
            faces.push([*a, *b, *c].map(u32::from_le_bytes));
        }
        Ok((points, faces))
    }
}

fn check() -> io::Result<()> {
    if solidcraft_doc::progress::cancelled() {
        return Err(io::Error::new(io::ErrorKind::Interrupted, stop::STOPPED));
    }
    Ok(())
}

fn publish(mut disk: Disk, map: Option<Vec<u32>>, out: &mut File) -> io::Result<usize> {
    let mut w = io::BufWriter::with_capacity(256 << 10, out);
    let mut id = 0usize;
    let mut n = 0usize;
    let mut m = 0usize;
    let header = |n: usize, m: usize| {
        format!(
            "ply\nformat binary_little_endian 1.0\ncomment units mm\nelement vertex {n:20}\nproperty double x\nproperty double y\nproperty double z\nelement face {m:20}\nproperty list uchar int vertex_indices\nend_header\n"
        )
    };
    w.write_all(header(0, 0).as_bytes())?;
    let index = |i: usize| match &map {
        Some(ids) => ids.get(i).copied().ok_or_else(|| io::Error::other(BAD)),
        None => u32::try_from(i).map_err(io::Error::other),
    };
    for k in 0..disk.count() {
        check()?;
        let raw = disk.points.load(k).map_err(io::Error::other)?;
        for p in raw.as_chunks::<24>().0 {
            if index(id)? != u32::MAX {
                w.write_all(p)?;
                n += 1;
            }
            id += 1;
        }
    }
    drop(disk.points);
    for k in 0..disk.faces.records.len() {
        check()?;
        let raw = disk.faces.load(k).map_err(io::Error::other)?;
        for f in raw.as_chunks::<12>().0 {
            let [a, b, c] = f.as_chunks::<4>().0 else { return Err(io::Error::other(BAD)) };
            let [x, y, z] = [*a, *b, *c].map(|b| index(u32::from_le_bytes(b) as usize));
            let ids = [x?, y?, z?];
            if ids == [u32::MAX; 3] {
                continue;
            }
            if ids.iter().any(|&i| i as usize >= n) {
                return Err(io::Error::other(BAD));
            }
            w.write_all(&[3])?;
            for i in ids {
                w.write_all(&i.to_le_bytes())?;
            }
            m += 1;
        }
    }
    if n == 0 || m == 0 {
        return Err(io::Error::other("Empty mesh"));
    }
    w.flush()?;
    let size = w.stream_position()?;
    w.rewind()?;
    w.write_all(header(n, m).as_bytes())?;
    w.flush()?;
    w.seek(SeekFrom::End(0))?;
    check()?;
    usize::try_from(size).map_err(io::Error::other)
}

/// Generate and validate the final mesh before atomically replacing the destination.
pub fn write(path: &Path, low: Vec3, size: Vec3, layer: &Layer, step: f64, available: Option<u64>) -> io::Result<usize> {
    let mut size_bytes = 0;
    crate::safe_write::export_stream(
        path,
        || Err(io::Error::other("Disk meshes require a local output file")),
        |out| {
            let mut disk = Disk { points: Records::new()?, faces: Records::new()? };
            let map = stop::watching(solidcraft_doc::progress::cancelled, || generate_to_store(low, size, layer, step, available, &mut disk))
                .map_err(|e| if e == stop::STOPPED { io::Error::new(io::ErrorKind::Interrupted, e) } else { io::Error::other(e) })?;
            size_bytes = publish(disk, map, out)?;
            Ok(())
        },
    )?;
    Ok(size_bytes)
}

#[test]
fn corrupt_scratch_and_abandoned_contours_cannot_be_replayed() {
    let mut disk = Disk { points: Records::new().unwrap(), faces: Records::new().unwrap() };
    let p = Vec3::new(-0., 1. / 3., 1e-14);
    disk.append(&[p], &[]).unwrap();
    disk.append(&[Vec3::ZERO, Vec3::new(0., 1., 0.)], &[[0, 1, 2]]).unwrap();
    assert_eq!(disk.read(1).unwrap().1, [[0, 1, 2]]);
    assert_eq!(disk.read(0).unwrap().0[0].x.to_bits(), (-0f64).to_bits());
    disk.faces.file.rewind().unwrap();
    disk.faces.file.write_all(&[1]).unwrap();
    assert_eq!(disk.read(1).unwrap_err(), BAD);
    disk.reset().unwrap();
    assert_eq!(disk.count(), 0);
    assert_eq!(disk.read(0).unwrap_err(), BAD);
}
