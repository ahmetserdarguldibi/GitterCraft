//! Process-local layer files. Entries are never accepted from user files.
//! A failed write, failed read or checksum mismatch is an ordinary cache miss.
use cad_geom::structures::layer_cache::{self, Storage};
use sha2::{Digest, Sha256};
use std::{
    fs::File,
    io::{Read, Seek, SeekFrom, Write},
    sync::{Arc, Mutex, Once},
};
const LANES: usize = 4;
const SLOTS: usize = 32;
const MAX_RECORD: usize = 3 << 20;
struct Record {
    len: usize,
    key: usize,
    checksum: [u8; 32],
}
#[derive(Default)]
struct Lane {
    file: Option<File>,
    records: [Option<Record>; SLOTS],
}
struct Scratch([Mutex<Lane>; LANES]);
fn address(key: usize) -> (usize, usize, u64) {
    let slot = key / LANES % SLOTS;
    (key % LANES, slot, (slot * MAX_RECORD) as u64)
}
impl Storage for Scratch {
    fn stream(&self) -> Option<Box<dyn layer_cache::Stream>> {
        Some(Box::new(Spool { file: tempfile::tempfile().ok()?, entries: Vec::new(), end: 0 }))
    }
    fn load(&self, key: usize, limit: usize) -> Option<Vec<u8>> {
        let (lane, slot, at) = address(key);
        let mut guard = self.0.get(lane)?.lock().ok()?;
        let Lane { file, records } = &mut *guard;
        let r = records.get(slot)?.as_ref()?;
        if r.key != key || r.len > limit {
            return None;
        }
        let mut bytes = Vec::new();
        bytes.try_reserve_exact(r.len).ok()?;
        bytes.resize(r.len, 0);
        let f = file.as_mut()?;
        f.seek(SeekFrom::Start(at)).ok()?;
        f.read_exact(&mut bytes).ok()?;
        let checksum = r.checksum;
        drop(guard);
        (<[u8; 32]>::from(Sha256::digest(&bytes)) == checksum).then_some(bytes)
    }
    fn save(&self, key: usize, bytes: &[u8]) {
        if bytes.len() > MAX_RECORD {
            return;
        }
        let (lane, slot, at) = address(key);
        let checksum = Sha256::digest(bytes).into();
        let Some(lock) = self.0.get(lane) else { return };
        let Ok(mut guard) = lock.lock() else { return };
        let Lane { file, records } = &mut *guard;
        let Some(record) = records.get_mut(slot) else { return };
        *record = None;
        if file.is_none() {
            *file = tempfile::tempfile().ok();
        }
        if let Some(f) = file
            && f.seek(SeekFrom::Start(at)).is_ok()
            && f.write_all(bytes).is_ok()
        {
            *record = Some(Record { len: bytes.len(), key, checksum });
        }
    }
}
pub(super) fn install() {
    static INIT: Once = Once::new();
    INIT.call_once(|| layer_cache::install(Arc::new(Scratch(Default::default()))));
}
use cad_values::Vec3;
struct Spool {
    file: File,
    entries: Vec<(usize, usize, [u8; 32])>,
    end: u64,
}
impl layer_cache::Stream for Spool {
    fn append(&mut self, points: &[Vec3], faces: &[[u32; 3]]) -> bool {
        if self.entries.try_reserve(1).is_err() || self.file.seek(SeekFrom::Start(self.end)).is_err() {
            return false;
        }
        let mut w = std::io::BufWriter::with_capacity(262144, &mut self.file);
        let mut hash = Sha256::new();
        for p in points {
            for x in [p.x, p.y, p.z] {
                let b = x.to_le_bytes();
                if w.write_all(&b).is_err() {
                    return false;
                }
                hash.update(b);
            }
        }
        for x in faces.iter().flatten() {
            let b = x.to_le_bytes();
            if w.write_all(&b).is_err() {
                return false;
            }
            hash.update(b);
        }
        if w.flush().is_err() {
            return false;
        }
        self.entries.push((points.len(), faces.len(), hash.finalize().into()));
        self.end += points.len() as u64 * 24 + faces.len() as u64 * 12;
        true
    }
    fn restore(&mut self, points: &mut [Vec3], faces: &mut [[u32; 3]]) -> bool {
        if self.file.rewind().is_err() {
            return false;
        }
        let mut r = std::io::BufReader::with_capacity(262144, &mut self.file);
        let (mut a, mut b) = (0, 0);
        for &(nv, nf, expected) in &self.entries {
            let mut hash = Sha256::new();
            let Some(vertices) = points.get_mut(a..a + nv) else { return false };
            let Some(triangles) = faces.get_mut(b..b + nf) else { return false };
            for p in vertices {
                for x in [&mut p.x, &mut p.y, &mut p.z] {
                    let mut raw = [0; 8];
                    if r.read_exact(&mut raw).is_err() {
                        return false;
                    }
                    hash.update(raw);
                    *x = f64::from_le_bytes(raw);
                }
            }
            for x in triangles.iter_mut().flatten() {
                let mut raw = [0; 4];
                if r.read_exact(&mut raw).is_err() {
                    return false;
                }
                hash.update(raw);
                *x = u32::from_le_bytes(raw);
            }
            if <[u8; 32]>::from(hash.finalize()) != expected {
                return false;
            }
            a += nv;
            b += nf;
        }
        a == points.len() && b == faces.len()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use layer_cache::Stream;

    #[test]
    fn spill_preserves_global_faces_and_refuses_damaged_records() {
        let mut spool = Spool { file: tempfile::tempfile().unwrap(), entries: vec![], end: 0 };
        let a = [Vec3::new(-0., 0., 1.), Vec3::new(2., 0., 0.)];
        let b = [Vec3::new(0., 1., 0.)];
        assert!(spool.append(&a, &[]));
        assert!(spool.append(&b, &[[0, 1, 2]]));
        let mut p = [Vec3::ZERO; 3];
        let mut f = [[0; 3]];
        assert!(spool.restore(&mut p, &mut f));
        assert_eq!(p, [a[0], a[1], b[0]]);
        assert_eq!(p[0].x.to_bits(), (-0f64).to_bits());
        assert_eq!(f, [[0, 1, 2]]);
        spool.file.rewind().unwrap();
        spool.file.write_all(&[1]).unwrap();
        assert!(!spool.restore(&mut p, &mut f));
    }

    #[test]
    fn replaced_cache_slot_never_aliases_the_old_layer() {
        let s = Scratch(Default::default());
        s.save(0, b"first");
        assert_eq!(s.load(0, 5).unwrap(), b"first");
        assert!(s.load(0, 4).is_none());
        s.save(SLOTS * LANES, b"next");
        assert!(s.load(0, 5).is_none());
        assert_eq!(s.load(SLOTS * LANES, 5).unwrap(), b"next");
    }
}

// Optional matching input for viewport-gpu's compare_large_meshlet_frames.
// Use a fresh fixture directory so measurements cannot overwrite a reference.
#[cfg(test)]
#[test]
fn build_large_meshlet_fixtures() {
    use cad_geom::structures::{Layer, voxel};
    use cad_values::Vec3;
    use std::hash::{DefaultHasher, Hash, Hasher};
    let Some(dir) = std::env::var_os("SOLIDCRAFT_WRITE_MESH_BENCH") else { return };
    install();
    fn layer(family: &str, pattern: &str) -> Layer {
        Layer {
            design: Default::default(),
            face: None,
            heights: vec![],
            section: "Round".into(),
            placement: String::new(),
            plies: 1,
            gap: 0.,
            sampling: 0.,
            wall: 0.,
            wire_width: 0.,
            offset_u: 0.,
            offset_v: 0.,
            grading: String::new(),
            level: 0.,
            phase: String::new(),
            family: family.into(),
            pattern: pattern.into(),
            axis: "Z".into(),
            blend: String::new(),
            pitch: 4.,
            thickness: 1.,
            angle: 0.,
            skin: 0.,
            start: 0.,
            end: 100.,
            gradient: 0.,
        }
    }
    let width = if std::env::var_os("SOLIDCRAFT_MESH_BENCH_96").is_some() { 96. } else { 48. };
    for (family, name) in [("tpms", "Gyroid"), ("truss", "BCC"), ("weaven", "Plain")] {
        let recipe = layer(family, name);
        let start = std::time::Instant::now();
        let (_stock, _volume, (positions, faces)) =
            voxel::generate_domain_at(Vec3::ZERO, Vec3::new(width, width, width * 0.5), &recipe, Some(0.25), Some(8 << 30)).unwrap();
        let ms = start.elapsed().as_millis();
        let mut digest = DefaultHasher::new();
        for p in &positions {
            [p.x, p.y, p.z].map(f64::to_bits).hash(&mut digest);
        }
        faces.hash(&mut digest);
        eprintln!("{name} {ms} {} {} {}", positions.len(), faces.len(), digest.finish());
        let path = std::path::Path::new(&dir).join(format!("{name}.mesh"));
        let file = File::create_new(path).unwrap();
        let mut output = std::io::BufWriter::new(file);
        output.write_all(&u32::try_from(positions.len()).unwrap().to_le_bytes()).unwrap();
        for p in positions {
            for x in [p.x, p.y, p.z] {
                output.write_all(&(x as f32).to_le_bytes()).unwrap();
            }
        }
        for i in faces.iter().flatten() {
            output.write_all(&i.to_le_bytes()).unwrap();
        }
        output.flush().unwrap();
    }
}
