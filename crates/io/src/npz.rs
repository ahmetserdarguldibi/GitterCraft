//! Gitterburg generated_model NPZ snapshots and explicitly selected atlas
//! pairs. Read only the requested arrays. No extraction, paths or pickle.
use super::{IoError, MeshObject, Result, Vec3};
use std::io::{Cursor, Read};
use zip::ZipArchive;

const MAX_ARRAYS: usize = 16384;
const MAX_NODES: usize = 4_000_000;
const MAX_FACES: usize = 8_000_000;
const TOO_LARGE: &str = "mesh exceeds NPZ limits";
const BAD_HEADER: &str = "invalid NumPy header";
const BAD_SHAPE: &str = "expected a three-column array";

fn bad(s: impl std::fmt::Display) -> IoError {
    IoError::Invalid(format!("Gitterburg NPZ: {s}"))
}

fn read_exact<const N: usize>(stream: &mut impl Read) -> Result<[u8; N]> {
    let mut buf = [0; N];
    stream.read_exact(&mut buf).map_err(bad)?;
    Ok(buf)
}

struct Array {
    dtype: String,
    shape: String,
    column_major: bool,
    raw: Vec<u8>,
}

impl Array {
    fn rows(&self) -> Result<usize> {
        let mut dims = self.shape.split(',').map(str::trim);
        let n = dims.next().and_then(|s| s.parse::<usize>().ok()).ok_or_else(|| bad(BAD_SHAPE))?;
        if dims.next() != Some("3") || dims.any(|d| !d.is_empty()) {
            return Err(bad(BAD_SHAPE));
        }
        Ok(n)
    }
    fn elements<const W: usize, T>(&self, decode: impl Fn([u8; W]) -> Result<T>, mut push: impl FnMut([T; 3]) -> Result<()>) -> Result<()> {
        let rows = self.rows()?;
        let (items, tail) = self.raw.as_chunks::<W>();
        if !tail.is_empty() || rows.checked_mul(3) != Some(items.len()) {
            return Err(bad("array size differs from its shape"));
        }
        for r in 0..rows {
            let value = |col: usize| {
                let index = if self.column_major { col * rows + r } else { 3 * r + col };
                let bytes = items.get(index).ok_or_else(|| bad(BAD_SHAPE))?;
                decode(*bytes)
            };
            push([value(0)?, value(1)?, value(2)?])?;
        }
        Ok(())
    }
}

// NumPy writes a small literal dictionary of primitives. Only parse the
// numeric and scalar-unicode header grammar needed for this file format.
fn header(stream: &mut impl Read) -> Result<(String, String, bool)> {
    if read_exact::<6>(stream)? != *b"\x93NUMPY" {
        return Err(bad(BAD_HEADER));
    }
    let n = match read_exact::<2>(stream)? {
        [1, 0] => usize::from(u16::from_le_bytes(read_exact(stream)?)),
        [2 | 3, 0] => u32::from_le_bytes(read_exact(stream)?) as usize,
        _ => return Err(bad("unsupported NPY version")),
    };
    if n > 4096 {
        return Err(bad(BAD_HEADER));
    }
    let mut raw = vec![0; n];
    stream.read_exact(&mut raw).map_err(bad)?;
    let text = std::str::from_utf8(&raw).map_err(bad)?.trim();
    let mut rest = text.strip_prefix('{').and_then(|s| s.strip_suffix('}')).ok_or_else(|| bad(BAD_HEADER))?;
    let mut dtype = None;
    let mut shape = None;
    let mut order = None;
    for _ in 0..3 {
        let (key, raw) = rest.split_once(':').ok_or_else(|| bad(BAD_HEADER))?;
        let value = raw.trim_start();
        let tail = match key.trim() {
            "'descr'" if dtype.is_none() => {
                let (s, tail) = value.strip_prefix('\'').and_then(|s| s.split_once('\'')).ok_or_else(|| bad(BAD_HEADER))?;
                dtype = Some(s.to_owned());
                tail
            }
            "'shape'" if shape.is_none() => {
                let (s, tail) = value.strip_prefix('(').and_then(|s| s.split_once(')')).ok_or_else(|| bad(BAD_HEADER))?;
                shape = Some(s.trim().to_owned());
                tail
            }
            "'fortran_order'" if order.is_none() => {
                let (flag, tail) = if let Some(s) = value.strip_prefix("True") {
                    (true, s)
                } else if let Some(s) = value.strip_prefix("False") {
                    (false, s)
                } else {
                    return Err(bad(BAD_HEADER));
                };
                order = Some(flag);
                tail
            }
            _ => return Err(bad(BAD_HEADER)),
        };
        rest = tail.trim_start().strip_prefix(',').unwrap_or(tail).trim();
    }
    if !rest.is_empty() {
        return Err(bad(BAD_HEADER));
    }
    let (Some(dtype), Some(shape), Some(order)) = (dtype, shape, order) else {
        return Err(bad(BAD_HEADER));
    };
    Ok((dtype, shape, order))
}

struct Reader<'a> {
    archive: ZipArchive<Cursor<&'a [u8]>>,
    remaining: usize,
}

impl Reader<'_> {
    fn array(&mut self, name: &str, limit: usize) -> Result<Array> {
        let mut entry = self.archive.by_name(name).map_err(|e| bad(format!("{name}: {e}")))?;
        let cap = limit.min(self.remaining);
        if entry.size() > cap as u64 + 4108 {
            return Err(bad(TOO_LARGE));
        }
        let (dtype, shape, column_major) = header(&mut entry)?;
        let mut raw = Vec::new();
        raw.try_reserve_exact(cap.min(entry.size() as usize)).map_err(|_| bad(TOO_LARGE))?;
        entry.take(cap as u64 + 1).read_to_end(&mut raw).map_err(bad)?;
        if raw.len() > cap {
            return Err(bad(TOO_LARGE));
        }
        self.remaining -= raw.len();
        Ok(Array { dtype, shape, column_major, raw })
    }

    fn chunks(&mut self) -> Result<usize> {
        #[derive(serde::Deserialize)]
        struct Metadata {
            #[serde(default)]
            mesh_chunk_count: usize,
        }
        let data = self.array("metadata.npy", 8 << 20)?;
        let size = data.dtype.strip_prefix("<U").and_then(|s| s.parse::<usize>().ok());
        if !data.shape.is_empty() || size.and_then(|n| n.checked_mul(4)) != Some(data.raw.len()) {
            return Err(bad("invalid metadata type"));
        }
        let mut json = String::new();
        for &unit in data.raw.as_chunks::<4>().0 {
            json.push(char::from_u32(u32::from_le_bytes(unit)).ok_or_else(|| bad("invalid Unicode metadata"))?);
        }
        let meta: Metadata = serde_json::from_str(json.trim_end_matches('\0')).map_err(bad)?;
        if meta.mesh_chunk_count > 4096 {
            return Err(bad("too many mesh chunks"));
        }
        Ok(meta.mesh_chunk_count)
    }

    fn append(&mut self, points: &str, faces: &str, positions: &mut Vec<Vec3>, indices: &mut Vec<[u32; 3]>) -> Result<()> {
        let start = positions.len();
        let p = self.array(points, (MAX_NODES - start) * 24)?;
        let n = p.rows()?;
        if n > MAX_NODES - start {
            return Err(bad(TOO_LARGE));
        }
        positions.try_reserve_exact(n).map_err(|_| bad(TOO_LARGE))?;
        let add = |xyz: [f64; 3]| {
            if xyz.iter().any(|x| !x.is_finite() || x.abs() > solidcraft_doc::point_cloud::MAX_COORD) {
                return Err(bad("invalid vertex"));
            }
            positions.push(Vec3::from(xyz));
            Ok(())
        };
        match p.dtype.as_str() {
            "<f4" => p.elements(|b| Ok(f64::from(f32::from_le_bytes(b))), add)?,
            "<f8" => p.elements(|b| Ok(f64::from_le_bytes(b)), add)?,
            _ => return Err(bad("expected float32 or float64 vertices")),
        }
        drop(p);
        let t = self.array(faces, (MAX_FACES - indices.len()) * 24)?;
        let count = t.rows()?;
        if count > MAX_FACES - indices.len() {
            return Err(bad(TOO_LARGE));
        }
        indices.try_reserve_exact(count).map_err(|_| bad(TOO_LARGE))?;
        let add = |abc: [u32; 3]| {
            if abc.iter().any(|&v| v as usize >= n) {
                return Err(bad("triangle index outside its own chunk"));
            }
            indices.push(abc.map(|v| v + start as u32));
            Ok(())
        };
        match t.dtype.as_str() {
            "<i4" | "<u4" => t.elements(|b| Ok(u32::from_le_bytes(b)), add)?,
            "<i8" | "<u8" => t.elements(|b| u32::try_from(u64::from_le_bytes(b)).map_err(bad), add)?,
            _ => return Err(bad("expected integer triangle indices")),
        }
        Ok(())
    }
}

pub(super) fn read(bytes: &[u8], stem: &str, member: Option<&str>) -> Result<MeshObject> {
    if bytes.len() > 512 << 20 {
        return Err(bad(TOO_LARGE));
    }
    let archive = ZipArchive::new(Cursor::new(bytes)).map_err(bad)?;
    if archive.len() > MAX_ARRAYS {
        return Err(bad("too many array entries"));
    }
    let mut reader = Reader { archive, remaining: 256 << 20 };
    let mut name = stem.to_string();
    let mut positions = Vec::new();
    let mut indices = Vec::new();
    if let Some(id) = member {
        if id.is_empty() || id.len() > 128 || !id.bytes().all(|c| c.is_ascii_alphanumeric() || matches!(c, b'.' | b'_' | b'-')) {
            return Err(bad("invalid atlas member name"));
        }
        name = format!("{stem}-{id}");
        reader.append(&format!("p{id}.npy"), &format!("f{id}.npy"), &mut positions, &mut indices)?;
    } else {
        let chunks = reader.chunks()?;
        if chunks == 0 {
            reader.append("vertices.npy", "faces.npy", &mut positions, &mut indices)?;
        } else {
            for i in 0..chunks {
                reader.append(&format!("chunk-{i}-vertices.npy"), &format!("chunk-{i}-faces.npy"), &mut positions, &mut indices)?;
            }
        }
    }
    if indices.is_empty() {
        return Err(bad("no triangle mesh in the selected snapshot"));
    }
    Ok(MeshObject { name, positions, triangles: indices, ..Default::default() })
}

#[cfg(any(test, feature = "test-support"))]
pub(super) mod test_data {
    use super::*;
    use std::io::Write;
    use zip::{ZipWriter, write::SimpleFileOptions};

    pub fn fixture(chunks: usize, bad_index: bool) -> Vec<u8> {
        let mut archive = ZipWriter::new(Cursor::new(Vec::new()));
        let mut put = |name: &str, kind: &str, shape: &str, col: &str, bytes: &[u8]| {
            let mut head = format!("{{'descr': '{kind}', 'fortran_order': {col}, 'shape': ({shape}), }}");
            while (head.len() + 11) % 64 != 0 {
                head.push(' ');
            }
            head.push('\n');
            archive.start_file(name, SimpleFileOptions::default()).unwrap();
            archive.write_all(b"\x93NUMPY\x01\x00").unwrap();
            archive.write_all(&(head.len() as u16).to_le_bytes()).unwrap();
            archive.write_all(head.as_bytes()).unwrap();
            archive.write_all(bytes).unwrap();
        };
        let meta = format!(r#"{{"mesh_chunk_count":{chunks}}}"#);
        let utf32 = meta.chars().flat_map(|c| (c as u32).to_le_bytes()).collect::<Vec<_>>();
        put("metadata.npy", &format!("<U{}", meta.len()), "", "False", &utf32);
        let xyz = [0f32, 2., 0., 0., 0., 0., 2., 0., 0., 0., 0., 2.].into_iter().flat_map(f32::to_le_bytes).collect::<Vec<_>>();
        let abc = [0i32, 2, 1, 0, 3, 2, 0, 1, 3, 1, 2, if bad_index { -1 } else { 3 }].into_iter().flat_map(i32::to_le_bytes).collect::<Vec<_>>();
        for i in 0..chunks.max(1) {
            let prefix = if chunks == 0 { String::new() } else { format!("chunk-{i}-") };
            put(&format!("{prefix}vertices.npy"), "<f4", "4, 3", "True", &xyz);
            put(&format!("{prefix}faces.npy"), "<i4", "4, 3", "False", &abc);
        }
        put("pArm.l.npy", "<f4", "4, 3", "True", &xyz);
        put("fArm.l.npy", "<i4", "4, 3", "False", &abc);
        archive.finish().unwrap().into_inner()
    }
}

#[cfg(test)]
mod tests {
    use super::{read, test_data::fixture};

    #[test]
    fn voxel_gitterburg_npz_pairs_and_chunk_offsets() {
        let flat = fixture(0, false);
        let model = read(&flat, "Model", None).unwrap();
        assert_eq!(model.positions[2].y, 2.);
        assert_eq!(model.triangles[2], [0, 1, 3]);
        let atlas = read(&flat, "Atlas", Some("Arm.l")).unwrap();
        assert_eq!(atlas.triangles, model.triangles);
        assert!(read(&flat, "Atlas", Some("../Arm.l")).is_err());
        let merged = read(&fixture(2, false), "Chunks", None).unwrap();
        assert_eq!(merged.triangles[6], [4, 5, 7]);
        assert!(read(&fixture(1, true), "Invalid", None).is_err());
        assert!(read(&flat[..flat.len() / 2], "Truncated", None).is_err());
    }
}
