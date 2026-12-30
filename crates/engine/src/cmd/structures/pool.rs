//! Native transfer from a committed body, only on explicit confirmation.
use crate::{Result, Session, params::bad};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::{
    fs,
    io::Read,
    path::{Path, PathBuf},
};

const CMD: &str = "voxel.rustmech";

pub(super) fn root() -> Result<PathBuf> {
    if let Some(dir) = std::env::var_os("RUSTMECH_DESIGN_POOL").filter(|s| !s.is_empty()) {
        let dir = PathBuf::from(dir);
        if !dir.is_absolute() {
            return Err(bad(CMD, "Use an absolute RUSTMECH_DESIGN_POOL path"));
        }
        return Ok(dir);
    }
    let base = std::env::var_os("LOCALAPPDATA")
        .map(PathBuf::from)
        .or_else(|| std::env::home_dir().map(|d| d.join(".local/share")))
        .filter(|p| p.is_absolute())
        .ok_or_else(|| bad(CMD, "Set RUSTMECH_DESIGN_POOL"))?;
    Ok(base.join("Gitterburg-RustMech/DesignPool"))
}

pub(super) fn publish(s: &mut Session, body: &str, name: &str, root: &Path) -> Result<Value> {
    if !s.model.state().body(body).is_some_and(|b| b.voxel.is_some()) {
        return Err(bad(CMD, "Select a Voxel/Grid body"));
    }
    let name = if name.trim().is_empty() { body } else { name.trim() };
    if name.len() > 512 {
        return Err(bad(CMD, "Use a shorter design name"));
    }
    let id = format!("{:032x}", solidcraft_doc::ids::new_object_id().map_err(|e| bad(CMD, e.to_string()))?.bits());
    let io = |e: std::io::Error| bad(CMD, e.to_string());
    fs::create_dir_all(root).map_err(io)?;
    let temp = tempfile::Builder::new().prefix(".incoming-").suffix("_x").tempdir_in(root).map_err(io)?;
    let geometry = temp.path().join("geometry.stl");
    super::super::file::export(s, &json!({"path":geometry,"format":"stl","bodies":[body]}))?;
    let mut file = fs::File::open(&geometry).map_err(io)?;
    let mut header = [0u8; 84];
    file.read_exact(&mut header).map_err(io)?;
    let [a, b, c, d] = header.last_chunk::<4>().copied().ok_or_else(|| bad(CMD, "Missing STL count"))?;
    let triangles = u32::from_le_bytes([a, b, c, d]);
    if triangles == 0 || file.metadata().map_err(io)?.len() != 84 + 50 * u64::from(triangles) {
        return Err(bad(CMD, "Incomplete binary STL"));
    }
    let mut hash = Sha256::new();
    hash.update(header);
    let mut buffer = [0u8; 32768];
    loop {
        if solidcraft_doc::progress::cancelled() {
            return Err(bad(CMD, "Transfer cancelled"));
        }
        let n = file.read(&mut buffer).map_err(io)?;
        if n == 0 {
            break;
        }
        hash.update(buffer.get(..n).ok_or_else(|| bad(CMD, "Invalid read"))?);
    }
    drop(file);
    let digest = format!("{:x}", hash.finalize());
    let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_err(|e| bad(CMD, e.to_string()))?;
    let manifest = json!({"schema_version":1,"id":id,"name":name,"source":"GitterCraft",
        "created_at":crate::crash::utc(now.as_secs()),"units":"mm","geometry":"geometry.stl","sha256":digest,
        "parameters":{"body":body,"source_mode":"voxel","voxel_spacing":s.doc.voxel_spacing}});
    let bytes = serde_json::to_vec_pretty(&manifest).map_err(|e| bad(CMD, e.to_string()))?;
    fs::write(temp.path().join("manifest.json"), bytes).map_err(io)?;
    if solidcraft_doc::progress::cancelled() {
        return Err(bad(CMD, "Transfer cancelled"));
    }
    fs::rename(temp.path(), root.join(&id)).map_err(io)?;
    Ok(json!({"id":id,"name":name,"triangles":triangles,"sha256":digest}))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn voxel_rustmech_local_package() {
        let dir = tempfile::Builder::new().suffix("_x").tempdir().unwrap();
        let mut s = Session::default();
        s.execute("file.new", &json!({"mode":"voxel","voxel_spacing":1})).unwrap();
        s.execute("solid.box", &json!({"body_name":"Part","length":4,"width":4,"height":4})).unwrap();
        let result = publish(&mut s, "Part", "Cube", dir.path()).unwrap();
        let id = result["id"].as_str().unwrap();
        assert_eq!(id.len(), 32);
        let package = dir.path().join(id);
        let manifest: Value = serde_json::from_slice(&fs::read(package.join("manifest.json")).unwrap()).unwrap();
        assert_eq!(manifest["units"], "mm");
        assert_eq!(manifest["id"], id);
        assert_eq!(manifest["sha256"], format!("{:x}", Sha256::digest(fs::read(package.join("geometry.stl")).unwrap())));
        assert!(publish(&mut s, "missing", "Cube", dir.path()).is_err());
        assert_eq!(fs::read_dir(dir.path()).unwrap().count(), 1);
    }
}
