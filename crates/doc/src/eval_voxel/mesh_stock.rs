//! Import the original mesh geometry as a grid stock in voxel designs.
use super::*;

pub(in crate::eval) fn mesh_stock(doc: &Document, body: &mut ModelBody) -> Result<()> {
    if !body.body.is_closed_mesh() {
        return Err(DocError::Invalid("Voxel/Grid needs a closed mesh. Repair open edges before importing.".into()));
    }
    let (points, triangles) = body.body.triangle_mesh().ok_or_else(|| DocError::Invalid("Expected a mesh body".into()))?;
    let (grid, mesh) = cad_geom::structures::voxel::from_mesh(points, triangles, doc.voxel_spacing.unwrap_or(0.5), kernel::available_memory_bytes())
        .map_err(|e| DocError::Invalid(e.into()))?;
    install(body, grid, mesh)
}
