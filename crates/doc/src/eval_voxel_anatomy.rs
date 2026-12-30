//! Replay posed parts as ordinary grid bodies. Every mesh must be
//! accepted before any of the original model state is changed.
use super::*;

pub(in super::super) fn evaluate(doc: &Document, st: &mut ModelState, f: &Feature, body: &crate::BodyName, layer: &Layer) -> Result<()> {
    let source = st.body(&body.0).ok_or_else(|| DocError::Unknown(body.0.clone()))?;
    let stock = field(source)?;
    let regions = cad_geom::structures::anatomy::apply(stock.as_ref(), layer, doc.voxel_spacing.unwrap_or(0.5), kernel::available_memory_bytes())
        .map_err(|e| DocError::Invalid(e.into()))?;
    let mut regions = regions.into_iter();
    let (grid, mesh) = regions.next().ok_or_else(|| DocError::Invalid("Missing region".into()))?;
    let mut primary = source.clone();
    install(&mut primary, grid, mesh)?;
    primary.structures = None;
    primary.voxel_stock = None;
    let mut extras = Vec::new();
    for ((grid, (points, faces)), prefix) in regions.zip(["Fat", "Dermis"]) {
        let mut part = ModelBody::new(format!("{prefix} {}", body.0), kernel::mesh_body(&points, &faces)?, f.id);
        part.voxel = Some(Arc::new(grid));
        extras.push(part);
    }
    let target = st.bodies.iter_mut().find(|b| b.name == *body).ok_or_else(|| DocError::Unknown(body.0.clone()))?;
    *target = primary;
    for (slot, mut part) in extras.into_iter().enumerate() {
        part.name = if f.body_names.get(slot).is_some_and(|n| !n.is_empty()) { new_name(st, f, slot) } else { unique_body_name(st, &part.name) };
        st.bodies.push(part);
    }
    Ok(())
}
