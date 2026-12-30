//! Scalar grids are retained with evaluated bodies for history replay.
#[path = "eval_voxel_anatomy.rs"]
pub(super) mod anatomy;
#[path = "eval_voxel/mesh_stock.rs"]
mod mesh_stock;
use super::*;
use cad_geom::structures::{
    Layer,
    voxel::{Boolean, Volume},
};
pub(super) use mesh_stock::mesh_stock;

/// The reference export stores one-based line segments and sampled paths in
/// millimetres. Read section profiles without resolving external paths.
pub(super) fn import_yarn_paths(layer: &mut Layer, text: &str) -> Result<()> {
    #[derive(serde::Deserialize)]
    struct Graph {
        schema: String,
        units: String,
        index_base: u8,
        nodes: Vec<[f64; 3]>,
        elements: Vec<[u32; 2]>,
        section: Section,
        #[serde(default)]
        design: serde_json::Value,
    }
    #[derive(serde::Deserialize)]
    struct Section {
        section: String,
        width: f64,
        depth: f64,
        hollow: bool,
        wall: f64,
        top: f64,
        joint: f64,
    }
    if text.len() > 4 * 1024 * 1024 || layer.family != "network" || layer.pattern != "Gitterburg.Weave/1" {
        return Err(DocError::Invalid("Choose Gitterburg.Weave/1 and paste up to 4 MiB of graph JSON".into()));
    }
    let graph: Graph = serde_json::from_str(text).map_err(|e| DocError::Invalid(format!("Invalid Weave graph: {e}")))?;
    let sec = graph.section;
    if graph.schema != "Gitterburg.Weave/1" || graph.units != "mm" || graph.index_base != 1 {
        return Err(DocError::Invalid("Expected Gitterburg.Weave/1 in mm with one-based indices".into()));
    }
    if !(0.0..=10000.).contains(&sec.joint)
        || !(10.0..=400.).contains(&sec.top)
        || !(0.0001..=10000.).contains(&sec.width)
        || !(0.0001..=10000.).contains(&sec.depth)
        || (sec.hollow && sec.wall <= 0.)
    {
        return Err(DocError::Invalid("Use positive section dimensions, a joint diameter of 0–10000 mm and a top scale of 10–400%".into()));
    }
    let (section, depth, width) = match sec.section.as_str() {
        "Circle" => ("Round", sec.width, 0.),
        "Square" => ("Rectangle", sec.width, sec.width),
        "Rectangle" => ("Rectangle", sec.depth, sec.width),
        "Ellipse" => ("Ellipse", sec.depth, sec.width),
        _ => return Err(DocError::Invalid("Unknown Weave section".into())),
    };
    layer.section = section.into();
    layer.thickness = depth;
    layer.wire_width = width;
    layer.wall = if sec.hollow { sec.wall } else { 0. };
    layer.design.joint = sec.joint;
    layer.gradient = sec.top - 100.;
    layer.design.imported = Some(Arc::new(cad_geom::structures::network::Imported { nodes: graph.nodes, elements: graph.elements }));
    let design = &graph.design;
    let invalid = || DocError::Invalid("Invalid Weave thickness profile".into());
    let mut change = layer.clone();
    let mut apply = |name: &str, controls: Vec<u16>, offsets: [f64; 2]| -> Result<()> {
        change.pattern = name.into();
        change.design.cage = controls;
        [change.offset_u, change.offset_v] = offsets;
        cad_geom::structures::network::adjust(layer, &change).map_err(|_| invalid())
    };
    if let Some(values) = design.get("limits") {
        let bounds: [f64; 2] = serde_json::from_value(values.clone()).map_err(|_| invalid())?;
        apply("Thickness limits", Vec::new(), bounds)?;
    }
    if let Some(values) = design.get("tips") {
        let tips: [f64; 2] = serde_json::from_value(values.clone()).map_err(|_| invalid())?;
        if tips.iter().any(|v| !(10.0..=400.).contains(v)) {
            return Err(invalid());
        }
        apply("Tip ratios", tips.map(|v| v.round() as u16).to_vec(), [0.; 2])?;
    }
    if let Some(curves) = design.pointer("/thickness/curves") {
        for (key, curve) in curves.as_object().ok_or_else(invalid)? {
            if curve["enabled"] != true {
                continue;
            }
            let axis = match key.as_str() {
                "Z" => 2,
                "R" => 3,
                "theta" => 4,
                _ => return Err(invalid()),
            };
            let method = match curve["method"].as_str() {
                Some("Linear") => 0,
                Some("PCHIP") | None => 1,
                Some("Cubic spline") => 2,
                Some("B-spline") => 3,
                _ => return Err(invalid()),
            };
            let rows = curve["rows"].as_array().ok_or_else(invalid)?;
            if !(2..=101).contains(&rows.len()) {
                return Err(invalid());
            }
            let mut controls = vec![axis, method];
            for row in rows {
                let [x, y]: [f64; 2] = serde_json::from_value(row.clone()).map_err(|_| invalid())?;
                if !(0.0..=100.).contains(&x) || !(0.1..=10.).contains(&y) {
                    return Err(invalid());
                }
                controls.extend([(100. * x).round() as u16, (100. * y).round() as u16]);
            }
            apply("Thickness curve", controls, [0.; 2])?;
        }
    }
    Ok(())
}

pub(super) fn field(body: &ModelBody) -> Result<Arc<Volume>> {
    body.voxel.clone().ok_or_else(|| DocError::Invalid("Choose a Voxel/Grid body".into()))
}

fn install(body: &mut ModelBody, volume: Volume, (points, triangles): (Vec<Vec3>, Vec<[u32; 3]>)) -> Result<()> {
    let mesh = kernel::mesh_body(&points, &triangles)?;
    *body = body.remade(Traced::unnamed(mesh));
    body.voxel = Some(Arc::new(volume));
    Ok(())
}

type Sampled = (Volume, (Vec<Vec3>, Vec<[u32; 3]>));

impl ModelBody {
    /// A component transfer changes coordinates, including those of the scalar samples.
    pub(crate) fn transferred_grid(&self, doc: &Document, transform: &Mat) -> Result<Self> {
        let mut moved = self.clone();
        if !crate::is_identity(transform) {
            let inv = crate::mat_inverse(transform).ok_or_else(|| DocError::Invalid("Invalid voxel transform".into()))?;
            let (grid, mesh) = field(self)?
                .transformed(transform, &inv, doc.voxel_spacing.unwrap_or(0.5), kernel::available_memory_bytes())
                .map_err(|why| DocError::Invalid(why.into()))?;
            install(&mut moved, grid, mesh)?;
        }
        Ok(moved)
    }
}

pub(super) fn apply(
    doc: &Document,
    st: &mut ModelState,
    f: &Feature,
    targets: &[String],
    operation: Operation,
    (grid, (points, faces)): Sampled,
) -> Result<()> {
    let ids = boolean_targets(doc, st, f, targets, true)?;
    let grid = Arc::new(grid);
    if operation == Operation::NewBody || (operation == Operation::Join && ids.is_empty()) {
        let mut body = ModelBody::new(new_name(st, f, 0), kernel::mesh_body(&points, &faces)?, f.id);
        body.voxel = Some(grid);
        st.bodies.push(body);
    } else {
        if ids.is_empty() {
            return Err(DocError::Invalid("Select a grid target".into()));
        }
        for i in ids {
            let body = st.bodies.get_mut(i).ok_or_else(|| DocError::Invalid("Missing grid target".into()))?;
            voxel::combine(doc, body, std::slice::from_ref(&grid), operation)?;
        }
    }
    Ok(())
}

pub(super) fn primitive(
    doc: &Document,
    st: &mut ModelState,
    f: &Feature,
    operation: Operation,
    shape: cad_geom::structures::voxel::Primitive,
) -> Result<()> {
    let sampled = shape.evaluate(doc.voxel_spacing.unwrap_or(0.5), kernel::available_memory_bytes()).map_err(|e| DocError::Invalid(e.into()))?;
    apply(doc, st, f, &[], operation, sampled)
}

pub(super) fn tool(doc: &Document, vals: &BTreeMap<String, Value>, st: &ModelState, f: &Feature) -> Result<Sampled> {
    use cad_geom::structures::voxel as grid;
    let step = doc.voxel_spacing.unwrap_or(0.5);
    let ram = kernel::available_memory_bytes();
    let unsupported = || DocError::Invalid("This option requires a CAD reference. Use a sketch or a numeric extent in Voxel/Grid.".into());
    let result = match &f.kind {
        FeatureKind::Extrude { sketch, profiles, extent, thin, .. } => {
            if extent.to_next || extent.to_ref.is_some() || extent.from_ref.is_some() || extent.to2_ref.is_some() || extent.symmetric_offset {
                return Err(unsupported());
            }
            let ss = constructor_profile_in_frame(doc, require_sketch(doc, st, sketch.0, "sketch")?, f)?;
            let regions = match thin {
                Some(thin) => thin_regions_closed(vals, &ss, thin, profiles)?.into_iter().map(|(r, _)| r).collect(),
                None => select_profiles(&ss, profiles)?,
            };
            let off = extent.start_offset.as_deref().map(|v| val(vals, v, Kind::Length)).transpose()?.unwrap_or(0.)
                + extent.from.as_ref().map_or(0., |p| ss.plane.height(p.0));
            let reach = st.bodies.iter().filter_map(|b| b.voxel.as_ref()).map(|v| grid::reach(&ss.plane, v)).fold(0., f64::max) + off.abs() + step;
            let d = if extent.through_all {
                reach
            } else if let Some(p) = &extent.to {
                ss.plane.height(p.0) - off + extent.to_offset.as_deref().map(|v| val(vals, v, Kind::Length)).transpose()?.unwrap_or(0.)
            } else {
                val(vals, &extent.distance, Kind::Length)?
            };
            let second = if extent.through_all2 {
                Some(SecondEnd::Reach(reach))
            } else {
                extent.to2.as_ref().map(|p| SecondEnd::Level(ss.plane.height(p.0) - off))
            };
            let (a, b) = extent_sides(vals, extent, d, extent.direction, second)?;
            extrude_within_reach([a + off, b + off])?;
            let tp = extent.taper.as_deref().map(|v| val(vals, v, Kind::Angle)).transpose()?.unwrap_or(0.);
            let tp2 = extent.taper2.as_deref().map(|v| val(vals, v, Kind::Angle)).transpose()?.unwrap_or(tp);
            if tp == 0. && tp2 == 0. {
                grid::extrude(&ss.plane, &regions, a + off, b + off, step, ram)
            } else {
                grid::draft(&ss.plane, &regions, [a, b], [tp2, tp], off, step, ram)
            }
        }
        FeatureKind::Revolve { sketch, profiles, axis, angle, angle2, symmetric, convention, to, to_ref, .. } => {
            if to_ref.is_some() {
                return Err(unsupported());
            }
            let (ss, regions, o, d) = revolve_profile(doc, vals, st, f, *sketch, profiles, axis)?;
            let turn = (ss.plane.to_world(o), ss.plane.dir_to_world(d));
            let angles = (val(vals, angle, Kind::Angle)?, angle2.as_deref().map(|v| val(vals, v, Kind::Angle)).transpose()?);
            let range =
                revolve_extent_with_convention(st, &ss.plane, &regions, turn, angles, *symmetric, to.as_ref().map(|p| Vec3::from(*p)), *convention)?;
            grid::revolve(&ss.plane, &regions, turn.0, range.rotation_axis, [range.display_start, range.sweep], step, ram)
        }
        FeatureKind::Loft { sections, rails, centerline, connectors, leave, continuity, .. } => {
            if !rails.is_empty()
                || centerline.is_some()
                || !connectors.is_empty()
                || crate::LoftEndLeave::any_set(leave)
                || continuity.iter().any(|&g| g != kernel::Continuity::G0)
            {
                return Err(unsupported());
            }
            let mut profiles = Vec::new();
            for sec in sections {
                let ss = sketch_in_feature_frame(doc, require_sketch(doc, st, sec.sketch.0, "sketch")?, f.component)?;
                let regions = solidcraft_sketch::merge_regions(&select_profiles(&ss, &sec.profiles)?);
                let [r] = regions.as_slice() else {
                    return Err(unsupported());
                };
                profiles.push((ss.plane, r.clone()));
            }
            grid::loft(&profiles, step, ram)
        }
        FeatureKind::Sweep { sketch, profiles, path_sketch, path, path_body, orientation, twist, scale, rails, rail_fit, .. } => {
            if path_body.is_some() || !rails.is_empty() || !matches!(orientation, crate::SweepOrientation::Perpendicular) {
                return Err(unsupported());
            }
            let readers = sweep_readers(doc, sketch.0, path, *path_sketch, rails);
            let frames = ReadFrames::of(doc, f, &readers, true);
            let curves = path_curves(doc, st, path, *path_sketch, f.component, &frames)?;
            let ss = require_sketch(doc, st, sketch.0, "sketch")?;
            let owner = doc.feature(sketch.0).map(|g| g.component).unwrap_or(0);
            let ss = profile_with_transform(ss, &frames.relative(doc, owner)?)?;
            let regions = solidcraft_sketch::merge_regions(&select_profiles(&ss, profiles)?);
            let start = regions.first().map(|r| ss.plane.to_world(r.centroid())).ok_or_else(unsupported)?;
            let segments = path_segments_at(&curves, start, Some(&ss.plane))?;
            let ctl = sweep_control(vals, orientation, twist, scale, Vec::new(), *rail_fit)?;
            grid::sweep(&ss.plane, &regions, &segments, ctl.twist, ctl.scale, step, ram)
        }
        FeatureKind::Pipe { path_sketch, path, path_body, diameter, wall, .. } => {
            if path_body.is_some() {
                return Err(unsupported());
            }
            let ps = require_sketch(doc, st, path_sketch.0, "sketch")?;
            let ps = path_in_frame(doc, ps, f.component)?;
            let segs = path_segments_at(&curves_in(&ps, path), Vec3::new(f64::NAN, f64::NAN, f64::NAN), None)?;
            let seg = segs.first().ok_or_else(unsupported)?;
            let (dir, _) = seg.tangents().ok_or_else(unsupported)?;
            let plane = Plane::from_normal(seg.start(), dir).ok_or_else(unsupported)?;
            let section = pipe_region(vals, val(vals, diameter, Kind::Length)? / 2., wall)?;
            grid::sweep(&plane, &[section], &segs, 0., 1., step, ram)
        }
        _ => return Err(unsupported()),
    };
    result.map_err(|e| DocError::Invalid(e.into()))
}

/// Sample in the result frame without changing the source solid or its placement.
pub(super) fn in_frame(doc: &Document, body: &ModelBody, frame: Mat) -> Result<Arc<Volume>> {
    let world = body_world(doc, body);
    let relative = if world == frame {
        None
    } else {
        let inverse = crate::mat_inverse(&frame).ok_or_else(|| DocError::Invalid("Invalid target placement".into()))?;
        Some(crate::mat_mul(&inverse, &world))
    };
    let step = doc.voxel_spacing.unwrap_or(0.5);
    let memory = kernel::available_memory_bytes();
    if let Some(grid) = &body.voxel {
        let Some(m) = relative else { return Ok(Arc::clone(grid)) };
        let inv = crate::mat_inverse(&m).ok_or_else(|| DocError::Invalid("Invalid voxel transform".into()))?;
        let (grid, _) = grid.transformed(&m, &inv, step, memory).map_err(|e| DocError::Invalid(e.into()))?;
        return Ok(Arc::new(grid));
    }
    if body.body.is_mesh() || body.sheet || !body.body.is_manifold_solid()? {
        return Err(DocError::Invalid("Voxel Combine requires a closed CAD solid or a grid body".into()));
    }
    let transformed;
    let solid = if let Some(m) = relative {
        transformed = kernel::transform_matrix(&body.body, m)?;
        &transformed
    } else {
        &body.body
    };
    let bounds = solid.exact_bounds()?;
    let (grid, _) = kernel::probe::probe(solid, "voxel combine", |probe| {
        cad_geom::structures::voxel::rasterize(bounds, step, memory, |origin, dir| {
            Some(probe.ray_hits(origin, dir)?.into_iter().map(|hit| (hit.distance, hit.face)).collect())
        })
    })?
    .map_err(|why| DocError::Invalid(why.into()))?;
    Ok(Arc::new(grid))
}

pub(super) fn combine(doc: &Document, target: &mut ModelBody, tools: &[Arc<Volume>], op: Operation) -> Result<()> {
    let op = match op {
        Operation::Join => Boolean::Union,
        Operation::Cut => Boolean::Difference,
        Operation::Intersect => Boolean::Intersection,
        Operation::NewBody => return Err(DocError::Invalid("Select a boolean operation".into())),
    };
    for tool in tools {
        let (grid, mesh) = field(target)?
            .boolean(tool, op, doc.voxel_spacing.unwrap_or(0.5), kernel::available_memory_bytes())
            .map_err(|e| DocError::Invalid(e.into()))?;
        install(target, grid, mesh)?;
    }
    Ok(())
}

/// Retain the exact sampled facets for picking and export. Give their corners
/// the same crease-aware lighting used by the viewport's smooth mesh levels.
fn structure_mesh((positions, triangles): (Vec<Vec3>, Vec<[u32; 3]>), grid: &Volume, layers: &[Layer]) -> Result<Body> {
    let (points, faces, normals) = grid.display_surface((positions, triangles), layers, kernel::available_memory_bytes());
    if let Some(corners) = normals {
        return Ok(kernel::mesh_body_with_normals(&points, &faces, &corners)?);
    }
    Ok(kernel::mesh_body(&points, &faces)?)
}

/// The sample interval of feature `id`: the design's own, or a coarse one for a draft.
fn structure_spacing(doc: &Document, id: u64, size: Vec3, layers: &[Layer]) -> Result<Option<f64>> {
    if !crate::progress::drafts(id) {
        return Ok(doc.voxel_spacing);
    }
    let coarse = cad_geom::structures::voxel::draft_spacing(size, layers)
        .filter(|step| doc.voxel_spacing.is_none_or(|exact| *step > 1.5 * exact))
        .ok_or_else(|| DocError::Invalid("This structure has no draft".into()))?;
    crate::progress::drafted();
    Ok(Some(coarse))
}

#[cfg(not(target_arch = "wasm32"))]
#[path = "eval_voxel/scratch.rs"]
mod scratch;

/// Run a structure's sampling so that a preview left behind ends it part way.
fn stoppable<R>(f: impl FnOnce() -> R) -> R {
    #[cfg(not(target_arch = "wasm32"))]
    scratch::install();
    cad_geom::structures::stop::watching(crate::progress::cancelled, f)
}

/// Generate directly from the saved domain. Publish only a completed body.
pub(super) fn generate(
    doc: &Document,
    st: &mut ModelState,
    f: &Feature,
    (low, size): (Vec3, Vec3),
    layer: Layer,
    warning: &mut Option<String>,
) -> Result<()> {
    if layer.family == "network"
        && crate::progress::drafts(f.id)
        && let Some(progress) = crate::progress::current()
        && progress.wants_lines()
    {
        let paths = stoppable(|| cad_geom::structures::voxel::domain_lines(low, size, &layer, doc.voxel_spacing, kernel::available_memory_bytes()))
            .map_err(|why| DocError::Invalid(why.into()))?;
        progress.set_lines(paths);
        return Err(DocError::Invalid("Centreline preview only".into()));
    }
    let spacing = structure_spacing(doc, f.id, size, std::slice::from_ref(&layer))?;
    let (stock, grid, (points, triangles)) =
        stoppable(|| cad_geom::structures::voxel::generate_domain_at(low, size, &layer, spacing, kernel::available_memory_bytes()))
            .map_err(|why| DocError::Invalid(why.into()))?;
    let shells = structure_shells(points.len(), &triangles);
    if shells > 1 {
        append_warning(warning, format!("Structure has {shells} disconnected surfaces. Inspect cavities and loose fragments."));
    }
    let mesh = structure_mesh((points, triangles), &grid, std::slice::from_ref(&layer))?;
    let mut body = ModelBody::new(new_name(st, f, 0), mesh, f.id);
    body.voxel = Some(Arc::new(grid));
    body.voxel_stock = Some(Arc::new(stock));
    body.structures = Some(Arc::new((body.body.clone(), vec![layer])));
    st.bodies.push(body);
    Ok(())
}

pub(super) fn structure(doc: &Document, id: u64, target: &mut ModelBody, layers: Vec<Layer>, warning: &mut Option<String>) -> Result<()> {
    let stock = target.voxel_stock.clone().unwrap_or(field(target)?);
    if let [layer] = layers.as_slice()
        && layer.open_surface()
    {
        let (points, faces) =
            stock.level_surface(layer, doc.voxel_spacing, kernel::available_memory_bytes()).map_err(|why| DocError::Invalid(why.into()))?;
        *target = target.remade(Traced::unnamed(kernel::mesh_body(&points, &faces)?));
        target.voxel = None;
        target.voxel_stock = Some(stock);
        target.structures = Some(Arc::new((target.body.clone(), layers)));
        append_warning(warning, "This open surface has zero material volume. Edit the source generator for solid operations.".into());
        return Ok(());
    }
    if crate::progress::drafts(id)
        && let Some(progress) = crate::progress::current()
        && progress.wants_lines()
        && let Some(layer) = layers.last().filter(|l| l.family == "network")
    {
        let paths = stoppable(|| {
            cad_geom::structures::network::Paths::centrelines(layer, &stock, doc.voxel_spacing.unwrap_or(0.5), kernel::available_memory_bytes())
        })
        .map_err(|why| DocError::Invalid(why.into()))?;
        progress.set_lines(paths);
        // Stop the scratch evaluation before it can cache stock as a completed feature.
        return Err(DocError::Invalid("Centreline preview only".into()));
    }
    let spacing = structure_spacing(doc, id, stock.bounds.size(), &layers)?;
    let (grid, mesh) = stoppable(|| stock.structure_at(&layers, spacing.unwrap_or(0.5), kernel::available_memory_bytes(), spacing.is_some()))
        .map_err(|e| DocError::Invalid(e.into()))?;
    let shells = structure_shells(mesh.0.len(), &mesh.1);
    if shells > 1 {
        append_warning(warning, format!("Structure has {shells} disconnected surfaces. Inspect cavities and loose fragments."));
    }
    *target = target.remade(Traced::unnamed(structure_mesh(mesh, &grid, &layers)?));
    target.voxel = Some(Arc::new(grid));
    target.voxel_stock = Some(stock);
    target.structures = Some(Arc::new((target.body.clone(), layers)));
    Ok(())
}

pub(super) fn opening(doc: &Document, target: &mut ModelBody, size: f64, bevel: bool) -> Result<()> {
    let (grid, mesh) = field(target)?
        .opening(size, bevel, doc.voxel_spacing.unwrap_or(0.5), kernel::available_memory_bytes())
        .map_err(|e| DocError::Invalid(e.into()))?;
    install(target, grid, mesh)
}

pub(super) fn shell(doc: &Document, target: &mut ModelBody, thickness: f64) -> Result<()> {
    let (grid, mesh) = field(target)?
        .shell(thickness, doc.voxel_spacing.unwrap_or(0.5), kernel::available_memory_bytes())
        .map_err(|e| DocError::Invalid(e.into()))?;
    install(target, grid, mesh)
}

/// Keep Move's surface and the field used by later Combine operations in sync.
pub(super) fn move_field(doc: &Document, source: &ModelBody, motion: &Mat, out: &mut ModelBody) -> Result<()> {
    if source.voxel.is_some() {
        let moved = source.transferred_grid(doc, motion)?;
        *out = out.remade(Traced::unnamed(moved.body));
        out.voxel = moved.voxel;
    }
    Ok(())
}

pub(super) fn copies(doc: &Document, st: &mut ModelState, f: &Feature, bodies: &[crate::BodyName], mats: &[Mat], join: bool) -> Result<()> {
    if bodies.is_empty() {
        return Err(DocError::Invalid("Select grid bodies to copy".into()));
    }
    let mut slot = 0;
    for name in bodies {
        let index = st.bodies.iter().position(|b| b.name == name.0).ok_or_else(|| DocError::Unknown(name.0.clone()))?;
        let seed = st.bodies.get(index).cloned().ok_or_else(|| DocError::Unknown(name.0.clone()))?;
        let source = field(&seed)?;
        for m in mats {
            let inv = crate::mat_inverse(m).ok_or_else(|| DocError::Invalid("Invalid voxel transform".into()))?;
            let (grid, mesh) = source
                .transformed(m, &inv, doc.voxel_spacing.unwrap_or(0.5), kernel::available_memory_bytes())
                .map_err(|e| DocError::Invalid(e.into()))?;
            if join {
                let dest = st.bodies.get_mut(index).ok_or_else(|| DocError::Unknown(name.0.clone()))?;
                combine(doc, dest, &[Arc::new(grid)], Operation::Join)?;
            } else {
                let mut copy = ModelBody::new(new_name(st, f, slot), seed.body.clone(), f.id);
                install(&mut copy, grid, mesh)?;
                st.bodies.push(copy);
                slot += 1;
            }
        }
    }
    Ok(())
}
