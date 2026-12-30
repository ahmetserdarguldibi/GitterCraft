//! Create one editable structure layer on the named body.
#[cfg(not(target_arch = "wasm32"))]
mod compression;
#[cfg(not(target_arch = "wasm32"))]
mod pool;
use crate::schema::structures::{Compression, CompressionReport};
use crate::schema::structures::{PrintQuery, PrintReport};
use crate::schema::structures::{Transfer, TransferReport};
use crate::schema::structures::{WeaveQuery, WeaveSummary};
const WEAVE: TypedContract<WeaveQuery> = TypedContract::new();
const PRINT: TypedContract<PrintQuery> = TypedContract::new();
const TRANSFER: TypedContract<Transfer> = TypedContract::new();
const LOAD: TypedContract<Compression> = TypedContract::new();
use super::{
    CommandSpec,
    features::{add_feature, check_expr},
};
use crate::schema::structures::{GridQuery, GridReport, GridSpacing};
use crate::{
    Result, Session,
    params::{bad, req_expr, str_},
    schema::{TypedContract, features::FeatureResult, output_schema_for, structures::StructureParams},
};
use serde_json::Value;
const QUERY: TypedContract<GridQuery> = TypedContract::new();
use crate::schema::structures::{Compute, ComputeInfo};
const COMPUTE: TypedContract<Compute> = TypedContract::new();
const GRID: TypedContract<GridSpacing> = TypedContract::new();
use solidcraft_doc::{BodyName, FeatureKind, expr::Kind};
const CONTRACT: TypedContract<StructureParams> = TypedContract::new();
const HELP: &str = "Supply body or all three lengths domain_x, domain_y, domain_z for a new independent voxel structure. Place it with position_x, position_y, position_z and anchor (empty for the lowest corner, Center, Bottom or Top). A structure on a body stays in the shape and place of that body. Also supply pattern, pitch and thickness. Optional face point (surface tools), axis (Z), start/end (0–100%), skin, angle, gradient (±95%) and blend (second lattice pattern). Texture defaults to axis Auto for all body surfaces or only the picked face. Texture accepts canvas (image name), heights (64×64 bytes) or equation (unitless u,v from 0 to 1, output clamped to 0–1). offset_u and offset_v translate the tile in local coordinates. Set placement to Engrave to cut into the surface. Weave accepts section (Round, Ellipse, Rectangle) and gap. Grading sets the thickness curve (empty linear, Smooth or Quadratic). wire_width overrides the ellipse or rectangle width. Sampling caps grid spacing (0 automatic), wall sets hollow wire thickness (0 solid). Pore solver controls are seed, iterations, material %, sigma times 100, resolution and threshold times 1000 plus 32768. Network level sets crossing lift as a pitch percentage with optional controls [box rows]. Beam graph takes up to 32 beams as controls [x1,y1,z1,x2,y2,z2,...] in whole percentages of the cell. TPMS and truss accept density (0 for thickness, otherwise material percent) and optional density_end. Truss junctions use section and wire_width for shape and diameter. TPMS takes level and phase (empty sheet, Positive or Negative). Keeps the grid and produces a display mesh.";
use crate::schema::structures::{DoeInput, DoeQuery};
const DOE: TypedContract<DoeQuery> = TypedContract::new();

fn doe_inputs(s: &mut Session, _: &Value) -> Result<Value> {
    let mut fields = Vec::new();
    for f in s.doc.features.iter().filter(|f| !f.suppressed) {
        let mut add = |key, label, value, choices| fields.push(DoeInput { feature: f.id, name: f.name.clone(), key, label, value, choices });
        if let FeatureKind::Structure { family, pattern, .. } = &f.kind
            && matches!(family.as_str(), "tpms" | "truss" | "porous" | "network" | "texture")
        {
            let choices = cad_geom::structures::patterns(family).into_iter().map(String::from).collect();
            add(format!("{}:pattern", f.id), if family == "network" { "WEAVE".into() } else { family.to_uppercase() }, pattern.clone(), choices);
        }
        for (index, (label, value, _)) in f.kind.inputs().into_iter().enumerate() {
            if let FeatureKind::Structure { family, .. } = &f.kind
                && family == "tpms"
                && !matches!(label, "Pitch" | "Thickness" | "Skin" | "Angle" | "Start" | "End" | "Gradient" | "Level" | "Sampling")
            {
                continue;
            }
            add(format!("{}:{index}:{label}", f.id), label.to_owned(), value, Vec::new());
        }
    }
    serde_json::to_value(fields).map_err(|e| bad("mass.setup", e.to_string()))
}

pub static COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("mass.setup", "DoE Setup", crate::checked!("mass.setup", doe_inputs))
        .read_only()
        .icon("settings")
        .at("MASSGENERATOR", "CREATE")
        .contract(&DOE)
        .output(output_schema_for::<Vec<DoeInput>>)
        .params("List feature inputs and pattern choices for a design of experiments."),
    CommandSpec::new("voxel.compute","Grid computing",crate::checked!("voxel.compute",grid_compute))
        .read_only().icon("settings").at("LATTICE","MODIFY")
        .contract(&COMPUTE).output(output_schema_for::<ComputeInfo>)
        .params("Optional backend (Auto, CPU or GPU), chunk_mib (1–64). Applies to subsequent grid evaluations in this session. Empty input reads the settings and GPU counters."),
    CommandSpec::new("voxel.weave_report","Weave volume",crate::checked!("voxel.weave_report",weave_report))
        .read_only().icon("measure").at("WEAVEN","INSPECT")
        .contract(&WEAVE).output(output_schema_for::<WeaveSummary>)
        .params("body. Integrate the last parametric Weave carrier and measure the entire grid. Sections contain world Z in mm and nominal and occupied areas in mm². Percent is null outside the reference."),
    CommandSpec::new("voxel.print","Print inspection",crate::checked!("voxel.print",print_inspection))
        .read_only().icon("measure").at("LATTICE","INSPECT")
        .contract(&PRINT).output(output_schema_for::<PrintReport>)
        .params("body, process (FDM, SLA), layer_mm. Estimates local Z slice count, peak area, volume and unsupported area."),
    CommandSpec::new("voxel.rustmech","RustMech",crate::checked!("voxel.rustmech",rustmech))
        .noundo().icon("export").at("WEAVEN","INSPECT")
        .enabled(desktop_grid_design)
        .contract(&TRANSFER).output(output_schema_for::<TransferReport>)
        .params("body, name?. Send one committed body as a millimetre STL package to the local RustMech Design Pool."),
    CommandSpec::new("voxel.compression","RustFEM",crate::checked!("voxel.compression", compression_test))
        .noundo()
        .icon("measure")
        .at("WEAVEN","INSPECT")
        .enabled(desktop_grid_design)
        .contract(&LOAD)
        .output(output_schema_for::<CompressionReport>)
        .params("body, young_gpa, poisson, strain_percent, results_folder? (existing absolute output directory). Axial compression of a connected HEX8 grid. Returns force, maximum stress and an optional XY projection of peak nodal von Mises stress in MPa."),
    CommandSpec::new("structure.anatomy", "Anatomy", crate::checked!("structure.anatomy", anatomy))
        .begins_edit().icon("move").at("WEAVEN", "MODIFY")
        .contract(&CONTRACT).output(output_schema_for::<FeatureResult>)
        .params("body, pattern (Joint, Soft joint, Dermis, Fat, Core, Tissue set, Region placement), angle, axis, offset_u, offset_v, gap (joint XYZ in mm), pitch (fat thickness), skin (dermis thickness), thickness (soft transition half-width), profile (moving side of soft joint)."),
    CommandSpec::new("structure.network","Weave",crate::checked!("structure.network",network))
        .begins_edit().icon("sweep").at("WEAVEN","CREATE")
        .contract(&CONTRACT).output(output_schema_for::<FeatureResult>)
        .params("body, pattern, pitch (reserved), thickness. Optional profile, columns, rows, tile (16-bit), caps (Rings, Radial), angle (twist), gap (lift), wall, section, wire_width, gradient, sampling, operation (Union, Intersect, Subtract). Uses the body bounds, or choose Stock wrap for radial sections through the original grid. Nodes makes separate markers. Gitterburg.Weave/1 takes a weave_json string with one-based paths in mm and section data, centred on the stock."),
    CommandSpec::new("structure.tune","Modify structure",crate::checked!("structure.tune",tune))
        .begins_edit().icon("perforate").at("WEAVEN","MODIFY")
        .contract(&CONTRACT).output(output_schema_for::<FeatureResult>)
        .params("body, pattern (Thickness, Section, Density, Twist, Bend, FFD, Profile, End rings, Radial caps, Links, Crossing lift, Divisions, Sampling, Taper, Bulge, Pinch, Wave), pitch and thickness. Uses level for density or scale %, angle for bend or twist, offset_u for wave, offset_v for FFD. FFD node controls [nx,ny,nz,i,j,k] with zero-based indices and offset_u,offset_v,gap in mm. Spline profile controls repeat [z,x,y] in percent. Anisotropic pitch uses pitch,wire_width,thickness. Phase shift uses offset_u,offset_v,gap. Fixed blend, Periodic blend and Sigmoid blend use level. Smooth junction uses gap. Wrap angle uses angle. Side rails and Strap loops require an open wrap. Use level, pitch, thickness for loop pairs, length, rise. Clearance uses offset_u. Oval window and Rectangular window use controls [u,v,width,height] in percent. Gradient axis and Helical gradient take [axis, start and end density x100]. Material region takes blend, pitch, level, start, end and controls [method, optional weight x100]. Implicit surface and Parametric surface use pitch as scale, controls [kind, count X,Y,Z, samples] and offset_u,offset_v as bounds. Volume match corrects interpolated volume for a constant density. Joint diameter uses gap in mm. Thickness limits uses offset_u and offset_v in mm. Tip ratios uses bottom and top percentages. Ring counts, Thickness curve, Density curve, Cap pattern, Cylinder layers, Pole angles and Box sides take numeric controls."),
    CommandSpec::new("voxel.inspect", "Inspect Grid", crate::checked!("voxel.inspect", grid_report))
        .read_only()
        .icon("surface_loft")
        .enabled(grid_design)
        .contract(&QUERY)
        .output(output_schema_for::<GridReport>)
        .params("body, point?: [x,y,z] in mm. Returns dimensions, spacing, occupied fraction and local axis chords for an interior point."),
    CommandSpec::new("voxel.spacing", "Grid Spacing", crate::checked!("voxel.spacing", grid_spacing))
        .begins_edit()
        .icon("surface_loft")
        .enabled(grid_design)
        .contract(&GRID)
        .output(output_schema_for::<GridSpacing>)
        .params("spacing: positive millimetres or null for Auto. Rebuild the voxel design at this spacing."),
    CommandSpec::new("structure.texture", "Relief", crate::checked!("structure.texture", texture))
        .begins_edit()
        .icon("emboss")
        .at("TEXTURE", "CREATE")
        .contract(&CONTRACT)
        .output(output_schema_for::<FeatureResult>)
        .params(HELP),
    CommandSpec::new("structure.tpms", "TPMS", crate::checked!("structure.tpms", tpms))
        .begins_edit()
        .icon("surface_loft")
        .at("LATTICE", "CREATE")
        .contract(&CONTRACT)
        .output(output_schema_for::<FeatureResult>)
        .params(HELP),
    CommandSpec::new("structure.truss", "Truss", crate::checked!("structure.truss", truss))
        .begins_edit()
        .icon("frame_member")
        .at("LATTICE", "CREATE")
        .contract(&CONTRACT)
        .output(output_schema_for::<FeatureResult>)
        .params(HELP),
    CommandSpec::new("structure.porous", "Porous", crate::checked!("structure.porous", porous))
        .begins_edit()
        .icon("perforate")
        .at("LATTICE", "CREATE")
        .contract(&CONTRACT)
        .output(output_schema_for::<FeatureResult>)
        .params(HELP),
];
fn print_inspection(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "voxel.print";
    let query: PrintQuery = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    if !matches!(query.process.as_str(), "FDM" | "SLA") {
        return Err(bad(cmd, "Choose FDM or SLA"));
    }
    let state = s.model.state();
    let grid = state.body(&query.body).and_then(|b| b.voxel.as_ref()).ok_or_else(|| bad(cmd, "Select a grid body"))?;
    let cad_geom::structures::printing::Slices { layers, occupied, peak_mm2, volume_mm3, contact_mm2, unsupported_mm2, isolated_samples } =
        cad_geom::structures::printing::inspect(grid, query.layer_mm).map_err(|e| bad(cmd, e))?;
    serde_json::to_value(PrintReport {
        process: query.process,
        layers,
        occupied,
        peak_mm2,
        volume_mm3,
        contact_mm2,
        unsupported_mm2,
        isolated_samples,
    })
    .map_err(|e| bad(cmd, e.to_string()))
}
fn rustmech(s: &mut Session, p: &Value) -> Result<Value> {
    #[cfg(not(target_arch = "wasm32"))]
    {
        let req: Transfer = serde_json::from_value(p.clone()).map_err(|e| bad("voxel.rustmech", e.to_string()))?;
        pool::publish(s, &req.body, req.name.as_deref().unwrap_or(""), &pool::root()?)
    }
    #[cfg(target_arch = "wasm32")]
    {
        let _ = (s, p);
        Err(bad("voxel.rustmech", "RustMech requires desktop"))
    }
}
fn compression_test(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "voxel.compression";
    let load: Compression = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let state = s.model.state();
    let grid = state.body(&load.body).and_then(|b| b.voxel.as_ref()).ok_or_else(|| bad(cmd, "Select a grid body"))?;
    #[cfg(target_arch = "wasm32")]
    {
        let _ = grid;
        Err(bad(cmd, "RustFEM requires desktop"))
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        let report = compression::solve(&load.body, grid, load.young_gpa, load.poisson, load.strain_percent, load.results_folder.as_deref())
            .map_err(|e| bad(cmd, e))?;
        serde_json::to_value(report).map_err(|e| bad(cmd, e.to_string()))
    }
}
fn anatomy(s: &mut Session, p: &Value) -> Result<Value> {
    create(s, p, "structure.anatomy", "anatomy")
}
fn network(s: &mut Session, p: &Value) -> Result<Value> {
    create(s, p, "structure.network", "network")
}
fn tune(s: &mut Session, p: &Value) -> Result<Value> {
    create(s, p, "structure.tune", "tune")
}
fn weave_report(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "voxel.weave_report";
    let query: WeaveQuery = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let report = s.model.state().body(&query.body).and_then(|b| b.weave_inspection()).ok_or_else(|| bad(cmd, "Select a parametric Weave body"))?()
        .map_err(|e| bad(cmd, e))?;
    let percent = report.percent();
    serde_json::to_value(WeaveSummary {
        reference_mm3: report.reference_mm3,
        material_mm3: report.material_mm3,
        material_percent: percent,
        porosity_percent: (percent <= 100.).then_some(100. - percent),
        profile_z_percent: report.profile(),
        sections_z_reference_material: report.sections,
    })
    .map_err(|e| bad(cmd, e.to_string()))
}

fn grid_report(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "voxel.inspect";
    let query: GridQuery = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let state = s.model.state();
    let grid = state.body(&query.body).and_then(|b| b.voxel.as_ref()).ok_or_else(|| bad(cmd, "Select a grid body"))?;
    let (origin_mm, spacing_mm, dimensions, _) = grid.grid();
    serde_json::to_value(GridReport {
        dimensions,
        origin_mm,
        spacing_mm,
        material_fraction: grid.material_fraction(),
        axis_chords_mm: query.point.and_then(|point| grid.chords(point)),
    })
    .map_err(|e| bad(cmd, e.to_string()))
}

fn grid_compute(_: &mut Session, p: &Value) -> Result<Value> {
    use cad_geom::structures::voxel::compute::{self, Backend};
    let cmd = "voxel.compute";
    let query: Compute = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let (current, size) = compute::settings();
    let mode = match query.backend.as_deref() {
        None => current,
        Some("Auto") => Backend::Auto,
        Some("CPU") => Backend::Cpu,
        Some("GPU") => Backend::Gpu,
        _ => return Err(bad(cmd, "Choose Auto, CPU or GPU")),
    };
    let chunk_mib = query.chunk_mib.unwrap_or(size);
    if !(1..=64).contains(&chunk_mib) {
        return Err(bad(cmd, "Choose between 1 and 64 MiB"));
    }
    if query.backend.is_some() || query.chunk_mib.is_some() {
        compute::configure(mode, chunk_mib);
    }
    let backend = match mode {
        Backend::Auto => "Auto",
        Backend::Cpu => "CPU",
        Backend::Gpu => "GPU",
    }
    .to_owned();
    let (gpu_slabs, fallback_slabs) = compute::counters();
    serde_json::to_value(ComputeInfo { backend, chunk_mib, available: compute::available(), gpu_slabs, fallback_slabs })
        .map_err(|e| bad(cmd, e.to_string()))
}

fn grid_spacing(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "voxel.spacing";
    let spacing = match p.get("spacing") {
        Some(Value::Null) => None,
        Some(value) => Some(
            value.as_f64().filter(|v| (1e-6..=1e6).contains(v)).ok_or_else(|| bad(cmd, "Grid spacing must be between 0.000001 and 1000000 mm"))?,
        ),
        None => return Err(bad(cmd, "Specify spacing or null for Auto")),
    };
    if s.doc.voxel_spacing != spacing {
        let working: Vec<_> = s.model.results.iter().filter(|r| r.error.is_none() && !r.skipped).map(|r| r.id).collect();
        s.doc_mut().voxel_spacing = spacing;
        s.refresh();
        if let Some(failed) = s.model.results.iter().find(|r| r.error.is_some() && working.contains(&r.id)) {
            return Err(bad(cmd, format!("Grid rebuild failed at feature {}. Check spacing and available memory", failed.id)));
        }
    }
    serde_json::to_value(GridSpacing { spacing }).map_err(|e| bad(cmd, e.to_string()))
}

fn grid_design(s: &Session) -> std::result::Result<(), String> {
    if s.doc.supports_voxels() { Ok(()) } else { Err("Open a Voxel/Grid or Hybrid design".into()) }
}

fn desktop_grid_design(s: &Session) -> std::result::Result<(), String> {
    if cfg!(target_arch = "wasm32") {
        return Err("Open a desktop Voxel/Grid or Hybrid design".into());
    }
    grid_design(s)
}

fn texture(s: &mut Session, p: &Value) -> Result<Value> {
    create(s, p, "structure.texture", "texture")
}
fn tpms(s: &mut Session, p: &Value) -> Result<Value> {
    create(s, p, "structure.tpms", "tpms")
}
fn truss(s: &mut Session, p: &Value) -> Result<Value> {
    create(s, p, "structure.truss", "truss")
}
fn porous(s: &mut Session, p: &Value) -> Result<Value> {
    create(s, p, "structure.porous", "porous")
}

fn create(s: &mut Session, p: &Value, cmd: &str, family: &str) -> Result<Value> {
    let body = str_(p, "body").filter(|b| !b.is_empty());
    let standalone = ["domain_x", "domain_y", "domain_z"].iter().any(|k| p.get(*k).is_some());
    if standalone {
        if !s.doc.supports_voxels()
            || !matches!(family, "tpms" | "truss" | "porous" | "weaven" | "texture" | "network")
            || p.get("body").is_some()
            || p.get("face").is_some()
        {
            return Err(bad(cmd, "A new voxel domain cannot target an existing body or face"));
        }
    } else if body.is_none() {
        return Err(bad(cmd, "Pick a body or specify a voxel domain"));
    }
    let positioned = ["position_x", "position_y", "position_z", "anchor"].iter().any(|k| p.get(*k).is_some());
    if positioned && !standalone {
        return Err(bad(cmd, "A structure on a body stays where the body is. Give a position with a new voxel domain only"));
    }
    let anchor = str_(p, "anchor").unwrap_or_default();
    if !cad_geom::structures::voxel::ANCHORS.contains(&anchor) {
        return Err(bad(cmd, "Choose Center, Bottom, Top or an empty anchor for the lowest corner"));
    }
    let pattern = str_(p, "pattern").ok_or_else(|| bad(cmd, "Choose a pattern"))?;
    if !cad_geom::structures::patterns(family).contains(&pattern) {
        return Err(bad(cmd, "Unknown pattern"));
    }
    let field = |key: &str, unit: Kind, default: &str| {
        let e = if p.get(key).is_some() || default.is_empty() { req_expr(cmd, p, key)? } else { default.into() };
        check_expr(s, &e, unit, cmd, key)?;
        Ok::<_, crate::EngineError>(e)
    };
    let face = crate::params::opt_vec3(cmd, p, "face")?.map(solidcraft_doc::FacePick);
    if face.is_some() && !matches!(family, "texture" | "weaven") {
        return Err(bad(cmd, "Pick a body for a volume lattice"));
    }
    let heights = if let Some(name) = str_(p, "canvas") {
        let canvas = s.doc.canvases.iter().find(|c| c.name == name).ok_or_else(|| bad(cmd, "Select an inserted image"))?;
        let mut reader =
            image::ImageReader::new(std::io::Cursor::new(canvas.data.as_ref())).with_guessed_format().map_err(|e| bad(cmd, e.to_string()))?;
        let mut limits = image::Limits::default();
        limits.max_alloc = Some(64 << 20);
        limits.max_image_width = Some(4096);
        limits.max_image_height = Some(4096);
        reader.limits(limits);
        let (image, _) = crate::render::image_orientation::decode_upright(reader).map_err(|e| bad(cmd, e.to_string()))?;
        image.resize_exact(64, 64, image::imageops::FilterType::Triangle).to_luma8().into_raw()
    } else if let Some(values) = p.get("heights") {
        if values.as_array().is_none_or(|a| a.len() != 4096) {
            return Err(bad(cmd, "Expected 4096 height samples"));
        }
        serde_json::from_value(values.clone()).map_err(|e| bad(cmd, e.to_string()))?
    } else {
        Vec::new()
    };
    let count = |key: &str, default: u16| {
        p.get(key).map_or(Ok(default), |v| v.as_u64().and_then(|n| u16::try_from(n).ok()).ok_or_else(|| bad(cmd, format!("Invalid {key}"))))
    };
    let controls = if let Some(data) = p.get("controls") {
        let editable = (family == "tune"
            && matches!(
                pattern,
                "FFD node"
                    | "Spline profile"
                    | "Oval window"
                    | "Rectangular window"
                    | "Yarn sketch"
                    | "Guide X"
                    | "Guide Y"
                    | "Crossing edit"
                    | "End layout"
                    | "Strap band"
                    | "Ring counts"
                    | "Density curve"
                    | "Thickness curve"
                    | "Tip ratios"
                    | "Cap pattern"
                    | "Cylinder layers"
                    | "Pole angles"
                    | "Box sides"
                    | "Gradient axis"
                    | "Helical gradient"
                    | "Implicit surface"
                    | "Parametric surface"
                    | "Material region"
                    | "Pitch lift"
                    | "Density band"
                    | "Wrap angle"
                    | "Pore solver"
                    | "Paint mask"
                    | "Erase mask"
                    | "Projection"
                    | "Brick height"
            ))
            || (matches!(family, "tpms" | "truss") && (pattern == "Beam graph" || str_(p, "blend") == Some("Beam graph")))
            || (family == "porous"
                && matches!(
                    pattern,
                    "Voronoi Cell"
                        | "Advanced Voronoi"
                        | "Weighted Voronoi"
                        | "Centroidal Voronoi"
                        | "Stochastic Foam"
                        | "Gaussian Random Field"
                        | "Stochastic Foam (Reflect)"
                        | "Reaction-Diffusion"
                        | "Spinodal / Cahn-Hilliard"
                        | "Stochastic Reconstruction"
                        | "Wang Tile"
                ))
            || (family == "network" && pattern != "Gitterburg.Weave/1");
        if data.as_array().is_none_or(|a| {
            a.len()
                > if pattern == "Spline profile" {
                    406
                } else if matches!(pattern, "Ring counts" | "Density curve" | "Thickness curve") {
                    258
                } else {
                    192
                }
        }) || !editable
        {
            return Err(bad(cmd, "Unsupported controls or too many values for this structure tool"));
        }
        serde_json::from_value(data.clone()).map_err(|e| bad(cmd, e.to_string()))?
    } else {
        Vec::new()
    };
    let kind = FeatureKind::Structure {
        controls,
        weave_json: str_(p, "weave_json").unwrap_or_default().into(),
        profile: str_(p, "profile").unwrap_or(if family == "network" { "Cylinder" } else { "" }).into(),
        caps: str_(p, "caps").unwrap_or_default().into(),
        columns: count("columns", 12)?,
        rows: count("rows", 6)?,
        tile: count("tile", 0x9c63)?,
        operation: str_(p, "operation").unwrap_or_default().into(),
        heights,
        equation: str_(p, "equation").unwrap_or_default().to_owned(),
        section: str_(p, "section").unwrap_or("Round").into(),
        placement: str_(p, "placement")
            .unwrap_or_else(|| if family == "weaven" && face.is_none() && str_(p, "axis") != Some("Radial") { "Volume" } else { "" })
            .into(),
        plies: p.get("plies").map_or(Ok(1), |v| v.as_u64().and_then(|n| u8::try_from(n).ok()).ok_or_else(|| bad(cmd, "Expected a ply count")))?,
        sampling: field("sampling", Kind::Length, "0")?,
        wall: field("wall", Kind::Length, "0")?,
        wire_width: field("wire_width", Kind::Length, "0")?,
        offset_u: field("offset_u", Kind::Length, "0")?,
        offset_v: field("offset_v", Kind::Length, "0")?,
        grading: str_(p, "grading").unwrap_or("").into(),
        level: field("level", Kind::Unitless, "0")?,
        density: field("density", Kind::Unitless, "0")?,
        density_end: field("density_end", Kind::Unitless, "0")?,
        phase: str_(p, "phase").unwrap_or("").into(),
        gap: field("gap", Kind::Length, "0")?,
        face,
        body: body.map(|name| BodyName(name.into())),
        domain_x: standalone.then(|| field("domain_x", Kind::Length, "")).transpose()?,
        domain_y: standalone.then(|| field("domain_y", Kind::Length, "")).transpose()?,
        domain_z: standalone.then(|| field("domain_z", Kind::Length, "")).transpose()?,
        position_x: p.get("position_x").map(|_| field("position_x", Kind::Length, "")).transpose()?,
        position_y: p.get("position_y").map(|_| field("position_y", Kind::Length, "")).transpose()?,
        position_z: p.get("position_z").map(|_| field("position_z", Kind::Length, "")).transpose()?,
        anchor: anchor.into(),
        family: family.into(),
        pattern: pattern.into(),
        axis: str_(p, "axis").unwrap_or(if family == "texture" { "Auto" } else { "Z" }).into(),
        blend: str_(p, "blend").unwrap_or("").into(),
        pitch: field("pitch", Kind::Length, "")?,
        thickness: field("thickness", Kind::Length, "")?,
        skin: field("skin", Kind::Length, "0")?,
        angle: field("angle", Kind::Angle, "0")?,
        start: field("start", Kind::Unitless, "0")?,
        end: field("end", Kind::Unitless, "100")?,
        gradient: field("gradient", Kind::Unitless, "0")?,
    };
    if p.get("name").is_none() {
        let prefix = match family {
            "tpms" => "TPMS",
            "truss" => "Truss",
            "porous" => "Porous",
            "network" => "Weave",
            "tune" | "anatomy" => pattern,
            "weaven" => "Weaven",
            _ => "Texture",
        };
        let mut args = p.clone();
        args["name"] = Value::String(s.doc.unique_name(prefix));
        return add_feature(s, &args, kind);
    }
    add_feature(s, p, kind)
}
