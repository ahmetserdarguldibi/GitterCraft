//! Shared body picker and expression fields for regional structure features.
mod anatomy;
mod studio;
use crate::{
    SolveApp,
    dialogs::{
        Dialog, Kind, shown_expr,
        tool_body::{ToolBody, render},
    },
    selection::{BODIES, FACES, SelInput},
    tool_form::Field,
};
use cad_geom::structures::patterns;
use cad_values::Vec3;
use serde_json::{Map, Value, json};
use solidcraft_engine::{
    Sel,
    doc::{FeatureKind, expr::Kind as Unit},
};
use solidcraft_ui_intent::form::Control;

use cad_geom::structures::{network, profiles, voxel::ANCHORS};
pub(crate) struct StressMap {
    document: std::sync::Weak<solidcraft_engine::doc::Document>,
    body: String,
    peaks: Vec<Vec<Option<f64>>>,
}

impl StressMap {
    pub(crate) fn from_result(app: &SolveApp, reply: &Value) -> Option<Self> {
        let peaks: Vec<Vec<Option<f64>>> = serde_json::from_value(reply.get("stress_xy_mpa")?.clone()).ok()?;
        let width = peaks.first()?.len();
        if width == 0 || width > 48 || peaks.len() > 48 || peaks.iter().any(|row| row.len() != width) {
            return None;
        }
        Some(Self { document: std::sync::Arc::downgrade(&app.session.doc), body: reply.get("body")?.as_str()?.to_owned(), peaks })
    }
}

fn profiles_list() -> Vec<&'static str> {
    network::SHAPES.iter().chain(profiles::NAMES).copied().collect()
}
const CAPS: &[&str] = &["", "Rings", "Radial"];
const TOOLS: &[(&str, &str, &str)] = &[
    ("structure.anatomy", "anatomy", "cmd.structure.anatomy"),
    ("structure.network", "network", "cmd.structure.network"),
    ("structure.tune", "tune", "cmd.structure.tune"),
    ("voxel.compute", "compute", "cmd.voxel.compute"),
    ("voxel.weave_report", "report", "cmd.voxel.weave_report"),
    ("voxel.print", "print", "cmd.voxel.print"),
    ("voxel.rustmech", "rustmech", "cmd.voxel.rustmech"),
    ("voxel.compression", "compression", "cmd.voxel.compression"),
    ("structure.texture", "texture", "cmd.structure.texture"),
    ("structure.tpms", "tpms", "cmd.structure.tpms"),
    ("structure.truss", "truss", "cmd.structure.truss"),
    ("structure.porous", "porous", "cmd.structure.porous"),
];
const GRADES: &[&str] = &["", "Smooth", "Quadratic"];
const PHASES: &[&str] = &["", "Positive", "Negative"];
const JUNCTIONS: &[&str] = &["None", "Sphere", "Rounded Cube", "Octahedron"];
const SECTIONS: &[&str] = &["Round", "Ellipse", "Rectangle"];
const AXES: &[&str] = &["Z", "X", "Y", "-Z", "-X", "-Y", "Radial", "Auto"];
#[derive(Clone, Debug)]
pub struct Form {
    pub(crate) stage: usize,
    pub id: &'static str,
    pub title: &'static str,
    family: &'static str,
    inspection: Option<Inspection>,
    profile: usize,
    columns: String,
    rows: String,
    tile: String,
    cage: String,
    spline: String,
    window: String,
    loop_count: String,
    graph: String,
    weave_json: String,
    caps: usize,
    operation: usize,
    rig: Option<String>,
    studio: studio::Draft,
    atlas: [String; 2],
    material: [String; 3],
    pattern: usize,
    image: usize,
    equation: String,
    saved: Vec<u8>,
    placement: usize,
    section: usize,
    pub gap: String,
    pub sampling: String,
    pub wall: String,
    pub wire_width: String,
    pub offset_u: String,
    pub offset_v: String,
    grading: usize,
    level: String,
    density_mode: usize,
    density: String,
    density_end: String,
    phase: usize,
    settings: usize,
    axis: usize,
    blend: usize,
    pub stock: Option<[String; 3]>,
    /// The stock size the view was last framed for (`preview::frame_structure`).
    pub framed: Option<[String; 3]>,
    /// Coordinates of the reference point of a new object, and which of `ANCHORS` that is.
    pub place: [String; 3],
    anchor: usize,
    /// The coordinates when the drag of the on-screen handle began.
    dragged: Option<([String; 3], Vec3)>,
    domain_switch: Option<DomainSwitch>,
    pub pitch: String,
    pub thickness: String,
    pub skin: String,
    angle: String,
    start: String,
    end: String,
    gradient: String,
}
#[derive(Clone, Debug)]
struct DomainSwitch {
    dimensions: [String; 3],
    picks: Vec<Sel>,
}

fn direct_generator(app: &SolveApp, family: &str) -> bool {
    app.session.doc.supports_voxels() && matches!(family, "tpms" | "truss" | "porous" | "texture" | "network")
}

impl Form {
    pub(crate) fn lines_only(&self) -> bool {
        self.family == "network" && self.stage == 0
    }

    fn set_new_body(&mut self, create: bool, inputs: &mut Vec<SelInput>) {
        let Some(switch) = &mut self.domain_switch else { return };
        if create && self.stock.is_none() {
            switch.picks = inputs.pop().map(|i| i.items).unwrap_or_default();
            self.stock = Some(switch.dimensions.clone());
        } else if !create && let Some(dimensions) = self.stock.take() {
            switch.dimensions = dimensions;
            let mut input = picker(self.family);
            input.items = std::mem::take(&mut switch.picks);
            inputs.push(input);
        }
    }

    fn reanchor(&mut self, app: &SolveApp, before: usize) {
        let offset = |at: usize, size| ANCHORS.get(at).and_then(|name| cad_geom::structures::voxel::anchor_offset(name, size));
        let Some(size) = self.stock.as_ref().and_then(|stock| lengths(app, stock)) else { return };
        let (Some(at), Some(old), Some(new)) = (lengths(app, &self.place), offset(before, size), offset(self.anchor, size)) else { return };
        let to = at - old + new;
        for (field, (from, to)) in self.place.iter_mut().zip([(at.x, to.x), (at.y, to.y), (at.z, to.z)]) {
            if from != to {
                *field = crate::length_input::model(&app.session.doc, to);
            }
        }
    }

    pub(crate) fn waiting_for_stroke(&self) -> bool {
        if self.family != "tune" {
            return false;
        }
        let minimum = match patterns("tune").get(self.pattern).copied() {
            Some("Paint mask" | "Erase mask") => 1,
            Some("Guide X" | "Guide Y" | "Yarn sketch") => 2,
            _ => return false,
        };
        self.studio.points.len() < minimum
    }

    fn surface(&self) -> bool {
        self.family == "texture"
    }
    fn axes(&self) -> &'static [&'static str] {
        if self.surface() { AXES } else { &AXES[..6] }
    }
}
fn blends() -> Vec<&'static str> {
    std::iter::once("").chain(["tpms", "truss", "porous"].into_iter().flat_map(patterns)).collect()
}
fn picker(family: &str) -> SelInput {
    if family == "texture" {
        SelInput::new("ui.structure.target", BODIES | FACES, false)
    } else {
        SelInput::new("ui.bodies", BODIES, family == "anatomy")
    }
}
#[cfg(test)]
#[test]
fn voxel_mesh_preset_below_cube_and_manual_mm() {
    let mut h = crate::scenario::Harness::new();
    h.app.run("file.new", json!({"mode":"voxel"})).unwrap();
    h.app.home.open = false;
    crate::icon_svg::audit::start();
    h.frames(3);
    let icons = crate::icon_svg::audit::take();
    crate::icon_svg::audit::stop();
    assert!(icons.iter().any(|icon| icon.name == "mesh_body" && !icon.placeholder));
    let cube = crate::scenario::rect_of("axis_view:outer").unwrap();
    let mesh = crate::scenario::rect_of("axis_view:voxel.spacing").unwrap();
    assert!(mesh.top() >= cube.bottom());
    assert!((mesh.center().x - cube.center().x).abs() < 1.0);
    assert!(crate::scenario::rect_of("ribbon:voxel.spacing").is_none());
    assert!(h.shapes.iter().any(|s| matches!(&s.shape, egui::Shape::Text(text) if text.galley.text() == "Mesh" && mesh.contains(text.pos))));
    h.app.preferences.show_view_angles = true;
    h.frames(3);
    assert!(crate::scenario::rect_of("view_angles:readout").unwrap().top() > mesh.bottom());
    h.step(&json!({"click":{"handle":"axis_view:voxel.spacing"}})).unwrap();
    h.frames(3);
    let Some(Kind::Structure(mut c)) = h.app.dialog.as_ref().map(|d| d.kind.clone()) else { panic!("Mesh navigator action") };
    assert_eq!(c.family, "spacing");
    for (i, v) in STEPS.iter().enumerate() {
        c.pattern = i;
        assert_eq!(commands(&h.app, &c, &[]).unwrap()[0].1["spacing"], json!(v));
    }
    c.pattern = 4;
    c.level = "0,075".into();
    assert_eq!(commands(&h.app, &c, &[]).unwrap()[0].1["spacing"], json!(0.075));
    c.level = "0".into();
    assert!(commands(&h.app, &c, &[]).is_err());
}

const MESH: [&str; 5] = ["Auto", "Coarse · 1 mm", "Medium · 0.5 mm", "Fine · 0.1 mm", "Manual"];
const STEPS: [Option<f64>; 4] = [None, Some(1.), Some(0.5), Some(0.1)];

pub(crate) fn mesh_label(step: Option<f64>) -> String {
    let choice = STEPS.iter().position(|v| *v == step).and_then(|i| MESH.get(i));
    match choice {
        Some(label) => format!("Mesh · {label}"),
        None => format!("Mesh · {} mm", step.unwrap_or_default()),
    }
}

pub fn start(app: &SolveApp, id: &str) -> Option<(Kind, Vec<SelInput>)> {
    let (id, family, title) = match id {
        "voxel.spacing" => ("voxel.spacing", "spacing", "cmd.voxel.spacing"),
        "solid.fillet" => ("solid.fillet", "fillet", "ui.grid_fillet"),
        "solid.chamfer" => ("solid.chamfer", "chamfer", "ui.grid_chamfer"),
        _ => *TOOLS.iter().find(|t| t.0 == id)?,
    };
    let c = Form {
        stage: 0,
        inspection: None,
        id,
        family,
        title,
        cage: "3 3 3 1 1 1".into(),
        window: "50 50 25 30".into(),
        loop_count: "1".into(),
        weave_json: String::new(),
        graph: "0 50 50 100 50 50 50 0 50 50 100 50 50 50 0 50 50 100".into(),
        spline: "0 100 100 50 65 65 100 100 100".into(),
        profile: usize::from(family == "anatomy"),
        columns: "12".into(),
        rows: "6".into(),
        tile: "1001110001100011".into(),
        caps: usize::from(family == "network"),
        operation: 0,
        rig: (family == "anatomy").then(String::new),
        studio: studio::Draft::default(),
        atlas: Default::default(),
        material: ["1".into(), "0.3".into(), "0.1".into()],
        domain_switch: direct_generator(app, family).then(|| DomainSwitch { dimensions: std::array::from_fn(|_| "12 mm".into()), picks: Vec::new() }),
        stock: (!matches!(family, "report" | "print" | "rustmech" | "compute" | "anatomy" | "tune" | "compression")
            && TOOLS.iter().any(|tool| tool.0 == id)
            && (direct_generator(app, family) || app.session.doc.features.is_empty())
            && app.session.model.state().bodies.is_empty())
        .then(|| ["12".into(), "12".into(), "12".into()]),
        pattern: 0,
        image: 0,
        equation: "4*u*(1-u)".into(),
        saved: vec![],
        placement: 0,
        section: 0,
        gap: "0".into(),
        sampling: "0".into(),
        wall: "0".into(),
        wire_width: "0".into(),
        offset_u: "0".into(),
        offset_v: "0".into(),
        grading: 0,
        density_mode: 0,
        density: "30".into(),
        density_end: "0".into(),
        level: if family == "print" { "0.2" } else { "0" }.into(),
        phase: 0,
        settings: 0,
        axis: if family == "texture" { AXES.len() - 1 } else { 0 },
        blend: 0,
        framed: None,
        place: std::array::from_fn(|_| "0".into()),
        anchor: 0,
        dragged: None,
        pitch: if family == "anatomy" { "4" } else { "6" }.into(),
        thickness: "1".into(),
        skin: if family == "anatomy" { "2" } else { "0" }.into(),
        angle: "0".into(),
        start: "0".into(),
        end: "100".into(),
        gradient: "0".into(),
    };
    if family == "compute" {
        use cad_geom::structures::voxel::compute::{Backend, settings};
        let mut c = c;
        let (mode, size) = settings();
        c.pattern = match mode {
            Backend::Auto => 0,
            Backend::Cpu => 1,
            Backend::Gpu => 2,
        };
        c.level = size.to_string();
        return Some((Kind::Structure(c), Vec::new()));
    }
    if family == "spacing" {
        let step = app.session.doc.voxel_spacing;
        let mut c = c;
        c.pattern = STEPS.iter().position(|v| *v == step).unwrap_or(4);
        c.level = step.unwrap_or(0.5).to_string();
        return Some((Kind::Structure(c), Vec::new()));
    }
    let inputs = if c.stock.is_some() || family == "anatomy" && app.session.model.state().bodies.is_empty() {
        Vec::new()
    } else {
        let mut input = picker(family);
        // In Body mode a single visible grid is unambiguous. A face
        // filter must still wait for the actual surface under the pointer.
        if matches!(family, "texture" | "network" | "report")
            && crate::selection_mode::picks(app) == solidcraft_engine::PickMode::Bodies
            && app.session.selection.is_empty()
            && let [body] = app.session.model.state().bodies.as_slice()
            && body.voxel.is_some()
            && crate::viewport::body_shown(app, &body.name)
            && !app.session.body_disabled(&body.name)
        {
            input.items.push(Sel::Body { name: body.name.clone() });
        }
        vec![input]
    };
    Some((crate::length_input::defaults(&app.session.doc, Kind::Structure(c)), inputs))
}
pub(crate) fn swatch(ctx: &egui::Context, pattern: &str) -> String {
    let key = format!("structure.texture:{pattern}");
    let id = egui::Id::unique(("structure_swatch", pattern));
    let handle = ctx.data(|d| d.get_temp::<egui::TextureHandle>(id)).unwrap_or_else(|| {
        let samples = cad_geom::structures::texture_swatch(pattern);
        let image = egui::ColorImage::from_gray([48, 48], &samples);
        let handle = ctx.load_texture(&key, image, egui::TextureOptions::LINEAR);
        ctx.data_mut(|d| d.insert_temp(id, handle.clone()));
        handle
    });
    crate::tool_form::register_choice_image(ctx, &key, egui::load::SizedTexture::from(&handle));
    key
}

fn texture_field(mut field: Field<'_>) -> Field<'_> {
    let (icon, tip) = match field.id {
        "structure_angle" => ("constraint_angle", tr!("ui.texture.tip_angle")),
        "structure_axis" => ("axis", tr!("ui.texture.tip_axis")),
        "structure_end" => ("gusset_side_positive", tr!("ui.texture.tip_end")),
        "structure_gradient" => ("draft", tr!("ui.texture.tip_gradient")),
        "structure_height" => ("thicken", tr!("ui.height")),
        "structure_length" => ("constraint_distance", tr!("ui.length")),
        "structure_width" => ("c_horizontal", tr!("ui.width")),
        "structure_image" => ("drawing_image", tr!("ui.texture.tip_image")),
        "structure_pattern" => ("pattern_rect", tr!("ui.texture.tip_pattern")),
        "structure_pitch" => ("constraint_distance", tr!("ui.texture.tip_pitch")),
        "structure_sampling" => ("mesh_body", tr!("ui.texture.tip_sampling")),
        "structure_start" => ("gusset_side_negative", tr!("ui.texture.tip_start")),
        "structure_thickness" => ("thicken", tr!("ui.texture.tip_thickness")),
        "texture_direction" => ("extrude", tr!("ui.texture.tip_direction")),
        "texture_formula" => ("params", tr!("ui.texture.tip_formula")),
        "texture_offset_u" => ("c_horizontal", tr!("ui.texture.tip_offset_u")),
        "texture_offset_v" => ("c_vertical", tr!("ui.texture.tip_offset_v")),
        "texture_settings" => ("settings", tr!("ui.texture.tip_settings")),
        _ => return field,
    };
    field.label_icon = Some(icon);
    field.with_help(tip)
}

fn render_structure<'a>(texture: bool, host: &mut impl ToolBody, fields: impl IntoIterator<Item = Field<'a>>) -> bool {
    render(host, fields.into_iter().map(|field| if texture { texture_field(field) } else { field }))
}

/// The largest side of the new body in mm, for the range of the size sliders.
fn stock_span(app: &SolveApp, c: &Form) -> f64 {
    let (scale, _) = crate::prefs::unit_scale(&app.session.doc.units);
    c.stock.iter().flatten().filter_map(|v| crate::prefs::parse_length_mm(v, scale)).fold(0.0, f64::max).max(1.0)
}

/// A value field with a slider under it. The field keeps expressions and parameter names; the
/// slider shows while the text is a plain value, and widens its range to a value typed past it.
fn slid(app: &SolveApp, texture: bool, host: &mut impl ToolBody, field: (&str, &str, &mut String), length: bool, range: [f64; 2]) -> bool {
    let (id, label, text) = field;
    let enter = render_structure(texture, host, [Field::expr(id, label, text, "")]);
    let scale = if length { crate::prefs::unit_scale(&app.session.doc.units).0 } else { 1.0 };
    let value = if length { crate::prefs::parse_length_mm(text, scale) } else { text.trim().replace(',', ".").parse::<f64>().ok() };
    let Some(mut value) = value.filter(|v| v.is_finite() && *v >= 0.0) else { return enter };
    let (low, high) = (range[0].min(value), range[1].max(value));
    if low < high {
        let mut changed = false;
        let target = format!("structure_slider:{id}");
        render(host, [Field::control(&target, Control::Scrub { value: &mut value, range: low..=high, target: &target, changed: &mut changed })]);
        if changed {
            let shown = format!("{:.2}", value * scale);
            *text = shown.trim_end_matches('0').trim_end_matches('.').to_owned();
        }
    }
    enter
}

fn lengths(app: &SolveApp, fields: &[String; 3]) -> Option<Vec3> {
    let [x, y, z] = fields.each_ref().map(|text| crate::length_input::eval(&app.session.doc, text, Unit::Length).ok().filter(|v| v.is_finite()));
    Some(Vec3::new(x?, y?, z?))
}

/// The reference point of a new object and its coordinates. Another reference point leaves the
/// object where it is and shows the coordinates of that point.
fn place_rows(app: &SolveApp, texture: bool, host: &mut impl ToolBody, c: &mut Form) -> bool {
    if c.stock.is_none() {
        return false;
    }
    let before = c.anchor;
    let names = [tr!(app, "ui.corner"), tr!(app, "ui.center"), tr!(app, "ui.structure.anchor_bottom"), tr!(app, "ui.structure.anchor_top")];
    render_structure(texture, host, [Field::choice("structure_anchor", tr!(app, "ui.structure.anchor"), &mut c.anchor, &names)]);
    if c.anchor != before {
        c.reanchor(app, before);
    }
    let [x, y, z] = &mut c.place;
    render_structure(
        texture,
        host,
        [
            Field::expr("structure_x", tr!(app, "ui.structure.position_x"), x, ""),
            Field::expr("structure_y", tr!(app, "ui.structure.position_y"), y, ""),
            Field::expr("structure_z", tr!(app, "ui.structure.position_z"), z, ""),
        ],
    )
}

/// The on-screen handle at the reference point of a new object.
pub(crate) fn triad(app: &SolveApp, d: &Dialog) -> Option<crate::gizmo::Triad> {
    let Kind::Structure(c) = &d.kind else { return None };
    c.stock.as_ref()?;
    let at = lengths(app, &c.place)?;
    let frame = app.session.active_component_frame();
    let shown = |p: Vec3| solidcraft_engine::doc::apply_point(&frame, p);
    let center = shown(at);
    let axes = [Vec3::X, Vec3::Y, Vec3::Z].map(|axis| shown(at + axis) - center);
    Some(crate::gizmo::Triad { frame: axes, ..crate::gizmo::Triad::world(center, true, false) })
}

/// Write a drag of the handle into the coordinates. An axis dragged back to its start gets its
/// expression back.
pub(crate) fn drag(app: &SolveApp, d: &mut Dialog, t: &crate::gizmo::Triad, g: crate::gizmo::Drag, step: f64) {
    let Kind::Structure(c) = &mut d.kind else { return };
    if g.started || c.dragged.is_none() {
        c.dragged = lengths(app, &c.place).map(|at| (c.place.clone(), at));
    }
    if let (Some((fields, from)), crate::gizmo::Change::Translate(by)) = (&c.dragged, g.change) {
        let from = [from.x, from.y, from.z];
        for (i, (((field, original), from), axis)) in c.place.iter_mut().zip(fields).zip(from).zip(t.frame).enumerate() {
            let delta = solidcraft_engine::geom::Vec3Geom::dot(by, axis);
            if delta == 0.0 || !crate::canvas::handle_moves_axis(g.handle, i) {
                field.clone_from(original);
            } else if crate::tool_modifiers::manipulator_free() {
                *field = crate::length_input::model(&app.session.doc, from + delta);
            } else {
                *field = crate::canvas::format_len_triad_drag(&app.session.doc, from + delta, step, app.preferences.length_decimals);
            }
        }
    }
    if g.done {
        c.dragged = None;
    }
}

/// Whether the folded settings are open. They start open when one of them is in use, so a
/// reopened feature never hides a value that shapes it.
fn advanced(app: &SolveApp, host: &mut impl ToolBody, c: &Form) -> bool {
    let zero = |s: &str| s.trim().is_empty() || s.trim().parse::<f64>() == Ok(0.0);
    let used = c.operation != 0
        || c.blend != 0
        || c.grading != 0
        || c.end.trim() != "100"
        || c.axis != if c.family == "texture" { AXES.len() - 1 } else { 0 }
        || [&c.sampling, &c.angle, &c.start, &c.gradient, &c.skin, &c.wall, &c.gap, &c.offset_u, &c.offset_v].into_iter().any(|v| !zero(v))
        || (c.density_mode == 0 && !zero(&c.level));
    let id = if used { "structure_advanced_used" } else { "structure_advanced" };
    host.expanded(id, app.tr_label("Advanced"), used)
}

fn operation_row(app: &SolveApp, host: &mut impl ToolBody, c: &mut Form) {
    let options = [tr!(app, "ui.yarn.replace"), tr!(app, "ui.yarn.union"), tr!(app, "ui.yarn.intersect"), tr!(app, "ui.yarn.subtract")];
    render(host, [Field::choice("yarn_operation", tr!(app, "ui.yarn.operation"), &mut c.operation, &options)]);
}

#[derive(Debug, Clone)]
struct Inspection {
    grid: std::sync::Weak<cad_geom::structures::voxel::Volume>,
    result: std::sync::Arc<std::sync::OnceLock<Result<network::WeaveReport, &'static str>>>,
}

fn inspection_rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Form, inputs: &[SelInput]) -> bool {
    use std::sync::Arc;
    let unavailable = tr!(app, "ui.weave.select");
    let [Sel::Body { name }] = crate::selection::items(inputs, 0) else {
        return render(host, [Field::hint("weave_body", unavailable)]);
    };
    let state = app.session.model.state();
    let Some((body, grid)) = state.body(name).and_then(|b| Some((b, b.voxel.as_ref()?))) else {
        return render(host, [Field::hint("weave_missing", unavailable)]);
    };
    let key = Arc::downgrade(grid);
    if c.inspection.as_ref().is_none_or(|job| !job.grid.ptr_eq(&key)) {
        let Some(work) = body.weave_inspection() else {
            return render(host, [Field::hint("weave_invalid", unavailable)]);
        };
        let job = Inspection { grid: key, result: Arc::default() };
        let result = job.result.clone();
        #[cfg(not(target_arch = "wasm32"))]
        if std::thread::Builder::new()
            .name("weave-volume".into())
            .spawn(move || {
                let _ = result.set(work());
            })
            .is_err()
        {
            let _ = job.result.set(Err("Worker unavailable"));
        }
        #[cfg(target_arch = "wasm32")]
        let _ = result.set(work());
        c.inspection = Some(job);
    }
    let Some(result) = c.inspection.as_ref().and_then(|job| job.result.get()) else {
        host.request_frame_after(std::time::Duration::from_millis(60));
        return render(host, [Field::hint("weave_pending", "…")]);
    };
    let Ok(report) = result else {
        return render(host, [Field::hint("weave_error", unavailable)]);
    };
    let percent = report.percent();
    let volume = |v: f64| if (0.001..1e7).contains(&v) { format!("{v:.5}") } else { format!("{v:.5e}") };
    let reference = format!("{} ≈ {} mm³", tr!(app, "ui.weave.reference"), volume(report.reference_mm3));
    let material = format!("{} ≈ {} mm³ ({percent:.2}%)", tr!(app, "ui.weave.material"), volume(report.material_mm3));
    let porosity =
        if percent > 100. { tr!(app, "ui.weave.excess").to_owned() } else { format!("{} ≈ {:.2}%", tr!(app, "ui.weave.porosity"), 100. - percent) };
    render(
        host,
        [
            Field::hint("weave_reference", &reference),
            Field::hint("weave_material", &material),
            Field::hint("weave_porosity", &porosity),
            Field::hint("weave_ratio", tr!(app, "ui.weave.ratio")),
        ],
    );
    host.weave_plot(&report.profile());
    false
}

pub(crate) fn rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Form, inputs: &mut Vec<SelInput>) -> bool {
    if c.domain_switch.is_some() {
        let mut mode = usize::from(c.stock.is_some());
        let existing = if app.session.doc.modeling_mode == Some(solidcraft_engine::doc::ModelingMode::Hybrid) {
            tr!(app, "ui.hybrid_source")
        } else {
            tr!(app, "ui.structure.convert")
        };
        let options = [existing, tr!(app, "ui.structure.fresh")];
        render(host, [Field::choice("structure_domain", tr!(app, "ui.structure.source"), &mut mode, &options)]);
        c.set_new_body(mode == 1, inputs);
        if mode == 0 && app.session.model.state().bodies.is_empty() {
            render(host, [Field::hint("structure_no_solid", tr!(app, "ui.structure.no_solid"))]);
        }
    }
    if c.family == "compute" {
        return render(
            host,
            [
                Field::choice("grid_mode", tr!(app, "cmd.voxel.compute"), &mut c.pattern, &["Auto", "CPU", "GPU"]),
                Field::expr("grid_chunk", "MiB", &mut c.level, ""),
            ],
        );
    }
    let texture = c.family == "texture";
    if c.family == "spacing" {
        render_structure(texture, host, [Field::choice("mesh_preset", "Mesh", &mut c.pattern, &MESH)]);
        return c.pattern == 4 && render_structure(texture, host, [Field::expr("mesh_step", "Mesh (mm)", &mut c.level, "")]);
    }
    if matches!(c.family, "fillet" | "chamfer") {
        let label = if c.family == "fillet" { tr!(app, "ui.radius") } else { tr!(app, "ui.distance") };
        return render_structure(texture, host, [Field::expr("structure_thickness", label, &mut c.thickness, "")]);
    }
    if c.family == "anatomy" {
        return anatomy::rows(app, host, c);
    }
    let stock_enter = if let Some([length, width, height]) = &mut c.stock {
        render_structure(
            texture,
            host,
            [
                Field::expr("structure_length", tr!(app, "ui.length"), length, ""),
                Field::expr("structure_width", tr!(app, "ui.width"), width, ""),
                Field::expr("structure_height", tr!(app, "ui.height"), height, ""),
            ],
        )
    } else {
        false
    };
    let stock_enter = place_rows(app, texture, host, c) || stock_enter;
    if c.family == "report" {
        return inspection_rows(app, host, c, inputs);
    }
    if c.family == "print" {
        return render(
            host,
            [
                Field::choice("print_process", tr!(app, "cmd.voxel.print"), &mut c.pattern, &["FDM", "SLA"]),
                Field::expr("print_layer", tr!(app, "ui.studio.layer"), &mut c.level, "mm"),
            ],
        );
    }
    if c.family == "rustmech" {
        return render(host, [Field::text("pool_name", tr!(app, "ui.studio.name"), &mut c.weave_json, "")]);
    }
    if c.family == "compression" {
        if let Some(map) = &app.voxel_stress
            && map.document.ptr_eq(&std::sync::Arc::downgrade(&app.session.doc))
        {
            host.stress_plot(&format!("{} · {}", tr!(app, "ui.studio.last_solve"), map.body), &map.peaks);
        }
        render(host, [Field::text("fem_folder", tr!(app, "ui.studio.folder"), &mut c.weave_json, "")]);
        let [young, nu, strain] = &mut c.material;
        return render(
            host,
            [
                Field::expr("fem_e", tr!(app, "ui.yarn.young"), young, ""),
                Field::expr("fem_nu", tr!(app, "ui.yarn.poisson"), nu, ""),
                Field::expr("fem_strain", tr!(app, "ui.yarn.strain"), strain, ""),
            ],
        );
    }
    // Combining needs something to combine with: on a new body it moves to the folded settings.
    let operates = matches!(c.family, "tpms" | "truss" | "porous" | "network");
    let fresh = c.stock.is_some();
    if operates && !fresh {
        operation_row(app, host, c);
    }
    if matches!(c.family, "network" | "tune") {
        return network_rows(app, host, c) || stock_enter;
    }
    let axes = c.axes();
    let mut equation_enter = false;
    if c.family == "texture" {
        let settings = [tr!(app, "ui.texture.manual"), tr!(app, "ui.fillet_turn_auto")];
        render_structure(texture, host, [Field::choice("texture_settings", tr!(app, "ui.details_settings"), &mut c.settings, &settings)]);
        let options = [tr!(app, "ui.texture.raise"), tr!(app, "ui.texture.engrave")];
        render_structure(texture, host, [Field::choice("texture_direction", tr!(app, "ui.structure.placement"), &mut c.placement, &options)]);
        let mut images = vec![tr!(app, "ui.structure.pattern"), tr!(app, "ui.texture.equation")];
        if !c.saved.is_empty() {
            images.push(tr!(app, "ui.structure.saved"))
        }
        images.extend(app.session.doc.canvases.iter().map(|i| i.name.as_str()));
        render_structure(texture, host, [Field::choice("structure_image", tr!(app, "ui.texture.source"), &mut c.image, &images)]);
        if c.image == 1 {
            equation_enter =
                render_structure(texture, host, [Field::text("texture_formula", tr!(app, "ui.texture.equation"), &mut c.equation, "4*u*(1-u)")]);
        }
    }
    if c.family != "texture" || c.image == 0 {
        let names = patterns(c.family);
        let label = tr!(app, "ui.structure.pattern");
        let images: Vec<_> = if c.family == "texture" { names.iter().map(|name| host.texture_swatch(name)).collect() } else { Vec::new() };
        if images.iter().any(Option::is_some) {
            let mut selected = Some(c.pattern);
            render_structure(
                texture,
                host,
                [Field::accessory(
                    "structure_pattern",
                    crate::tool_form::Accessory::ImageChoice {
                        label,
                        titles: names.iter().map(|name| (*name).to_owned()).collect(),
                        images,
                        selected: &mut selected,
                        placeholder: label,
                        search_hint: app.tr_by_id("Search"),
                        preview: true,
                    },
                )],
            );
            if let Some(i) = selected {
                c.pattern = i;
            }
        } else {
            render_structure(texture, host, [Field::choice("structure_pattern", label, &mut c.pattern, &names)]);
            if names.get(c.pattern) == Some(&"Beam graph") {
                equation_enter = render(host, [Field::text("truss_graph", "XYZ → XYZ (%)", &mut c.graph, "0 0 0 100 100 100")]);
            }
        }
    }
    if texture && c.settings == 1 {
        return stock_enter || equation_enter;
    }
    if c.family == "tpms" {
        let phases = [tr!(app, "ui.structure.sheet"), tr!(app, "ui.structure.positive"), tr!(app, "ui.structure.negative")];
        render_structure(texture, host, [Field::choice("structure_phase", tr!(app, "ui.structure.phase"), &mut c.phase, &phases)]);
    }
    let span = stock_span(app, c);
    let mut enter = slid(
        app,
        texture,
        host,
        ("structure_pitch", tr!(app, "ui.structure.pitch"), &mut c.pitch),
        true,
        [span / 20.0, if fresh { span } else { 20.0 }],
    );
    if c.family == "porous"
        && direct_generator(app, c.family)
        && let Some(&name) = patterns("porous").get(c.pattern).filter(|name| pore_field(name))
    {
        let options = [tr!(app, "ui.structure.pitch"), "Gitterburg"];
        render(host, [Field::choice("pore_mode", tr!(app, "ui.material.control"), &mut c.density_mode, &options)]);
        if c.density_mode == 1 {
            if c.studio.pore_name != name {
                c.studio.pore_name = name.into();
                c.studio.select("Pore solver");
                let (steps, sigma, n) = match name {
                    "Voronoi Cell" | "Advanced Voronoi" | "Weighted Voronoi" | "Centroidal Voronoi" => (24, 200, 32),
                    "Stochastic Foam" => (60, 160, 32),
                    "Wang Tile" => (60, 600, 24),
                    "Spinodal / Cahn-Hilliard" => (200, 150, 28),
                    "Reaction-Diffusion" => (90, 150, 32),
                    "Stochastic Foam (Reflect)" => (60, 160, 24),
                    _ => (60, 150, 24),
                };
                c.studio.values = [42, steps, 30, sigma, n, 0].map(|x| x.to_string());
                if matches!(name, "Advanced Voronoi" | "Weighted Voronoi") {
                    c.studio.values[5] = "0.35".into();
                }
            }
            enter |= studio::rows(app, host, c, "Pore solver");
        }
    } else if c.family == "porous" {
        c.density_mode = 0;
    }
    if c.family == "truss" {
        render(host, [Field::choice("truss_junction", tr!(app, "ui.material.junction"), &mut c.section, JUNCTIONS)]);
        if c.section != 0 {
            enter |= render(host, [Field::expr("junction_width", tr!(app, "ui.structure.diameter"), &mut c.wire_width, "")]);
        }
    }
    if matches!(c.family, "tpms" | "truss") && direct_generator(app, c.family) {
        let options = [tr!(app, "ui.structure.thickness"), tr!(app, "ui.studio.material")];
        render(host, [Field::choice("density_mode", tr!(app, "ui.material.control"), &mut c.density_mode, &options)]);
        if c.density_mode == 1 {
            enter |= slid(app, false, host, ("relative_density", tr!(app, "ui.studio.material"), &mut c.density), false, [5.0, 80.0]);
            enter |= render(host, [Field::expr("density_end", tr!(app, "ui.material.end"), &mut c.density_end, "")]);
        }
    }
    if c.phase == 0 && c.density_mode == 0 {
        let size = tr!(app, "ui.structure.thickness");
        let (scale, _) = crate::prefs::unit_scale(&app.session.doc.units);
        let cell = crate::prefs::parse_length_mm(&c.pitch, scale).unwrap_or(span / 2.0);
        enter |= slid(app, texture, host, ("structure_thickness", size, &mut c.thickness), true, [cell / 40.0, cell / 2.0]);
    }
    if !advanced(app, host, c) {
        return enter || stock_enter || equation_enter;
    }
    if operates && fresh {
        operation_row(app, host, c);
    }
    render_structure(texture, host, [Field::choice("structure_axis", tr!(app, "ui.structure.axis"), &mut c.axis, axes)]);
    enter |= render_structure(
        texture,
        host,
        [
            Field::expr("structure_angle", tr!(app, "ui.angle"), &mut c.angle, ""),
            Field::expr("structure_start", tr!(app, "ui.structure.start"), &mut c.start, ""),
            Field::expr("structure_end", tr!(app, "ui.structure.end"), &mut c.end, ""),
            Field::expr("structure_sampling", tr!(app, "ui.structure.sampling"), &mut c.sampling, ""),
        ],
    );
    if c.family == "texture" {
        enter |= render_structure(
            texture,
            host,
            [
                Field::expr("texture_offset_u", tr!(app, "ui.texture.offset_u"), &mut c.offset_u, ""),
                Field::expr("texture_offset_v", tr!(app, "ui.texture.offset_v"), &mut c.offset_v, ""),
            ],
        );
    }
    if c.family == "tpms" && c.density_mode == 0 {
        enter |= render_structure(texture, host, [Field::expr("structure_level", tr!(app, "ui.structure.level"), &mut c.level, "")]);
    }
    if c.phase == 0 && c.density_mode == 0 {
        if c.family == "tpms" {
            let curves = [tr!(app, "ui.structure.linear"), tr!(app, "ui.structure.smooth"), tr!(app, "ui.structure.quadratic")];
            render_structure(texture, host, [Field::choice("structure_grading", tr!(app, "ui.structure.grading"), &mut c.grading, &curves)]);
        }
        enter |= render_structure(texture, host, [Field::expr("structure_gradient", tr!(app, "ui.structure.gradient"), &mut c.gradient, "")]);
    }
    if !c.surface() {
        let mut options = blends();
        if let Some(first) = options.first_mut() {
            *first = tr!(app, "ui.structure.none")
        }
        enter |= render_structure(texture, host, [Field::expr("structure_skin", tr!(app, "ui.structure.skin"), &mut c.skin, "")]);
        if c.phase == 0 && c.density_mode == 0 {
            render_structure(texture, host, [Field::choice("structure_blend", tr!(app, "ui.structure.blend"), &mut c.blend, &options)]);
            if options.get(c.blend) == Some(&"Beam graph") && patterns(c.family).get(c.pattern) != Some(&"Beam graph") {
                equation_enter |= render(host, [Field::text("secondary_graph", "XYZ → XYZ (%)", &mut c.graph, "0 0 0 100 100 100")]);
            }
        }
    }
    enter || stock_enter || equation_enter
}
fn pore_field(name: &str) -> bool {
    matches!(
        name,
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
    )
}

fn extra_controls(tool: &str) -> Option<&'static str> {
    Some(match tool {
        "Tip ratios" => "100 100",
        "Ring counts" => "8 12 16 12 8",
        "Density curve" | "Thickness curve" => "2 1 0 100 5000 50 10000 100",
        "Cap pattern" => "0 1 12 3",
        "Cylinder layers" => "1 0",
        "Pole angles" => "0 0",
        "Box sides" => "255 255 255 255",
        "Gradient axis" => "0 2000 6000",
        "Helical gradient" => "2 2000 6000",
        "Implicit surface" | "Parametric surface" => "0 1 1 1 48",
        "Material region" => "0",
        _ => return None,
    })
}
fn network_rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Form) -> bool {
    let names = patterns(c.family);
    let labels: Vec<_> = names
        .iter()
        .map(|&name| match name {
            "Thickness curve" => tr!(app, "ui.weave.curve"),
            "Tip ratios" => tr!(app, "ui.weave.tips"),
            "Thickness limits" => tr!(app, "ui.weave.limits"),
            "Joint diameter" => tr!(app, "ui.weave.joint"),
            _ => name,
        })
        .collect();
    render(host, [Field::choice("yarn_pattern", tr!(app, "ui.structure.pattern"), &mut c.pattern, &labels)]);
    let tool = names.get(c.pattern).copied().unwrap_or_default();
    let base = c.family == "network";
    if c.studio.tool != tool
        && let Some(defaults) = extra_controls(tool).or_else(|| (tool == "Thickness limits").then_some(""))
    {
        c.graph = defaults.into();
        match tool {
            "Thickness limits" => {
                c.offset_u = "0.0001 mm".into();
                c.offset_v = "10000 mm".into();
            }
            "Helical gradient" => c.angle = "360 deg".into(),
            "Parametric surface" | "Implicit surface" => {
                c.pitch = "1".into();
                c.offset_u = "-1.5".into();
                c.offset_v = "1.5".into();
            }
            "Material region" => {
                c.blend = 1;
                c.level = "30".into();
            }
            _ => {}
        }
    }
    let mut enter = if base { false } else { studio::rows(app, host, c, tool) };
    if matches!(tool, "Thickness curve" | "Density curve") {
        let axes = ["X", "Y", "Z", "R", "θ", "φ", "W"];
        let first = if tool == "Thickness curve" { 2 } else { 0 };
        let options = if first == 2 { &axes[2..5] } else { &axes[..] };
        let mut tokens = c.graph.split_whitespace();
        let old = tokens.next().and_then(|v| v.parse::<usize>().ok()).unwrap_or(2);
        let mut axis = old.saturating_sub(first).min(options.len() - 1);
        let mut preset = 0;
        let presets = [
            "—",
            tr!(app, "ui.weave.constant"),
            tr!(app, "ui.weave.increasing"),
            tr!(app, "ui.weave.decreasing"),
            tr!(app, "ui.weave.center"),
            tr!(app, "ui.weave.ends"),
            tr!(app, "ui.weave.hourglass"),
            tr!(app, "ui.weave.sine"),
            tr!(app, "ui.weave.gaussian"),
            tr!(app, "ui.weave.exponential"),
            tr!(app, "ui.weave.logarithmic"),
            tr!(app, "ui.weave.asymmetric"),
        ];
        render(
            host,
            [
                Field::choice("curve_axis", tr!(app, "ui.structure.axis"), &mut axis, options),
                Field::choice("curve_preset", tr!(app, "ui.weave.preset"), &mut preset, &presets),
            ],
        );
        let current = first + axis;
        if preset > 0
            && let Some(data) = network::layout::curve_preset(current as u16, preset - 1)
        {
            c.graph = data.iter().map(u16::to_string).collect::<Vec<_>>().join(" ");
        } else if current != old {
            c.graph = format!("{current} {}", tokens.collect::<Vec<_>>().join(" "));
        }
    }
    if let Some(hint) = extra_controls(tool)
        && !matches!(tool, "Gradient axis" | "Helical gradient" | "Implicit surface" | "Parametric surface" | "Material region" | "Pole angles")
    {
        let label = match tool {
            "Tip ratios" => "Z₀ % / Z₁ %",
            "Ring counts" => "N₀ … Nᵥ",
            "Thickness curve" => "Z=2 R=3 θ=4 / 0–3 / x₀ y₀ …",
            "Density curve" => "XYZ R θ φ W / 0–3 / x₀ y₀ …",
            "Cylinder layers" => "0–1 / W",
            "Pole angles" => "θ₁ θ₂ (° × 100)",
            "Box sides" => "−X +X −Y +Y",
            "Gradient axis" | "Helical gradient" => "X=0 Y=1 Z=2 / % × 100",
            "Implicit surface" | "Parametric surface" => "E=0 C=1 H=2 / X Y Z N",
            "Material region" => "0–8 / % × 100",
            _ => tr!(app, "ui.material.parameters"),
        };
        enter |= render(host, [Field::text("material_controls", label, &mut c.graph, hint)]);
    }
    if matches!(tool, "Bend" | "Twist" | "Taper" | "Wave" | "Pinch" | "Bulge" | "Material region") {
        enter |= render(
            host,
            [
                Field::expr("tune_start", tr!(app, "ui.structure.start"), &mut c.start, ""),
                Field::expr("tune_end", tr!(app, "ui.structure.end"), &mut c.end, ""),
            ],
        );
    }
    if tool == "RBF field" {
        enter |= render(
            host,
            [Field::expr("rbf_sigma", "σ", &mut c.pitch, "1"), Field::expr("rbf_level", tr!(app, "ui.material.threshold"), &mut c.level, "0.18")],
        );
    }
    if tool == "Material region" {
        render(host, [Field::choice("region_type", tr!(app, "ui.structure.pattern"), &mut c.blend, &blends())]);
        enter |= render(
            host,
            [
                Field::expr("region_pct", tr!(app, "ui.studio.material"), &mut c.level, ""),
                Field::expr("region_dx", "ΔX", &mut c.offset_u, ""),
                Field::expr("region_dy", "ΔY", &mut c.offset_v, ""),
                Field::expr("region_dz", "ΔZ", &mut c.gap, ""),
            ],
        );
    }
    if matches!(tool, "Implicit surface" | "Parametric surface" | "Material region") {
        enter |= render(host, [Field::expr("surface_scale", tr!(app, "ui.structure.pitch"), &mut c.pitch, "")]);
    }
    if tool == "Parametric surface" {
        enter |= render(
            host,
            [Field::expr("surface_lo", "u, v min", &mut c.offset_u, "-1.5"), Field::expr("surface_hi", "u, v max", &mut c.offset_v, "1.5")],
        );
    }
    if tool == "Cap pattern" {
        enter |= render(host, [Field::expr("bore_mm", tr!(app, "ui.structure.diameter"), &mut c.gap, "")]);
    }
    if tool == "Helical gradient" {
        enter |= render(host, [Field::expr("helix_angle", "°", &mut c.angle, "")]);
    }
    if tool == "Gitterburg.Weave/1" {
        enter |= render(host, [Field::text("yarn_json", "weave.json", &mut c.weave_json, "Gitterburg.Weave/1")]);
        enter |= render(host, [Field::expr("structure_sampling", tr!(app, "ui.structure.sampling"), &mut c.sampling, "")]);
        return enter;
    }
    if base || tool == "Profile" {
        render(host, [Field::choice("yarn_profile", tr!(app, "ui.yarn.profile"), &mut c.profile, &profiles_list())]);
    }
    if base || tool == "Divisions" {
        enter |= render(
            host,
            [
                Field::expr("yarn_columns", tr!(app, "ui.yarn.columns"), &mut c.columns, ""),
                Field::expr("yarn_rows", tr!(app, "ui.yarn.rows"), &mut c.rows, ""),
            ],
        );
    }
    if tool == "Custom" {
        enter |= render(host, [Field::text("yarn_tile", tr!(app, "ui.yarn.tile"), &mut c.tile, "")]);
    }
    if base {
        let stages = [tr!(app, "ui.weave.lines"), tr!(app, "ui.structure.thickness")];
        render(host, [Field::choice("weave_stage", tr!(app, "ui.weave.stage"), &mut c.stage, &stages)]);
    }
    let torus = profiles_list().get(c.profile) == Some(&"Torus");
    if base {
        if torus {
            c.caps = 0;
        }
        if !c.lines_only() {
            let reach = stock_span(app, c) / 6.0;
            enter |=
                slid(app, false, host, ("structure_thickness", tr!(app, "ui.structure.diameter"), &mut c.thickness), true, [reach / 20.0, reach]);
        }
        if !advanced(app, host, c) {
            return enter;
        }
        if !c.lines_only() && c.stock.is_some() {
            operation_row(app, host, c);
        }
        let options = [tr!(app, "ui.structure.none"), tr!(app, "ui.yarn.rings"), tr!(app, "ui.yarn.spokes")];
        if !torus {
            render(host, [Field::choice("yarn_caps", tr!(app, "ui.yarn.caps"), &mut c.caps, &options)]);
        }
    }
    if (base && !c.lines_only()) || tool == "Thickness" {
        if !base {
            enter |= render(host, [Field::expr("structure_thickness", tr!(app, "ui.structure.diameter"), &mut c.thickness, "")]);
        }
        enter |= render(host, [Field::expr("structure_gradient", tr!(app, "ui.structure.gradient"), &mut c.gradient, "")]);
        let curves = [tr!(app, "ui.structure.linear"), tr!(app, "ui.structure.smooth"), tr!(app, "ui.structure.quadratic")];
        render(host, [Field::choice("structure_grading", tr!(app, "ui.structure.grading"), &mut c.grading, &curves)]);
    }
    if tool == "Thickness limits" {
        enter |= render(
            host,
            [
                Field::expr("min_width", tr!(app, "ui.weave.min_width"), &mut c.offset_u, ""),
                Field::expr("max_width", tr!(app, "ui.weave.max_width"), &mut c.offset_v, ""),
            ],
        );
    }
    if (base && !c.lines_only()) || tool == "Section" {
        enter |= render(
            host,
            [
                Field::choice("structure_section", tr!(app, "ui.structure.section"), &mut c.section, SECTIONS),
                Field::expr("structure_wall", tr!(app, "ui.structure.wall"), &mut c.wall, ""),
            ],
        );
        if c.section != 0 {
            enter |= render(host, [Field::expr("structure_wire_width", tr!(app, "ui.structure.width"), &mut c.wire_width, "")]);
        }
    }
    if base {
        let options = ["mm", "Gitterburg (%)"];
        render(host, [Field::choice("pitch_lift_mode", tr!(app, "ui.material.control"), &mut c.density_mode, &options)]);
        if c.density_mode == 1 {
            if c.level == "0" {
                c.level = "9".into();
            }
            enter |= render(host, [Field::expr("pitch_lift", tr!(app, "ui.yarn.lift"), &mut c.level, "")]);
            if profiles_list().get(c.profile) == Some(&"Box") {
                enter |= render(host, [Field::expr("box_w", "W", &mut c.studio.values[0], "")]);
            }
        }
    }
    if (base && c.density_mode == 0) || tool == "Crossing lift" {
        enter |= render(host, [Field::expr("structure_gap", tr!(app, "ui.yarn.lift"), &mut c.gap, "")]);
    }
    if base || tool == "Twist" {
        enter |= render(host, [Field::expr("structure_angle", tr!(app, "ui.yarn.twist"), &mut c.angle, "")]);
    }
    if c.lines_only() {
        return enter;
    }
    if base || tool == "Sampling" {
        enter |= render(host, [Field::expr("structure_sampling", tr!(app, "ui.structure.sampling"), &mut c.sampling, "")]);
    }
    match tool {
        "Density" => enter |= render(host, [Field::expr("yarn_density", tr!(app, "ui.yarn.density"), &mut c.level, "")]),
        "FFD node" => {
            enter |= render(
                host,
                [
                    Field::text("yarn_cage", "Nx Ny Nz / i j k", &mut c.cage, "3 3 3 1 1 1"),
                    Field::expr("texture_offset_u", "ΔX", &mut c.offset_u, ""),
                    Field::expr("texture_offset_v", "ΔY", &mut c.offset_v, ""),
                    Field::expr("structure_gap", "ΔZ", &mut c.gap, ""),
                ],
            )
        }
        "Clearance" => enter |= render(host, [Field::expr("texture_offset_u", tr!(app, "ui.offset"), &mut c.offset_u, "")]),
        "Strap loops" => {
            enter |= render(
                host,
                [
                    Field::expr("yarn_loop_count", "N", &mut c.loop_count, ""),
                    Field::expr("structure_pitch", tr!(app, "ui.length"), &mut c.pitch, ""),
                    Field::expr("structure_thickness", tr!(app, "ui.height"), &mut c.thickness, ""),
                ],
            )
        }
        "Oval window" | "Rectangular window" => enter |= render(host, [Field::text("yarn_window", "U V ΔU ΔV (%)", &mut c.window, "50 50 25 30")]),
        "Spline profile" => enter |= render(host, [Field::text("yarn_spline", "Z X Y (%)", &mut c.spline, "0 100 100 50 65 65 100 100 100")]),
        "Joint diameter" => enter |= render(host, [Field::expr("joint_diameter", tr!(app, "ui.structure.diameter"), &mut c.gap, "")]),
        "Smooth junction" => enter |= render(host, [Field::expr("structure_gap", tr!(app, "ui.radius"), &mut c.gap, "")]),
        "Anisotropic pitch" | "Graded pitch" => {
            if tool == "Graded pitch" {
                enter |= render(
                    host,
                    [
                        Field::expr("texture_offset_u", "X₁", &mut c.offset_u, ""),
                        Field::expr("texture_offset_v", "Y₁", &mut c.offset_v, ""),
                        Field::expr("structure_gap", "Z₁", &mut c.gap, ""),
                    ],
                );
            }
            enter |= render(
                host,
                [
                    Field::expr("structure_pitch", tr!(app, "ui.length"), &mut c.pitch, ""),
                    Field::expr("structure_wire_width", tr!(app, "ui.width"), &mut c.wire_width, ""),
                    Field::expr("structure_thickness", tr!(app, "ui.height"), &mut c.thickness, ""),
                ],
            )
        }
        "Cell shear" => {
            enter |= render(
                host,
                [
                    Field::choice("structure_axis", tr!(app, "ui.structure.axis"), &mut c.axis, &AXES[..3]),
                    Field::expr("structure_angle", tr!(app, "ui.angle"), &mut c.angle, ""),
                ],
            );
        }
        "Phase shift" => {
            enter |= render(
                host,
                [
                    Field::expr("texture_offset_u", "U", &mut c.offset_u, ""),
                    Field::expr("texture_offset_v", "V", &mut c.offset_v, ""),
                    Field::expr("structure_gap", "W", &mut c.gap, ""),
                ],
            )
        }
        "Fixed blend" | "Periodic blend" | "Sigmoid blend" => {
            enter |= render(host, [Field::expr("mix_parameter", tr!(app, "ui.structure.level"), &mut c.level, "")])
        }
        "Bend" | "Wrap angle" => enter |= render(host, [Field::expr("structure_angle", tr!(app, "ui.angle"), &mut c.angle, "")]),
        "Taper" | "Pinch" | "Bulge" => enter |= render(host, [Field::expr("yarn_change", tr!(app, "ui.yarn.change"), &mut c.level, "")]),
        "Wave" => enter |= render(host, [Field::expr("yarn_wave", tr!(app, "ui.yarn.wave"), &mut c.offset_u, "")]),
        "FFD" => enter |= render(host, [Field::expr("yarn_ffd", tr!(app, "ui.yarn.ffd"), &mut c.offset_v, "")]),
        _ => {}
    }
    enter
}
pub fn commands(app: &SolveApp, c: &Form, inputs: &[SelInput]) -> Result<Vec<(String, Value)>, String> {
    if c.family == "spacing" {
        let spacing = if let Some(step) = STEPS.get(c.pattern) {
            *step
        } else {
            Some(
                c.level
                    .trim()
                    .replace(',', ".")
                    .parse::<f64>()
                    .ok()
                    .filter(|x| (1e-6..=1e6).contains(x))
                    .ok_or_else(|| "Mesh (mm) 0.000001 – 1000000".to_string())?,
            )
        };
        return Ok(vec![(c.id.into(), json!({"spacing":spacing}))]);
    }
    if c.family == "compute" {
        let size = c.level.trim().parse::<u32>().ok().filter(|x| (1..=64).contains(x)).ok_or_else(|| "1–64 MiB".to_string())?;
        return Ok(vec![(c.id.into(), json!({"backend":(["Auto","CPU","GPU"].get(c.pattern)),"chunk_mib":size}))]);
    }
    let mut result = Vec::new();
    if c.family == "anatomy" {
        return anatomy::commands(app, c, inputs);
    }
    let stock_name = String::from("Core");
    let (body, face) = match (&c.stock, crate::selection::items(inputs, 0).first()) {
        (Some(_), None) if direct_generator(app, c.family) => (&stock_name, None),
        (Some([length, width, height]), None) => {
            result.push((
                "solid.box".into(),
                json!({
                    "length": length, "width": width, "height": height, "body_name": stock_name
                }),
            ));
            (&stock_name, None)
        }
        (None, Some(Sel::Body { name })) => (name, None),
        (None, Some(Sel::Face { body, point, .. })) if c.surface() => (body, Some([point.x, point.y, point.z])),
        _ => return Err(tr!(app, "error.structure.body").into()),
    };
    if matches!(c.family, "fillet" | "chamfer") {
        let key = if c.family == "fillet" { "radius" } else { "distance" };
        return Ok(vec![(c.id.into(), json!({"body":body, "edges":[], (key):c.thickness}))]);
    }
    if c.family == "report" {
        return Ok(vec![(c.id.into(), json!({"body":body}))]);
    }
    if c.family == "print" {
        let layer =
            c.level.trim().replace(',', ".").parse::<f64>().ok().filter(|v| (0.001..=100.).contains(v)).ok_or_else(|| "0.001–100 mm".to_string())?;
        return Ok(vec![(c.id.into(), json!({"body":body,"layer_mm":layer,"process":(["FDM","SLA"].get(c.pattern))}))]);
    }
    if c.family == "rustmech" {
        return Ok(vec![(c.id.into(), json!({"body":body,"name":c.weave_json}))]);
    }
    if c.family == "compression" {
        let [young, nu, strain] = &c.material;
        let number =
            |s: &str| s.trim().replace(',', ".").parse::<f64>().ok().filter(|v| v.is_finite()).ok_or_else(|| tr!(app, "ui.yarn.invalid").to_string());
        let mut job = json!({"body":body,"young_gpa":number(young)?,"poisson":number(nu)?,"strain_percent":number(strain)?});
        if !c.weave_json.trim().is_empty() {
            job["results_folder"] = json!(c.weave_json.trim());
        }
        return Ok(vec![(c.id.into(), job)]);
    }
    let mut data = json!({"body":body,"pattern":patterns(c.family).get(c.pattern),"axis":c.axes().get(c.axis),"blend":blends().get(c.blend),
 "pitch":c.pitch,"thickness":c.thickness,"angle":c.angle,"start":c.start,"end":c.end,"skin":c.skin,"gradient":c.gradient});
    data["grading"] = json!(GRADES.get(c.grading));
    data["sampling"] = json!(c.sampling);
    data["operation"] = json!(network::OPERATIONS.get(c.operation));
    if data["pattern"] == "Beam graph" || data["blend"] == "Beam graph" {
        let values = c
            .graph
            .split_whitespace()
            .take(193)
            .map(|v| v.parse::<u16>())
            .collect::<Result<Vec<_>, _>>()
            .map_err(|_| tr!(app, "ui.structure.pattern").to_string())?;
        data["controls"] = json!(values);
    }
    if data["pattern"] == "Gitterburg.Weave/1" {
        data["weave_json"] = json!(c.weave_json.trim());
        data["angle"] = json!(0);
        data["gradient"] = json!(0);
        data["thickness"] = json!(1);
    } else if matches!(c.family, "network" | "tune") {
        let invalid = || tr!(app, "ui.yarn.invalid").to_string();
        data["profile"] = json!(profiles_list().get(c.profile));
        data["columns"] = json!(c.columns.trim().parse::<u16>().map_err(|_| invalid())?);
        data["rows"] = json!(c.rows.trim().parse::<u16>().map_err(|_| invalid())?);
        data["caps"] = json!(CAPS.get(c.caps));
        if c.tile.len() != 16 || !c.tile.bytes().all(|b| matches!(b, b'0' | b'1')) {
            return Err(invalid());
        }
        data["tile"] = json!(u16::from_str_radix(&c.tile, 2).map_err(|_| invalid())?);
        data["section"] = json!(SECTIONS.get(c.section));
        if c.section != 0 || data["pattern"] == "Anisotropic pitch" || data["pattern"] == "Graded pitch" {
            data["wire_width"] = json!(c.wire_width);
        }
        data["gap"] = json!(c.gap);
        data["wall"] = json!(c.wall);
        if c.family == "network" && c.density_mode == 1 {
            data["level"] = json!(c.level);
            data["gap"] = json!(0);
            if data["profile"] == "Box" && !c.studio.values[0].trim().is_empty() {
                c.studio.commands(app, "Pitch lift", &mut data)?;
            }
        }
        if c.family == "tune" {
            if let Some(text) = match data["pattern"].as_str() {
                Some(name) if extra_controls(name).is_some() => Some(&c.graph),
                Some("FFD node") => Some(&c.cage),
                Some("Oval window" | "Rectangular window") => Some(&c.window),
                Some("Spline profile") => Some(&c.spline),
                _ => None,
            } {
                let values = text.split_whitespace().take(407).map(|v| v.parse::<u16>()).collect::<Result<Vec<_>, _>>().map_err(|_| invalid())?;
                data["controls"] = json!(values);
            }
            data["level"] = if data["pattern"] == "Strap loops" { json!(c.loop_count) } else { json!(c.level) };
            c.studio.commands(app, patterns(c.family).get(c.pattern).copied().unwrap_or_default(), &mut data)?;
            data["offset_u"] = json!(c.offset_u);
            data["offset_v"] = json!(c.offset_v);
        }
    }
    if c.family == "tpms" {
        data["phase"] = json!(PHASES.get(c.phase));
        data["level"] = json!(c.level);
        if c.phase != 0 {
            data["gradient"] = json!(0);
            data["blend"] = json!("");
        }
    }
    if c.family == "porous" && c.density_mode == 1 && data["pattern"].as_str().is_some_and(pore_field) {
        c.studio.commands(app, "Pore solver", &mut data)?;
        data["gradient"] = json!(0);
        data["blend"] = json!("");
    }
    if c.family == "truss" && c.section > 0 {
        data["section"] = json!(JUNCTIONS.get(c.section));
        data["wire_width"] = json!(c.wire_width);
    }
    if matches!(c.family, "tpms" | "truss") && c.density_mode == 1 {
        data["density"] = json!(c.density);
        data["density_end"] = json!(c.density_end);
        data["gradient"] = json!(0);
        data["level"] = json!(0);
        data["blend"] = json!("");
    }
    if c.family == "texture" {
        data["offset_u"] = json!(c.offset_u);
        data["offset_v"] = json!(c.offset_v);
        if c.settings == 1 {
            let dimensions = if let Some(stock) = &c.stock {
                let (scale, _) = crate::prefs::unit_scale(&app.session.doc.units);
                let [x, y, z] = stock.each_ref().map(|v| crate::prefs::parse_length_mm(v, scale));
                match (x, y, z) {
                    (Some(x), Some(y), Some(z)) => [x, y, z],
                    _ => return Err(tr!(app, "ui.texture.dimensions").into()),
                }
            } else {
                let state = app.session.model.state();
                let target = state.body(body).ok_or_else(|| tr!(app, "error.structure.body").to_string())?;
                let bounds = target
                    .voxel
                    .as_ref()
                    .map(|grid| grid.bounds)
                    .or_else(|| target.body.exact_bounds().ok())
                    .ok_or_else(|| tr!(app, "ui.texture.dimensions").to_string())?;
                let size = bounds.size();
                [size.x, size.y, size.z]
            };
            let (pitch, height) = cad_geom::structures::texture_sizes(dimensions);
            data["axis"] = json!("Auto");
            data["pitch"] = json!(format!("{pitch} mm"));
            data["thickness"] = json!(format!("{height} mm"));
            for key in ["angle", "gradient", "start", "sampling", "offset_u", "offset_v"] {
                data[key] = json!(0);
            }
            data["end"] = json!(100);
        }
    }
    if c.family == "texture" && c.placement == 1 {
        data["placement"] = json!("Engrave");
    }
    if c.family == "texture" && c.image > 0 {
        if c.image == 1 {
            if c.equation.trim().is_empty() {
                return Err(tr!(app, "ui.texture.equation").into());
            }
            data["equation"] = json!(c.equation);
        } else if c.image == 2 && !c.saved.is_empty() {
            data["heights"] = json!(c.saved)
        } else {
            let at = c.image.saturating_sub(if c.saved.is_empty() { 2 } else { 3 });
            let Some(canvas) = app.session.doc.canvases.get(at) else { return Err(tr!(app, "ui.structure.image").into()) };
            data["canvas"] = json!(canvas.name);
        }
    }
    if let Some(face) = face {
        data["face"] = json!(face)
    }
    if direct_generator(app, c.family)
        && let Some([x, y, z]) = &c.stock
    {
        if let Some(object) = data.as_object_mut() {
            object.remove("body");
        }
        if app.session.model.state().body("Core").is_none() {
            data["body_name"] = json!("Core");
        }
        data["domain_x"] = json!(x);
        data["domain_y"] = json!(y);
        data["domain_z"] = json!(z);
        // An object at the origin is saved as it was before positions existed.
        if c.anchor != 0 || lengths(app, &c.place) != Some(Vec3::ZERO) {
            let [x, y, z] = &c.place;
            data["position_x"] = json!(x);
            data["position_y"] = json!(y);
            data["position_z"] = json!(z);
            data["anchor"] = json!(ANCHORS.get(c.anchor));
        }
    }
    result.push((c.id.into(), data));
    Ok(result)
}
pub fn for_feature(app: &SolveApp, kind: &FeatureKind) -> Option<(Kind, Vec<SelInput>, Map<String, Value>)> {
    let FeatureKind::Structure {
        domain_x,
        domain_y,
        domain_z,
        position_x,
        position_y,
        position_z,
        anchor,
        profile,
        columns,
        rows,
        caps,
        tile,
        operation,
        controls,
        weave_json,
        family,
        body,
        face,
        heights,
        equation,
        section,
        plies: _,
        placement,
        gap,
        sampling,
        wall,
        wire_width,
        offset_u,
        offset_v,
        grading,
        density,
        density_end,
        level,
        phase,
        pattern,
        axis,
        blend,
        pitch,
        thickness,
        skin,
        angle,
        start,
        end,
        gradient,
    } = kind
    else {
        return None;
    };
    let &(id, family, title) = TOOLS.iter().find(|t| t.1 == family)?;
    let mut input = picker(family);
    if family == "anatomy" {
        input.multi = false;
    }
    let stock = match (body, domain_x, domain_y, domain_z) {
        (None, Some(x), Some(y), Some(z)) => Some([x, y, z].map(|v| shown_expr(v, Unit::Length))),
        (Some(body), None, None, None) => {
            input.items = vec![if let Some(at) = face {
                crate::dialogs::face_sel_on(&app.session, Some(body), at.0).unwrap_or_else(|| Sel::Face {
                    body: body.to_string(),
                    index: usize::MAX,
                    point: at.0,
                })
            } else {
                Sel::Body { name: body.to_string() }
            }];
            None
        }
        _ => return None,
    };
    let c = Form {
        stage: 1,
        inspection: None,
        id,
        family,
        title,
        cage: if pattern == "FFD node" { controls.iter().map(u16::to_string).collect::<Vec<_>>().join(" ") } else { "3 3 3 1 1 1".into() },
        weave_json: weave_json.clone(),
        graph: if pattern == "Beam graph" || blend == "Beam graph" || extra_controls(pattern).is_some() {
            controls.iter().map(u16::to_string).collect::<Vec<_>>().join(" ")
        } else {
            String::new()
        },
        loop_count: if pattern == "Strap loops" { shown_expr(level, Unit::Unitless) } else { "1".into() },
        window: if matches!(pattern.as_str(), "Oval window" | "Rectangular window") {
            controls.iter().map(u16::to_string).collect::<Vec<_>>().join(" ")
        } else {
            "50 50 25 30".into()
        },
        spline: if pattern == "Spline profile" {
            controls.iter().map(u16::to_string).collect::<Vec<_>>().join(" ")
        } else {
            "0 100 100 50 65 65 100 100 100".into()
        },
        profile: if family == "anatomy" {
            AXES[..6].iter().position(|p| *p == profile).or(Some(1))
        } else {
            profiles_list().iter().position(|p| *p == profile)
        }
        .unwrap_or_default(),
        columns: columns.to_string(),
        rows: rows.to_string(),
        tile: format!("{tile:016b}"),
        placement: usize::from(placement == "Engrave"),
        caps: CAPS.iter().position(|p| *p == caps)?,
        operation: network::OPERATIONS.iter().position(|p| *p == operation)?,
        rig: None,
        studio: {
            let tool = match family {
                "porous" if !controls.is_empty() => "Pore solver",
                "network" => "Pitch lift",
                _ => pattern,
            };
            let mut draft = studio::Draft::restore(tool, controls, equation);
            if family == "porous" && !controls.is_empty() {
                draft.pore_name = pattern.clone();
            }
            if matches!(pattern.as_str(), "Paint mask" | "Erase mask") {
                draft.radius = shown_expr(level, Unit::Unitless);
                draft.hardness = shown_expr(gradient, Unit::Unitless);
            }
            draft
        },
        atlas: Default::default(),
        material: Default::default(),
        domain_switch: None,
        stock: stock.clone(),
        framed: stock,
        place: [position_x, position_y, position_z]
            .map(|v| v.as_ref().map_or_else(|| crate::length_input::default(&app.session.doc, "0"), |v| shown_expr(v, Unit::Length))),
        anchor: ANCHORS.iter().position(|name| name == anchor)?,
        dragged: None,
        image: if equation.is_empty() { 2 * usize::from(!heights.is_empty()) } else { 1 },
        equation: equation.clone(),
        saved: heights.clone(),
        section: if family == "truss" {
            JUNCTIONS.iter().position(|n| *n == section).unwrap_or_default()
        } else {
            SECTIONS.iter().position(|n| *n == section)?
        },
        gap: shown_expr(gap, Unit::Length),
        sampling: shown_expr(sampling, Unit::Length),
        wall: shown_expr(wall, Unit::Length),
        wire_width: shown_expr(wire_width, Unit::Length),
        offset_u: shown_expr(offset_u, Unit::Length),
        offset_v: shown_expr(offset_v, Unit::Length),
        grading: GRADES.iter().position(|p| *p == grading)?,
        density_mode: usize::from(match family {
            "network" => level.as_str().parse::<f64>() != Ok(0.),
            "porous" => !controls.is_empty(),
            _ => density.as_str().parse::<f64>() != Ok(0.),
        }),
        density: if density.as_str().parse::<f64>() == Ok(0.) { "30".into() } else { shown_expr(density, Unit::Unitless) },
        density_end: shown_expr(density_end, Unit::Unitless),
        level: shown_expr(level, Unit::Unitless),
        phase: PHASES.iter().position(|p| *p == phase)?,
        pattern: patterns(family).iter().position(|n| *n == pattern)?,
        settings: 0,
        axis: AXES.iter().position(|n| *n == axis)?,
        blend: blends().iter().position(|n| *n == blend)?,
        pitch: shown_expr(pitch, Unit::Length),
        thickness: shown_expr(thickness, Unit::Length),
        skin: shown_expr(skin, Unit::Length),
        angle: shown_expr(angle, Unit::Angle),
        start: shown_expr(start, Unit::Unitless),
        end: shown_expr(end, Unit::Unitless),
        gradient: shown_expr(gradient, Unit::Unitless),
    };
    let inputs = if c.stock.is_some() { Vec::new() } else { vec![input] };
    Some((Kind::Structure(c), inputs, Map::new()))
}

#[cfg(test)]
#[test]
fn voxel_domains_are_independent_and_undoable() {
    let mut h = crate::scenario::Harness::new();
    let id = "structure.tpms";
    let mut p = json!({"domain_x":"8 mm","domain_y":"8 mm","domain_z":"8 mm",
                       "pitch":"4 mm","thickness":"1 mm","pattern":"Gyroid"});
    h.app.run("file.new", json!({"mode":"cad"})).unwrap();
    assert!(h.app.session.execute(id, &p).is_err());
    h.app.run("file.new", json!({"mode":"voxel"})).unwrap();
    let mut missing = p.clone();
    missing.as_object_mut().unwrap().remove("domain_z");
    assert!(h.app.session.execute(id, &missing).is_err());
    h.app.session.execute(id, &p).unwrap();
    let name = h.app.session.model.state().bodies[0].name.clone();
    p["body"] = json!(name);
    assert!(h.app.session.execute(id, &p).is_err());
    let (Kind::Structure(mut form), mut picks) = start(&h.app, "structure.truss").unwrap() else { panic!() };
    picks[0].items = vec![Sel::Body { name: name.clone() }];
    form.set_new_body(true, &mut picks);
    assert!(picks.is_empty());
    form.stock = Some(std::array::from_fn(|_| "8 mm".into()));
    form.set_new_body(false, &mut picks);
    assert_eq!(commands(&h.app, &form, &picks).unwrap()[0].1["body"], name);
    form.set_new_body(true, &mut picks);
    let batch = commands(&h.app, &form, &picks).unwrap();
    assert_eq!(batch[0].1["domain_x"], "8 mm");
    assert!(batch[0].1.get("body").is_none());
    h.app.session.execute("structure.truss", &batch[0].1).unwrap();
    let bodies = &h.app.session.model.state().bodies;
    assert_eq!(bodies.len(), 2);
    assert_ne!(bodies[0].name, bodies[1].name);
    assert!(bodies.iter().all(|b| b.voxel.is_some()));
    h.app.session.execute("edit.undo", &json!({})).unwrap();
    assert_eq!(h.app.session.model.state().bodies.len(), 1);
    assert_eq!(h.app.session.model.state().bodies[0].name, name);
    h.app.session.execute("edit.redo", &json!({})).unwrap();
    assert_eq!(h.app.session.model.state().bodies.len(), 2);
}

/// The low and high corners of a body's mesh.
#[cfg(test)]
fn stock_box(h: &crate::scenario::Harness, name: &str) -> [f64; 6] {
    let state = h.app.session.model.state();
    let b = state.body(name).unwrap().body.exact_bounds().unwrap();
    [b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]
}

#[cfg(test)]
fn near(a: [f64; 6], b: [f64; 6], slack: f64) -> bool {
    a.iter().zip(b).all(|(a, b)| (a - b).abs() <= slack)
}

#[cfg(test)]
const MOVABLE: [(&str, &str); 4] =
    [("structure.tpms", "Gyroid"), ("structure.truss", "BCC"), ("structure.porous", "Voronoi"), ("structure.network", "Woven")];

#[cfg(test)]
#[test]
fn new_object_goes_where_its_reference_point_is_set() {
    for (id, pattern) in MOVABLE {
        let mut h = crate::scenario::Harness::new();
        h.app.run("file.new", json!({"mode":"voxel"})).unwrap();
        let (Kind::Structure(mut form), picks) = start(&h.app, id).unwrap() else { panic!() };
        form.stock = Some(["8 mm".into(), "8 mm".into(), "8 mm".into()]);
        (form.pitch, form.thickness) = ("4 mm".into(), "1 mm".into());
        let plain = commands(&h.app, &form, &picks).unwrap();
        assert!(plain[0].1.get("position_x").is_none() && plain[0].1["pattern"] == pattern);
        h.app.session.execute(id, &plain[0].1).unwrap();
        let home = stock_box(&h, "Core");
        h.app.session.execute("edit.undo", &json!({})).unwrap();

        // The centre goes to (50, -20, 14): the corner is 4 mm before it on each axis.
        form.anchor = 1;
        form.place = ["50 mm".into(), "-20 mm".into(), "14 mm".into()];
        let batch = commands(&h.app, &form, &picks).unwrap();
        h.app.session.execute(id, &batch[0].1).unwrap();
        let by = [46., -24., 10., 46., -24., 10.];
        let expected: [f64; 6] = std::array::from_fn(|i| home[i] + by[i]);
        assert!(near(stock_box(&h, "Core"), expected, 1e-3), "{id}: {:?} {expected:?}", stock_box(&h, "Core"));

        // Saved, reopened and shown from another reference point, it has not moved.
        let kind = &h.app.session.doc.features[0].kind;
        let restored: FeatureKind = serde_json::from_value(serde_json::to_value(kind).unwrap()).unwrap();
        assert_eq!(&restored, kind);
        let (Kind::Structure(mut edit), _, _) = for_feature(&h.app, &restored).unwrap() else { panic!() };
        assert_eq!((edit.anchor, lengths(&h.app, &edit.place)), (1, Some(Vec3::new(50., -20., 14.))));
        edit.anchor = 0;
        edit.reanchor(&h.app, 1);
        assert_eq!(lengths(&h.app, &edit.place), Some(Vec3::new(46., -24., 10.)));

        h.app.session.execute("edit.undo", &json!({})).unwrap();
        assert!(h.app.session.model.state().bodies.is_empty());
        h.app.session.execute("edit.redo", &json!({})).unwrap();
        assert!(near(stock_box(&h, "Core"), expected, 1e-3), "{id}");
    }
}

#[cfg(test)]
#[test]
fn converted_solid_keeps_its_place_and_shape() {
    for (id, pattern) in MOVABLE {
        let mut h = crate::scenario::Harness::new();
        h.app.run("file.new", json!({"mode":"voxel"})).unwrap();
        h.app.session.execute("solid.cylinder", &json!({"base":[0,30,10],"axis":[1,0,1],"radius":"8 mm","height":"22 mm"})).unwrap();
        let name = h.app.session.model.state().bodies[0].name.clone();
        let solid = stock_box(&h, &name);
        let (Kind::Structure(mut form), mut picks) = start(&h.app, id).unwrap() else { panic!() };
        assert!(form.stock.is_none(), "an existing solid is offered for conversion");
        picks[0].items = vec![Sel::Body { name: name.clone() }];
        // Weave normally extends beyond the envelope. Intersect it with the
        // tilted stock when checking containment.
        if id == "structure.network" {
            form.operation = network::OPERATIONS.iter().position(|v| *v == "Intersect").unwrap();
            form.profile = profiles_list().iter().position(|v| *v == "Box").unwrap();
        }
        (form.pitch, form.thickness) = ("5 mm".into(), "1.2 mm".into());
        let batch = commands(&h.app, &form, &picks).unwrap();
        assert_eq!(batch[0].1["pattern"], pattern);
        h.app.session.execute(id, &batch[0].1).unwrap();
        let state = h.app.session.model.state();
        assert_eq!(state.bodies.len(), 1, "{id}: the solid becomes the structure");
        let made = stock_box(&h, &name);
        assert!(near(made, solid, 1.5), "{id}: {made:?} {solid:?}");
        for i in 0..3 {
            assert!(made[i] >= solid[i] - 0.1 && made[i + 3] <= solid[i + 3] + 0.1, "{id}: {made:?} {solid:?}");
        }
        let mut moved = batch[0].1.clone();
        moved["position_x"] = json!("5 mm");
        assert!(h.app.session.execute(id, &moved).is_err());
    }
}

#[cfg(test)]
#[test]
fn empty_structure_stock() {
    for (tab, id, pattern) in [
        ("LATTICE", "structure.tpms", "Gyroid"),
        ("LATTICE", "structure.truss", "BCC"),
        ("LATTICE", "structure.porous", "Voronoi"),
        ("WEAVEN", "structure.network", "Woven"),
        ("TEXTURE", "structure.texture", "Diamond"),
    ] {
        let mut h = crate::scenario::Harness::new();
        h.app.run("file.new", json!({"mode":"voxel"})).unwrap();
        h.app.home.open = false;
        h.frames(3);
        h.step(&json!({"click":{"handle":format!("tab:{tab}")}})).unwrap();
        h.frames(2);
        h.step(&json!({"click":{"handle":format!("button:{id}")}})).unwrap();
        let d = h.app.dialog.as_ref().unwrap();
        let Kind::Structure(c) = &d.kind else { panic!("{id}") };
        let batch = commands(&h.app, c, &d.inputs).unwrap();
        assert_eq!(batch.len(), 1);
        assert_eq!(batch[0].0, id);
        assert!(batch[0].1.get("body").is_none());
        assert_eq!(batch[0].1["pattern"], pattern);
        crate::dialogs::confirm(&mut h.app);
        h.settle();
        assert_eq!(h.app.session.doc.features.len(), 1, "{id}: {:?}", h.app.status);
        let kind = &h.app.session.doc.features[0].kind;
        let saved = serde_json::to_value(kind).unwrap();
        assert!(saved.get("body").is_none() && saved.get("domain_x").is_some());
        let restored: FeatureKind = serde_json::from_value(saved).unwrap();
        assert_eq!(&restored, kind);
        let (Kind::Structure(edit), picks, _) = for_feature(&h.app, &restored).unwrap() else { panic!() };
        assert!(edit.stock.is_some() && picks.is_empty());
        assert_eq!(commands(&h.app, &edit, &picks).unwrap()[0].1["pattern"], pattern);
        let state = h.app.session.model.state();
        let core = state.body("Core").unwrap();
        assert!(core.body.is_mesh() && core.voxel.is_some(), "{id}");
    }
}

#[cfg(test)]
#[test]
fn texture_auto_preserves_source_and_manual_values() {
    let mut h = crate::scenario::Harness::new();
    h.app.run("file.new", json!({"mode":"voxel"})).unwrap();
    h.app.home.open = false;
    h.call("ui.resize", json!({"width":1280,"height":720}));
    h.app.dialog = crate::dialogs::Dialog::for_command(&h.app, "structure.texture");
    crate::icon_svg::audit::start();
    h.frames(3);
    let icons = crate::icon_svg::audit::take();
    crate::icon_svg::audit::stop();
    for name in ["settings", "extrude", "drawing_image"] {
        assert!(icons.iter().any(|icon| icon.name == name && !icon.placeholder), "{name}");
    }
    if let Some(dir) = std::env::var_os("SOLIDCRAFT_TEXTURE_EVIDENCE") {
        let screen = h.ctx.content_rect();
        let mut textures = std::collections::HashMap::from([(egui::TextureId::default(), h.ctx.fonts(|fonts| fonts.image()))]);
        for (mode, name) in [(0, "manual"), (1, "auto")] {
            let Kind::Structure(c) = &mut h.app.dialog.as_mut().unwrap().kind else { panic!() };
            c.settings = mode;
            h.frames(2);
            crate::icons::clear_texture_cache(&h.ctx);
            let mut frame = h.ctx.run_ui(egui::RawInput { screen_rect: Some(screen), focused: true, ..Default::default() }, |ui| {
                h.app.logic(ui.ctx());
                h.app.ui(ui);
            });
            crate::ui_kit::test_textures_update(&mut textures, &frame.textures_delta);
            frame.textures_delta.clear();
            crate::ui_kit::test_raster(&h.ctx, frame.shapes, frame.pixels_per_point, screen, &textures)
                .save(std::path::Path::new(&dir).join(format!("texture-{name}.png")))
                .unwrap();
        }
    }
    let d = h.app.dialog.as_ref().unwrap();
    let Kind::Structure(mut c) = d.kind.clone() else { panic!() };
    c.pitch = "8 mm".into();
    c.offset_u = "1 mm".into();
    c.settings = 1;
    c.placement = 1;
    c.image = 1;
    c.stock = Some(["15 mm".into(), "10 mm".into(), "10 mm".into()]);
    let batch = commands(&h.app, &c, &d.inputs).unwrap();
    let params = &batch[0].1;
    assert_eq!(params["axis"], "Auto");
    assert_eq!(params["pitch"], "3 mm");
    assert_eq!(params["thickness"], "0.5 mm");
    assert_eq!(params["placement"], "Engrave");
    assert_eq!(params["offset_u"], 0);
    assert_eq!(params["equation"], "4*u*(1-u)");
    c.settings = 0;
    let manual = commands(&h.app, &c, &d.inputs).unwrap();
    assert_eq!(manual[0].1["pitch"], "8 mm");
    assert_eq!(manual[0].1["offset_u"], "1 mm");
    for (id, params) in batch {
        h.app.run(&id, params).unwrap();
    }
    h.settle();
    assert!(h.app.session.model.state().body("Core").unwrap().voxel.is_some());
}

#[cfg(test)]
#[test]
fn texture_equation_reopens_with_engraving_and_offsets() {
    let mut h = crate::scenario::Harness::new();
    h.app.run("file.new", json!({"mode":"voxel"})).unwrap();
    let (Kind::Structure(mut form), inputs) = start(&h.app, "structure.texture").unwrap() else { panic!() };
    form.image = 1;
    form.placement = 1;
    form.offset_u = "2 mm".into();
    form.offset_v = "3 mm".into();
    for (id, params) in commands(&h.app, &form, &inputs).unwrap() {
        h.app.run(&id, params).unwrap();
    }
    h.settle();
    let kind = &h.app.session.doc.features.last().unwrap().kind;
    let (Kind::Structure(reopened), picks, _) = for_feature(&h.app, kind).unwrap() else { panic!() };
    let data = &commands(&h.app, &reopened, &picks).unwrap()[0].1;
    assert_eq!(data["placement"], "Engrave");
    assert_eq!(data["equation"], "4*u*(1-u)");
    assert_eq!(data["offset_u"], "2 mm");
    assert_eq!(data["offset_v"], "3 mm");
}

#[cfg(test)]
fn capture_grid_dialog(h: &mut crate::scenario::Harness, name: &str) {
    let Some(dir) = std::env::var_os("SOLIDCRAFT_GRID_EVIDENCE") else {
        return;
    };
    let screen = h.ctx.content_rect();
    let mut textures = std::collections::HashMap::from([(egui::TextureId::default(), h.ctx.fonts(|fonts| fonts.image()))]);
    crate::icons::clear_texture_cache(&h.ctx);
    let mut frame = h.ctx.run_ui(egui::RawInput { screen_rect: Some(screen), focused: true, ..Default::default() }, |ui| {
        h.app.logic(ui.ctx());
        h.app.ui(ui);
    });
    crate::ui_kit::test_textures_update(&mut textures, &frame.textures_delta);
    frame.textures_delta.clear();
    crate::ui_kit::test_raster(&h.ctx, frame.shapes, frame.pixels_per_point, screen, &textures)
        .save(std::path::Path::new(&dir).join(format!("{name}.png")))
        .unwrap();
}

#[cfg(all(test, not(target_arch = "wasm32")))]
#[test]
#[ignore = "requires a local RustFEM solver"]
fn voxel_studio_native_stress_map() {
    let mut h = crate::scenario::Harness::new();
    h.app.run("file.new", json!({"mode":"voxel","voxel_spacing":1})).unwrap();
    h.app.home.open = false;
    h.call("ui.resize", json!({"width":1280,"height":900}));
    h.app.run("solid.box", json!({"length":4,"width":4,"height":4,"body_name":"Block"})).unwrap();
    h.frames(3);
    h.app.start("voxel.compression");
    let d = h.app.dialog.as_mut().unwrap();
    d.inputs[0].items = vec![Sel::Body { name: "Block".into() }];
    let Kind::Structure(form) = &mut d.kind else { panic!() };
    form.material = ["1".into(), "0".into(), "0.1".into()];
    h.frames(3);
    assert!(h.app.voxel_stress.is_none());
    crate::dialogs::confirm(&mut h.app);
    h.settle();
    // The scenario harness waits for imports but not external solver jobs.
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(60);
    while h.app.applying.is_some() && std::time::Instant::now() < deadline {
        std::thread::sleep(std::time::Duration::from_millis(10));
        h.frames(1);
    }
    let report =
        h.app.voxel_stress.as_ref().unwrap_or_else(|| panic!("{:?} {:?}", h.app.status, h.app.dialog.as_ref().and_then(|d| d.error.as_ref())));
    assert_eq!(report.peaks.iter().flatten().flatten().count(), 25);
    assert!(report.peaks.iter().flatten().flatten().all(|v| (v - 1.).abs() < 1e-6));
    h.app.start("voxel.compression");
    h.frames(5);
    assert!(crate::scenario::rect_of("dialog:stress:map").is_some());
    capture_grid_dialog(&mut h, "stress-map");
}

#[cfg(test)]
#[test]
fn voxel_studio_draws_stroke_in_shared_dialog() {
    let mut h = crate::scenario::Harness::new();
    h.app.run("file.new", json!({"mode":"voxel","voxel_spacing":0.25})).unwrap();
    h.app.home.open = false;
    h.call("ui.resize", json!({"width":1280,"height":900}));
    h.app.run("solid.box", json!({"length":6,"width":6,"height":6,"body_name":"Core"})).unwrap();
    h.app.run("structure.texture", json!({"body":"Core","pattern":"Diamond","axis":"Auto","pitch":3,"thickness":0.5,"placement":"Engrave"})).unwrap();
    h.frames(3);
    for tool in ["voxel.compute", "voxel.print", "voxel.rustmech", "voxel.compression"] {
        assert!(crate::dialogs::Dialog::for_command(&h.app, tool).is_some(), "{tool}");
    }
    h.app.start("structure.tune");
    let d = h.app.dialog.as_mut().unwrap();
    d.inputs[0].items = vec![Sel::Body { name: "Core".into() }];
    let Kind::Structure(c) = &mut d.kind else { panic!() };
    c.pattern = patterns("tune").iter().position(|p| *p == "Paint mask").unwrap();
    assert!(!d.previews());
    // Let the dialog measure its new controls before targeting the chart centre.
    h.settle();
    h.step(&json!({"move":{"handle":"dialog:structure:pad"}})).unwrap();
    h.frames(10);
    let before = crate::scenario::rect_of("dialog:structure:pad").unwrap();
    h.step(&json!({"click":{"handle":"dialog:structure:pad"}})).unwrap();
    h.frames(2);
    let after = crate::scenario::rect_of("dialog:structure:pad").unwrap();
    capture_grid_dialog(&mut h, "voxel-studio-dialog");
    let d = h.app.dialog.as_ref().unwrap();
    let Kind::Structure(c) = &d.kind else { panic!() };
    let stroke = &commands(&h.app, c, &d.inputs).unwrap()[0].1["controls"];
    assert!(d.previews());
    assert_eq!(stroke.as_array().unwrap().len(), 2);
    for v in stroke.as_array().unwrap() {
        assert!((490..=510).contains(&v.as_u64().unwrap()), "{stroke} on {before:?} then {after:?}");
    }
}

#[cfg(test)]
#[test]
fn voxel_material_region_reopens_from_the_same_tree() {
    let mut h = crate::scenario::Harness::new();
    h.app.home.open = false;
    h.app.run("file.new", json!({"mode":"voxel","voxel_spacing":0.25})).unwrap();
    h.app.run("solid.box", json!({"body_name":"Core","length":6,"width":6,"height":6})).unwrap();
    h.app.run("structure.tpms", json!({"body":"Core","pattern":"Gyroid","density":30,"pitch":3,"thickness":0.5})).unwrap();
    h.app.run("structure.tune",json!({"body":"Core","pattern":"Material region","blend":"BCC","level":35,"pitch":3,"thickness":0.5,"start":20,"end":80,"controls":[4,3500]})).unwrap();
    assert!(h.app.session.model.results.iter().all(|r| r.error.is_none()));
    let last = &h.app.session.doc.features.last().unwrap().kind;
    let (Kind::Structure(form), picks, _) = for_feature(&h.app, last).unwrap() else { panic!() };
    let params = &commands(&h.app, &form, &picks).unwrap()[0].1;
    assert_eq!(params["controls"], json!([4, 3500]));
    assert_eq!(params["blend"], "BCC");
}

#[test]
fn voxel_material_generator_settings_reopen_from_tree() {
    let mut h = crate::scenario::Harness::new();
    h.app.home.open = false;
    h.call("ui.resize", json!({"width":1280,"height":900}));
    for (id, mut params) in [
        ("structure.tpms", json!({"pattern":"Gyroid","phase":"Negative","density":25,"density_end":40})),
        ("structure.truss", json!({"pattern":"BCC","section":"Sphere","wire_width":1.2,"density":25})),
        ("structure.porous", json!({"pattern":"Gaussian Random Field","controls":[42,60,30,150,12,32518]})),
        ("structure.network", json!({"pattern":"Woven","profile":"Box","level":9,"controls":[4],"rows":4,"columns":6})),
    ] {
        h.app.run("file.new", json!({"mode":"voxel","voxel_spacing":0.2})).unwrap();
        for key in ["domain_x", "domain_y", "domain_z"] {
            params[key] = json!(6);
        }
        params["pitch"] = json!(3);
        params["thickness"] = json!(0.6);
        h.app.run(id, params.clone()).unwrap_or_else(|e| panic!("{id}: {e:?}"));
        assert!(h.app.session.model.results.iter().all(|r| r.error.is_none()), "{id}");
        let (Kind::Structure(form), picks, _) = for_feature(&h.app, &h.app.session.doc.features[0].kind).unwrap() else { panic!() };
        assert_eq!(form.density_mode, 1);
        let saved = &commands(&h.app, &form, &picks).unwrap()[0].1;
        assert_eq!(saved["pattern"], params["pattern"]);
        assert_eq!(saved["controls"], params["controls"]);
        if id == "structure.tpms" {
            assert_eq!(saved["phase"], "Negative");
            assert_eq!(saved["density_end"], "40");
        }
        if id == "structure.truss" {
            assert_eq!(saved["section"], "Sphere");
        }
        if id == "structure.network" {
            assert_eq!(saved["level"], "9");
        }
        h.app.run("view.fit", json!({})).unwrap();
        h.frames(3);
        h.step(&json!({"shot":format!("voxel-material-{}",form.family)})).unwrap();
    }
    for (name, controls) in [
        ("Parametric surface", vec![2, 3, 2, 1, 48]),
        ("Implicit surface", vec![1, 1, 1, 1, 48]),
        ("Material region", vec![4, 2750]),
        ("Gradient axis", vec![1, 2025, 6755]),
        ("Helical gradient", vec![2, 2500, 4000, 3400]),
        ("Pole angles", vec![1030, 4500]),
        ("Pore solver", vec![42, 90, 30, 150]),
        ("Pore solver", vec![42, 90, 30, 150, 96, 32768, 1600, 800, 367, 649, 10000, 300]),
        ("Wrap angle", vec![4000, 2400, 1700, 0]),
        ("Density band", vec![10, 40, 150, 220, 90, 180]),
        ("Pitch lift", vec![5]),
    ] {
        let draft = studio::Draft::restore(name, &controls, "");
        let mut data = json!({});
        draft.commands(&h.app, name, &mut data).unwrap();
        assert_eq!(data["controls"], json!(controls));
    }
}

#[cfg(test)]
#[test]
fn voxel_studio_reopens_from_tree() {
    let mut h = crate::scenario::Harness::new();
    h.app.run("file.new", json!({"mode":"voxel","voxel_spacing":0.25})).unwrap();
    h.app.home.open = false;
    h.call("ui.resize", json!({"width":1280,"height":720}));
    h.app.run("solid.box", json!({"length":6,"width":6,"height":6,"body_name":"Core"})).unwrap();
    h.app.run("structure.texture", json!({"body":"Core","pattern":"Diamond","axis":"Auto","pitch":3,"thickness":0.5,"placement":"Engrave"})).unwrap();
    let controls = json!([123, 320, 800, 540]);
    h.app
        .run("structure.tune", json!({"body":"Core","pattern":"Paint mask","controls":controls,"level":15,"gradient":60,"pitch":4,"thickness":1}))
        .unwrap();
    h.settle();
    let (Kind::Structure(reopened), picks, _) = for_feature(&h.app, &h.app.session.doc.features[2].kind).unwrap() else { panic!() };
    let data = &commands(&h.app, &reopened, &picks).unwrap()[0].1;
    assert_eq!(data["controls"], controls);
    assert_eq!(data["level"], "15");
    assert_eq!(data["gradient"], "60");
}

#[cfg(test)]
#[test]
fn weave_volume_draws_selected_body_profile() {
    let mut h = crate::scenario::Harness::new();
    h.app.run("file.new", json!({"mode":"voxel"})).unwrap();
    h.app.home.open = false;
    h.app
        .run(
            "structure.network",
            json!({"domain_x":12,"domain_y":12,"domain_z":12,"pattern":"Grid",
        "body_name":"Core","columns":8,"rows":4,"pitch":4,"thickness":1,"profile":"Cylinder"}),
        )
        .unwrap();
    h.app.start("voxel.weave_report");
    let d = h.app.dialog.as_mut().unwrap();
    d.inputs[0].items = vec![Sel::Body { name: "Core".into() }];
    assert!(!d.previews());
    let until = std::time::Instant::now() + std::time::Duration::from_secs(10);
    while std::time::Instant::now() < until {
        h.frames(2);
        if crate::scenario::rect_of("dialog:weave:profile").is_some() {
            break;
        }
        std::thread::yield_now();
    }
    assert!(crate::scenario::rect_of("dialog:weave:profile").is_some());
    capture_grid_dialog(&mut h, "weave-volume");
}

#[cfg(test)]
#[test]
fn yarn_network_dialog_reopens_from_tree() {
    let mut h = crate::scenario::Harness::new();
    h.app.run("file.new", json!({"mode":"voxel"})).unwrap();
    h.app.home.open = false;
    h.call("ui.resize", json!({"width":1280,"height":720}));
    h.frames(3);
    h.step(&json!({"click":{"handle":"tab:WEAVEN"}})).unwrap();
    h.frames(2);
    h.step(&json!({"click":{"handle":"button:structure.network"}})).unwrap();
    h.frames(2);
    let d = h.app.dialog.as_ref().unwrap();
    let Kind::Structure(form) = &d.kind else { panic!() };
    let batch = commands(&h.app, form, &d.inputs).unwrap();
    assert_eq!(batch[0].1["columns"], 12);
    assert_eq!(batch[0].1["profile"], "Cylinder");
    assert!(form.lines_only());
    h.frames_after_preview(6);
    assert!(!h.app.preview.centrelines.is_empty(), "{:?}", h.app.preview.error);
    crate::dialogs::confirm(&mut h.app);
    h.frames(2);
    assert!(h.app.session.doc.features.is_empty());
    assert!(matches!(&h.app.dialog.as_ref().unwrap().kind, Kind::Structure(f) if !f.lines_only()));
    crate::dialogs::confirm(&mut h.app);
    h.settle();
    assert_eq!(
        h.app.session.doc.features.len(),
        1,
        "status {:?}, error {:?}, batch {:?}",
        h.app.status,
        h.app.dialog.as_ref().and_then(|d| d.error.as_ref()),
        batch
    );
    let (Kind::Structure(reopened), picks, _) = for_feature(&h.app, &h.app.session.doc.features[0].kind).unwrap() else { panic!() };
    assert_eq!(commands(&h.app, &reopened, &picks).unwrap()[0].1["rows"], 6);
    h.app.run("view.fit", json!({})).unwrap();
    h.frames(3);
    h.step(&json!({"shot":"weave"})).unwrap();
    let controls = json!([3, 4, 5, 1, 2, 3]);
    h.app.run("structure.tune", json!({"body":"Core","pattern":"FFD node","controls":controls,"offset_u":0.2,"pitch":4,"thickness":1})).unwrap();
    let (Kind::Structure(reopened), picks, _) = for_feature(&h.app, &h.app.session.doc.features[1].kind).unwrap() else { panic!() };
    assert_eq!(commands(&h.app, &reopened, &picks).unwrap()[0].1["controls"], controls);
    for (pattern, controls) in [("Tip ratios", json!([80, 120])), ("Thickness curve", json!([2, 1, 0, 100, 5000, 50, 10000, 100]))] {
        h.app.run("structure.tune", json!({"body":"Core","pattern":pattern,"controls":controls,"pitch":4,"thickness":1})).unwrap();
        let kind = &h.app.session.doc.features.last().unwrap().kind;
        let (Kind::Structure(edit), picks, _) = for_feature(&h.app, kind).unwrap() else { panic!() };
        assert_eq!(commands(&h.app, &edit, &picks).unwrap()[0].1["controls"], controls);
    }
}
