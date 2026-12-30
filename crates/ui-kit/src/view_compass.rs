//! The view cube has six signed faces drawn as the camera's view axes
//! pose them, with clickable edges and corners, Home and optional Turn Around chips, and a drag anywhere on it to orbit. It takes plain inputs
//! ([`Compass`], [`ViewAxes`]) and returns the [`ViewAction`] chosen, and [`orbit`] returns a drag's
//! [`OrbitStep`]; the app turns the camera.
//! Each visible face, edge and corner and each edge-on neighbour publishes its handle (`axis_view:<axis>`, with the
//! axes of an edge or corner joined by commas: `axis_view:x,-y,z`) to the widget registry while it is drawn.
use crate::BackingTooltipExt as _;
use egui::{Pos2, Rect, Sense, Stroke, pos2, vec2};
use solidcraft_theme::Tokens;

/// Leave room above the cube for the two camera controls.
const HALF: f32 = 24.0;
const LIFT_CLEARANCE: f32 = 7.0;
const EDGE_ON: f64 = 1e-6;
const RADIUS: f32 = 49.5;
/// The part of a face, from its centre, that picks the face. The rest picks its edges and corners.
const FACE_PART: f32 = 0.6;
/// The outermost part of a square-on face, where an edge-on neighbour's shortcut wins over the edge.
const RIM: f32 = 0.95;

/// The six signed world axes, by name.
pub const AXES: [(&str, [f64; 3]); 6] = [
    ("x", [1.0, 0.0, 0.0]),
    ("-x", [-1.0, 0.0, 0.0]),
    ("y", [0.0, 1.0, 0.0]),
    ("-y", [0.0, -1.0, 0.0]),
    ("z", [0.0, 0.0, 1.0]),
    ("-z", [0.0, 0.0, -1.0]),
];

/// The camera's view axes in world space.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ViewAxes {
    pub right: [f64; 3],
    pub up: [f64; 3],
    /// Toward the viewer.
    pub back: [f64; 3],
}

impl ViewAxes {
    /// World direction `d` as the camera poses it: its parts along the screen's right and down,
    /// and its depth toward the viewer.
    pub fn pose(&self, d: [f64; 3]) -> ([f64; 2], f64) {
        ([dot(d, self.right), -dot(d, self.up)], dot(d, self.back))
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// One cube face: its signed name, world normal, projected centre
/// and depth along the camera's back.
pub type Tip = (&'static str, [f64; 3], Pos2, f64);

/// What the user chose on the compass.
#[derive(Clone, Debug, PartialEq)]
pub enum ViewAction {
    /// Look at a face, an edge or a corner (`direction`: the unit vector toward it).
    Snap { axis: String, direction: [f64; 3] },
    /// The Home chip was clicked.
    Home,
    /// Turn the view half a turn about its screen's vertical axis.
    TurnAround,
    /// Rotate the image a quarter turn about the viewing direction.
    Roll { clockwise: bool },
}

/// One frame's step of a drag on a view navigator: `(dx, dy)` screen points (`snap`: Shift was
/// held).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct OrbitStep {
    pub dx: f64,
    pub dy: f64,
    pub snap: bool,
}

/// One frame of the compass.
#[derive(Clone, Debug)]
pub struct Compass {
    /// The area it may paint in.
    pub clip: Rect,
    pub centre: Pos2,
    pub axes: ViewAxes,
    /// The pointer, when it may act on the compass (the app leaves out a pointer over a floating
    /// window or with the view disabled).
    pub hover: Option<Pos2>,
    /// A drag on it is turning the view (no tip lights while it does).
    pub orbiting: bool,
    /// The tip's hover text mentions holding Shift to snap.
    pub snap_hint: bool,
    pub home_label: String,
    /// Show a Turn Around chip when the host supplies its translated hover text.
    pub turn_around_label: Option<String>,
}

/// Offset of a face from the cube centre, for a direction posed on screen as `[right, down]`
/// ([`ViewAxes::pose`]); a figure of the compass scales it.
pub fn tip_offset([x, y]: [f64; 2]) -> egui::Vec2 {
    vec2(x as f32, y as f32) * HALF
}

/// The six signed axes as `axes` poses them around `c`, back to front so overlapping tips have
/// one owner.
pub fn tips(axes: &ViewAxes, c: Pos2) -> Vec<Tip> {
    let mut tips: Vec<Tip> = AXES
        .into_iter()
        .map(|(name, d)| {
            let (screen, depth) = axes.pose(d);
            (name, d, c + vec2(0.0, LIFT_CLEARANCE) + tip_offset(screen), depth)
        })
        .collect();
    tips.sort_by(|a, b| a.3.total_cmp(&b.3));
    tips
}

/// The two other positive axes span the projected face. Paint and picking
/// share these vectors so a rotated edge stays on the click boundary.
fn spans(tips: &[Tip], face: &Tip) -> Option<[egui::Vec2; 2]> {
    side_axes(tips, face).map(|sides| sides.map(|(_, span)| span))
}

/// The two positive axes beside a face: world direction and projected span.
fn side_axes(tips: &[Tip], face: &Tip) -> Option<[([f64; 3], egui::Vec2); 2]> {
    let opposite = tips.iter().find(|t| dot(t.1, face.1) < -0.5)?;
    let centre = face.2.lerp(opposite.2, 0.5);
    let mut others = tips.iter().filter(|t| !t.0.starts_with('-') && dot(face.1, t.1) == 0.0);
    let mut side = || others.next().map(|t| (t.1, t.2 - centre));
    Some([side()?, side()?])
}

/// Where `p` lies on a face, as parts of its two spans (±1 at its edges).
fn face_point(spans: [egui::Vec2; 2], face: &Tip, p: Pos2) -> Option<[f32; 2]> {
    let cross = |a: egui::Vec2, b: egui::Vec2| a.x * b.y - a.y * b.x;
    let [u, v] = spans;
    let q = p - face.2;
    let area = cross(u, v);
    (area != 0.0).then(|| [cross(q, v) / area, cross(u, q) / area])
}

/// A face, edge or corner of the cube, by the signed axes it lies on: one, two or three nonzero
/// parts, each 1 or -1.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Part([f64; 3]);

impl Part {
    fn name(self) -> String {
        let on: Vec<&str> = AXES.iter().filter(|(_, d)| dot(self.0, *d) > 0.0).map(|(name, _)| *name).collect();
        on.join(",")
    }

    fn direction(self) -> [f64; 3] {
        let length = dot(self.0, self.0).sqrt();
        self.0.map(|c| c / length)
    }

    fn is_face(self) -> bool {
        dot(self.0, self.0) == 1.0
    }

    /// The area this part takes on a visible `face`, as the least and greatest part of each span.
    fn cell(self, face: &Tip, sides: [([f64; 3], egui::Vec2); 2]) -> Option<[(f32, f32); 2]> {
        (dot(self.0, face.1) > 0.0).then(|| {
            sides.map(|(axis, _)| match dot(self.0, axis) {
                d if d > 0.0 => (FACE_PART, 1.0),
                d if d < 0.0 => (-1.0, -FACE_PART),
                _ => (-FACE_PART, FACE_PART),
            })
        })
    }
}

/// The face, edge or corner under `p`.
fn part_at(tips: &[Tip], p: Pos2) -> Option<Part> {
    let shortcut = hit(tips, p).and_then(|i| tips.get(i))?;
    let on_face = |face: &Tip| {
        let sides = side_axes(tips, face)?;
        let at = face_point(sides.map(|(_, span)| span), face, p)?;
        at.iter().all(|c| c.abs() <= 1.0).then_some((sides, at))
    };
    let found = tips.iter().rev().filter(|t| t.3 > EDGE_ON).find_map(|face| on_face(face).map(|(sides, at)| (face, sides, at)));
    let Some((face, sides, at)) = found else { return Some(Part(shortcut.1)) };
    if shortcut.3 <= EDGE_ON && at.iter().any(|c| c.abs() > RIM) {
        return Some(Part(shortcut.1));
    }
    let mut part = face.1;
    for ((axis, _), c) in sides.into_iter().zip(at) {
        if c.abs() > FACE_PART {
            for (sum, d) in part.iter_mut().zip(axis) {
                *sum += d * f64::from(c.signum());
            }
        }
    }
    Some(Part(part))
}

/// The visible edges and corners, each with the middle of its area on the face nearest the viewer.
fn visible_edges_and_corners(tips: &[Tip]) -> Vec<(Part, Pos2)> {
    let signs = [-1.0, 0.0, 1.0];
    let parts = signs.into_iter().flat_map(|x| signs.into_iter().flat_map(move |y| signs.into_iter().map(move |z| Part([x, y, z]))));
    parts
        .filter(|part| dot(part.0, part.0) > 1.0)
        .filter_map(|part| {
            tips.iter().rev().filter(|t| t.3 > EDGE_ON).find_map(|face| {
                let sides = side_axes(tips, face)?;
                let [a, b] = part.cell(face, sides)?.map(|(from, to)| (from + to) / 2.0);
                Some((part, face.2 + sides[0].1 * a + sides[1].1 * b))
            })
        })
        .collect()
}

/// A square-on view leaves four neighbours edge-on. Their edge centres
/// remain shortcuts to adjacent views without covering the face label.
pub fn hit(tips: &[Tip], p: Pos2) -> Option<usize> {
    if let Some(i) = tips.iter().position(|t| t.3.abs() <= EDGE_ON && t.2.distance(p) <= 7.0) {
        return Some(i);
    }
    tips.iter().rposition(|face| {
        face.3 > EDGE_ON && spans(tips, face).and_then(|spans| face_point(spans, face, p)).is_some_and(|at| at.iter().all(|c| c.abs() <= 1.0))
    })
}

pub(crate) fn paint_cube(painter: &egui::Painter, tips: &[Tip], scale: f32) {
    paint_cube_lit(painter, tips, None, scale);
}

fn paint_cube_lit(painter: &egui::Painter, tips: &[Tip], hovered: Option<Part>, scale: f32) {
    let t = Tokens::get();
    let edge = t.border.lerp_to_gamma(t.text, 0.45);
    for face in tips {
        let (name, d, at, depth) = *face;
        if depth <= EDGE_ON {
            continue;
        }
        let Some(sides) = side_axes(tips, face) else { continue };
        let [u, v] = sides.map(|(_, span)| span);
        let shade = if d[2] != 0.0 {
            0.08
        } else if d[0] != 0.0 {
            0.24
        } else {
            0.16
        };
        let active = hovered == Some(Part(d));
        let fill = t.panel.lerp_to_gamma(t.accent, if active { 0.42 } else { shade });
        let corners = vec![at - u - v, at + u - v, at + u + v, at - u + v];
        painter.add(egui::Shape::convex_polygon(corners, fill, Stroke::new(1.25 * scale, edge)));
        // An edge or corner lights on every visible face it touches.
        if let Some([(a0, a1), (b0, b1)]) = hovered.filter(|part| !part.is_face()).and_then(|part| part.cell(face, sides)) {
            let corners = [(a0, b0), (a1, b0), (a1, b1), (a0, b1)].map(|(a, b)| at + u * a + v * b);
            painter.add(egui::Shape::convex_polygon(corners.to_vec(), t.panel.lerp_to_gamma(t.accent, 0.7), Stroke::NONE));
        }
        // Draw the same boundaries used for face, edge and corner picking.
        let stroke = Stroke::new(scale, t.border.lerp_to_gamma(t.text, 0.5));
        for (across, along) in [(u, v), (v, u)] {
            for sign in [-1.0, 1.0] {
                let mid = at + across * (sign * FACE_PART);
                painter.line_segment([mid - along, mid + along], stroke);
            }
        }
        // Keep letters upright, shrinking them as the face turns away.
        let size = (depth as f32 * 30.0).min(15.0);
        if size >= 8.0 {
            painter.text(at, egui::Align2::CENTER_CENTER, name.to_ascii_uppercase(), egui::FontId::proportional(size * scale), t.text);
        }
    }
    if let Some(face) = hovered.and_then(|part| tips.iter().find(|t| part == Part(t.1))).filter(|t| t.3.abs() <= EDGE_ON)
        && let Some([u, v]) = spans(tips, face)
    {
        let tangent = if u.length_sq() > v.length_sq() { u } else { v };
        painter.line_segment([face.2 - tangent, face.2 + tangent], Stroke::new(3.0 * scale, t.accent));
    }
}

/// Draw the compass; a face, edge, corner or Home clicked this frame (a drag on it is [`orbit`]'s).
pub fn show(ui: &mut egui::Ui, compass: &Compass) -> Option<ViewAction> {
    show_with_roll(ui, compass, false)
}

// A projected corner can reach 24√3 points from the centre. Keep the entire
// clickable ribbon outside that radius, including at the arrowhead.
fn roll_point(c: Pos2, side: f32, degrees: f32) -> Pos2 {
    let (sin, cos) = degrees.to_radians().sin_cos();
    c + vec2(side * 51.0 * cos, LIFT_CLEARANCE + 51.0 * sin)
}

pub fn roll_targets(c: Pos2, side: f32) -> [Rect; 15] {
    std::array::from_fn(|i| Rect::from_center_size(roll_point(c, side, -34.0 + 6.0 * i as f32), vec2(13.0, 13.0)))
}

/// Respect the navigator preference for inverted curved arrows.
pub fn show_with_roll(ui: &mut egui::Ui, compass: &Compass, invert_roll: bool) -> Option<ViewAction> {
    let t = Tokens::get();
    let c = compass.centre;
    let tips = tips(&compass.axes, c);
    let hover = compass.hover;
    let hovered = if compass.orbiting { None } else { hover.and_then(|p| part_at(&tips, p)) };
    let painter = ui.painter_at(compass.clip);
    let mut action = None;
    let in_circle = hover.is_some_and(|p| p.distance(c) <= RADIUS);
    paint_cube_lit(&painter, &tips, hovered, 1.0);
    for (name, _, at, depth) in &tips {
        if *depth >= -EDGE_ON {
            solidcraft_ui_registry::publish_handle(&format!("axis_view:{name}"), *at);
        }
    }
    for (part, at) in visible_edges_and_corners(&tips) {
        solidcraft_ui_registry::publish_handle(&format!("axis_view:{}", part.name()), at);
    }
    solidcraft_ui_registry::publish_count("axis_view_highlights", f64::from(u8::from(hovered.is_some())));
    if let Some(part) = hovered {
        let name = part.name();
        solidcraft_ui_registry::publish_handle(&format!("axis_view_hover:{name}"), hover.unwrap_or(c));
        ui.interact(Rect::from_center_size(hover.unwrap_or(c), vec2(2.0, 2.0)), ui.scope_id().with("axis_view_tip"), Sense::hover())
            .backing_on_hover_text(solidcraft_ui_text::format(
                if compass.snap_hint { "ui.view_compass_tip_snap" } else { "ui.view_compass_tip" },
                &[("axis", &name.to_uppercase().replace(',', ", "))],
            ));
        ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
        if ui.input(|i| i.pointer.primary_clicked()) {
            action = Some(ViewAction::Snap { axis: name, direction: part.direction() });
        }
    }
    let may_hover = hover.is_some() && !compass.orbiting;
    let home = Rect::from_center_size(pos2(c.x - 37.0, c.y - 37.0), vec2(18.0, 18.0));
    solidcraft_ui_registry::publish_target("axis_view:home", home);
    let hr = ui.interact(home, ui.scope_id().with("axis_view_home"), Sense::click());
    let home_hovered = may_hover && hr.hovered();
    // The home button sits in its own small round chip.
    painter.circle(home.center(), 12.0, t.overlay.gamma_multiply(if home_hovered { 0.9 } else { 0.5 }), Stroke::new(1.0, t.border));
    crate::icons::paint_icon(&painter, home, "home", f32::from(t.icon.a()) / 255.0);
    // Cursors: a grabbing hand while orbiting, an open hand over the circle, a pointer on the home
    // chip (the axis ends keep their pointing hand).
    if home_hovered {
        ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
    } else if compass.orbiting {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
    } else if in_circle && hovered.is_none() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
    }
    let hr = if may_hover { hr.backing_on_hover_text(&compass.home_label) } else { hr };
    if hr.clicked() {
        action = Some(ViewAction::Home);
    }
    for side in [-1.0_f32, 1.0] {
        let clockwise = (side > 0.0) != invert_roll;
        let id = if clockwise { "axis_view:clockwise" } else { "axis_view:counterclockwise" };
        let targets = roll_targets(c, side);
        solidcraft_ui_registry::publish_target(id, targets[6]);
        // Follow the curve instead of blocking clicks inside its bounding box.
        let button = |i: usize| ui.interact(targets[i], ui.scope_id().with((id, i)), Sense::click());
        let response = (1..targets.len()).fold(button(0), |r, i| r | button(i));
        let hot = may_hover && response.hovered();
        let ink = if hot { t.accent } else { t.border.lerp_to_gamma(t.text, 0.55) };
        let arc = (0..=40).map(|i| roll_point(c, side, -34.0 + 2.0 * i as f32));
        painter.add(egui::Shape::line(arc.collect(), Stroke::new(if hot { 3.0 } else { 2.2 }, ink)));
        let base = roll_point(c, side, 45.0);
        let wing = vec2(side, 1.0) * 3.8;
        let tip = base + vec2(-side, 1.0) * 6.5;
        painter.add(egui::Shape::convex_polygon(vec![base - wing, tip, base + wing], ink, Stroke::NONE));
        if hot {
            ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
        }
        let label = if clockwise { "Rotate view clockwise 90°" } else { "Rotate view counterclockwise 90°" };
        if may_hover && response.backing_on_hover_text(label).clicked() {
            action = Some(ViewAction::Roll { clockwise });
        }
    }
    if let Some(label) = &compass.turn_around_label {
        let turn = Rect::from_center_size(pos2(c.x + 37.0, c.y - 37.0), vec2(18.0, 18.0));
        solidcraft_ui_registry::publish_target("axis_view:turn_around", turn);
        let may_act = hover.is_some() && !compass.orbiting;
        // Register the click target before movement and press can arrive together next frame.
        let response = ui.interact(turn, ui.scope_id().with("axis_view_turn_around"), Sense::click());
        let hovered = may_act && response.hovered();
        painter.circle(turn.center(), 12.0, t.overlay.gamma_multiply(if hovered { 0.9 } else { 0.5 }), Stroke::new(1.0, t.border));
        crate::icons::paint_icon(&painter, turn, "turn_around", f32::from(t.icon.a()) / 255.0);
        if hovered {
            ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
        }
        if may_act && response.backing_on_hover_text(label).clicked() {
            action = Some(ViewAction::TurnAround);
        }
    }
    action
}

/// Where a drag on a view navigator stands between frames: the pointer at the last step, and
/// where the cursor was warped back to (if it hit the screen's edge).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Drag {
    pub at: Option<Pos2>,
    pub warp: Option<Pos2>,
}

/// One frame of a drag on a view navigator: whether it started or ended, whether it is turning
/// the view, and this frame's step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Orbit {
    /// A press landed on the navigator and holds it.
    pub grabbed: bool,
    /// The button was let go of a held navigator.
    pub released: bool,
    /// The drag is turning the view.
    pub orbiting: bool,
    pub step: Option<OrbitStep>,
}

/// Track a drag on a view navigator. A press may start one (`may_start`: the pointer is over the
/// view and free to act) where `starts_at` says the navigator is; once the drag is decided each
/// frame's motion is an [`OrbitStep`]. The custom body uses it.
pub fn orbit(ui: &egui::Ui, drag: &mut Drag, may_start: bool, starts_at: impl Fn(Pos2) -> bool) -> Orbit {
    let mut out = Orbit::default();
    let (pressed, down, decided, origin, pos, shift) = ui.input(|i| {
        let p = &i.pointer;
        (p.primary_pressed(), p.primary_down(), p.is_decidedly_dragging(), p.press_origin(), p.interact_pos(), i.modifiers.shift)
    });
    if pressed && may_start {
        drag.at = origin.filter(|p| starts_at(*p));
        drag.warp = None;
        out.grabbed = drag.at.is_some();
    }
    if !down && drag.at.take().is_some() {
        drag.warp = None;
        out.released = true;
    }
    let Some(last) = drag.at.filter(|_| decided) else { return out };
    out.orbiting = true;
    ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
    if let Some(p) = pos {
        // While a warp is pending the pointer may still sit at the edge it hit (the OS has not
        // echoed the warp, or cannot), have landed at the centre (the echo), or have moved past
        // it (the echo plus a fast flick): measure each step from whichever reference the
        // pointer is nearer to, so the view never jumps by the warp distance and a platform
        // that ignores warps keeps orbiting from the real pointer instead of freezing.
        let from = match drag.warp {
            Some(w) if p.distance(w) <= p.distance(last) => {
                drag.warp = None;
                w
            }
            _ => last,
        };
        out.step = Some(OrbitStep { dx: f64::from(p.x - from.x), dy: f64::from(p.y - from.y), snap: shift });
        drag.at = Some(p);
        // The OS stops feeding movement once the cursor is pinned at the screen edge, so an
        // orbit toward that edge would stall: warp the cursor back to the window centre and
        // measure the next steps from there, keeping the orbit tracking while the button is held (#9943).
        let screen = ui.ctx().viewport_rect();
        let edge = 6.0;
        if drag.warp.is_none()
            && (p.x <= screen.min.x + edge || p.x >= screen.max.x - edge || p.y <= screen.min.y + edge || p.y >= screen.max.y - edge)
        {
            let home = screen.center();
            drag.warp = Some(home);
            ui.ctx().send_viewport_cmd(egui::ViewportCommand::CursorPosition(home));
        }
        ui.ctx().request_repaint();
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use egui::{Event, RawInput};

    /// Looking at the front: X to the right, Z up, -Y toward the viewer.
    const FRONT: ViewAxes = ViewAxes { right: [1.0, 0.0, 0.0], up: [0.0, 0.0, 1.0], back: [0.0, -1.0, 0.0] };

    #[test]
    fn opposite_octants_show_and_pick_all_six_cube_faces() {
        let ctx = crate::test_support::context();
        let screen = Rect::from_min_size(Pos2::ZERO, vec2(240.0, 120.0));
        let output = crate::test_support::raw_frame(&ctx, RawInput { screen_rect: Some(screen), ..Default::default() }, |ui| {
            let a = 1.0 / 2.0_f64.sqrt();
            let b = 1.0 / 6.0_f64.sqrt();
            let d = 1.0 / 3.0_f64.sqrt();
            for (x, sign) in [(60.0, 1.0), (180.0, -1.0)] {
                let axes = ViewAxes { right: [a * sign, a * sign, 0.0], up: [-b, b, 2.0 * b], back: [d * sign, -d * sign, d * sign] };
                let centre = pos2(x, 56.0);
                let faces = tips(&axes, centre);
                for (i, face) in faces.iter().enumerate().filter(|(_, face)| face.3 > 0.0) {
                    assert_eq!(hit(&faces, face.2), Some(i));
                }
                // Two cubes in one ui: each needs its own widget ids.
                ui.push_id(x as i32, |ui| {
                    show(
                        ui,
                        &Compass {
                            clip: screen,
                            centre,
                            axes,
                            hover: None,
                            orbiting: false,
                            snap_hint: true,
                            home_label: "Home".into(),
                            turn_around_label: Some("Turn around".into()),
                        },
                    );
                });
            }
        });
        let mut labels: Vec<_> = output
            .shapes
            .iter()
            .filter_map(|s| match &s.shape {
                egui::Shape::Text(text) => Some(text.galley.text()),
                _ => None,
            })
            .collect();
        labels.sort_unstable();
        assert_eq!(labels, ["-X", "-Y", "-Z", "X", "Y", "Z"]);
    }

    fn run(ctx: &egui::Context, events: Vec<Event>, hover: Option<Pos2>, drag: &mut Drag) -> (Option<ViewAction>, Orbit) {
        run_with_button(ctx, events, hover, drag, true)
    }

    fn run_with_button(ctx: &egui::Context, events: Vec<Event>, hover: Option<Pos2>, drag: &mut Drag, shown: bool) -> (Option<ViewAction>, Orbit) {
        let mut out = (None, Orbit::default());
        crate::test_support::raw_frame(
            ctx,
            RawInput { screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(400.0, 400.0))), events, focused: true, ..Default::default() },
            |ui| {
                let orbit = super::orbit(ui, drag, true, |p| p.distance(pos2(200.0, 200.0)) <= RADIUS);
                let compass = Compass {
                    clip: ui.max_rect(),
                    centre: pos2(200.0, 200.0),
                    axes: FRONT,
                    hover,
                    orbiting: orbit.orbiting,
                    snap_hint: true,
                    home_label: "Home".into(),
                    turn_around_label: shown.then(|| "Turn around".into()),
                };
                out = (show(ui, &compass), orbit);
            },
        );
        out
    }

    fn click(ctx: &egui::Context, at: Pos2) -> Option<ViewAction> {
        let mut drag = Drag::default();
        run(ctx, vec![Event::PointerMoved(at)], Some(at), &mut drag);
        let pressed = run(ctx, crate::test_support::pointer(at, true), Some(at), &mut drag).0;
        pressed.or(run(ctx, crate::test_support::pointer(at, false), Some(at), &mut drag).0)
    }

    #[test]
    fn a_click_on_a_tip_or_home_returns_its_view_from_plain_axes() {
        let ctx = crate::test_support::context();
        let tips = tips(&FRONT, pos2(200.0, 200.0));
        let x = tips.iter().find(|t| t.0 == "x").map(|t| t.2).unwrap();
        assert_eq!(x, pos2(224.0, 207.0), "X points right");
        assert_eq!(click(&ctx, x), Some(ViewAction::Snap { axis: "x".into(), direction: [1.0, 0.0, 0.0] }));
        let z = tips.iter().find(|t| t.0 == "z").map(|t| t.2).unwrap();
        assert_eq!(click(&ctx, z), Some(ViewAction::Snap { axis: "z".into(), direction: [0.0, 0.0, 1.0] }));
        assert_eq!(click(&ctx, pos2(147.0, 207.0)), Some(ViewAction::Roll { clockwise: false }));
        assert_eq!(click(&ctx, pos2(253.0, 207.0)), Some(ViewAction::Roll { clockwise: true }));
        assert_eq!(click(&ctx, pos2(158.0, 179.0)), Some(ViewAction::Roll { clockwise: false }));
        assert_eq!(click(&ctx, pos2(230.0, 249.0)), Some(ViewAction::Roll { clockwise: true }));
        assert_eq!(click(&ctx, pos2(163.0, 163.0)), Some(ViewAction::Home));
        assert_eq!(click(&ctx, pos2(237.0, 163.0)), Some(ViewAction::TurnAround));
        assert_eq!(click(&ctx, pos2(20.0, 20.0)), None, "outside the compass");
    }

    /// Seen square-on, a face's border picks its edges and corners; past the border the edge-on
    /// neighbour's shortcut stays.
    #[test]
    fn a_click_near_a_faces_border_returns_its_edge_or_corner() {
        let ctx = crate::test_support::context();
        let (half, third) = (1.0 / 2.0_f64.sqrt(), 1.0 / 3.0_f64.sqrt());
        // The front face is centred on (200, 207) and reaches 24 each way.
        for (at, axis, direction) in [
            (pos2(200.0, 207.0), "-y", [0.0, -1.0, 0.0]),
            (pos2(219.0, 207.0), "x,-y", [half, -half, 0.0]),
            (pos2(200.0, 188.0), "-y,z", [0.0, -half, half]),
            (pos2(219.0, 188.0), "x,-y,z", [third, -third, third]),
            (pos2(181.0, 226.0), "-x,-y,-z", [-third, -third, -third]),
            (pos2(227.0, 207.0), "x", [1.0, 0.0, 0.0]),
        ] {
            assert_eq!(click(&ctx, at), Some(ViewAction::Snap { axis: axis.into(), direction }), "{at:?}");
        }
    }

    /// From an octant the three visible faces share nine edges and seven corners; each one's
    /// handle picks it.
    #[test]
    fn every_visible_edge_and_corner_picks_itself() {
        let (a, b, d) = (1.0 / 2.0_f64.sqrt(), 1.0 / 6.0_f64.sqrt(), 1.0 / 3.0_f64.sqrt());
        let axes = ViewAxes { right: [a, a, 0.0], up: [-b, b, 2.0 * b], back: [d, -d, d] };
        let tips = tips(&axes, pos2(60.0, 56.0));
        let parts = visible_edges_and_corners(&tips);
        let corners = parts.iter().filter(|(part, _)| dot(part.0, part.0) == 3.0).count();
        assert_eq!((parts.len() - corners, corners), (9, 7));
        for (part, at) in parts {
            assert_eq!(part_at(&tips, at), Some(part), "{}", part.name());
        }
    }

    #[test]
    fn turn_around_is_inactive_when_hidden_or_covered() {
        for (shown, hover) in [(false, Some(pos2(237.0, 163.0))), (true, None)] {
            let ctx = crate::test_support::context();
            let mut drag = Drag::default();
            let at = pos2(237.0, 163.0);
            run_with_button(&ctx, vec![Event::PointerMoved(at)], hover, &mut drag, shown);
            for pressed in [true, false] {
                assert_eq!(run_with_button(&ctx, crate::test_support::pointer(at, pressed), hover, &mut drag, shown).0, None);
            }
        }
    }

    #[test]
    fn home_clicks_without_pointer_hover_while_keeping_hover_styling_quiet() {
        let ctx = crate::test_support::context();
        let at = pos2(163.0, 163.0);
        let draw = |events, hover| {
            let mut action = None;
            let output = crate::test_support::raw_frame(
                &ctx,
                RawInput { screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(400.0, 400.0))), events, focused: true, ..Default::default() },
                |ui| {
                    let compass = Compass {
                        clip: ui.max_rect(),
                        centre: pos2(200.0, 200.0),
                        axes: FRONT,
                        hover,
                        orbiting: false,
                        snap_hint: true,
                        home_label: "Home".into(),
                        turn_around_label: None,
                    };
                    action = show(ui, &compass);
                },
            );
            (action, output)
        };

        let (_, hover_out) = draw(vec![Event::PointerMoved(at)], None);
        assert_ne!(hover_out.platform_output.cursor_icon, egui::CursorIcon::PointingHand);

        let _ = draw(crate::test_support::pointer(at, true), Some(at));
        let mut release = crate::test_support::pointer(at, false);
        release.push(Event::PointerGone);
        let (action, _) = draw(release, None);
        assert_eq!(action, Some(ViewAction::Home));
    }

    #[test]
    fn a_drag_on_the_compass_returns_orbit_steps_and_ends_on_release() {
        let ctx = crate::test_support::context();
        let mut drag = Drag::default();
        let start = pos2(180.0, 215.0);
        run(&ctx, vec![Event::PointerMoved(start)], Some(start), &mut drag);
        let (_, pressed) = run(&ctx, crate::test_support::pointer(start, true), Some(start), &mut drag);
        assert!(pressed.grabbed && pressed.step.is_none());
        let mut steps = Vec::new();
        for x in [190.0, 200.0, 230.0] {
            let at = pos2(x, 205.0);
            let (snap, orbit) = run(&ctx, vec![Event::PointerMoved(at)], Some(at), &mut drag);
            assert_eq!(snap, None, "dragging over a tip does not snap");
            steps.extend(orbit.step);
        }
        let travel = steps.iter().fold((0.0, 0.0, false), |(x, y, held), s| (x + s.dx, y + s.dy, held || s.snap));
        assert!(!steps.is_empty());
        assert_eq!(travel, (50.0, -10.0, false), "the steps add up to the pointer's travel once the drag is decided");
        let end = pos2(230.0, 205.0);
        let (_, released) = run(&ctx, crate::test_support::pointer(end, false), Some(end), &mut drag);
        assert!(released.released && drag.at.is_none());
    }
}
