//! The grid button in the 3D view's bottom right corner: an icon that shows or hides the grid
//! (`view.grid`). The frame-rate readout, when shown, keeps the corner and the button stands
//! above it; the running operations and the quick measurement stand left of the button, and the
//! notices clear it.
use egui::{Rect, StrokeKind, pos2, vec2};
use serde_json::json;
use solidcraft_theme::Tokens;

use crate::SolveApp;

/// Where the button is, or `None` in the pages that have no grid button. Pointer input over it
/// belongs to it, never to the model underneath.
pub(crate) fn rect(app: &SolveApp) -> Option<Rect> {
    if app.home.open || crate::render_workspace::active(app) || crate::drawing_workspace::active(app) {
        return None;
    }
    app.viewport.grid_button
}

/// Settles the button's place for this frame in the bottom right corner of `view`, clear of the
/// panels, the navigation bar and the axis view, above the frame-rate readout painted this frame.
/// Nothing when there is no room for it.
pub(crate) fn place(app: &mut SolveApp, view: Rect) {
    app.viewport.grid_button = None;
    if !view.is_finite() || !view.is_positive() {
        return;
    }
    let t = Tokens::get();
    let mut taken = crate::shell::covered_rects(app);
    if let Some(layout) = &app.viewport.layout {
        taken.extend([layout.navigation, layout.axis_view]);
    }
    let size = vec2(t.control_height, t.control_height);
    let bottom = app.frame_rate.top.filter(|top| top.is_finite()).map_or(view.bottom(), |top| top.min(view.bottom()));
    let mut r = Rect::from_min_size(pos2(view.right(), bottom) - size - vec2(t.space_8, t.space_8), size);
    // Each step clears one rectangle: a tall one by moving left of it, a short one by moving above.
    for _ in 0..=2 * taken.len() {
        let Some(o) = taken.iter().find(|o| o.is_positive() && o.expand(t.space_4).intersects(r)) else { break };
        r = if o.height() > view.height() * 0.5 {
            r.translate(vec2(o.left() - t.space_8 - r.right(), 0.0))
        } else {
            r.translate(vec2(0.0, o.top() - t.space_8 - r.bottom()))
        };
    }
    app.viewport.grid_button = view.contains_rect(r).then_some(r);
}

/// `view` without the strip at its right that the button stands in, for the readouts beside it:
/// they keep their distance from the view's bottom.
pub(crate) fn beside(app: &SolveApp, mut view: Rect) -> Rect {
    if let Some(r) = rect(app) {
        view.max.x = view.max.x.min(r.left()).max(view.left());
    }
    view
}

/// Draws the button where [`place`] put it; a click shows or hides the grid.
pub(crate) fn show(app: &mut SolveApp, ui: &mut egui::Ui) {
    let Some(r) = rect(app) else { return };
    let t = Tokens::get();
    let on = app.grid_shown();
    ui.painter().rect(r, t.control_radius, t.overlay, t.control_border_stroke(if on { t.accent } else { t.border }), StrokeKind::Inside);
    crate::scenario::publish_target("view:grid", r);
    let label = tr!(app, "navbar.description.grid").to_owned();
    if crate::ui_kit::icon_button_colored(ui, r, "grid", &label, on.then_some(t.accent)).clicked()
        && let Err(error) = app.run("view.grid", json!({ "on": !on }))
    {
        app.set_status(error, true);
    }
}
