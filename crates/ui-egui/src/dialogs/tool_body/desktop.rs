//! The native host for semantic tool definitions.

use super::{FieldsSink, PickLayout, Picks, ToolBody};
use crate::dialogs::{Dialog, PickSlots, input_rows_range, surrender_keyboard_focus};
use crate::prefs::OriginPlaneNames;
use crate::tool_form::{Field, render};
use std::sync::Arc;
use std::time::Duration;

pub(crate) struct DesktopToolBody<'a> {
    ui: &'a mut egui::Ui,
    names: OriginPlaneNames,
    allow_focus: bool,
    pub(crate) enter: bool,
    /// The pick boxes controls show, presented under the fields that reveal them.
    picks: Option<PickSlots>,
}

impl<'a> DesktopToolBody<'a> {
    pub(crate) fn new(ui: &'a mut egui::Ui, names: OriginPlaneNames, allow_focus: bool) -> Self {
        Self { ui, names, allow_focus, enter: false, picks: None }
    }
}

fn weave_plot(ui: &mut egui::Ui, profile: &[(f64, Option<f64>)]) {
    let (Some(&(lo, _)), Some(&(hi, _))) = (profile.first(), profile.last()) else {
        return;
    };
    let peak = profile.iter().filter_map(|(_, v)| *v).fold(100_f64, f64::max);
    let (rect, response) = ui.allocate_exact_size(egui::vec2(ui.available_width().max(1.), 155.), egui::Sense::hover());
    crate::scenario::publish_rect("dialog:weave:profile", rect);
    let painter = ui.painter_at(rect);
    let theme = ui.visuals();
    painter.rect_filled(rect, 0., theme.extreme_bg_color);
    let graph = rect.shrink2(egui::vec2(8., 24.));
    if graph.width() <= 0. {
        return;
    }
    let text = |p, align, s: String| painter.text(p, align, s, egui::FontId::default(), theme.text_color());
    text(graph.left_top(), egui::Align2::LEFT_BOTTOM, format!("{peak:.2}%"));
    text(graph.left_bottom(), egui::Align2::LEFT_TOP, format!("{lo:.4}"));
    text(graph.right_bottom(), egui::Align2::RIGHT_TOP, format!("{hi:.4}"));
    text(graph.center_bottom(), egui::Align2::CENTER_TOP, "Z (mm)".into());
    let y = |v: f64| graph.bottom() - graph.height() * (v / peak) as f32;
    for v in [0., 50., 100.] {
        painter.hline(graph.x_range(), y(v), theme.widgets.noninteractive.bg_stroke);
    }
    let mut last = None;
    for &(z, value) in profile {
        let Some(v) = value else {
            last = None;
            continue;
        };
        let x = graph.left() + graph.width() * ((z - lo) / (hi - lo).max(1e-15)) as f32;
        let p = egui::pos2(x, y(v));
        let color = if v > 100. { theme.warn_fg_color } else { theme.hyperlink_color };
        if let Some(prev) = last {
            painter.line_segment([prev, p], egui::Stroke::new(1.7, color));
        } else {
            painter.circle_filled(p, 1.8, color);
        }
        last = Some(p);
    }
    if let Some(at) = response.hover_pos() {
        let f = ((at.x - graph.left()) / graph.width()).clamp(0., 1.);
        let i = (f * (profile.len() - 1) as f32).round() as usize;
        if let Some(&(z, Some(v))) = profile.get(i) {
            painter.vline(at.x, graph.y_range(), egui::Stroke::new(1., theme.text_color()));
            response.on_hover_text(format!("Z = {z:.6} mm · {v:.3}%"));
        }
    }
}

fn stress_plot(ui: &mut egui::Ui, label: &str, rows: &[Vec<Option<f64>>]) {
    let Some(width) = rows.first().map(Vec::len) else {
        return;
    };
    let peak = rows.iter().flatten().flatten().copied().fold(0_f64, f64::max);
    if width == 0 || !peak.is_finite() {
        return;
    }
    ui.label(label);
    let scale = ui.available_width().clamp(1., 180.) / width.max(rows.len()) as f32;
    let size = egui::vec2(width as f32, rows.len() as f32) * scale;
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::hover());
    crate::scenario::publish_rect("dialog:stress:map", rect);
    let paint = ui.painter_at(rect);
    let colors = ui.visuals();
    paint.rect_filled(rect, 0., colors.extreme_bg_color);
    let mut value = None;
    for (j, row) in rows.iter().rev().enumerate() {
        for (i, stress) in row.iter().enumerate() {
            let Some(v) = stress else {
                continue;
            };
            let cell = egui::Rect::from_min_size(rect.min + egui::vec2(i as f32, j as f32) * scale, egui::Vec2::splat(scale));
            let t = (*v / peak.max(f64::EPSILON)).clamp(0., 1.) as f32;
            let color = colors.selection.bg_fill.lerp_to_gamma(colors.error_fg_color, t);
            paint.rect_filled(cell, 0., color);
            if response.hover_pos().is_some_and(|p| cell.contains(p)) {
                value = Some(*v);
            }
        }
    }
    ui.label(format!("XY · max Z · σᵥₘ 0–{peak:.4} MPa"));
    if let Some(v) = value {
        ui.label(format!("σᵥₘ = {v:.5} MPa"));
    }
}

// Keep pointer editing in the desktop adapter. The controller and command
// share only the normalized coordinates, independent of scale and panel size.
fn draw_pad(ui: &mut egui::Ui, points: &mut Vec<[u16; 2]>, radius: f32, guide: bool) {
    let size = ui.available_width().clamp(1., 210.);
    let (rect, response) = ui.allocate_exact_size(egui::Vec2::splat(size), egui::Sense::click_and_drag());
    crate::scenario::publish_target("dialog:structure:pad", rect);
    if (response.clicked() || response.dragged() || response.drag_started())
        && let Some(p) = response.interact_pointer_pos()
    {
        let coord = |v: f32| (1000. * (v / size).clamp(0., 1.)).round() as u16;
        let point = [coord(p.x - rect.left()), coord(rect.bottom() - p.y)];
        if guide && let Some(old) = points.iter_mut().find(|p| p[1].abs_diff(point[1]) < 10) {
            *old = point;
        } else if points.len() < 96 && points.last().is_none_or(|last| last[0].abs_diff(point[0]).max(last[1].abs_diff(point[1])) >= 8) {
            points.push(point);
        }
    }
    if response.secondary_clicked() {
        points.pop();
    }
    let paint = ui.painter_at(rect);
    let visuals = ui.visuals();
    paint.rect_filled(rect, 0., visuals.extreme_bg_color);
    for i in 0..=10 {
        let f = i as f32 / 10.;
        let line = if i == 5 { visuals.widgets.noninteractive.fg_stroke } else { visuals.widgets.noninteractive.bg_stroke };
        paint.vline(rect.left() + size * f, rect.y_range(), line);
        paint.hline(rect.x_range(), rect.top() + size * f, line);
    }
    let mut ordered = points.clone();
    if guide {
        ordered.sort_by_key(|p| p[1]);
    }
    let accent = visuals.selection.bg_fill;
    let line = egui::Stroke::new(2., accent);
    let mut prior = None;
    for [u, v] in ordered {
        let p = egui::pos2(rect.left() + size * f32::from(u) / 1000., rect.bottom() - size * f32::from(v) / 1000.);
        if radius > 0. {
            paint.circle_filled(p, size * radius / 100., accent.gamma_multiply(0.2));
        }
        if let Some(a) = prior {
            paint.line_segment([a, p], line);
        }
        paint.circle_filled(p, 2.5, accent);
        prior = Some(p);
    }
    if radius > 0.
        && let Some(p) = response.hover_pos()
    {
        paint.circle_stroke(p, size * radius / 100., line);
    }
}

impl ToolBody for DesktopToolBody<'_> {
    fn picks(&mut self, picks: Picks<'_>) {
        let range = picks.roles();
        let show = |ui: &mut egui::Ui| input_rows_range(picks.dialog, ui, picks.session, self.names, range);
        match picks.layout {
            PickLayout::Inline => show(self.ui),
            PickLayout::Highlighted(label) => paint_highlight(self.ui, label, show),
            PickLayout::Group => {
                self.ui.scope(show);
            }
            PickLayout::Scroll { visible_rows } => {
                egui::ScrollArea::vertical()
                    .id_salt("tool_picks_scroll")
                    .max_height(solidcraft_theme::Tokens::get().control_height * visible_rows)
                    .show(self.ui, show);
            }
        }
    }

    fn fields(&mut self, fields: Vec<Field<'_>>) {
        let enter = self.show(fields);
        self.enter |= enter;
    }

    fn show<'a>(&mut self, fields: impl IntoIterator<Item = Field<'a>>) -> bool {
        match &mut self.picks {
            Some(picks) => picks.present(fields, |fields| render(self.ui, fields)),
            None => render(self.ui, fields),
        }
    }

    fn hold_picks(&mut self, picks: PickSlots) -> Option<PickSlots> {
        self.picks = Some(picks);
        None
    }

    fn release_picks(&mut self) -> Option<PickSlots> {
        self.picks.take()
    }

    fn hide_picks(&mut self, labels: &[&'static str]) {
        if let Some(picks) = &mut self.picks {
            picks.hide(labels);
        }
    }

    fn advance_focus(&mut self, dialog: &Dialog) {
        advance_form_focus(dialog, self.ui, self.allow_focus);
    }

    fn keyboard_elsewhere(&self) -> bool {
        crate::dialogs::keyboard_elsewhere(self.ui)
    }

    fn clear_focus(&mut self) {
        surrender_keyboard_focus(self.ui);
    }

    fn request_frame_after(&self, delay: Duration) {
        self.ui.ctx().request_repaint_after(delay);
    }

    fn time_seconds(&self) -> f64 {
        self.ui.input(|i| i.time)
    }

    fn frame_delta_seconds(&self) -> f64 {
        self.ui.input(|i| f64::from(i.stable_dt))
    }

    fn structure_pad(&mut self, points: &mut Vec<[u16; 2]>, radius: f32, guide: bool) {
        draw_pad(self.ui, points, radius, guide);
    }

    fn weave_plot(&mut self, profile: &[(f64, Option<f64>)]) {
        weave_plot(self.ui, profile);
    }
    fn stress_plot(&mut self, label: &str, rows: &[Vec<Option<f64>>]) {
        stress_plot(self.ui, label, rows);
    }

    fn texture_swatch(&self, pattern: &str) -> Option<String> {
        Some(crate::dialogs_structures::swatch(self.ui.ctx(), pattern))
    }

    fn font_families(&self) -> Option<Arc<Vec<String>>> {
        crate::sketch_text::families(self.ui.ctx())
    }

    fn value_has_focus(&self) -> bool {
        let ctx = self.ui.ctx();
        crate::ui_kit::last_value_field(ctx).is_some_and(|id| ctx.memory(|m| m.has_focus(id)))
    }

    fn editing_value(&self, id: &str) -> bool {
        crate::tool_form::editing_value(self.ui.ctx(), id)
    }

    fn focus_last_value_if_no_canvas_boxes(&mut self, dialog: &mut Dialog) -> bool {
        if crate::canvas::boxes_shown(self.ui.ctx()) {
            return false;
        }
        if let Some(id) = crate::ui_kit::last_value_field(self.ui.ctx()) {
            dialog.give_keyboard(id);
        }
        true
    }

    fn fillet_setback_limit(
        &self,
        session: &crate::dialogs::Session,
        items: &[crate::dialogs::Sel],
        corners: &[crate::dialogs::Vec3],
        radius: f64,
    ) -> Option<f64> {
        crate::dialogs::fillet_least_setback(self.ui.ctx(), session, items, corners, radius)
    }

    fn separator(&mut self) {
        self.ui.separator();
    }

    fn highlighted<'a>(&mut self, name: &str, lit: bool, fields: impl IntoIterator<Item = Field<'a>>) -> bool {
        if lit { paint_highlight(self.ui, name, |ui| render(ui, fields)) } else { self.show(fields) }
    }

    fn shaft_figure(
        &mut self,
        target: &str,
        preview: Option<&solidcraft_engine::cmd::SplinePreview>,
        view: crate::tool_form::shaft_figure::View,
        look: &crate::tool_form::shaft_figure::Look<'_>,
    ) {
        crate::tool_form::shaft_figure::show(self.ui, target, preview, view, look);
    }

    fn end_plate_ends(&mut self, labels: [&str; 2], enabled: [bool; 2]) -> [bool; 2] {
        crate::end_plate_canvas::ends_buttons(self.ui, labels, enabled)
    }

    fn end_plate_plates(&mut self, label: &str, names: &[String], open: &mut bool) {
        crate::end_plate_canvas::plates_row(self.ui, label, names, open);
    }

    fn end_plate_preview(&mut self, app: &mut crate::SolveApp, k: &mut crate::dialogs_end_plate::EndPlate) {
        crate::end_plate_canvas::show(app, self.ui, k);
    }

    fn gdt_fields(
        &mut self,
        draft: &mut crate::drawing_workspace::gdt::Draft,
        given: &crate::drawing_workspace::gdt::Given<'_>,
    ) -> Option<&'static str> {
        crate::drawing_workspace::gdt::fields(self.ui, draft, given)
    }

    fn popup_visible(&mut self, id: &'static str) {
        let ctx = self.ui.ctx();
        // Read the frame before locking the data: the context's lock is not re-entrant (#26708).
        let frame = ctx.cumulative_frame_nr();
        ctx.data_mut(|data| data.insert_temp(egui::Id::unique(id), frame));
    }

    fn start_drag<T: Send + Sync + 'static>(&mut self, value: T) {
        egui::DragAndDrop::set_payload(self.ui.ctx(), value);
    }

    fn take_drop<T: Send + Sync + 'static>(&mut self) -> Option<Arc<T>> {
        self.ui.input(|i| i.pointer.any_released()).then(|| egui::DragAndDrop::take_payload(self.ui.ctx())).flatten()
    }

    fn block(&mut self, key: &str, title: &str, first: bool, body: impl FnOnce(&mut FieldsSink<'_>)) {
        let rect = crate::tool_form::groups::block(self.ui, key, title, first, |ui| {
            body(&mut |fields| render(ui, fields));
        });
        solidcraft_ui_registry::publish_rect(&format!("dialog:group:{key}"), rect);
    }
}

fn paint_highlight<R>(ui: &mut egui::Ui, label: &str, show: impl FnOnce(&mut egui::Ui) -> R) -> R {
    let background = ui.painter().add(egui::Shape::Noop);
    let top = ui.cursor().top();
    let result = show(ui);
    let t = solidcraft_theme::Tokens::get();
    let rect = egui::Rect::from_x_y_ranges(ui.max_rect().x_range(), top..=ui.cursor().top());
    ui.painter().set(background, egui::Shape::rect_filled(rect, t.radius_sm, t.hover));
    solidcraft_ui_registry::publish_rect(&format!("dialog:lit:{label}"), rect);
    result
}

pub(crate) fn desktop_fields<R>(ui: &mut egui::Ui, show: impl FnOnce(&mut DesktopToolBody<'_>) -> R) -> R {
    show(&mut DesktopToolBody::new(ui, OriginPlaneNames::default(), true))
}

pub(in crate::dialogs) fn advance_form_focus(d: &Dialog, ui: &mut egui::Ui, allow_focus: bool) {
    let ctx = ui.ctx();
    // When a pick field is active (no widget holds keyboard focus), Tab enters the first
    // control after the pick inputs (e.g. Direction in Extrude) instead of jumping to the app bar.
    let prior_focus = d.had_keyboard_focus || ctx.memory(|m| m.focused().is_some_and(|id| m.had_focus_last_frame(id)));
    if !prior_focus
        && !ui.is_sizing_pass()
        && allow_focus
        && ui.memory(|m| m.allows_interaction(ui.layer_id()))
        && ctx.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Tab))
    {
        ctx.memory_mut(|m| {
            if let Some(id) = m.focused() {
                m.surrender_focus(id);
            }
            m.move_focus(egui::FocusDirection::Next);
        });
        ctx.request_repaint();
    }
}

#[cfg(test)]
impl ToolBody for egui::Ui {
    fn picks(&mut self, picks: Picks<'_>) {
        desktop_fields(self, |host| host.picks(picks));
    }

    fn fields(&mut self, fields: Vec<Field<'_>>) {
        render(self, fields);
    }

    fn show<'a>(&mut self, fields: impl IntoIterator<Item = Field<'a>>) -> bool {
        render(self, fields)
    }

    fn editing_value(&self, id: &str) -> bool {
        crate::tool_form::editing_value(self.ctx(), id)
    }

    fn shaft_figure(
        &mut self,
        target: &str,
        preview: Option<&solidcraft_engine::cmd::SplinePreview>,
        view: crate::tool_form::shaft_figure::View,
        look: &crate::tool_form::shaft_figure::Look<'_>,
    ) {
        crate::tool_form::shaft_figure::show(self, target, preview, view, look);
    }

    fn structure_pad(&mut self, points: &mut Vec<[u16; 2]>, radius: f32, guide: bool) {
        draw_pad(self, points, radius, guide);
    }

    fn weave_plot(&mut self, profile: &[(f64, Option<f64>)]) {
        weave_plot(self, profile);
    }
    fn stress_plot(&mut self, label: &str, rows: &[Vec<Option<f64>>]) {
        stress_plot(self, label, rows);
    }

    fn texture_swatch(&self, pattern: &str) -> Option<String> {
        Some(crate::dialogs_structures::swatch(self.ctx(), pattern))
    }

    fn font_families(&self) -> Option<Arc<Vec<String>>> {
        crate::sketch_text::families(self.ctx())
    }
}

#[cfg(test)]
mod tests {
    use super::{ToolBody as _, desktop_fields};
    use std::time::Duration;

    /// #26708: a freeze fails the test instead of hanging it.
    #[test]
    fn noting_a_visible_popup_does_not_freeze_the_frame() {
        let (done, wait) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let ctx = egui::Context::default();
            let mut first = ctx.run_ui(egui::RawInput::default(), |_| {});
            first.textures_delta.clear();
            let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
                desktop_fields(ui, |host| host.popup_visible("sc_test_popup"));
            });
            out.textures_delta.clear();
            let noted = ctx.data(|data| data.get_temp::<u64>(egui::Id::unique("sc_test_popup")));
            let _ = done.send(noted);
        });
        let noted = wait.recv_timeout(Duration::from_secs(30)).expect("popup_visible froze: it locked the egui context inside its own write lock");
        assert_eq!(noted, Some(1));
    }
}
