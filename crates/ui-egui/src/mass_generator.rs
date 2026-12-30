//! Independent experiment editor. Only Apply writes document metadata.
use crate::{SolveApp, ui_kit as kit};
use serde::{Deserialize, Serialize};
use serde_json::json;
use solidcraft_engine::schema::structures::DoeInput;
use solidcraft_ui_text::tr_by_id as tr;
use std::collections::{BTreeMap, BTreeSet};

const KEY: &str = "org.gittercraft.massgenerator";
const LIMIT: usize = 10000;

#[derive(Default, PartialEq, Clone, Serialize, Deserialize)]
struct Plan {
    variables: BTreeMap<String, Factor>,
    template: String,
}

#[derive(PartialEq, Clone, Serialize, Deserialize)]
struct Factor {
    alias: String,
    item_only: bool,
    items: Vec<String>,
    min: String,
    max: String,
    levels: String,
}

impl Factor {
    fn new(field: &DoeInput) -> Self {
        Self {
            alias: field.label.replace(' ', "_"),
            item_only: false,
            items: vec![field.value.clone()],
            min: field.value.clone(),
            max: field.value.clone(),
            levels: "1".into(),
        }
    }

    fn values(&self, field: &DoeInput) -> Option<Vec<String>> {
        if !field.choices.is_empty() {
            return (!self.items.is_empty() && self.items.iter().all(|v| field.choices.contains(v))).then(|| self.items.clone());
        }
        let n = self.levels.trim().parse::<usize>().ok()?;
        let a = self.min.trim().parse::<f64>().ok()?;
        let b = if n == 1 { a } else { self.max.trim().parse::<f64>().ok()? };
        if !(1..=LIMIT).contains(&n) || !a.is_finite() || !b.is_finite() || (n > 1 && (a >= b || !(b - a).is_finite())) {
            return None;
        }
        let mut values = Vec::new();
        for i in 0..n {
            let x = if i + 1 == n { b } else { a + (b - a) * (i as f64 / (n - 1) as f64) };
            let text = format!("{x:.12}");
            let text = text.trim_end_matches('0').trim_end_matches('.');
            if !x.is_finite() || (x != 0. && matches!(text, "0" | "-0")) || values.last().is_some_and(|v: &String| v == text) {
                return None;
            }
            values.push(text.to_owned());
        }
        Some(values)
    }
}

pub(crate) struct Setup {
    source: (u64, u64),
    fields: Vec<DoeInput>,
    plan: Plan,
    preview: bool,
    page: usize,
    cache: Option<(Plan, Result<Matrix, &'static str>)>,
}

pub(crate) fn open(app: &mut SolveApp) {
    let fields =
        app.session.execute("mass.setup", &json!({})).map_err(|e| e.to_string()).and_then(|v| serde_json::from_value(v).map_err(|e| e.to_string()));
    let fields = match fields {
        Ok(v) => v,
        Err(e) => {
            app.set_status(e, true);
            return;
        }
    };
    let plan = match app.session.doc.metadata.0.get(KEY) {
        Some(v) => match serde_json::from_value(v.clone()) {
            Ok(plan) => plan,
            Err(e) => {
                app.set_status(e.to_string(), true);
                return;
            }
        },
        None => Plan::default(),
    };
    app.mass_generator = Some(Setup { source: (app.session.uid, app.session.revision), fields, plan, cache: None, preview: false, page: 0 });
}

struct Matrix {
    columns: Vec<(String, Vec<String>)>,
    names: Vec<String>,
}

fn safe(s: &str) -> bool {
    !s.is_empty() && s.len() <= 200 && !s.ends_with([' ', '.']) && !s.chars().any(|c| c.is_control() || "<>:\"/\\|?*{}".contains(c))
}

impl Setup {
    fn matrix(&self) -> Result<Matrix, &'static str> {
        let mut columns = Vec::new();
        let mut aliases = BTreeSet::new();
        let mut size = 1usize;
        let mut template = self.plan.template.clone();
        if self.plan.variables.len() > 64 || template.len() > 200 {
            return Err("mass.limit");
        }
        for field in &self.fields {
            let Some(f) = self.plan.variables.get(&field.key) else { continue };
            let alias = f.alias.trim();
            if !safe(alias) || alias.eq_ignore_ascii_case("ID") || !aliases.insert(alias.to_lowercase()) {
                return Err("mass.alias_error");
            }
            let values = f.values(field).ok_or("mass.invalid")?;
            size = size.checked_mul(values.len()).filter(|n| *n <= LIMIT).ok_or("mass.limit")?;
            columns.push((alias.to_string(), values));
        }
        if columns.len() != self.plan.variables.len() {
            return Err("mass.missing");
        }
        if columns.is_empty() {
            return Err("mass.select");
        }
        if template.is_empty() {
            template = columns.iter().map(|(a, _)| format!("{{{a}}}")).collect::<Vec<_>>().join("_");
        }
        let factors = self.fields.iter().filter_map(|field| self.plan.variables.get(&field.key)).collect::<Vec<_>>();
        let mut seen = BTreeSet::new();
        let mut names = Vec::with_capacity(size);
        for i in 0..size {
            let mut name = template.replace("{ID}", &format!("{:03}", i + 1));
            for ((alias, value), f) in cells(&columns, i).zip(&factors) {
                let part = if f.item_only { value.to_owned() } else { format!("{alias}-{value}") };
                name = name.replace(&format!("{{{alias}}}"), &part);
                if name.len() > 512 {
                    return Err("mass.name_error");
                }
            }
            if !safe(&name) {
                return Err("mass.name_error");
            }
            if !seen.insert(name.to_lowercase()) {
                return Err("mass.duplicate");
            }
            names.push(name);
        }
        Ok(Matrix { columns, names })
    }
}

fn cells(columns: &[(String, Vec<String>)], mut index: usize) -> impl Iterator<Item = (&str, &str)> {
    let mut row = Vec::new();
    for (alias, values) in columns.iter().rev() {
        let n = values.len().max(1);
        if let Some(value) = values.get(index % n) {
            row.push((alias.as_str(), value.as_str()));
        }
        index /= n;
    }
    row.into_iter().rev()
}

fn tree(ui: &mut egui::Ui, fields: &[DoeInput], plan: &mut Plan) {
    kit::section_heading(ui, tr("mass.features"));
    for group in fields.chunk_by(|a, b| a.feature == b.feature) {
        let Some(first) = group.first() else { continue };
        kit::section(ui, ("mass_feature", first.feature), &first.name, true, |ui| {
            for field in group {
                let mut on = plan.variables.contains_key(&field.key);
                if kit::checkbox(ui, &format!("{}  ·  {}", field.label, field.value), &mut on).changed() {
                    if on {
                        plan.variables.insert(field.key.clone(), Factor::new(field));
                    } else {
                        plan.variables.remove(&field.key);
                    }
                }
            }
        });
    }
    if fields.is_empty() {
        kit::text(ui, tr("mass.empty"), kit::Text::Cell);
    }
}

fn settings(ui: &mut egui::Ui, fields: &[DoeInput], plan: &mut Plan) {
    kit::section_heading(ui, tr("mass.factors"));
    for field in fields {
        let Some(f) = plan.variables.get_mut(&field.key) else { continue };
        kit::section(ui, ("mass_factor", &field.key), &format!("{} / {}", field.name, field.label), true, |ui| {
            kit::text_row(ui, tr("mass.alias"), &mut f.alias, &field.label);
            kit::checkbox(ui, tr("mass.only"), &mut f.item_only);
            if field.choices.is_empty() {
                kit::count_row(ui, tr("mass.levels"), &mut f.levels, &kit::Count { min: 1, max: LIMIT as i64, eval: &|v| v.parse().ok() });
                kit::expr_row(ui, tr("mass.min"), &mut f.min);
                if f.levels.trim() != "1" {
                    kit::expr_row(ui, tr("mass.max"), &mut f.max);
                }
            } else {
                let summary = format!("{} · {}", tr("mass.items"), f.items.join(", "));
                kit::section(ui, ("mass_options", &field.key), &summary, false, |ui| {
                    for choice in &field.choices {
                        let mut on = f.items.contains(choice);
                        if kit::checkbox(ui, choice, &mut on).changed() {
                            if on {
                                f.items.push(choice.clone());
                            } else {
                                f.items.retain(|v| v != choice);
                            }
                        }
                    }
                });
            }
        });
    }
    kit::section_heading(ui, tr("mass.rename"));
    kit::text_row(ui, tr("mass.template"), &mut plan.template, tr("mass.auto"));
    ui.horizontal_wrapped(|ui| {
        for token in plan.variables.values().map(|f| f.alias.trim()).chain(["ID"]) {
            let tag = format!("{{{token}}}");
            if kit::text_button(ui, &tag, true).clicked() {
                plan.template.push_str(&tag);
            }
        }
    });
}

fn preview(ui: &mut egui::Ui, m: &Matrix, page: &mut usize) {
    const ROWS: usize = 15;
    *page = (*page).min(m.names.len().saturating_sub(1) / ROWS);
    ui.horizontal(|ui| {
        if kit::text_button(ui, "◀", *page > 0).clicked() {
            *page = page.saturating_sub(1);
        }
        kit::text(ui, &format!("{} / {}", *page + 1, m.names.len().div_ceil(ROWS)), kit::Text::Inline);
        if kit::text_button(ui, "▶", (*page + 1) * ROWS < m.names.len()).clicked() {
            *page += 1;
        }
        if kit::text_button(ui, tr("mass.copy"), true).clicked() {
            let mut out = String::from("ID\tName");
            for (alias, _) in &m.columns {
                out.push('\t');
                out.push_str(alias);
            }
            for (i, name) in m.names.iter().enumerate() {
                out.push_str(&format!("\n{}\t{name}", i + 1));
                for (_, v) in cells(&m.columns, i) {
                    out.push('\t');
                    out.push_str(v);
                }
            }
            ui.ctx().copy_text(out);
        }
    });
    egui::ScrollArea::both().id_salt("mass_matrix").show(ui, |ui| {
        // Inline kit labels truncate to the previous grid width. Measure each cell
        // before layout so longer sample names grow the horizontal scroll area.
        let cell = |ui: &mut egui::Ui, text: &str| {
            let font = egui::TextStyle::Body.resolve(ui.style());
            let width = ui.painter().layout_no_wrap(text.to_owned(), font, ui.visuals().text_color()).size().x;
            ui.scope(|ui| {
                ui.set_width(width.ceil() + ui.spacing().item_spacing.x);
                kit::text(ui, text, kit::Text::Inline);
            });
        };
        egui::Grid::new("mass_rows").striped(true).show(ui, |ui| {
            cell(ui, "ID");
            cell(ui, tr("mass.name"));
            for (alias, _) in &m.columns {
                cell(ui, alias);
            }
            ui.end_row();
            for (i, name) in m.names.iter().enumerate().skip(*page * ROWS).take(ROWS) {
                cell(ui, &format!("{:03}", i + 1));
                cell(ui, name);
                for (_, v) in cells(&m.columns, i) {
                    cell(ui, v);
                }
                ui.end_row();
            }
        });
    });
}

pub(crate) fn show(app: &mut SolveApp, ctx: &egui::Context) {
    let Some(mut d) = app.mass_generator.take() else { return };
    if d.source != (app.session.uid, app.session.revision) {
        app.set_status(tr("mass.changed").to_string(), true);
        return;
    }
    if d.cache.as_ref().is_none_or(|(plan, _)| plan != &d.plan) {
        d.cache = Some((d.plan.clone(), d.matrix()));
        d.page = 0;
    }
    let Some((last, result)) = &d.cache else { return };
    let valid = result.is_ok() || d.plan.variables.is_empty();
    let (close, action) = kit::Window::new(egui::Id::unique("mass_generator"), "settings", tr("mass.title"))
        .fields()
        .cards(2.4)
        .actions(tr("mass.apply"), tr("mass.cancel"), None)
        .show(ctx, valid, |ui| {
            let height = (ctx.content_rect().height() * 0.54).min(520.);
            ui.horizontal(|ui| {
                if kit::text_button(ui, if d.preview { tr("mass.back") } else { tr("mass.matrix") }, result.is_ok()).clicked() {
                    d.preview = !d.preview;
                }
                match result {
                    Ok(m) => {
                        kit::text(
                            ui,
                            &format!("{}  ·  {}  ·  {}", tr("mass.full"), m.names.len(), m.names.first().map_or("", String::as_str)),
                            kit::Text::Cell,
                        );
                    }
                    Err(reason) => {
                        kit::text(ui, tr(reason), kit::Text::Cell);
                    }
                }
            });
            if let Ok(m) = result
                && d.preview
            {
                preview(ui, m, &mut d.page);
                return;
            }
            if result.as_ref().err() == Some(&"mass.missing") && kit::text_button(ui, tr("mass.clean"), true).clicked() {
                d.plan.variables.retain(|key, _| d.fields.iter().any(|f| &f.key == key));
            }
            ui.columns(2, |cols| {
                let [left, right] = cols else { return };
                egui::ScrollArea::vertical()
                    .id_salt("mass_features")
                    .max_height(height)
                    .auto_shrink([false, false])
                    .show(left, |ui| tree(ui, &d.fields, &mut d.plan));
                egui::ScrollArea::vertical()
                    .id_salt("mass_settings")
                    .max_height(height)
                    .auto_shrink([false, false])
                    .show(right, |ui| settings(ui, &d.fields, &mut d.plan));
            });
        });
    if close || action == kit::Action::Cancel {
        return;
    }
    if *last != d.plan {
        ctx.request_repaint();
    }
    if action == kit::Action::Ok && valid && *last == d.plan {
        match app.run("document.metadata.set", json!({"key":KEY,"value":d.plan})) {
            Ok(_) => return,
            Err(e) => app.set_status(e, true),
        }
    }
    app.mass_generator = Some(d);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenario::Harness;

    #[test]
    fn mass_generator_ribbon_and_factorial_names() {
        let mut h = Harness::new();
        h.app.home.open = false;
        h.app.run("file.new", json!({"name":"CAD","mode":"cad"})).unwrap();
        assert!(crate::workspace::visible_tabs(&h.app).contains(&"MASSGENERATOR"));
        h.app.run("file.new", json!({"name":"Grid","mode":"voxel"})).unwrap();
        h.app.run("solid.box", json!({"body_name":"Core","length":2,"width":2,"height":2})).unwrap();
        h.app.run("structure.tpms", json!({"body":"Core","pattern":"Gyroid","pitch":4,"thickness":0.7})).unwrap();
        let rev = h.app.session.revision;
        h.app.ui.tab = "MASSGENERATOR".into();
        h.frames(3);
        let at = crate::scenario::handle_at("toolbar:mass.setup").unwrap();
        h.step(&json!({"click":[at.x,at.y]})).unwrap();
        h.frames(2);
        let d = h.app.mass_generator.as_mut().unwrap();
        let field = d.fields.iter().find(|f| f.label == "TPMS").unwrap();
        let key = field.key.clone();
        let mut f = Factor::new(field);
        f.items.push(field.choices.iter().find(|v| **v != "Gyroid").unwrap().clone());
        d.plan.variables.insert(key.clone(), f);
        assert_eq!(d.matrix().unwrap().names[0], "TPMS-Gyroid");
        d.plan.variables.get_mut(&key).unwrap().item_only = true;
        assert_eq!(d.matrix().unwrap().names[0], "Gyroid");
        let thickness = d.fields.iter().find(|f| f.label == "Thickness").unwrap();
        let mut t = Factor::new(thickness);
        t.alias = "T".into();
        t.min = "0.4".into();
        t.max = "0.8".into();
        t.levels = "3".into();
        d.plan.variables.insert(thickness.key.clone(), t);
        d.plan.template = "{TPMS}_{T}_{ID}".into();
        let m = d.matrix().unwrap();
        assert_eq!(m.names.len(), 6);
        assert_eq!(m.names[1], "Gyroid_T-0.6_002");
        d.plan.template = "{TPMS}".into();
        assert_eq!(d.matrix().err(), Some("mass.duplicate"));
        d.plan.template.clear();
        let plan = json!(d.plan);
        assert_eq!(rev, h.app.session.revision);
        h.app.run("document.metadata.set", json!({"key":KEY,"value":plan})).unwrap();
        open(&mut h.app);
        assert_eq!(json!(h.app.mass_generator.as_ref().unwrap().plan), plan);
        h.frames(2);
    }
}
