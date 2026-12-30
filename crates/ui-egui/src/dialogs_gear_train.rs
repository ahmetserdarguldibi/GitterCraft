//! The Gear tab's shaft forms: name a drawn round face as a shaft, take the name back, and put a
//! gear pair between two shafts. The engine (`cmd::gear_train`) finds the pairs that fit and
//! builds them; the forms read their fields and list what it found.

use serde_json::{Value, json};
use solidcraft_engine::cmd::gear_train::{outdated_pairs, pair_options, shaft_names};
use solidcraft_engine::schema::gear_train::PairOption;
use solidcraft_ui_text::{tr as text, tr_by_id};

use crate::SolveApp;
use crate::dialogs::Kind;
use crate::dialogs::tool_body::ToolBody;
use crate::selection::{FACES, SelInput};
use crate::tool_form::{Field, Numeric};

pub const ASSIGN: &str = "gear.shaft.assign";
pub const REMOVE: &str = "gear.shaft.remove";
pub const CONNECT: &str = "gear.pair.create";

#[derive(Clone, Debug)]
pub enum Train {
    Project(Box<Studio>),
    Assign { name: String },
    Remove { shaft: usize },
    Connect(Box<Connect>),
}

/// The values the form for a pair edits.
#[derive(Clone, Debug)]
pub struct Connect {
    power: f64,
    material: usize,
    pub input: usize,
    pub output: usize,
    pub input_rpm: f64,
    pub output_rpm: f64,
    pub helical: bool,
    /// 0 lets the engine choose.
    pub face_width: f64,
    pub option: usize,
    /// What fits, with the request and the model it was found for.
    found: Option<(Value, u64, Result<Vec<PairOption>, String>)>,
}

impl Train {
    pub fn command_id(&self) -> &'static str {
        match self {
            Self::Project(_) => "gear.project",
            Self::Assign { .. } => ASSIGN,
            Self::Remove { .. } => REMOVE,
            Self::Connect(_) => CONNECT,
        }
    }

    pub fn title(&self) -> &'static str {
        match self {
            Self::Project(_) => "cmd.gear.project",
            Self::Assign { .. } => "gear_train.assign_title",
            Self::Remove { .. } => "gear_train.remove_title",
            Self::Connect(_) => "gear_train.connect_title",
        }
    }
}

pub fn start(_: &SolveApp, id: &str) -> Option<(Kind, Vec<SelInput>)> {
    let (train, inputs) = match id {
        ASSIGN => {
            (Train::Assign { name: String::new() }, vec![SelInput::new("gear_train.pick_shaft", FACES, false).tip("gear_train.pick_shaft_help")])
        }
        "gear.project" => (Train::Project(Box::new(Studio::new())), vec![]),
        REMOVE => (Train::Remove { shaft: 0 }, Vec::new()),
        CONNECT => {
            let connect = Connect {
                power: 0.,
                material: 0,
                input: 0,
                output: 1,
                input_rpm: 1500.0,
                output_rpm: 750.0,
                helical: false,
                face_width: 0.0,
                option: 0,
                found: None,
            };
            (Train::Connect(Box::new(connect)), Vec::new())
        }
        _ => return None,
    };
    Some((Kind::GearTrain(train), inputs))
}

impl Connect {
    fn params(&self, names: &[String]) -> Option<Value> {
        let mut p = json!({
            "input": names.get(self.input)?,
            "output": names.get(self.output)?,
            "input_rpm": self.input_rpm,
            "output_rpm": self.output_rpm,
            "helical": self.helical,
        });
        if self.power > 0. {
            p["power_w"] = json!(self.power);
            p["material"] = json!(material(self.material));
        }
        if self.face_width > 0.0 {
            p["face_width"] = json!(self.face_width);
        }
        Some(p)
    }

    /// The pairs that fit, looked for again when the form or the model changed.
    fn find(&mut self, app: &SolveApp, names: &[String]) -> Result<Vec<PairOption>, String> {
        let Some(params) = self.params(names) else { return Ok(Vec::new()) };
        let revision = app.session.model_revision();
        if self.found.as_ref().is_none_or(|(p, r, _)| *p != params || *r != revision) {
            let found = pair_options(&app.session, &params).map(|r| r.options).map_err(|e| e.to_string());
            self.option = 0;
            self.found = Some((params, revision, found));
        }
        self.found.as_ref().map_or_else(|| Ok(Vec::new()), |(_, _, found)| found.clone())
    }
}

/// One pair as the list shows it.
fn line(o: &PairOption) -> String {
    let (module, first, second, rpm) =
        (format!("{}", o.normal_module), o.teeth[0].to_string(), o.teeth[1].to_string(), format!("{:.0}", o.output_rpm));
    tr!("gear_train.option", module = &module, first = &first, second = &second, rpm = &rpm)
}

pub fn rows(app: &mut SolveApp, host: &mut impl ToolBody, train: &mut Train) -> bool {
    let names = shaft_names(&app.session);
    let shown: Vec<&str> = names.iter().map(String::as_str).collect();
    match train {
        Train::Project(studio) => studio.rows(app, host),
        Train::Assign { name } => host.show([Field::text("shaft_name", text("gear_train.name"), name, text("gear_train.name_hint"))]),
        Train::Remove { shaft } => {
            if shown.is_empty() {
                return host.show([Field::hint("no_shafts", text("gear_train.no_shafts"))]);
            }
            *shaft = (*shaft).min(shown.len() - 1);
            host.show([Field::choice("shaft", text("gear_train.shaft"), shaft, &shown), Field::hint("shaft_stays", text("gear_train.part_stays"))])
        }
        Train::Connect(c) => {
            if shown.len() < 2 {
                return host.show([Field::hint("two_shafts", text("gear_train.two_shafts"))]);
            }
            let kinds = [text("gear_train.spur"), text("gear_train.helical")];
            let mut kind = usize::from(c.helical);
            let mut enter = host.show([
                Field::choice("input", text("gear_train.input"), &mut c.input, &shown),
                Field::numeric("input_rpm", Numeric::Number(text("gear_train.input_rpm"), &mut c.input_rpm, 0.001..=1e6, 10.0, " rpm")),
                Field::choice("output", text("gear_train.output"), &mut c.output, &shown),
                Field::numeric("output_rpm", Numeric::Number(text("gear_train.output_rpm"), &mut c.output_rpm, 0.001..=1e6, 10.0, " rpm")),
                Field::choice("teeth_kind", text("gear_train.kind"), &mut kind, &kinds),
                Field::numeric("face_width", Numeric::Number(text("gear_train.width"), &mut c.face_width, 0.0..=1e5, 0.5, " mm")),
            ]);
            c.helical = kind == 1;
            power_rows(host, &mut c.power, &mut c.material);
            match c.find(app, &names) {
                Ok(found) if found.is_empty() => {
                    enter |= host.show([Field::hint("none_fit", text("gear_train.none_fit"))]);
                }
                Ok(found) => {
                    let lines: Vec<String> = found.iter().map(line).collect();
                    let lines: Vec<&str> = lines.iter().map(String::as_str).collect();
                    c.option = c.option.min(lines.len() - 1);
                    enter |= host.show([Field::choice("option", text("gear_train.options"), &mut c.option, &lines)]);
                    // The closed list has no room for the whole line.
                    if let Some([b, h, f]) = found.get(c.option).and_then(|o| o.safety) {
                        let info = format!("SF {b:.2} · SH {h:.2} · Ft {f:.1} N");
                        host.show([Field::value("rg_rating", text("rg.rating"), &info)]);
                    }
                    let chosen = lines.get(c.option).copied().unwrap_or_default();
                    enter |= host.show([Field::hint("chosen", chosen), Field::hint("turns_back", text("gear_train.turns_back"))]);
                }
                // The preview says why under the form.
                Err(_) => {}
            }
            if outdated_pairs(&app.session) > 0 {
                enter |= host.show([Field::hint("outdated", text("gear_train.outdated"))]);
            }
            enter
        }
    }
}

pub fn commands(app: &SolveApp, train: &Train, inputs: &[SelInput]) -> Result<Vec<(String, Value)>, String> {
    let names = shaft_names(&app.session);
    let params = match train {
        Train::Project(studio) => studio.params()?,
        Train::Assign { name } => {
            let pick = inputs.first().and_then(|i| i.items.first()).ok_or("pick the outside of a round face")?;
            let snap = crate::dialogs_assembly::snap_of(&app.session, pick).ok_or("pick the outside of a round face")?;
            if snap.param.get("circle").is_none() {
                return Err("pick the outside of a round face".into());
            }
            let mut p = json!({});
            for key in ["circle", "occurrence", "body", "path"] {
                if let Some(v) = snap.param.get(key) {
                    p[key] = v.clone();
                }
            }
            if !name.trim().is_empty() {
                p["name"] = json!(name.trim());
            }
            p
        }
        Train::Remove { shaft } => json!({"shaft": names.get(*shaft).ok_or_else(|| tr_by_id("gear_train.no_shafts").to_string())?}),
        Train::Connect(c) => {
            let mut p = c.params(&names).ok_or_else(|| tr_by_id("gear_train.two_shafts").to_string())?;
            p["option"] = json!(c.option);
            p
        }
    };
    Ok(vec![(train.command_id().into(), params)])
}

#[cfg(test)]
#[path = "dialogs_gear_train_tests.rs"]
mod tests;

use solidcraft_engine::{cmd::kraftburg, schema::gear_train::ProjectResult};
use std::sync::{Arc, OnceLock};

fn material(i: usize) -> &'static str {
    match i {
        1 => "brass",
        2 => "pom",
        3 => "plastic",
        _ => "steel",
    }
}
fn power_rows(host: &mut impl ToolBody, power: &mut f64, kind: &mut usize) {
    let items = [text("rg.steel"), text("rg.brass"), "POM", text("rg.plastic")];
    host.show([
        Field::numeric("power_w", Numeric::Number(text("rg.power"), power, 0.0..=1e7, 10., " W")),
        Field::choice("material", text("rg.material"), kind, &items),
    ]);
}
type Choices = Result<Arc<Vec<ProjectResult>>, String>;
#[derive(Clone, Debug)]
pub struct Studio {
    input: f64,
    output: f64,
    power: f64,
    material: usize,
    drive: usize,
    distance: f64,
    housing: bool,
    limits: [f64; 3],
    module: f64,
    option: usize,
    source: Option<String>,
    link: bool,
    update: bool,
    request: Option<Value>,
    choices: Arc<Vec<ProjectResult>>,
    pending: Option<Arc<OnceLock<Choices>>>,
    message: String,
}
impl Studio {
    fn new() -> Self {
        Self {
            input: 1500.,
            output: 300.,
            power: 150.,
            material: 0,
            drive: 0,
            distance: 0.,
            housing: false,
            limits: [0.; 3],
            module: 0.,
            option: 0,
            source: None,
            link: false,
            update: false,
            request: None,
            choices: Arc::default(),
            pending: None,
            message: String::new(),
        }
    }
    fn query(&self) -> Value {
        let drive = match self.drive {
            1 => "helical",
            2 => "herringbone",
            3 => "internal",
            4 => "planetary",
            5 => "worm",
            6 => "bevel",
            7 => "rack",
            _ => "spur",
        };
        json!({"max_mm":(self.drive<3&&self.limits!=[0.;3]).then_some(self.limits),"input_rpm":self.input,"output_rpm":self.output,"power_w":self.power,"material":material(self.material),"drive":drive,"distance":(self.distance>0.).then_some(self.distance),"module":(self.module>0.).then_some(self.module)})
    }
    fn params(&self) -> Result<Value, String> {
        let choice = self.choices.get(self.option).ok_or_else(|| text("rg.choose").to_owned())?;
        if self.pending.is_some() || self.request.as_ref().is_some_and(|q| *q != self.query()) {
            return Err(text("rg.choose").to_owned());
        }
        Ok(
            json!({"housing":self.source.is_none()&&self.drive<3&&self.housing,"assembly":self.source.is_none(),"project":choice.project,"link":if self.link{self.source.clone()}else{None},"update":self.link&&self.update}),
        )
    }
    fn complete(&mut self, r: Choices) {
        self.option = 0;
        self.message.clear();
        self.choices = match r {
            Ok(items) => items,
            Err(e) => {
                self.message = e;
                Arc::default()
            }
        };
    }
    fn active(app: &mut SolveApp) -> Option<&mut Studio> {
        if let Kind::GearTrain(Train::Project(t)) = &mut app.dialog.as_mut()?.kind { Some(t) } else { None }
    }
    fn rows(&mut self, app: &mut SolveApp, host: &mut impl ToolBody) -> bool {
        if let Some(r) = self.pending.as_ref().and_then(|v| v.get()).cloned() {
            self.pending = None;
            self.complete(r)
        }
        let kinds = [
            text("gear.preset_spur"),
            text("gear.preset_helical"),
            text("gear.preset_herringbone"),
            text("gear.preset_ring"),
            text("rg.planet"),
            text("rg.worm"),
            text("rg.bevel"),
            text("rg.rack"),
        ];
        let unit = if self.drive == 7 { " mm/s" } else { " rpm" };
        host.show([
            Field::numeric("input_rpm", Numeric::Number(text("gear_train.input_rpm"), &mut self.input, 0.001..=1e6, 10., " rpm")),
            Field::numeric("output_rpm", Numeric::Number(text("gear_train.output_rpm"), &mut self.output, 0.001..=1e6, 10., unit)),
            Field::choice("rg_kind", text("gear_train.kind"), &mut self.drive, &kinds),
            Field::numeric("distance", Numeric::Number(text("rg.distance"), &mut self.distance, 0.0..=1e5, 1., " mm")),
            Field::numeric("module", Numeric::Number(text("rg.module"), &mut self.module, 0.0..=100., 0.1, " mm")),
        ]);
        power_rows(host, &mut self.power, &mut self.material);
        if self.drive < 3 && host.expanded("rg_box", text("rg.box"), false) {
            host.show([Field::toggle("rg_case", text("rg.case"), &mut self.housing)]);
            for (key, value) in ["rg.x", "rg.y", "rg.z"].into_iter().zip(&mut self.limits) {
                host.show([Field::numeric(key, Numeric::Number(text(key), value, 0.0..=1e6, 1., " mm"))]);
            }
        }
        if self.request.as_ref().is_some_and(|q| *q != self.query()) {
            self.choices = Arc::default()
        }
        let [mut search, mut open, mut save, mut report] = [false; 4];
        let idle = self.pending.is_none();
        host.show([
            Field::action("rg_search", text("rg.search"), idle, &mut search).target("dialog:rg:search"),
            Field::action("rg_open", text("rg.open"), idle, &mut open),
            Field::action("rg_save", text("rg.save"), idle, &mut save),
            Field::action("rg_report", text("rg.report"), idle, &mut report),
        ]);
        if search {
            let query = self.query();
            self.request = Some(query.clone());
            self.source = None;
            self.link = false;
            self.update = false;
            self.choices = Arc::default();
            self.message.clear();
            let state = Arc::new(OnceLock::new());
            self.pending = Some(state.clone());
            let run = move || {
                let _ = state.set(kraftburg::alternatives(&query).map(Arc::new).map_err(|e| e.to_string()));
            };
            #[cfg(not(target_arch = "wasm32"))]
            if let Err(e) = std::thread::Builder::new().name("kraftburg".into()).stack_size(8 * 1024 * 1024).spawn(run) {
                self.pending = None;
                self.message = e.to_string()
            }
            #[cfg(target_arch = "wasm32")]
            run();
        }
        if self.pending.is_some() {
            host.show([Field::hint("rg_busy", text("rg.busy"))]);
            host.request_frame_after(std::time::Duration::from_millis(80));
        }
        if open {
            app.pick_file("Kraftburg", &["kraftburg", "rustgear"], |app, path| {
                let (Some(t), Some(path)) = (Self::active(app), path) else { return };
                use std::io::Read;
                let mut data = String::new();
                let r = std::fs::File::open(&path)
                    .and_then(|f| f.take(2_000_001).read_to_string(&mut data))
                    .map_err(|e| e.to_string())
                    .and_then(|_| kraftburg::inspect(&data).map(|p| vec![p]).map_err(|e| e.to_string()));
                t.request = None;
                t.source = Some(path);
                t.link = false;
                t.update = false;
                t.complete(r.map(Arc::new));
            });
        }
        if save || report {
            match kraftburg::current(&app.session, crate::dialogs_gear::selected(app)) {
                Err(e) => self.message = e.to_string(),
                Ok(p) if report => self.message = summary(&p),
                Ok(p) => app.pick_save("GitterCraft.kraftburg", &["kraftburg"], move |app, path| {
                    if let (Some(t), Some(path)) = (Self::active(app), path) {
                        let mut dest = std::path::PathBuf::from(path);
                        if dest.extension().is_none() {
                            dest.set_extension("kraftburg");
                        }
                        if !dest.extension().is_some_and(|x| x.eq_ignore_ascii_case("kraftburg")) {
                            t.message = "*.kraftburg".into();
                            return;
                        }
                        t.message = match solidcraft_engine::io::write_atomic(&dest, p.project.as_bytes(), true) {
                            Ok(()) => text("rg.saved").into(),
                            Err(e) => e.to_string(),
                        };
                    }
                }),
            }
        }
        if let Some(src) = &self.source {
            host.show([Field::value("rg_src", text("rg.source"), src), Field::toggle("rg_link", text("rg.link"), &mut self.link)]);
            if self.link {
                host.show([Field::toggle("rg_refresh", text("rg.refresh"), &mut self.update)]);
            }
        }
        let titles: Vec<_> = self.choices.iter().map(summary).collect();
        if !titles.is_empty() {
            let items: Vec<_> = titles.iter().map(String::as_str).collect();
            host.show([Field::choice("rg_options", text("gear_train.options"), &mut self.option, &items)]);
            if let Some(line) = items.get(self.option) {
                host.show([Field::hint("rg_result", line), Field::hint("rg_limit", text("rg.min"))]);
                if let Some(p) = self.choices.get(self.option) {
                    if let Some(d) = p.report["housing_mm"].as_array() {
                        let size = d.iter().filter_map(Value::as_f64).map(|n| format!("{n:.1}")).collect::<Vec<_>>().join(" × ");
                        host.show([Field::value("rg_size", text("rg.box"), &size)]);
                    }
                    if let Some(factors) = p.report["factors"].as_array() {
                        for f in factors {
                            let row = format!("G{} · ISO {} · AGMA D04 {} MPa · {}", f["gear"], f["iso_mpa"], f["agma_d04_mpa"], f["source"]);
                            host.show([Field::hint("rg_factor", &row)]);
                        }
                    }
                }
            }
        }
        if !self.message.is_empty() {
            host.show([Field::hint("rg_message", &self.message)]);
        }
        false
    }
}
fn summary(p: &ProjectResult) -> String {
    let r = &p.report;
    let num = |k: &str| r[k].as_f64().map_or_else(|| "—".to_string(), |n| format!("{n:.2}"));
    format!(
        "Z {} · {} {} · SF {} · SH {} · {} {} W · {} {} · σF {} MPa · σH {} MPa · η {} · {} h",
        r["teeth"],
        num("rpm"),
        if r["rack"] == true { "mm/s" } else { "rpm" },
        num("bending"),
        num("contact"),
        text("rg.loss"),
        num("loss_w"),
        text("rg.warnings"),
        r["warnings"],
        num("bending_mpa"),
        num("contact_mpa"),
        num("efficiency"),
        num("life_hours")
    )
}
