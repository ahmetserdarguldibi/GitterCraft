//! Shafts and the gear pairs between them. A shaft is the outside of a drawn round face with a
//! name: a joint origin holds the face by its lasting name, so the shaft follows the design. A
//! pair is two ordinary gears (`gear.insert`), a revolute joint for each on its shaft and a gear
//! link between the joints. What belongs together is kept in the design's metadata under [`KEY`].
//! The sizes that fit, and where the gears stand, are `cad_geom::gear_pair`'s.

use cad_geom::gear_pair::{self, Apart, Facing, GearPair, ShaftSpan, Wanted};
use cad_values::Vec3;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use solidcraft_doc::joints::Snap;
use solidcraft_doc::metadata::Owner;

use super::CommandSpec;
use crate::params::{bad, bool_, num, str_};
use crate::schema::gear_train::{
    PairCreateParams, PairOption, PairOptionsParams, PairOptionsResult, PairRow, PairUpdateParams, PairsUpdated, ShaftAssignParams,
    ShaftRemoveParams, ShaftRemoved, ShaftRow, TrainListParams, TrainListResult,
};
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const ASSIGN_CONTRACT: TypedContract<ShaftAssignParams> = TypedContract::new();
const REMOVE_CONTRACT: TypedContract<ShaftRemoveParams> = TypedContract::new();
const LIST_CONTRACT: TypedContract<TrainListParams> = TypedContract::new();
const OPTIONS_CONTRACT: TypedContract<PairOptionsParams> = TypedContract::new();
const CREATE_CONTRACT: TypedContract<PairCreateParams> = TypedContract::new();
const UPDATE_CONTRACT: TypedContract<PairUpdateParams> = TypedContract::new();

/// Where the design's metadata keeps the shafts and pairs.
const KEY: &str = "org.gittercraft.gears";
/// How many pairs are offered.
const OPTIONS: usize = 5;
/// The face width without one given, in modules.
const WIDTH: f64 = 8.0;
/// Taken from each gear's teeth, in modules, so that the pair turns freely.
const BACKLASH: f64 = 0.03;

pub static COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("gear.shaft.assign", "Assign Shaft", crate::checked!("gear.shaft.assign", assign))
        .icon("shaft_spline")
        .contract(&ASSIGN_CONTRACT)
        .output(output_schema_for::<ShaftRow>)
        .params("circle: [x, y, z] on the outside of a round face; occurrence?, body?, path?, name? → the shaft: name, diameter, length, axis"),
    CommandSpec::new("gear.shaft.remove", "Unassign Shaft", crate::checked!("gear.shaft.remove", remove))
        .icon("delete")
        .contract(&REMOVE_CONTRACT)
        .output(output_schema_for::<ShaftRemoved>)
        .params("shaft: name; refused while a gear pair is on it. The drawn part stays → removed"),
    CommandSpec::new("gear.train.list", "List Shafts and Gears", crate::checked!("gear.train.list", list))
        .icon("gear")
        .noundo()
        .contract(&LIST_CONTRACT)
        .output(output_schema_for::<TrainListResult>)
        .params("→ shafts: name, diameter, length, axis, problem; pairs: pair (id), input, output, gears, teeth, module, output_rpm, outdated"),
    CommandSpec::new("gear.pair.options", "List Gear Pairs That Fit", crate::checked!("gear.pair.options", options_command))
        .icon("gear")
        .noundo()
        .contract(&OPTIONS_CONTRACT)
        .output(output_schema_for::<PairOptionsResult>)
        .params("input, output: shaft names; input_rpm, output_rpm; helical? → distance, overlap, options: module, teeth, output_rpm…, best first"),
    CommandSpec::new("gear.pair.create", "Connect Shafts", crate::checked!("gear.pair.create", create))
        .icon("gear")
        .contract(&CREATE_CONTRACT)
        .output(output_schema_for::<PairRow>)
        .params(
            "input, output: names of two parallel shafts; input_rpm, output_rpm (the output turns against the input); helical?; option? \
             (of gear.pair.options, from 0); face_width? (mm) → pair, gears, teeth, module, output_rpm",
        ),
    CommandSpec::new("gear.pair.update", "Update Gears", crate::checked!("gear.pair.update", update))
        .icon("gear")
        .enabled(|s| if trains(s).pairs.is_empty() { Err("connect two shafts first".into()) } else { Ok(()) })
        .contract(&UPDATE_CONTRACT)
        .output(output_schema_for::<PairsUpdated>)
        .params("pair?: id (default: every pair whose shafts changed) → updated: the pairs that were rebuilt"),
];

/// The shafts and pairs a design holds.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
struct Trains {
    /// The joint origins that stand for shafts, by name.
    #[serde(default)]
    shafts: Vec<String>,
    #[serde(default)]
    pairs: Vec<Pair>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Pair {
    id: u64,
    input: String,
    output: String,
    input_rpm: f64,
    output_rpm: f64,
    helical: bool,
    power_w: Option<f64>,
    material: Option<String>,
    /// As given; none follows the module.
    face_width: Option<f64>,
    gears: [u64; 2],
    teeth: [u32; 2],
    normal_module: f64,
    module: f64,
    /// The shafts the gears were made for.
    fitted: [Fitted; 2],
}

/// What the gears depend on of a shaft.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
struct Fitted {
    point: [f64; 3],
    axis: [f64; 3],
    radius: f64,
    ends: [f64; 2],
}

impl Fitted {
    fn of(s: &ShaftSpan) -> Self {
        Self { point: [s.point.x, s.point.y, s.point.z], axis: [s.axis.x, s.axis.y, s.axis.z], radius: s.radius, ends: s.ends }
    }

    fn matches(&self, now: &Self) -> bool {
        let of = |f: &Self| f.point.into_iter().chain(f.axis).chain(f.ends).chain([f.radius]).collect::<Vec<_>>();
        of(self).iter().zip(of(now)).all(|(a, b)| (a - b).abs() < 1e-6)
    }
}

/// The design's shafts and pairs. A shaft whose origin was deleted, and a pair that lost a gear,
/// are gone.
fn trains(s: &Session) -> Trains {
    let mut t: Trains = s.doc.metadata.get(KEY).and_then(|v| serde_json::from_value(v.clone()).ok()).unwrap_or_default();
    t.shafts.retain(|name| s.doc.assembly.origins.iter().any(|o| &o.name == name));
    t.pairs.retain(|p| p.gears.iter().all(|g| s.doc.components.iter().any(|c| c.id == *g)));
    t
}

fn keep(s: &mut Session, t: &Trains, cmd: &str) -> Result<()> {
    let value = serde_json::to_value(t).map_err(|e| bad(cmd, e.to_string()))?;
    s.doc_mut().metadata.set(Owner::Design, KEY, value).map_err(|e| bad(cmd, e.to_string()))?;
    Ok(())
}

fn reply(cmd: &str, r: impl Serialize) -> Result<Value> {
    serde_json::to_value(r).map_err(|e| bad(cmd, e.to_string()))
}

/// The names of the design's shafts, for a form.
pub fn shaft_names(s: &Session) -> Vec<String> {
    trains(s).shafts
}

/// How many pairs no longer fit their shafts.
pub fn outdated_pairs(s: &Session) -> usize {
    let t = trains(s);
    t.pairs.iter().filter(|p| outdated(s, p)).count()
}

fn shaft(s: &Session, name: &str, cmd: &str) -> Result<ShaftSpan> {
    if !trains(s).shafts.iter().any(|n| n == name) {
        return Err(bad(cmd, format!("no shaft `{name}`: assign one with gear.shaft.assign")));
    }
    let origin = s.doc.assembly.origins.iter().find(|o| o.name == name).ok_or_else(|| bad(cmd, format!("no shaft `{name}`")))?;
    s.doc.origin_shaft(&s.model.state(), &origin.origin).map_err(|e| bad(cmd, format!("{name}: {e}")))
}

fn outdated(s: &Session, p: &Pair) -> bool {
    [&p.input, &p.output].iter().zip(&p.fitted).any(|(name, was)| shaft(s, name, "").map_or(true, |now| !was.matches(&Fitted::of(&now))))
}

fn row(s: &Session, p: &Pair) -> PairRow {
    PairRow {
        pair: p.id,
        input: p.input.clone(),
        output: p.output.clone(),
        gears: p.gears,
        teeth: p.teeth,
        module: p.module,
        output_rpm: p.input_rpm * f64::from(p.teeth[0]) / f64::from(p.teeth[1].max(1)),
        outdated: outdated(s, p),
    }
}

fn shaft_row(s: &Session, name: &str) -> ShaftRow {
    match shaft(s, name, "gear.train.list") {
        Ok(span) => ShaftRow {
            name: name.into(),
            diameter: Some(2.0 * span.radius),
            length: Some((span.ends[1] - span.ends[0]).abs()),
            axis: Some([span.axis.x, span.axis.y, span.axis.z]),
            problem: None,
        },
        Err(e) => ShaftRow { name: name.into(), diameter: None, length: None, axis: None, problem: Some(e.to_string()) },
    }
}

/// Runs `make` on a copy of the session and takes it over only whole, as one step.
pub(super) fn whole(s: &mut Session, make: impl FnOnce(&mut Session) -> Result<Value>) -> Result<Value> {
    let mut computed = s.scratch();
    let result = make(&mut computed)?;
    computed.undo.clear();
    computed.active_component = s.active_component;
    computed.active_occurrence_path = s.active_occurrence_path.clone();
    computed.active_sketch = s.active_sketch.filter(|id| computed.doc.feature(*id).is_some());
    s.accept_computed(computed)?;
    Ok(result)
}

fn assign(s: &mut Session, p: &Value) -> Result<Value> {
    whole(s, |s| {
        let cmd = "gear.shaft.assign";
        s.refresh();
        let mut t = trains(s);
        let taken = |n: &str| s.doc.assembly.origins.iter().any(|o| o.name == n);
        let name = match str_(p, "name").map(str::trim).filter(|n| !n.is_empty()) {
            Some(n) => n.to_string(),
            None => (1..).map(|k| format!("Shaft {k}")).find(|n| !taken(n)).unwrap_or_default(),
        };
        let mut origin = json!({"name": name, "circle": p.get("circle")});
        for key in ["occurrence", "body", "path"] {
            if let Some(v) = p.get(key).filter(|v| !v.is_null()) {
                origin[key] = v.clone();
            }
        }
        s.execute("joint.origin", &origin)?;
        let made = s.doc.assembly.origins.iter().find(|o| o.name == name).map(|o| o.origin.clone()).ok_or_else(|| bad(cmd, "no origin was made"))?;
        let Snap::CircleCenter { face: Some(face), .. } = &made.snap else {
            return Err(bad(cmd, "pick the outside of a round face"));
        };
        if !made.inside.is_empty() {
            return Err(bad(cmd, "a part inside a repeated subassembly cannot be a shaft"));
        }
        s.doc.origin_shaft(&s.model.state(), &made).map_err(|e| bad(cmd, e.to_string()))?;
        let same = |n: &&String| {
            s.doc.assembly.origins.iter().any(|o| {
                &o.name == *n
                    && o.origin.occurrence == made.occurrence
                    && matches!(&o.origin.snap, Snap::CircleCenter { face: Some(f), .. } if f == face)
            })
        };
        if let Some(old) = t.shafts.iter().find(same) {
            return Err(bad(cmd, format!("this face is already {old}")));
        }
        t.shafts.push(name.clone());
        keep(s, &t, cmd)?;
        reply(cmd, shaft_row(s, &name))
    })
}

fn remove(s: &mut Session, p: &Value) -> Result<Value> {
    whole(s, |s| {
        let cmd = "gear.shaft.remove";
        let name = str_(p, "shaft").unwrap_or_default().to_string();
        let mut t = trains(s);
        if !t.shafts.contains(&name) {
            return Err(bad(cmd, format!("no shaft `{name}`")));
        }
        if t.pairs.iter().any(|p| p.input == name || p.output == name) {
            return Err(bad(cmd, format!("{name} carries gears: delete them first")));
        }
        s.execute("joint.delete", &json!({"origin": name}))?;
        t.shafts.retain(|n| *n != name);
        keep(s, &t, cmd)?;
        reply(cmd, ShaftRemoved { removed: name })
    })
}

fn list(s: &mut Session, _: &Value) -> Result<Value> {
    s.refresh();
    let t = trains(s);
    let shafts = t.shafts.iter().map(|n| shaft_row(s, n)).collect();
    let pairs = t.pairs.iter().map(|p| row(s, p)).collect();
    reply("gear.train.list", TrainListResult { shafts, pairs })
}

/// What a pair is asked for.
#[derive(Clone, Debug)]
struct Request {
    input: String,
    output: String,
    input_rpm: f64,
    output_rpm: f64,
    helical: bool,
    power_w: Option<f64>,
    material: Option<String>,
    face_width: Option<f64>,
}

impl Request {
    fn read(p: &Value, cmd: &str) -> Result<Self> {
        let name = |key: &str| str_(p, key).map(str::to_string).ok_or_else(|| bad(cmd, format!("`{key}` must be a shaft's name")));
        let speed = |key: &str| num(p, key).filter(|v| *v > 0.0).ok_or_else(|| bad(cmd, format!("`{key}` must be above 0")));
        let r = Self {
            input: name("input")?,
            output: name("output")?,
            input_rpm: speed("input_rpm")?,
            output_rpm: speed("output_rpm")?,
            power_w: match p.get("power_w") {
                None | Some(Value::Null) => None,
                Some(_) => Some(num(p, "power_w").filter(|w| *w > 0.).ok_or_else(|| bad(cmd, "power_w must be positive"))?),
            },
            material: str_(p, "material").map(str::to_owned),
            helical: bool_(p, "helical").unwrap_or(false),
            face_width: match p.get("face_width") {
                None | Some(Value::Null) => None,
                Some(_) => Some(num(p, "face_width").filter(|w| *w > 0.0).ok_or_else(|| bad(cmd, "`face_width` must be above 0"))?),
            },
        };
        super::kraftburg::material(r.material.as_deref()).map_err(|e| bad(cmd, e))?;
        if r.input == r.output {
            return Err(bad(cmd, "choose two different shafts"));
        }
        Ok(r)
    }

    /// The shafts, how they lie, and the pairs that fit between them.
    fn fitting(&self, s: &Session, cmd: &str) -> Result<([ShaftSpan; 2], Facing, Vec<GearPair>)> {
        let shafts = [shaft(s, &self.input, cmd)?, shaft(s, &self.output, cmd)?];
        let facing = gear_pair::facing(&shafts[0], &shafts[1]).map_err(|why| {
            bad(
                cmd,
                match why {
                    Apart::NotParallel => "the shafts are not parallel",
                    Apart::SameAxis => "the shafts lie on one axis",
                    Apart::NotSideBySide => "the shafts do not lie side by side anywhere along their length",
                },
            )
        })?;
        let wanted = Wanted {
            distance: facing.distance,
            ratio: self.input_rpm / self.output_rpm,
            bores: [shafts[0].radius, shafts[1].radius],
            helical: self.helical,
        };
        let mut found = gear_pair::options(&wanted, if self.power_w.is_some() { OPTIONS * 5 } else { OPTIONS });
        if self.power_w.is_some() {
            found.retain(|g| self.rating(g, &facing).is_some());
            // Satisfy the safety criteria first, then retain the fit and speed order.
            found.sort_by_key(|g| !self.rating(g, &facing).is_some_and(|r| r.margin >= 1.));
            found.truncate(OPTIONS);
        }
        Ok((shafts, facing, found))
    }
    fn rating(&self, g: &GearPair, f: &Facing) -> Option<gear_bridge::Rating> {
        let gear = |i: usize| gear_bridge::GearGeometry {
            teeth: g.teeth[i],
            module: g.normal_module,
            pressure_angle: 20_f64.to_radians(),
            profile_shift: g.profile_shift[i],
            helix: if i == 0 { g.helix_angle } else { -g.helix_angle }.to_radians(),
        };
        gear_bridge::rate(
            gear(0),
            gear(1),
            self.face_width.unwrap_or_else(|| (WIDTH * g.normal_module).min(f.overlap)),
            f.distance,
            self.input_rpm,
            self.power_w?,
            super::kraftburg::material(self.material.as_deref()).ok()?,
        )
    }
}

fn options_command(s: &mut Session, p: &Value) -> Result<Value> {
    s.refresh();
    reply("gear.pair.options", pair_options(s, p)?)
}

/// The pairs that fit what a form or a call asks for.
pub fn pair_options(s: &Session, p: &Value) -> Result<PairOptionsResult> {
    let cmd = "gear.pair.options";
    let request = Request::read(p, cmd)?;
    let (_, facing, found) = request.fitting(s, cmd)?;
    let options = found
        .iter()
        .map(|g| PairOption {
            safety: request.rating(g, &facing).map(|r| [r.bending, r.contact, r.tangential_n]),
            normal_module: g.normal_module,
            module: g.module,
            teeth: g.teeth,
            profile_shift: g.profile_shift,
            pressure_angle: g.pressure_angle,
            helix_angle: g.helix_angle,
            output_rpm: request.input_rpm / g.ratio(),
        })
        .collect();
    Ok(PairOptionsResult { distance: facing.distance, overlap: facing.overlap, options })
}

fn create(s: &mut Session, p: &Value) -> Result<Value> {
    whole(s, |s| {
        let cmd = "gear.pair.create";
        s.refresh();
        let request = Request::read(p, cmd)?;
        let option = p.get("option").and_then(Value::as_u64).unwrap_or(0);
        let mut t = trains(s);
        let id = t.pairs.iter().map(|p| p.id).max().unwrap_or(0) + 1;
        let pair = build(s, id, &request, |found| usize::try_from(option).ok().and_then(|i| found.get(i)).copied(), cmd)?;
        let out = row(s, &pair);
        t.pairs.push(pair);
        keep(s, &t, cmd)?;
        reply(cmd, out)
    })
}

/// Makes the gears, their joints and the link between them.
fn build(s: &mut Session, id: u64, r: &Request, choose: impl Fn(&[GearPair]) -> Option<GearPair>, cmd: &str) -> Result<Pair> {
    let (shafts, facing, found) = r.fitting(s, cmd)?;
    if found.is_empty() {
        return Err(bad(
            cmd,
            format!(
                "no {} gear pair fits {:.2} mm between the axes at this ratio with these shafts: change the distance, a speed or a diameter",
                if r.helical { "helical" } else { "spur" },
                facing.distance
            ),
        ));
    }
    let gear = choose(&found).ok_or_else(|| bad(cmd, format!("`option` must be below {}", found.len())))?;
    let width = r.face_width.unwrap_or_else(|| (WIDTH * gear.normal_module).min(facing.overlap));
    if width > facing.overlap + 1e-6 {
        return Err(bad(cmd, format!("the gears are {width:.2} mm wide, but the shafts share only {:.2} mm", facing.overlap)));
    }
    let names = [r.input.as_str(), r.output.as_str()];
    let seats = gear_pair::seats(&facing, gear.teeth, width);
    let active = s.active_component;
    s.execute("component.activate", &json!({"component": 0}))?;
    let mut gears = [0; 2];
    let mut joints = Vec::new();
    for (i, slot) in gears.iter_mut().enumerate() {
        let (seat, name) = (seats[i], names[i]);
        let made = s.execute(
            "gear.insert",
            &json!({
                "module": if r.power_w.is_some(){gear.normal_module}else{gear.module},
                "kraftburg":r.power_w.is_some(),
                "teeth": gear.teeth[i],
                "pressure_angle": if r.power_w.is_some(){20.}else{gear.pressure_angle},
                "face_width": width,
                "profile_shift": gear.profile_shift[i],
                "backlash": BACKLASH * gear.module,
                "bore_diameter": 2.0 * shafts[i].radius,
                "helix_angle": if i == 0 { gear.helix_angle } else { -gear.helix_angle },
                "name": format!("{name} Gear Z{}", gear.teeth[i]),
            }),
        )?;
        *slot = made["component"].as_u64().ok_or_else(|| bad(cmd, "the gear has no component"))?;
        let occurrence = made["occurrence"].clone();
        let (x, z, o) = (seat.tooth, seat.axis, seat.origin);
        let y = solidcraft_doc::joints::frame_of(Vec3::ZERO, z, Some(x)).map(|m| m[1]).ok_or_else(|| bad(cmd, "the shaft has no direction"))?;
        let matrix = [x.x, y[0], z.x, o.x, x.y, y[1], z.y, o.y, x.z, y[2], z.z, o.z];
        s.execute("occurrence.move", &json!({"occurrence": occurrence, "to_matrix": matrix, "space": "world", "tolerance": 1e-6}))?;
        let on = s.doc.assembly.origins.iter().find(|o| o.name == name).map_or(0, |o| o.origin.occurrence);
        let joint = s.execute(
            "joint.as_built",
            &json!({
                "type": "revolute",
                "a": occurrence,
                "b": on,
                "at": {"occurrence": occurrence, "point": [o.x, o.y, o.z], "z": [z.x, z.y, z.z]},
                "name": format!("{name} Gear"),
            }),
        )?;
        joints.push(joint["joint"].clone());
    }
    s.execute("joint.gear", &json!({"a": joints.first(), "b": joints.get(1), "ra": gear.teeth[0], "rb": gear.teeth[1]}))?;
    s.execute("component.activate", &json!({"component": active}))?;
    Ok(Pair {
        id,
        input: r.input.clone(),
        output: r.output.clone(),
        input_rpm: r.input_rpm,
        output_rpm: r.output_rpm,
        helical: r.helical,
        power_w: r.power_w,
        material: r.material.clone(),
        face_width: r.face_width,
        gears,
        teeth: gear.teeth,
        normal_module: gear.normal_module,
        module: gear.module,
        fitted: [Fitted::of(&shafts[0]), Fitted::of(&shafts[1])],
    })
}

fn update(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "gear.pair.update";
    s.refresh();
    let one = p.get("pair").and_then(Value::as_u64);
    let t = trains(s);
    if let Some(id) = one
        && !t.pairs.iter().any(|p| p.id == id)
    {
        return Err(bad(cmd, format!("no gear pair {id}")));
    }
    let old: Vec<Pair> = t.pairs.iter().filter(|p| one.map_or_else(|| outdated(s, p), |id| p.id == id)).cloned().collect();
    if old.is_empty() {
        return reply(cmd, PairsUpdated { updated: Vec::new() });
    }
    whole(s, |s| {
        let mut t = t;
        let mut updated = Vec::new();
        for was in old {
            for gear in was.gears {
                s.execute("component.delete", &json!({"component": gear}))?;
            }
            s.refresh();
            let request = Request {
                input: was.input.clone(),
                output: was.output.clone(),
                input_rpm: was.input_rpm,
                output_rpm: was.output_rpm,
                helical: was.helical,
                power_w: was.power_w,
                material: was.material.clone(),
                face_width: was.face_width,
            };
            // The module that was chosen stays while it fits.
            let same = |found: &[GearPair]| found.iter().find(|g| g.normal_module == was.normal_module).or_else(|| found.first()).copied();
            let pair = build(s, was.id, &request, same, cmd)?;
            updated.push(row(s, &pair));
            if let Some(slot) = t.pairs.iter_mut().find(|p| p.id == pair.id) {
                *slot = pair;
            }
        }
        keep(s, &t, cmd)?;
        reply(cmd, PairsUpdated { updated })
    })
}
