//! Kraftburg works with project contents. Only interactive UI may access files.
use super::CommandSpec;
use crate::{
    Result, Session,
    params::bad,
    schema::{
        TypedContract,
        gear_train::{DesignRequest, ExportRequest, ProjectRequest, ProjectResult},
        output_schema_for,
    },
};
use gear_bridge::{self as rg, Drive, GearKind, Material, Project};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use solidcraft_doc::metadata::Owner;
const DESIGN: TypedContract<DesignRequest> = TypedContract::new();
const APPLY: TypedContract<ProjectRequest> = TypedContract::new();
const EXPORT: TypedContract<ExportRequest> = TypedContract::new();
const KEY: &str = "org.gittercraft.kraftburg";
pub static COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("gear.design", "Design Gearbox", crate::checked!("gear.design", design))
        .icon("gear")
        .noundo()
        .contract(&DESIGN)
        .output(output_schema_for::<Vec<ProjectResult>>)
        .params("input_rpm, output_rpm, power_w, material?, drive?, distance?, module? → Kraftburg alternatives"),
    CommandSpec::new("gear.project", "Kraftburg", crate::checked!("gear.project", apply))
        .at("GEAR", "GEARS")
        .icon("gear")
        .contract(&APPLY)
        .output(output_schema_for::<ProjectResult>)
        .params("project: Kraftburg JSON text, link?: source label, update?: replace matching gears in place"),
    CommandSpec::new("gear.export", "Export Kraftburg", crate::checked!("gear.export", export))
        .icon("gear")
        .noundo()
        .contract(&EXPORT)
        .output(output_schema_for::<ProjectResult>)
        .params("component? → Kraftburg project text and rating"),
];
pub fn diameters(module: f64, teeth: u32, angle: f64, shift: f64, helix: f64, ring: bool) -> Option<[f64; 4]> {
    let d = rg::diameters(
        rg::GearGeometry {
            module,
            teeth,
            pressure_angle: angle.to_radians(),
            profile_shift: if ring { 0. } else { shift },
            helix: helix.to_radians(),
        },
        ring,
    );
    d.iter().all(|v| v.is_finite() && *v > 0.).then_some(d)
}
pub(super) fn material(m: Option<&str>) -> std::result::Result<Material, &'static str> {
    match m.unwrap_or("steel") {
        "steel" => Ok(Material::Steel),
        "pom" => Ok(Material::Pom),
        "brass" => Ok(Material::Brass),
        "plastic" => Ok(Material::PrintedPlastic),
        _ => Err("Choose steel, brass, pom or plastic"),
    }
}
fn result(p: &Project, components: Vec<u64>, link: Option<String>) -> Result<ProjectResult> {
    Ok(ProjectResult { project: p.to_json().map_err(|e| bad("gear.project", e.to_string()))?, report: json!(rg::summary(p)), components, link })
}
pub fn alternatives(v: &Value) -> Result<Vec<ProjectResult>> {
    let cmd = "gear.design";
    let q: DesignRequest = serde_json::from_value(v.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let drive = match q.drive.as_deref().unwrap_or("spur") {
        "spur" => Drive::Spur,
        "helical" => Drive::Helical,
        "herringbone" => Drive::Herringbone,
        "internal" => Drive::Internal,
        "planetary" => Drive::Planetary,
        "worm" => Drive::Worm,
        "bevel" => Drive::Bevel,
        "rack" => Drive::Rack,
        _ => return Err(bad(cmd, "Unknown drive")),
    };
    let options =
        rg::design(q.input_rpm, q.output_rpm, q.power_w, material(q.material.as_deref()).map_err(|e| bad(cmd, e))?, drive, q.distance, q.module)
            .map_err(|e| bad(cmd, e))?
            .iter()
            .filter(|p| {
                q.max_mm.is_none_or(|limits| {
                    rg::assembly::case_bounds(p).is_some_and(|[lo, hi]| (0..3).all(|i| limits[i] == 0. || hi[i] - lo[i] <= limits[i]))
                })
            })
            .map(|p| result(p, vec![], None))
            .collect::<Result<Vec<_>>>()?;
    if options.is_empty() {
        return Err(bad(cmd, "No candidate fits the requested housing limits"));
    }
    Ok(options)
}
fn design(_: &mut Session, v: &Value) -> Result<Value> {
    Ok(json!(alternatives(v)?))
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct Binding {
    project: String,
    link: Option<String>,
    parts: Vec<(u32, u64, u64)>,
}
fn bindings(s: &Session) -> Result<Vec<Binding>> {
    s.doc
        .metadata
        .get(KEY)
        .or_else(|| s.doc.metadata.get("org.gittercraft.rustgear"))
        .map(|v| serde_json::from_value(v["projects"].clone()).map_err(|e| bad("gear.project", e.to_string())))
        .unwrap_or_else(|| Ok(vec![]))
}
fn apply(s: &mut Session, v: &Value) -> Result<Value> {
    let cmd = "gear.project";
    let q: ProjectRequest = serde_json::from_value(v.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let project = rg::read(&q.project).map_err(|e| bad(cmd, e))?;
    let with_case = q.housing.unwrap_or_default();
    if with_case && (q.assembly != Some(true) || rg::assembly::special(&project)) {
        return Err(bad(cmd, "A housing requires a cylindrical shaft assembly"));
    }
    let mut all = bindings(s)?;
    let link = q.link.filter(|n| !n.trim().is_empty());
    if link.is_some() && q.assembly == Some(true) {
        return Err(bad(cmd, "Linked gears cannot include generated shaft constraints"));
    }
    let previous = link.as_ref().and_then(|l| all.iter().position(|b| b.link.as_ref() == Some(l)));
    if q.update.unwrap_or_default() != previous.is_some() {
        return Err(bad(cmd, "Choose Update for an existing link or Import for a new one"));
    }
    let old = previous.and_then(|i| all.get(i)).cloned();
    if rg::assembly::special(&project) {
        if link.is_some() {
            return Err(bad(cmd, "Special drives are imported as STEP solids. Clear Link to source."));
        }
        return super::gear_train::whole(s, |s| {
            let step = rg::assembly::generate(&project).map_err(|e| bad(cmd, e))?;
            let options = super::file::step_options(&json!({}), cmd)?;
            let reply = super::file::add_step_bytes(s, "Kraftburg.step", Some("Kraftburg"), &options, step.as_bytes(), None)?;
            let id = reply["component"].as_u64().ok_or_else(|| bad(cmd, "Kraftburg STEP import did not return a component"))?;
            let out = result(&project, vec![id], None)?;
            all.push(Binding { project: serde_json::to_string(&project).map_err(|e| bad(cmd, e.to_string()))?, parts: vec![(0, id, 0)], link: None });
            s.doc_mut().metadata.set(Owner::Design, KEY, json!({"projects":all})).map_err(|e| bad(cmd, e.to_string()))?;
            Ok(json!(out))
        });
    }
    let m = &project.mechanism;
    if let Some(b) = &old {
        let original = rg::read(&b.project).map_err(|e| bad(cmd, e))?;
        if b.parts.len() != m.gears.len()
            || original.mechanism.meshes != m.meshes
            || m.gears.iter().any(|g| original.mechanism.gear(g.id).is_none_or(|a| a.shaft != g.shaft))
        {
            return Err(bad(cmd, "The train topology changed. Import it separately."));
        }
    }
    super::gear_train::whole(s, |s| {
        s.execute("component.activate", &json!({"component":0}))?;
        let mut parts = vec![];
        for g in &m.gears {
            let a = g.geometry;
            let ring = g.kind == GearKind::Ring;
            let mut params = json!({"kraftburg":true,"module":a.module,"pressure_angle":a.pressure_angle.to_degrees(),"teeth":a.teeth,"helix_angle":a.helix.to_degrees(),"face_width":g.face_width,"profile_shift":a.profile_shift,"internal":ring,"double_helical":g.kind==GearKind::Herringbone,"rim_thickness":if ring{g.rim()}else{0.},"bore_diameter":if ring{0.}else{2.*m.body(g).bore},"flank_points":5});
            let (component, occurrence) = if let Some(b) = &old {
                let &(_, c, o) = b.parts.iter().find(|(id, _, _)| *id == g.id.0).ok_or_else(|| bad(cmd, "Missing linked gear"))?;
                params["component"] = json!(c);
                s.execute("gear.edit", &params)?;
                (c, o)
            } else {
                params["name"] = json!(g.name);
                let made = s.execute("gear.insert", &params)?;
                (
                    made["component"].as_u64().ok_or_else(|| bad(cmd, "Missing component"))?,
                    made["occurrence"].as_u64().ok_or_else(|| bad(cmd, "Missing occurrence"))?,
                )
            };
            let matrix = rg::matrix(&project, g).map_err(|e| bad(cmd, e))?;
            s.execute("occurrence.move", &json!({"occurrence":occurrence,"to_matrix":matrix,"space":"world","tolerance":1e-6}))?;
            parts.push((g.id.0, component, occurrence));
        }
        if q.assembly == Some(true) {
            assemble(s, &project, &parts, with_case)?;
            if with_case {
                let step = rg::assembly::housing(&project).map_err(|e| bad(cmd, e))?;
                let opts = super::file::step_options(&json!({}), cmd)?;
                super::file::add_step_bytes(s, "Housing.step", Some("Kraftburg housing"), &opts, step.as_bytes(), None)?;
            }
        }
        let out = result(&project, parts.iter().map(|p| p.1).collect(), link.clone())?;
        let b = Binding { project: serde_json::to_string(&project).map_err(|e| bad(cmd, e.to_string()))?, parts, link };
        if let Some(slot) = previous.and_then(|i| all.get_mut(i)) {
            *slot = b
        } else {
            all.push(b)
        }
        s.doc_mut().metadata.set(Owner::Design, KEY, json!({"projects":all})).map_err(|e| bad(cmd, e.to_string()))?;
        Ok(json!(out))
    })
}

pub fn current(s: &Session, component: Option<u64>) -> Result<ProjectResult> {
    let cmd = "gear.export";
    let all = bindings(s)?;
    let b = all.iter().rev().find(|b| component.is_none_or(|c| b.parts.iter().any(|p| p.1 == c)));
    let (mut project, parts, link) = if let Some(b) = b {
        (rg::read(&b.project).map_err(|e| bad(cmd, e))?, b.parts.clone(), b.link.clone())
    } else {
        let c = component.ok_or_else(|| bad(cmd, "Select a gear or insert a gearbox first"))?;
        let mut m = rg::Mechanism::default();
        let shaft = m.add_shaft("Input", rg::ShaftRole::Input(0), rg::Point::default(), true);
        if let Some(axis) = m.shaft_mut(shaft) {
            axis.axis_only = true;
        }
        let id =
            m.add_gear(shaft, rg::GearGeometry { teeth: 20, module: 1., pressure_angle: 20_f64.to_radians(), profile_shift: 0., helix: 0. }, 10., 0);
        (Project::new(rg::DesignSpec::default(), m), vec![(id.0, c, 0)], None)
    };
    if rg::assembly::special(&project) {
        if !parts.iter().all(|p| s.doc.components.iter().any(|c| c.id == p.1)) {
            return Err(bad(cmd, "Missing imported assembly"));
        }
        return result(&project, parts.iter().map(|p| p.1).collect(), link);
    }
    for &(id, c, _) in &parts {
        let saved = s.doc.gears.get(&c).ok_or_else(|| bad(cmd, "Missing CAD gear"))?;
        if (!saved.kraftburg && saved.helix_angle != 0.) || saved.clearance != 0.25 || saved.bore_offset != 0. || saved.backlash != 0. {
            return Err(bad(cmd, "Export requires normal helical dimensions, standard clearance, zero backlash and a concentric bore"));
        }
        let g = project.mechanism.gear_mut(rg::GearId(id)).ok_or_else(|| bad(cmd, "Missing Kraftburg gear"))?;
        g.geometry = rg::GearGeometry {
            teeth: saved.teeth,
            module: saved.module,
            pressure_angle: saved.pressure_angle.to_radians(),
            profile_shift: saved.profile_shift,
            helix: saved.helix_angle.to_radians(),
        };
        g.kind = if saved.internal {
            GearKind::Ring
        } else if saved.double_helical {
            GearKind::Herringbone
        } else {
            GearKind::Cylindrical
        };
        g.face_width = saved.face_width;
        if saved.internal {
            g.sizes.bore = None;
            g.sizes.rim = Some(saved.rim_thickness)
        } else {
            g.sizes.bore = Some(saved.bore_diameter)
        }
    }
    let out = result(&project, parts.iter().map(|p| p.1).collect(), link)?;
    rg::read(&out.project).map_err(|e| bad(cmd, e))?;
    Ok(out)
}
fn export(s: &mut Session, v: &Value) -> Result<Value> {
    Ok(json!(current(s, v["component"].as_u64())?))
}

pub fn inspect(data: &str) -> Result<ProjectResult> {
    let p = rg::read(data).map_err(|e| bad("gear.project", e))?;
    result(&p, vec![], None)
}

/// A rigid group per shaft, one revolute at its axis, and one ratio per mesh.
fn assemble(s: &mut Session, p: &Project, parts: &[(u32, u64, u64)], with_case: bool) -> Result<()> {
    let cmd = "gear.project";
    let mut joints = std::collections::BTreeMap::new();
    let m = &p.mechanism;
    for shaft in &m.shafts {
        let mut wheels = m.gears.iter().filter(|g| g.shaft == shaft.id);
        let Some(first) = wheels.next() else { continue };
        let occ = |g: &rg::Gear| parts.iter().find(|v| v.0 == g.id.0).map(|v| v.2).ok_or_else(|| bad(cmd, "Missing gear occurrence"));
        let main = occ(first)?;
        let pose = rg::matrix(p, first).map_err(|e| bad(cmd, e))?;
        if let Some(axle) = rg::assembly::axle(p, shaft.id, with_case) {
            let shaft_part = s.execute("component.create", &json!({"name":shaft.name,"grounded":false}))?;
            s.execute("solid.cylinder", &json!({"diameter":axle.diameter,"height":axle.length,"axis":axle.axis,"base":axle.base,"operation":"new"}))?;
            s.execute("component.activate", &json!({"component":0}))?;
            s.execute("joint.as_built", &json!({"a":shaft_part["occurrence"],"b":main,"type":"rigid"}))?;
        }
        for wheel in wheels {
            s.execute("joint.as_built", &json!({"a":occ(wheel)?,"b":main,"type":"rigid"}))?;
        }
        let pin=s.execute("joint.as_built",&json!({"type":"revolute","a":main,"b":0,"at":{"occurrence":main,"point":[pose[3],pose[7],pose[11]],"z":[pose[2],pose[6],pose[10]]},"name":format!("Kraftburg {}",shaft.name)}))?;
        joints.insert(shaft.id, pin["joint"].clone());
    }
    for e in &m.meshes {
        let a = m.gear(e.driver).ok_or_else(|| bad(cmd, "Missing driver"))?;
        let b = m.gear(e.driven).ok_or_else(|| bad(cmd, "Missing wheel"))?;
        s.execute("joint.gear",&json!({"a":joints.get(&a.shaft),"b":joints.get(&b.shaft),"ra":a.geometry.teeth,"rb":b.geometry.teeth,"internal":a.kind==GearKind::Ring||b.kind==GearKind::Ring}))?;
    }
    Ok(())
}
