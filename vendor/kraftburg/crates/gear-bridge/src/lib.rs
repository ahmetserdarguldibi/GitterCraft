//! Headless access to the same geometry, analysis and synthesis as gear-app.
//! Normal module in mm, normal pressure and helix angles in radians.
use gear_analysis::{
    Analysis, power,
    strength::{Operation, analyze_pair, torque},
};
pub use gear_core::*;
pub mod assembly;
use gear_geometry::drives::{ring_root_radius, ring_tip_radius};
use serde::{Deserialize, Serialize};

pub fn diameters(g: GearGeometry, ring: bool) -> [f64; 4] {
    let (tip, root) = if ring { (ring_tip_radius(&g), ring_root_radius(&g)) } else { (g.tip_radius(), g.root_radius()) };
    [g.pitch_radius(), g.base_radius(), tip, root].map(|r| 2. * r)
}
pub fn profile(g: GearGeometry, ring: bool, n: u32, clearance: f64, backlash: f64) -> Result<Vec<[f64; 2]>, &'static str> {
    if !(6..=1000).contains(&g.teeth)
        || !(2..=64).contains(&n)
        || !(g.module > 0. && g.module <= 1000.)
        || !(g.pressure_angle > 0. && g.pressure_angle <= 35f64.to_radians())
        || g.helix.abs() > std::f64::consts::FRAC_PI_4
        || !(-2.0..=2.0).contains(&g.profile_shift)
        || (ring && g.profile_shift != 0.)
        || diameters(g, ring).iter().any(|d| !d.is_finite() || *d <= 0.)
    {
        return Err("Invalid Kraftburg tooth geometry");
    }
    if clearance != 0.25 {
        return Err("Kraftburg requires a clearance coefficient of 0.25");
    }
    let curves = sections(g, ring, n, backlash);
    if curves.is_empty() || curves.iter().any(|c| c.len() < 2 || c.iter().any(|p| !p.x.is_finite() || !p.y.is_finite())) {
        return Err("Invalid Kraftburg profile");
    }
    Ok(curves
        .into_iter()
        .flat_map(|mut c| {
            c.pop();
            c
        })
        .map(|p| [p.x, p.y])
        .collect())
}

pub fn sections(g: GearGeometry, ring: bool, n: u32, backlash: f64) -> Vec<Vec<Point>> {
    if !(6..=1000).contains(&g.teeth) || !(2..=64).contains(&n) {
        return vec![];
    }
    if ring { gear_geometry::drives::ring_outline_curves(&g, n as usize, backlash) } else { g.outline_curves(n as usize, backlash) }
}
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Rating {
    pub bending: f64,
    pub contact: f64,
    pub tangential_n: f64,
    pub margin: f64,
}
pub fn rate(a: GearGeometry, b: GearGeometry, width: f64, distance: f64, rpm: f64, watts: f64, material: Material) -> Option<Rating> {
    let op = Operation { torque: torque(watts, rpm), rpm, material, load: LoadKind::default(), reversed: [false; 2] };
    let gear = |geom| Gear::loose(GearKind::Cylindrical, geom, width);
    let (force, [x, y]) = analyze_pair(&gear(a), &gear(b), distance, &op)?;
    Some(Rating {
        bending: x.bending.min(y.bending),
        contact: x.contact.min(y.contact),
        tangential_n: force.tangential,
        margin: x.margin().min(y.margin()),
    })
}

/// Optional worksheet outputs with externally supplied, sourced factors.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FactorStress {
    pub gear: u32,
    pub source: String,
    pub iso_mpa: Option<[f64; 2]>,
    pub agma_d04_mpa: Option<[f64; 2]>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Summary {
    pub teeth: Vec<u32>,
    pub rack: bool,
    pub housing_mm: Option<[f64; 3]>,
    pub factors: Vec<FactorStress>,
    pub rpm: Option<f64>,
    pub bending: Option<f64>,
    pub contact: Option<f64>,
    pub loss_w: Option<f64>,
    pub efficiency: Option<f64>,
    pub life_hours: Option<f64>,
    pub bending_mpa: Option<f64>,
    pub contact_mpa: Option<f64>,
    pub warnings: usize,
}
pub fn summary(project: &Project) -> Summary {
    let (m, s) = (&project.mechanism, &project.spec);
    let motion = Motion::solve(m, s);
    let analysis = Analysis::new(m, s, &motion);
    let loss_w = power::solve(m, s, &motion).ok().map(|f| f.values().map(|v| v.loss_w).sum());
    let power_in: f64 = s.inputs.iter().filter_map(|i| i.power_w).sum();
    let efficiency = loss_w.filter(|_| power_in > 0. && s.inputs.iter().all(|i| i.power_w.is_some())).map(|w| 1. - w / power_in);
    let life_hours = if m.duty.is_empty() || m.duty.len() > 128 {
        None
    } else {
        m.duty.iter().map(|step| power::evaluate_step(m, s, step)).collect::<Result<Vec<_>, _>>().ok().and_then(|steps| {
            m.gears
                .iter()
                .map(|g| gear_analysis::fatigue::estimate(m, g, &steps).map(|d| d.hours))
                .collect::<Result<Vec<_>, _>>()
                .ok()?
                .into_iter()
                .reduce(f64::min)
        })
    };
    let rpm = m.shafts.iter().find(|s| s.role == ShaftRole::Output(0)).and_then(|s| motion.speed(s.id));
    let mut factors = Vec::new();
    for (mesh, f) in &analysis.meshes {
        let (Some(a), Some(b)) = (m.gear(mesh.driver), m.gear(mesh.driven)) else {
            continue;
        };
        if mesh_issue(m, *mesh).is_some() {
            continue;
        }
        let Some(reference) = gear_analysis::rating::Reference::new(a, b, s.material, f.tangential, f.normal) else {
            continue;
        };
        for g in [a, b] {
            if let Some(r) = g.rating.as_ref() {
                let iso_mpa = reference.iso(r).map(|v| [v.root, v.flank]);
                let agma_d04_mpa = reference.agma_d04(r).map(|v| [v.root, v.flank]);
                if iso_mpa.is_some() || agma_d04_mpa.is_some() {
                    factors.push(FactorStress { gear: g.id.0, source: r.source.clone(), iso_mpa, agma_d04_mpa });
                }
            }
        }
    }
    Summary {
        factors,
        housing_mm: gear_analysis::mechanical::shell(m, assembly::GAP, assembly::WALL),
        rack: m.gears.iter().any(|g| g.kind == GearKind::Rack),
        teeth: m.gears.iter().map(|g| g.geometry.teeth).collect(),
        rpm,
        loss_w,
        efficiency,
        life_hours,
        bending_mpa: analysis.gears.values().map(|r| r.bending_stress).reduce(f64::max),
        contact_mpa: analysis.gears.values().map(|r| r.contact_stress).reduce(f64::max),
        bending: analysis.gears.values().map(|r| r.bending).reduce(f64::min),
        contact: analysis.gears.values().map(|r| r.contact).reduce(f64::min),
        warnings: motion.conflicts.len() + m.meshes.iter().filter(|e| mesh_issue(m, **e).is_some()).count(),
    }
}

pub fn design(
    input: f64,
    output: f64,
    watts: f64,
    material: Material,
    drive: Drive,
    distance: Option<f64>,
    module: Option<f64>,
) -> Result<Vec<Project>, String> {
    if ![input, output, watts].iter().all(|n| (0.001..=1e7).contains(n))
        || !(0.001..=1000.).contains(&(input / output))
        || distance.is_some_and(|n| !(0.1..=1e5).contains(&n))
        || module.is_some_and(|n| !(0.01..=100.).contains(&n))
    {
        return Err("Invalid speed, power, shaft distance or normal module".into());
    }
    let mut spec = DesignSpec { material, module, ..Default::default() };
    let motor = spec.inputs.first_mut().ok_or("Missing motor")?;
    motor.rpm = input;
    motor.power_w = Some(watts);
    motor.position = distance.map(|_| Point::default());
    let load = spec.outputs.first_mut().ok_or("Missing output")?;
    load.rpm = output;
    load.drive = drive;
    load.position = distance.map(|x| Point::new(x, 0.));
    Ok(gear_synth::synthesize(&spec, 5).map_err(|e| e.to_string())?.into_iter().map(|c| Project::new(spec.clone(), c.mechanism)).collect())
}

pub fn read(data: &str) -> Result<Project, String> {
    if data.len() > 2_000_000 {
        return Err("Project exceeds 2 MB".into());
    }
    let raw: serde_json::Value = serde_json::from_str(data).map_err(|e| e.to_string())?;
    for (key, limit) in [("gears", 32), ("shafts", 32), ("meshes", 64), ("duty", 128)] {
        if raw["mechanism"][key].as_array().is_some_and(|v| v.len() > limit) {
            return Err(format!("Too many {key} for CAD import"));
        }
    }
    let p = Project::from_json(data).map_err(|e| e.to_string())?;
    let m = &p.mechanism;
    if !p.imports.is_empty()
        || m.gears.is_empty()
        || m.gears.len() > 32
        || m.shafts.len() > 32
        || m.meshes.len() > 64
        || m.shafts.iter().any(|s| {
            s.standalone.is_some()
                || s.mounted.is_some()
                || s.frame.is_some()
                || s.face_mate.is_some()
                || s.position.x.abs() > 1e6
                || s.position.y.abs() > 1e6
        })
        || m.gears.iter().any(|g| {
            !matches!(
                g.kind,
                GearKind::Cylindrical
                    | GearKind::Herringbone
                    | GearKind::Ring
                    | GearKind::PlanetSet { planets: 2..=12 }
                    | GearKind::Rack
                    | GearKind::BevelPinion { .. }
                    | GearKind::BevelWheel { .. }
                    | GearKind::Worm { .. }
                    | GearKind::WormWheel
            ) || !(1..=1000).contains(&g.geometry.teeth)
                || g.face_width > 1e5
                || g.layer.unsigned_abs() > 10000
                || g.geometry.module > 1000.
                || g.geometry.profile_shift.abs() > 2.
        })
    {
        return Err("Unsupported shaft frame, imported body, gear type or dimensions".into());
    }
    Ok(p)
}

/// CAD sweeps start at the lower face. Kraftburg locates gears by mid-plane.
pub fn matrix(project: &Project, gear: &Gear) -> Result<[f64; 12], String> {
    let m = &project.mechanism;
    let pos = m.gear_position(gear.id).ok_or("Missing position")?;
    let z = m.layer_positions().get(&gear.layer).copied().ok_or("Missing layer")? - gear.face_width / 2.;
    let angle = Motion::solve(m, &project.spec).gear_angle(m, gear.id, 0.)
        - gear.geometry.helix.tan() * gear.face_width / (2. * gear.geometry.pitch_radius());
    let (s, c) = angle.sin_cos();
    let [x, y, z, o] = [[c, s, 0.], [-s, c, 0.], [0., 0., 1.], [pos.x, pos.y, z]].map(|v| m.turn.apply(v));
    Ok([x[0], y[0], z[0], o[0], x[1], y[1], z[1], o[1], x[2], y[2], z[2], o[2]])
}
#[test]
fn reduction_round_trip() {
    let variants = design(1500., 300., 150., Material::Steel, Drive::Spur, None, None).unwrap();
    let p = read(&variants[0].to_json().unwrap()).unwrap();
    let report = summary(&p);
    assert!((report.rpm.unwrap().abs() - 300.).abs() <= 3.);
    assert!(report.bending.is_some() && report.contact.is_some());
}

#[test]
fn solid_gear_on_a_virtual_axis_keeps_a_zero_bore() {
    let mut m = Mechanism::default();
    let shaft = m.add_shaft("x", ShaftRole::Input(0), Point::default(), true);
    let id = m.add_gear(shaft, GearGeometry { teeth: 24, module: 2., pressure_angle: 20_f64.to_radians(), helix: 0., profile_shift: 0. }, 10., 0);
    m.shaft_mut(shaft).unwrap().axis_only = true;
    m.gear_mut(id).unwrap().sizes.bore = Some(0.);
    let p = Project::new(DesignSpec::default(), m);
    let p = read(&p.to_json().unwrap()).unwrap();
    assert_eq!(p.mechanism.body(&p.mechanism.gears[0]).bore, 0.);
}
