//! Shaft diameters and bearing loads.
//!
//! Each shaft is a steel beam on two bearings that sit right beside its outer
//! gears, or on one side of a gear that blocks the other side. How the outputs share the power is unknown. The loads are linear in
//! the shares, so the worst case is always all power going to one output; every
//! output is therefore calculated alone and the worst result is kept.

use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2, PI};

use gear_core::kind::cones;
use gear_core::{DesignSpec, Gear, GearId, GearKind, Mechanism, Motion, Point, Problem, Relation, ShaftId, ShaftRole, check, relation, relayout};

use crate::Analysis;
use crate::strength::{Forces, cone, shaft_pull};

/// Bending stress allowed in a rotating shaft of plain steel, in MPa. A low
/// value that leaves room for keyways and shoulders.
pub const SHAFT_STRESS: f64 = 50.0;

/// Life used for the bearing rating, in hours.
pub const BEARING_HOURS: f64 = 10_000.0;

/// Largest bore relative to the root circle; more leaves too little material
/// under the teeth.
const MAX_BORE: f64 = 0.75;

/// Preferred shaft diameters in mm; ball bearings exist for all of them.
const DIAMETERS: [f64; 34] = [
    3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 15.0, 17.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0, 60.0, 65.0, 70.0, 75.0, 80.0, 85.0, 90.0, 95.0,
    100.0, 110.0, 120.0, 130.0, 140.0, 150.0, 160.0, 180.0, 200.0,
];

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ShaftLoad {
    /// Largest bending moment in N·mm.
    pub moment: f64,
    /// Smallest diameter that is strong enough, in mm.
    pub required_diameter: f64,
    /// Largest load on each of the two bearings in N.
    pub bearings: [f64; 2],
    /// Dynamic load rating C, in N, that the more loaded ball bearing needs.
    pub bearing_rating: f64,
    /// Distance between the bearings in mm.
    pub span: f64,
    /// The shaft is at least as thick as required.
    pub is_strong: bool,
    /// The smallest gear on the shaft keeps enough material around the bore.
    pub fits_gears: bool,
}

impl ShaftLoad {
    pub fn is_enough(&self) -> bool {
        self.is_strong && self.fits_gears
    }
}

/// Smallest preferred diameter that is at least `required`.
pub fn preferred_diameter(required: f64) -> f64 {
    DIAMETERS.into_iter().find(|d| *d >= required).unwrap_or_else(|| (required / 20.0).ceil() * 20.0)
}

pub(crate) fn shaft_loads(
    mechanism: &Mechanism,
    spec: &DesignSpec,
    motion: &Motion,
    analysis: &Analysis,
    simultaneous: bool,
) -> BTreeMap<ShaftId, ShaftLoad> {
    let layers = mechanism.layer_positions();
    let mut result = BTreeMap::new();
    let cases = if simultaneous {
        let mut case: BTreeMap<ShaftId, GearForces> = BTreeMap::new();
        for (mesh, forces) in &analysis.meshes {
            let (Some(a), Some(b)) = (mechanism.gear(mesh.driver), mechanism.gear(mesh.driven)) else {
                return result;
            };
            let Some([on_a, on_b]) = gear_loads(mechanism, motion, a, b, forces) else {
                return result;
            };
            case.entry(a.shaft).or_default().push(on_a);
            if b.kind != GearKind::Rack {
                case.entry(b.shaft).or_default().push(on_b);
            }
        }
        vec![case]
    } else {
        load_cases(mechanism, motion, analysis)
    };
    for case in cases {
        for (&id, forces) in &case {
            let load = shaft_load(mechanism, spec, motion, analysis, &layers, id, forces);
            result
                .entry(id)
                .and_modify(|worst: &mut ShaftLoad| {
                    worst.moment = worst.moment.max(load.moment);
                    worst.required_diameter = worst.required_diameter.max(load.required_diameter);
                    worst.bearing_rating = worst.bearing_rating.max(load.bearing_rating);
                    for (a, b) in worst.bearings.iter_mut().zip(load.bearings) {
                        *a = a.max(b);
                    }
                })
                .or_insert(load);
        }
    }
    for (&id, load) in &mut result {
        let diameter = 2.0 * mechanism.shaft_radius(id);
        let smallest_root = mechanism.gears.iter().filter(|g| g.shaft == id).map(|g| 2.0 * g.body_radius()).fold(f64::INFINITY, f64::min);
        load.is_strong = diameter >= load.required_diameter;
        load.fits_gears = diameter <= MAX_BORE * smallest_root;
    }
    result
}

/// Load of one gear on its shaft. The two force axes are perpendicular to the
/// shaft.
#[derive(Clone, Copy)]
struct GearLoad {
    gear: GearId,
    force: [f64; 2],
    /// Moment of the axial force, in N·mm.
    moment: f64,
}

type GearForces = Vec<GearLoad>;

/// For every output, the force on each gear along its power path.
fn load_cases(mechanism: &Mechanism, motion: &Motion, analysis: &Analysis) -> Vec<BTreeMap<ShaftId, GearForces>> {
    let outputs = mechanism.shafts.iter().filter(|s| matches!(s.role, ShaftRole::Output(_)));
    outputs
        .map(|output| {
            let mut case: BTreeMap<ShaftId, GearForces> = BTreeMap::new();
            let mut shaft = output.id;
            // Follow the power back to the input.
            while let Some((from, to)) = motion.feed(shaft) {
                let (Some(a), Some(b)) = (mechanism.gear(from), mechanism.gear(to)) else {
                    break;
                };
                let forces =
                    analysis.meshes.iter().find(|(mesh, _)| (mesh.driver, mesh.driven) == (from, to) || (mesh.driver, mesh.driven) == (to, from));
                if let Some((_, forces)) = forces
                    && let Some([on_a, on_b]) = gear_loads(mechanism, motion, a, b, forces)
                {
                    case.entry(a.shaft).or_default().push(on_a);
                    if b.kind != GearKind::Rack {
                        case.entry(b.shaft).or_default().push(on_b);
                    }
                }
                shaft = a.shaft;
            }
            case
        })
        .collect()
}

/// What `driver` and `driven` do to their shafts.
fn gear_loads(mechanism: &Mechanism, motion: &Motion, driver: &Gear, driven: &Gear, forces: &Forces) -> Option<[GearLoad; 2]> {
    let (a, b) = (mechanism.gear_position(driver.id)?, mechanism.gear_position(driven.id)?);
    let turn = motion.speed(driver.shaft)?.signum();
    let line = a.angle_to(b);
    let vector = |size: f64, angle: f64| [size * angle.cos(), size * angle.sin()];
    let add = |p: [f64; 2], q: [f64; 2]| [p[0] + q[0], p[1] + q[1]];
    let load = |gear: &Gear, force: [f64; 2], moment: f64| GearLoad { gear: gear.id, force, moment };
    let (ra, rb) = (driver.pitch_radius(), driven.pitch_radius());
    let Forces { tangential, radial, axial, .. } = *forces;
    if relation(driven.kind, driver.kind) == Some(Relation::Bevel) {
        // Wheel input. The canonical cone calculation takes pinion first.
        // Reproject the separating force onto both shafts: in the full-load
        // envelope the supplied components refer to the pinion, whereas in
        // an operating result they refer to the wheel.
        let pinion = driven;
        let wheel = driver;
        let across = radial.hypot(axial);
        let (angle, mean) = cone(pinion, wheel);
        let (sp, cp) = angle.sin_cos();
        let (sw, cw) = cones(pinion, wheel).angles[1].sin_cos();
        let axis = b.angle_to(a);
        let sense = motion.speed(pinion.shaft)?.signum();
        let pinion_force = add(vector(tangential, axis + sense * FRAC_PI_2), vector(-across * cp, axis));
        return Some([load(wheel, [-sense * tangential, across * cw], across * sw * ra * mean), load(pinion, pinion_force, across * sp * rb * mean)]);
    }
    let reverse_ring = driver.kind == GearKind::Ring && driven.kind == GearKind::Cylindrical;
    let kind = if relation(driven.kind, driver.kind) == Some(Relation::Planetary) {
        // Equal spacing cancels transverse forces for either power direction.
        Relation::Planetary
    } else if reverse_ring {
        Relation::Internal
    } else {
        relation(driver.kind, driven.kind)?
    };
    Some(match kind {
        Relation::External | Relation::Internal => {
            let [x, y] = direction_on_driven(mechanism, motion, driver, driven)?.map(|v| v * tangential.hypot(radial));
            [load(driver, [-x, -y], axial * ra), load(driven, [x, y], axial * rb)]
        }
        // The planets surround both shafts evenly.
        Relation::Planetary => [load(driver, [0.0; 2], 0.0), load(driven, [0.0; 2], 0.0)],
        Relation::Bevel => {
            let (_, mean) = cone(driver, driven);
            // Both cones share the force across the teeth.
            let across = radial.hypot(axial);
            let (sin, cos) = cones(driver, driven).angles[1].sin_cos();
            let back = vector(tangential, line - turn * FRAC_PI_2);
            [load(driver, add(back, vector(-radial, line)), axial * ra * mean), load(driven, [tangential, across * cos], across * sin * rb * mean)]
        }
        Relation::Worm => {
            let wheel = mechanism.lying_wheel(driven.id)?;
            let toward = wheel.axis + FRAC_PI_2;
            let force = add(vector(axial, wheel.axis), vector(-radial, toward));
            [load(driver, force, tangential * ra), load(driven, [radial, tangential], axial * rb)]
        }
        Relation::Rack => {
            let back = vector(tangential, line - turn * FRAC_PI_2);
            [load(driver, add(back, vector(-radial, line)), axial * ra), load(driven, [0.0; 2], 0.0)]
        }
        Relation::Belt | Relation::Chain => {
            let pull = tangential * shaft_pull(driver.kind);
            [load(driver, vector(pull, line), 0.0), load(driven, vector(-pull, line), 0.0)]
        }
    })
}

/// Unit vector of the tooth force that `driver` exerts on `driven`, for parallel
/// shafts and racks. Belts and chains pull the driven side towards the driver.
pub fn direction_on_driven(mechanism: &Mechanism, motion: &Motion, driver: &Gear, driven: &Gear) -> Option<[f64; 2]> {
    let (a, b) = (mechanism.gear_position(driver.id)?, mechanism.gear_position(driven.id)?);
    let ccw = motion.speed(driver.shaft)? > 0.0;
    let turn = if ccw { 1.0 } else { -1.0 };
    let line = a.angle_to(b);
    // When the ring drives, the pinion is pushed toward the ring center
    // and in the direction of ring surface motion. The radial component
    // stays inward even when the sense of rotation changes.
    if driver.kind == GearKind::Ring && driven.kind == GearKind::Cylindrical {
        let angle = line + turn * (FRAC_PI_2 + driven.geometry.transverse_angle());
        return Some([angle.cos(), angle.sin()]);
    }
    let angle = match relation(driver.kind, driven.kind)? {
        Relation::External => {
            let (start, end) = gear_geometry::line_of_action(&driver.geometry, a, &driven.geometry, b, ccw)?;
            // Contact travels along the line of action in the direction of the force.
            start.angle_to(end)
        }
        Relation::Internal => {
            // CAD and full-power results keep pinion first. Return the
            // reaction on the ring if it is powering that pinion.
            let sign = if motion.feed(driver.shaft) == Some((driven.id, driver.id)) { -turn } else { turn };
            line + PI + sign * (FRAC_PI_2 - driver.geometry.transverse_angle())
        }
        Relation::Rack => line + turn * (FRAC_PI_2 - driver.geometry.transverse_angle()),
        Relation::Belt | Relation::Chain => line + PI,
        _ => return None,
    };
    Some([angle.cos(), angle.sin()])
}

fn shaft_load(
    mechanism: &Mechanism,
    spec: &DesignSpec,
    motion: &Motion,
    analysis: &Analysis,
    layers: &BTreeMap<i32, f64>,
    id: ShaftId,
    forces: &GearForces,
) -> ShaftLoad {
    let gears = || mechanism.gears.iter().filter(|g| g.shaft == id);
    let clearance = gears().map(|g| g.length() / 2.0).fold(5.0, f64::max);
    let low = |g: &Gear| layers[&g.layer] - g.length() / 2.0;
    let high = |g: &Gear| layers[&g.layer] + g.length() / 2.0;
    // Rings and bevel gears leave no room for a bearing on their open side.
    let overhung = |g: &Gear| {
        mechanism.meshes.iter().any(|m| {
            (m.driver == g.id || m.driven == g.id)
                && matches!(mechanism.mesh_relation(*m), Some(Relation::Internal | Relation::Planetary | Relation::Bevel))
        })
    };
    let lowest = gears().min_by(|a, b| low(a).total_cmp(&low(b)));
    let highest = gears().max_by(|a, b| high(a).total_cmp(&high(b)));
    let (mut first, mut last) = match (lowest, highest) {
        (Some(a), Some(b)) => (low(a) - clearance, high(b) + clearance),
        _ => (0.0, 1.0),
    };
    if let (Some(a), Some(b)) = (lowest, highest) {
        if overhung(b) {
            last = low(b) - clearance;
        } else if overhung(a) {
            first = high(a) + clearance;
        }
        // A single overhung gear: the second bearing sits further back.
        let least = b.length() + 2.0 * clearance;
        if last - first < least {
            first = last - least;
        }
    }
    let span = last - first;

    // Loads as (distance from the first bearing, force).
    let factor = spec.load.factor();
    let loads: Vec<(f64, [f64; 2])> = forces
        .iter()
        .filter_map(|load| {
            let layer = mechanism.gear(load.gear)?.layer;
            Some((layers[&layer] - first, load.force.map(|v| v * factor)))
        })
        .collect();
    // Direction of the moments from axial forces is ignored; they only add up.
    let axial_moment: f64 = forces.iter().map(|load| load.moment * factor).sum();
    let mut reactions = [[0.0; 2]; 2];
    for (z, force) in &loads {
        for axis in 0..2 {
            reactions[1][axis] += force[axis] * z / span;
            reactions[0][axis] += force[axis] * (1.0 - z / span);
        }
    }
    let moment_at = |z: f64| {
        let along = |axis: usize| {
            let gears: f64 = loads.iter().filter(|(other, _)| *other < z).map(|(other, force)| force[axis] * (z - other)).sum();
            let bearing = |k: usize, at: f64| reactions[k][axis] * (z - at).max(0.0);
            bearing(0, 0.0) + bearing(1, span) - gears
        };
        along(0).hypot(along(1))
    };
    let moment = loads.iter().map(|(z, _)| *z).chain([0.0, span]).map(moment_at).fold(0.0, f64::max) + axial_moment;

    // An idler turns freely: its shaft is bent but carries no torque.
    let is_idler = mechanism.shaft(id).is_some_and(|s| s.role == ShaftRole::Intermediate)
        && forces.len() > 1
        && forces.iter().all(|load| load.gear == forces[0].gear);
    let torque = if is_idler { 0.0 } else { factor * analysis.torques.get(&id).copied().unwrap_or(0.0) };
    // Equivalent moment after von Mises.
    let equivalent = moment.hypot(0.75f64.sqrt() * torque);
    let bearings = reactions.map(|[x, y]| x.hypot(y) + axial_moment / span);
    let turns = 60.0 * motion.speed(id).unwrap_or(0.0).abs() * BEARING_HOURS / 1e6;
    ShaftLoad {
        moment,
        required_diameter: (32.0 * equivalent / (PI * SHAFT_STRESS)).cbrt(),
        bearings,
        bearing_rating: bearings[0].max(bearings[1]) * turns.cbrt(),
        span,
        ..Default::default()
    }
}

/// Position and direction for drawing the force on the driven gear.
pub fn pitch_point(a: Point, b: Point, base_a: f64, base_b: f64) -> Point {
    a.polar(a.distance(b) * base_a / (base_a + base_b), a.angle_to(b))
}

/// Gives every shaft whose diameter the user did not fix the diameter it needs.
fn size_shafts(mechanism: &mut Mechanism, spec: &DesignSpec) {
    let motion = Motion::solve(mechanism, spec);
    let analysis = Analysis::new(mechanism, spec, &motion);
    for (id, load) in &analysis.shafts {
        if let Some(shaft) = mechanism.shaft_mut(*id)
            && !shaft.diameter_fixed
        {
            shaft.diameter = Some(preferred_diameter(load.required_diameter));
        }
    }
}

/// Sizes the shafts. When `may_move` is set and a new diameter hits a gear, the
/// free shafts are moved apart. Returns whether all gears clear the shafts.
pub fn settle(mechanism: &mut Mechanism, spec: &DesignSpec, may_move: bool) -> bool {
    // Moving shafts turns the forces a little, which can change a diameter.
    for _ in 0..4 {
        size_shafts(mechanism, spec);
        let motion = Motion::solve(mechanism, spec);
        let blocked = check(mechanism, spec, &motion).iter().any(|p| matches!(p, Problem::ShaftCollision(..)));
        if !blocked {
            return true;
        }
        if !may_move || !relayout(mechanism) {
            break;
        }
    }
    false
}

/// Largest normal force of all meshes in newtons.
pub fn largest_force(meshes: &[(gear_core::Mesh, Forces)]) -> f64 {
    meshes.iter().map(|(_, f)| f.normal).fold(0.0, f64::max)
}
