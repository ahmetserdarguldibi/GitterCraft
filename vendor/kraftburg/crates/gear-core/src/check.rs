//! Finds everything that would stop a mechanism from working as requested.

use gear_geometry::contact_ratio;

use crate::{
    BodyIssue, DesignSpec, Direction, Drive, Gear, GearId, GearKind, Mechanism, Mesh, Relation, Shaft, ShaftId, ShaftRole,
    kind::{LyingWheel, RING_CLEARANCE, SMALLEST_WRAP, bevel_fits, distance_to_segment, planets_fit, reach, relation, wrap},
    kinematics::Motion,
};

/// Centre distance error that still counts as meshing, in modules.
pub const DISTANCE_TOLERANCE: f64 = 0.02;
const MIN_CONTACT_RATIO: f64 = 1.2;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MeshIssue {
    Missing,
    ModuleMismatch,
    PressureAngleMismatch,
    /// Helix angles are not opposite.
    HelixMismatch,
    /// These two kinds cannot run together.
    KindMismatch,
    LayerMismatch,
    /// Gap in mm between the current and the required centre distance.
    TooFar(f64),
    /// Overlap in mm.
    TooClose(f64),
}

/// Why a pair cannot be put together although its distance is right.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AssemblyIssue {
    /// Tooth numbers do not allow evenly spaced planets.
    Planets,
    /// The pinion is too large for its ring.
    RingTooSmall,
    /// Both shafts of a ring or planet drive would need the same place.
    SharedAxis,
    /// Bevel gears cannot have this angle between their shafts.
    ShaftAngle,
    /// The belt or chain touches too little of the small pulley.
    SmallWrap,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Severity {
    Warning,
    Error,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Problem {
    Mesh(Mesh, MeshIssue),
    /// Two gears that should not touch overlap.
    GearCollision(GearId, GearId),
    /// A gear overlaps a shaft that passes through its layer.
    ShaftCollision(GearId, ShaftId),
    ShaftsOverlap(ShaftId, ShaftId),
    Assembly(Mesh, AssemblyIssue),
    SpeedConflict(Mesh),
    Undercut(GearId),
    /// Chosen body sizes do not fit any more; a plain body is used instead.
    Body(GearId, BodyIssue),
    LowContactRatio(Mesh, f64),
    OutputNotDriven(usize),
    OutputSpeed {
        output: usize,
        target: f64,
        actual: f64,
    },
    OutputDirection(usize),
}

impl Problem {
    pub fn severity(&self) -> Severity {
        match self {
            Self::Undercut(_)
            | Self::Body(..)
            | Self::LowContactRatio(..)
            | Self::Assembly(_, AssemblyIssue::SmallWrap)
            | Self::OutputSpeed { .. } => Severity::Warning,
            _ => Severity::Error,
        }
    }

    pub fn gears(&self) -> Vec<GearId> {
        match *self {
            Self::Mesh(m, _) | Self::Assembly(m, _) | Self::SpeedConflict(m) | Self::LowContactRatio(m, _) => {
                vec![m.driver, m.driven]
            }
            Self::GearCollision(a, b) => vec![a, b],
            Self::ShaftCollision(g, _) | Self::Undercut(g) | Self::Body(g, _) => vec![g],
            _ => Vec::new(),
        }
    }
}

/// Why these two gears cannot run together, if anything.
pub fn mesh_issue(mechanism: &Mechanism, mesh: Mesh) -> Option<MeshIssue> {
    let (Some(a), Some(b)) = (mechanism.gear(mesh.driver), mechanism.gear(mesh.driven)) else {
        return Some(MeshIssue::Missing);
    };
    let (Some(sa), Some(sb)) = (mechanism.shaft(a.shaft), mechanism.shaft(b.shaft)) else {
        return Some(MeshIssue::Missing);
    };
    if sa.frame != sb.frame {
        return Some(MeshIssue::KindMismatch);
    }
    let Some(relation) = relation(a.kind, b.kind) else {
        return Some(MeshIssue::KindMismatch);
    };
    if (a.geometry.module - b.geometry.module).abs() > 1e-9 {
        return Some(MeshIssue::ModuleMismatch);
    }
    if (a.geometry.pressure_angle - b.geometry.pressure_angle).abs() > 1e-9 {
        return Some(MeshIssue::PressureAngleMismatch);
    }
    if (a.geometry.helix + b.geometry.helix).abs() > 1e-9 {
        return Some(MeshIssue::HelixMismatch);
    }
    if a.layer != b.layer {
        return Some(MeshIssue::LayerMismatch);
    }
    let distance = sa.position.distance(sb.position);
    let needed = reach(a, b)?;
    let error = distance - needed.distance;
    if !needed.exact && error > 0.0 {
        return None;
    }
    let tolerance = if relation == Relation::Planetary { 0.05 } else { DISTANCE_TOLERANCE * a.geometry.module };
    if error > tolerance {
        Some(MeshIssue::TooFar(error))
    } else if error < -tolerance {
        Some(MeshIssue::TooClose(-error))
    } else {
        None
    }
}

pub(crate) fn are_meshed(mechanism: &Mechanism, a: GearId, b: GearId) -> bool {
    mechanism.meshes.iter().any(|m| (m.driver, m.driven) == (a, b) || (m.driver, m.driven) == (b, a))
}

/// A ring or planet set surrounds the shaft of its pinion.
fn shares_axis(mechanism: &Mechanism, shaft: &Shaft, gear: &Gear) -> bool {
    mechanism.meshes.iter().any(|m| {
        mechanism.pair(*m).is_some_and(|(a, b)| {
            matches!(relation(a.kind, b.kind), Some(Relation::Internal | Relation::Planetary))
                && ((a.id == gear.id && b.shaft == shaft.id) || (b.id == gear.id && a.shaft == shaft.id))
        })
    })
}

fn assembly_issue(mechanism: &Mechanism, mesh: Mesh) -> Option<AssemblyIssue> {
    let (a, b) = mechanism.pair(mesh)?;
    let relation = relation(a.kind, b.kind)?;
    match relation {
        Relation::Internal | Relation::Planetary => {
            if let GearKind::PlanetSet { planets } = b.kind {
                if !planets_fit(a.geometry.teeth, b.geometry.teeth, planets) {
                    return Some(AssemblyIssue::Planets);
                }
            } else if b.geometry.teeth < a.geometry.teeth + RING_CLEARANCE {
                return Some(AssemblyIssue::RingTooSmall);
            }
            // The shafts must leave the ring on opposite sides.
            let (low_a, high_a) = mechanism.shaft_layers(a.shaft)?;
            let (low_b, high_b) = mechanism.shaft_layers(b.shaft)?;
            let opposite = (high_a == a.layer && low_b == a.layer) || (low_a == a.layer && high_b == a.layer);
            (!opposite).then_some(AssemblyIssue::SharedAxis)
        }
        Relation::Bevel => (!bevel_fits(a, b)).then_some(AssemblyIssue::ShaftAngle),
        Relation::Belt | Relation::Chain => {
            let distance = mechanism.gear_position(a.id)?.distance(mechanism.gear_position(b.id)?);
            (wrap(a, b, distance) < SMALLEST_WRAP - 0.01).then_some(AssemblyIssue::SmallWrap)
        }
        _ => None,
    }
}

/// All ring and planet drives fit together.
pub fn can_be_assembled(mechanism: &Mechanism) -> bool {
    mechanism.meshes.iter().all(|m| matches!(assembly_issue(mechanism, *m), None | Some(AssemblyIssue::SmallWrap)))
}

/// Parts in one layer that would hit each other.
pub fn collisions(mechanism: &Mechanism) -> Vec<Problem> {
    let mut problems = Vec::new();
    for (i, a) in mechanism.gears.iter().enumerate() {
        let Some(position) = mechanism.gear_position(a.id) else {
            continue;
        };
        for b in &mechanism.gears[i + 1..] {
            if mechanism.frame(a.shaft) == mechanism.frame(b.shaft)
                && a.shaft != b.shaft
                && a.layer == b.layer
                && a.is_upright()
                && b.is_upright()
                && !are_meshed(mechanism, a.id, b.id)
                && let Some(other) = mechanism.gear_position(b.id)
                && position.distance(other) < a.outer_radius() + b.outer_radius()
            {
                problems.push(Problem::GearCollision(a.id, b.id));
            }
        }
        if let Some(wheel) = mechanism.lying_wheel(a.id).filter(|w| w.tilt != 0.0) {
            tilted_collisions(mechanism, a, &wheel, &mut problems);
        }
        let parts = mechanism.flat_parts(a);
        let driver = mechanism.driving_mesh(a.id).and_then(|m| mechanism.gear(m.driver)).map(|g| g.shaft);
        for shaft in &mechanism.shafts {
            if shaft.axis_only || shaft.frame != mechanism.frame(a.shaft) {
                continue;
            }
            let radius = mechanism.shaft_radius(shaft.id);
            let hits_disc = shaft_crosses(mechanism, shaft, a) && position.distance(shaft.position) < a.outer_radius() + radius;
            let hits_part = shaft.id != a.shaft
                && Some(shaft.id) != driver
                && mechanism.is_upright(shaft.id)
                && mechanism.shaft_layers(shaft.id).is_some_and(|(low, high)| (low..=high).contains(&a.layer))
                && parts.iter().any(|(p, q, r)| distance_to_segment(shaft.position, *p, *q) < r + radius);
            if hits_disc || hits_part {
                problems.push(Problem::ShaftCollision(a.id, shaft.id));
            }
        }
    }
    spatial::check(mechanism, &mut problems);
    problems
}

mod spatial;

/// What a tilted bevel wheel and its shaft hit on their way through the layers.
fn tilted_collisions(mechanism: &Mechanism, gear: &Gear, wheel: &LyingWheel, problems: &mut Vec<Problem>) {
    let layers = mechanism.layer_positions();
    let height = |g: &Gear| layers.get(&g.layer).copied().unwrap_or(0.0);
    let base = height(gear);
    let axis = wheel.direction();
    let origin = [wheel.center.x, wheel.center.y, base + wheel.rise[0]];
    let physical = mechanism.shaft(gear.shaft).is_some_and(|s| !s.axis_only);
    let thick = mechanism.shaft_radius(gear.shaft);

    // Points on the shaft and around the edge of the wheel.
    let length = wheel.length();
    let count = (length / thick.max(0.5)).ceil().clamp(8.0, 400.0) as usize;
    let shaft: Vec<[f64; 3]> = (0..=count).map(|i| std::array::from_fn(|k| origin[k] + axis[k] * length * i as f64 / count as f64)).collect();
    let level = [-wheel.axis.sin(), wheel.axis.cos(), 0.0];
    let steep = crate::space::cross(axis, level);
    let edge: Vec<[f64; 3]> = (0..72)
        .map(|i| {
            let (s, c) = f64::from(i * 5).to_radians().sin_cos();
            let r = gear.outer_radius();
            std::array::from_fn(|k| origin[k] + r * (c * level[k] + s * steep[k]))
        })
        .collect();
    // An upright cylinder comes closer than `room` to one of the points.
    let hits = |points: &[[f64; 3]], at: gear_geometry::Point, radius: f64, z: [f64; 2], room| {
        points.iter().any(|p| {
            let aside = gear_geometry::Point::new(p[0], p[1]).distance(at) - radius;
            let above = (z[0] - p[2]).max(p[2] - z[1]);
            aside.max(0.0).hypot(above.max(0.0)) < room
        })
    };

    for other in mechanism.gears.iter().filter(|g| {
        g.id != gear.id && mechanism.frame(g.shaft) == mechanism.frame(gear.shaft) && g.id != wheel.driver && g.is_upright() && g.shaft != gear.shaft
    }) {
        let Some(at) = mechanism.gear_position(other.id) else {
            continue;
        };
        let z = mechanism.upright_extent(other, height(other));
        let radius = other.outer_radius();
        if hits(&edge, at, radius, z, 1e-6) {
            problems.push(Problem::GearCollision(gear.id, other.id));
        }
        if physical && hits(&shaft, at, radius, z, thick) {
            problems.push(Problem::ShaftCollision(other.id, gear.shaft));
        }
    }
    for other in &mechanism.shafts {
        if other.frame != mechanism.frame(gear.shaft) || other.id == gear.shaft || !mechanism.is_upright(other.id) {
            continue;
        }
        let heights = || {
            let on_it = mechanism.gears.iter().filter(|g| g.shaft == other.id);
            on_it.map(height)
        };
        let (Some(low), Some(high)) = (heights().reduce(f64::min), heights().reduce(f64::max)) else {
            continue;
        };
        if other.axis_only {
            continue;
        }
        let radius = mechanism.shaft_radius(other.id);
        // A shaft with a single gear ends there.
        if high - low > 1e-9
            && (hits(&edge, other.position, radius, [low, high], 1e-6) || (physical && hits(&shaft, other.position, radius, [low, high], thick)))
        {
            problems.push(Problem::ShaftCollision(gear.id, other.id));
        }
    }
}

/// True when the shaft passes through the layer of a gear it does not carry.
pub(crate) fn shaft_crosses(mechanism: &Mechanism, shaft: &Shaft, gear: &Gear) -> bool {
    gear.shaft != shaft.id
        && gear.is_upright()
        && mechanism.is_upright(shaft.id)
        && !shares_axis(mechanism, shaft, gear)
        && mechanism.shaft_layers(shaft.id).is_some_and(|(low, high)| (low..=high).contains(&gear.layer))
}

/// Average number of tooth pairs in contact, for parallel gears.
pub fn total_contact_ratio(mechanism: &Mechanism, mesh: Mesh) -> Option<f64> {
    let (a, b) = mechanism.pair(mesh)?;
    match relation(a.kind, b.kind)? {
        Relation::External => {
            let distance = mechanism.gear_position(a.id)?.distance(mechanism.gear_position(b.id)?);
            // Helical teeth also overlap along their width.
            let width = a.face_width.min(b.face_width) / if a.kind == GearKind::Herringbone { 2.0 } else { 1.0 };
            let overlap = width * a.geometry.helix.sin().abs() / (std::f64::consts::PI * a.geometry.module);
            Some(contact_ratio(&a.geometry, &b.geometry, distance)? + overlap)
        }
        Relation::Internal => gear_geometry::drives::internal_contact_ratio(&a.geometry, &b.geometry),
        _ => None,
    }
}

pub fn check(mechanism: &Mechanism, spec: &DesignSpec, motion: &Motion) -> Vec<Problem> {
    let mut problems = Vec::new();

    for &mesh in &mechanism.meshes {
        if let Some(issue) = mesh_issue(mechanism, mesh) {
            problems.push(Problem::Mesh(mesh, issue));
            continue;
        }
        if let Some(issue) = assembly_issue(mechanism, mesh) {
            problems.push(Problem::Assembly(mesh, issue));
        }
        if let Some(ratio) = total_contact_ratio(mechanism, mesh)
            && ratio < MIN_CONTACT_RATIO
        {
            problems.push(Problem::LowContactRatio(mesh, ratio));
        }
    }
    problems.extend(motion.conflicts.iter().map(|m| Problem::SpeedConflict(*m)));
    problems.extend(
        mechanism
            .gears
            .iter()
            .filter(|g| matches!(g.kind, GearKind::Cylindrical | GearKind::Herringbone) && g.geometry.is_undercut())
            .map(|g| Problem::Undercut(g.id)),
    );
    problems.extend(mechanism.gears.iter().filter_map(|g| Some(Problem::Body(g.id, mechanism.body_issue(g)?))));
    problems.extend(collisions(mechanism));

    for (index, output) in spec.outputs.iter().enumerate() {
        let speed = mechanism.shafts.iter().find(|s| s.role == ShaftRole::Output(index)).and_then(|s| motion.speed(s.id));
        let Some(speed) = speed else {
            problems.push(Problem::OutputNotDriven(index));
            continue;
        };
        if (speed.abs() / output.rpm - 1.0).abs() > spec.ratio_tolerance + 1e-9 {
            problems.push(Problem::OutputSpeed { output: index, target: output.rpm, actual: speed.abs() });
        }
        let clockwise = speed < 0.0;
        let same = spec.inputs.get(output.input).is_some_and(|i| i.clockwise == clockwise);
        if output.drive != Drive::Rack && matches!((output.direction, same), (Direction::SameAsInput, false) | (Direction::OppositeToInput, true)) {
            problems.push(Problem::OutputDirection(index));
        }
    }
    problems.sort_by_key(|p| std::cmp::Reverse(p.severity()));
    problems
}
