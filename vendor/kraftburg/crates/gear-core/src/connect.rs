//! Moving a gear of a finished mechanism to another gear.

use std::collections::BTreeSet;
use std::f64::consts::FRAC_PI_6;

use gear_geometry::Point;

use crate::{
    DesignSpec, GearId, GearKind, Mechanism, Mesh, Motion, Relation, ShaftId, ShaftRole,
    build::{faults, free_shaft_name, heading, reachable},
    edit::{matching_kind, spread},
    kind::{comfortable_distance, relation},
    layout::relayout,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum ConnectError {
    #[error("bu iki parça zaten birbirine bağlı")]
    Already,
    #[error("bu iki tür birbirine bağlanamıyor")]
    NoMatch,
    #[error("kilitli bir dişli buna uymuyor; önce kilidini açın")]
    Locked,
    #[error("burada çarpışmadan duracağı bir yer yok")]
    NoRoom,
    /// The target gets its motion from the gear that should be moved.
    #[error("bu parça hareketini zaten taşınan dişliden alıyor")]
    Behind,
    #[error("motor milindeki tek dişli taşınamaz")]
    Motor,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Connected {
    /// The gear that really moved: the other one when the dragged gear is closer
    /// to the motor.
    pub moved: GearId,
    pub base: GearId,
    /// Both sit on one shaft now, instead of running with each other.
    pub same_shaft: bool,
}

/// Connects `gear` to `target`. Everything it drives comes along; its old
/// connection towards the motor is given up. On error nothing changes.
pub fn connect(mechanism: &mut Mechanism, spec: &DesignSpec, gear: GearId, target: GearId) -> Result<Connected, ConnectError> {
    match attach(mechanism, spec, gear, target) {
        Err(ConnectError::Behind | ConnectError::Motor) => attach(mechanism, spec, target, gear),
        result => result,
    }
}

fn attach(mechanism: &mut Mechanism, spec: &DesignSpec, id: GearId, base: GearId) -> Result<Connected, ConnectError> {
    let find = |id| mechanism.gear(id).cloned().ok_or(ConnectError::NoMatch);
    let (gear, target) = (find(id)?, find(base)?);
    let joins = |m: &Mesh, a, b| (m.driver, m.driven) == (a, b) || (m.driver, m.driven) == (b, a);
    if id == base || mechanism.meshes.iter().any(|m| joins(m, id, base)) {
        return Err(ConnectError::Already);
    }
    // These wheels run with nothing but their own partner, so the pair moves,
    // unless the target can take the partner's place.
    let is_partner = relation(target.kind, matching_kind(target.kind, gear.kind)).is_some();
    let half = mechanism
        .meshes
        .iter()
        .find(|m| !is_partner && m.driven == id && matches!(mechanism.mesh_relation(**m), Some(Relation::Bevel | Relation::Worm)));
    if let Some(mesh) = half {
        return attach(mechanism, spec, mesh.driver, base);
    }

    let before = faults(mechanism, spec);
    let mut loose = mechanism.clone();
    let feed = towards_motor(mechanism, spec, gear.shaft);
    let is_fed_here = feed.is_some_and(|m| m.driver == id || m.driven == id);
    let is_motor = mechanism.shaft(gear.shaft).is_some_and(|s| matches!(s.role, ShaftRole::Input(_)));
    if let Some(feed) = feed.filter(|_| is_fed_here) {
        loose.meshes.retain(|m| *m != feed);
    } else if mechanism.gears.iter().any(|g| g.shaft == gear.shaft && g.id != id) {
        // The shaft stays with its other gears.
        let at = loose.gear_position(id).unwrap_or_default();
        let name = free_shaft_name(&loose);
        let own = loose.add_shaft(name, ShaftRole::Intermediate, at, false);
        if let Some(gear) = loose.gear_mut(id) {
            gear.shaft = own;
        }
    } else if is_motor {
        return Err(ConnectError::Motor);
    }
    let shaft = loose.gear(id).map_or(gear.shaft, |g| g.shaft);
    let group = reachable(&loose, vec![shaft]);
    if group.contains(&target.shaft) {
        return Err(ConnectError::Behind);
    }

    let trials = if can_mesh(&loose, id, base) {
        meshed(&loose, id, base, &group)?
    } else {
        let is_single = matches!(gear.kind, GearKind::Cylindrical | GearKind::Herringbone);
        if !loose.is_upright(target.shaft) || !loose.is_upright(shaft) || !(is_single || !is_fed_here) {
            return Err(ConnectError::NoMatch);
        }
        on_shaft(&loose, id, base, &group)?
    };
    let fits = |m: &Mechanism| faults(m, spec) <= before;
    let found = trials.iter().find(|m| fits(m)).cloned().or_else(|| {
        // Changed sizes or a neighbour in the way: let the shafts move apart.
        trials.into_iter().find_map(|mut m| (relayout(&mut m) && fits(&m)).then_some(m))
    });
    *mechanism = found.ok_or(ConnectError::NoRoom)?;
    Ok(Connected { moved: id, base, same_shaft: mechanism.gear(id).map(|g| g.shaft) == mechanism.gear(base).map(|g| g.shaft) })
}

/// The mesh through which this shaft gets its motion.
fn towards_motor(mechanism: &Mechanism, spec: &DesignSpec, shaft: ShaftId) -> Option<Mesh> {
    let (a, b) = Motion::solve(mechanism, spec).feed(shaft)?;
    mechanism.meshes.iter().copied().find(|m| (m.driver, m.driven) == (a, b) || (m.driver, m.driven) == (b, a))
}

/// `base` could drive `id`, next to everything both already run with.
fn can_mesh(mechanism: &Mechanism, id: GearId, base: GearId) -> bool {
    let (Some(gear), Some(target)) = (mechanism.gear(id), mechanism.gear(base)) else {
        return false;
    };
    let Some(new) = relation(target.kind, matching_kind(target.kind, gear.kind)) else {
        return false;
    };
    // These surround the gear or its whole width.
    let alone = |r: Relation| matches!(r, Relation::Internal | Relation::Planetary | Relation::Belt | Relation::Chain | Relation::Bevel);
    let mut mates =
        mechanism.meshes.iter().filter(|m| [m.driver, m.driven].iter().any(|g| *g == id || *g == base)).filter_map(|m| mechanism.mesh_relation(*m));
    if alone(new) { mates.next().is_none() } else { !mates.any(alone) }
}

/// Ways to put the group of `id` beside `base`.
fn meshed(loose: &Mechanism, id: GearId, base: GearId, group: &BTreeSet<ShaftId>) -> Result<Vec<Mechanism>, ConnectError> {
    let layer = |m: &Mechanism, id| m.gear(id).map_or(0, |g| g.layer);
    let (own, wanted) = (layer(loose, id), layer(loose, base));
    let mut joined = loose.clone();
    for gear in joined.gears.iter_mut().filter(|g| group.contains(&g.shaft)) {
        gear.layer += wanted - own;
    }
    joined.add_mesh(base, id);
    let fixed = joined.gears.iter().filter(|g| g.locked || g.id == base).map(|g| g.id).collect();
    spread(&mut joined, &fixed, &mut BTreeSet::from([base]), base).map_err(|_| ConnectError::Locked)?;
    let slanted = joined.meshes.iter().any(|m| {
        let is_straight = matches!(joined.mesh_relation(*m), Some(Relation::Internal | Relation::Planetary | Relation::Rack));
        is_straight && joined.gear(m.driver).is_some_and(|g| g.geometry.helix != 0.0)
    });
    if slanted {
        return Err(ConnectError::NoMatch);
    }

    let (Some(gear), Some(target)) = (joined.gear(id), joined.gear(base)) else {
        return Err(ConnectError::NoMatch);
    };
    let (shaft, target_shaft) = (gear.shaft, target.shaft);
    let distance = comfortable_distance(target, gear);
    let from = joined.gear_position(base).unwrap_or_default();
    let old = joined.shaft(shaft).map_or(from, |s| s.position);
    let ahead = heading(loose, target_shaft);
    // Turned so that the group goes on in the direction of the new connection.
    let group_heading = loose
        .meshes
        .iter()
        .filter_map(|m| loose.pair(*m))
        .find(|(a, _)| a.shaft == shaft)
        .and_then(|(_, b)| loose.shaft(b.shaft))
        .map_or(0.0, |s| old.angle_to(s.position));
    let mut trials = Vec::new();
    for flip in [false, true] {
        for i in 0..12 {
            let side = if i % 2 == 0 { 1.0 } else { -1.0 };
            let angle = ahead + side * f64::from((i + 1) / 2) * FRAC_PI_6;
            for turn in [0.0, angle - group_heading] {
                let mut trial = joined.clone();
                shift(&mut trial, group, old, from.polar(distance, angle), turn);
                if flip {
                    for gear in trial.gears.iter_mut().filter(|g| group.contains(&g.shaft)) {
                        gear.layer = 2 * wanted - gear.layer;
                    }
                }
                trials.push(trial);
            }
        }
    }
    Ok(trials)
}

/// Ways to put `id`, and what shares its shaft, on the shaft of `base`.
fn on_shaft(loose: &Mechanism, id: GearId, base: GearId, group: &BTreeSet<ShaftId>) -> Result<Vec<Mechanism>, ConnectError> {
    let (Some(gear), Some(target)) = (loose.gear(id), loose.gear(base)) else {
        return Err(ConnectError::NoMatch);
    };
    let (Some(own), Some(shared)) = (loose.shaft(gear.shaft), loose.shaft(target.shaft)) else {
        return Err(ConnectError::NoMatch);
    };
    let (own, shared) = (own.clone(), shared.clone());
    let keeps_role = own.role != ShaftRole::Intermediate;
    if keeps_role && shared.role != ShaftRole::Intermediate {
        return Err(ConnectError::NoRoom);
    }
    let reach = loose.gears.len() as i32 + 1;
    let layers = (1..=reach).flat_map(|n| [target.layer + n, target.layer - n]);
    let mut trials = Vec::new();
    for layer in layers {
        for i in 0..12 {
            let mut trial = loose.clone();
            shift(&mut trial, group, own.position, shared.position, f64::from(i) * FRAC_PI_6);
            for other in trial.gears.iter_mut().filter(|g| group.contains(&g.shaft)) {
                other.layer += layer - gear.layer;
                if other.shaft == own.id {
                    other.shaft = shared.id;
                }
            }
            trial.shafts.retain(|s| s.id != own.id);
            if keeps_role && let Some(shaft) = trial.shaft_mut(shared.id) {
                shaft.role = own.role;
                shaft.name.clone_from(&own.name);
            }
            trials.push(trial);
        }
    }
    Ok(trials)
}

/// Moves the shafts of a group together from `old` to `new` and turns them there.
fn shift(mechanism: &mut Mechanism, group: &BTreeSet<ShaftId>, old: Point, new: Point, turn: f64) {
    for shaft in mechanism.shafts.iter_mut().filter(|s| group.contains(&s.id)) {
        let away = old.distance(shaft.position);
        shaft.position = if away < 1e-9 { new } else { new.polar(away, old.angle_to(shaft.position) + turn) };
    }
}
