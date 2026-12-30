//! Building a mechanism by hand, one gear or pair at a time.

use std::collections::{BTreeSet, VecDeque};
use std::f64::consts::{FRAC_PI_6, PI};

use gear_geometry::{GearGeometry, Point};

use crate::{
    DesignSpec, Drive, Gear, GearId, GearKind, InputSpec, Mechanism, Problem, Relation, Severity, ShaftId, ShaftRole, VSection, check,
    kind::{CHAINS, RING_CLEARANCE, Size, TIMING_BELTS, comfortable_distance, planets_fit, relation, teeth_limits},
    kinematics::Motion,
};

const PRESSURE_ANGLE_DEG: f64 = 20.0;
pub const HELICAL_DEG: f64 = 15.0;
pub const HERRINGBONE_DEG: f64 = 30.0;
pub const PLANETS: u32 = 3;
pub const WORM_QUOTIENT: f64 = 10.0;
/// Length of a worm relative to the width its size stands for.
const WORM_LENGTH: f64 = 1.4;

/// Kinds of the driving and the driven part. `reverse` turns the output of bevel
/// gears and worms the other way.
pub fn pair_kinds(drive: Drive, reverse: bool) -> (GearKind, GearKind) {
    use GearKind::*;
    match drive {
        Drive::Herringbone => (Herringbone, Herringbone),
        Drive::Internal => (Cylindrical, Ring),
        Drive::Planetary => (Cylindrical, PlanetSet { planets: PLANETS }),
        Drive::Bevel => (BevelPinion { above: reverse }, BevelWheel { above: reverse }),
        Drive::Worm => (Worm { quotient: WORM_QUOTIENT, left_hand: reverse }, WormWheel),
        Drive::Rack => (Cylindrical, Rack),
        Drive::FlatBelt => (FlatPulley, FlatPulley),
        Drive::VBelt => (VPulley(VSection::Spz), VPulley(VSection::Spz)),
        Drive::TimingBelt => (TimingPulley, TimingPulley),
        Drive::Chain => (Sprocket, Sprocket),
        Drive::Auto | Drive::Spur | Drive::Helical => (Cylindrical, Cylindrical),
    }
}

pub fn is_belt(drive: Drive) -> bool {
    matches!(drive, Drive::FlatBelt | Drive::VBelt | Drive::TimingBelt | Drive::Chain)
}

/// A single gear of this kind is useful alone; the others only work in pairs. A
/// worm can wait for its wheel, see [`Addition::alone`].
pub fn is_single(drive: Drive) -> bool {
    matches!(drive, Drive::Auto | Drive::Spur | Drive::Helical | Drive::Herringbone)
}

/// A driving and a driven part of matching size, without a place yet.
pub fn pair(drive: Drive, reverse: bool, size: &Size, teeth: [u32; 2]) -> [Gear; 2] {
    let (kind_a, kind_b) = pair_kinds(drive, reverse);
    let numbers = teeth;
    let part = |kind: GearKind, teeth: u32| {
        let geometry = GearGeometry { teeth, module: size.module, pressure_angle: PRESSURE_ANGLE_DEG.to_radians(), profile_shift: 0.0, helix: 0.0 };
        let width = match kind {
            GearKind::Worm { .. } => WORM_LENGTH * size.face_width,
            GearKind::WormWheel => 0.8 * size.face_width,
            // At most a third of the cone length.
            GearKind::BevelPinion { .. } | GearKind::BevelWheel { .. } => {
                let cone = f64::from(numbers[0]).hypot(f64::from(numbers[1]));
                (cone * size.module / 6.0).min(size.face_width)
            }
            _ => size.face_width,
        };
        Gear::loose(if is_belt(drive) { size.kind } else { kind }, geometry, width)
    };
    [part(kind_a, teeth[0]), part(kind_b, teeth[1])]
}

/// Where a new part goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Place {
    /// First part of an empty design, on the motor shaft.
    Start,
    /// Runs with this gear, on a shaft of its own.
    Mesh(GearId),
    /// On the shaft of this gear, in another layer.
    Shaft(GearId),
}

/// What to add.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Addition {
    pub drive: Drive,
    /// Of the driving and the driven part. A single gear uses the first number at
    /// the start or on a shaft and the second one when it meshes.
    pub teeth: [u32; 2],
    pub size: Size,
    /// Size of the helix angle in radians.
    pub helix: f64,
    pub planets: u32,
    pub reverse: bool,
    /// Only the worm of a worm drive; its wheel can follow later.
    pub alone: bool,
    /// Direction from the old part to the new shaft; `None` finds a free one.
    pub angle: Option<f64>,
}

impl Addition {
    /// Sizes to start with. They follow the part that the new one is connected to.
    pub fn suggest(mechanism: &Mechanism, drive: Drive, place: Place) -> Self {
        let (base, meshes) = match place {
            Place::Start => (None, false),
            Place::Mesh(id) => (mechanism.gear(id), true),
            Place::Shaft(id) => (mechanism.gear(id), false),
        };
        let (kind, _) = pair_kinds(drive, false);
        let size = match drive {
            Drive::FlatBelt => Size { kind, module: 1.0, face_width: 20.0 },
            Drive::VBelt => Size { kind, module: 1.0, face_width: VSection::Spz.groove_spacing() },
            Drive::TimingBelt => Size { kind, module: TIMING_BELTS[1].0 / PI, face_width: TIMING_BELTS[1].1[1] },
            Drive::Chain => Size { kind, module: CHAINS[1].pitch / PI, face_width: 0.93 * CHAINS[1].inner_width },
            _ => {
                let module = base.filter(|g| !g.is_belt_or_chain()).map_or(1.0, |g| g.geometry.module);
                Size { kind, module, face_width: 10.0 * module }
            }
        };
        let mut addition = Self {
            drive,
            teeth: match drive {
                Drive::Internal => [20, 60],
                Drive::Planetary => [18, 54],
                Drive::Worm => [1, 40],
                Drive::Rack => [20, 30],
                Drive::FlatBelt | Drive::VBelt => [80, 160],
                Drive::Chain => [17, 34],
                _ => [20, 40],
            },
            size,
            helix: match drive {
                Drive::Helical => HELICAL_DEG.to_radians(),
                Drive::Herringbone => HERRINGBONE_DEG.to_radians(),
                _ => 0.0,
            },
            planets: PLANETS,
            reverse: false,
            alone: drive == Drive::Worm && !meshes,
            angle: None,
        };
        if let Some(base) = base.filter(|_| meshes) {
            let first = addition.teeth[0];
            addition.adopt(base);
            let own = addition.teeth[0];
            match drive {
                Drive::Internal | Drive::Planetary => addition.teeth[1] = 3 * own,
                Drive::Rack | Drive::Worm => {}
                // Doubling every time would soon give huge gears.
                _ if own > first * 3 / 2 => addition.teeth[1] = own,
                _ => addition.teeth[1] = 2 * own,
            }
        }
        addition.repair();
        addition
    }

    /// Takes over everything that the mate decides.
    fn adopt(&mut self, base: &Gear) {
        self.teeth[0] = base.geometry.teeth;
        self.helix = base.geometry.helix.abs();
        self.size = Size { kind: base.kind, module: base.geometry.module, face_width: base.face_width };
        if let GearKind::Worm { left_hand, .. } = base.kind {
            // Both sizes come from the same number; see `pair`.
            self.size.face_width /= WORM_LENGTH;
            self.reverse = left_hand;
            self.alone = false;
        }
    }

    /// Adds one part instead of a pair when it goes on an existing shaft.
    pub fn is_single(&self) -> bool {
        is_single(self.drive) || (self.drive == Drive::Worm && self.alone)
    }

    /// Brings the tooth numbers to the nearest ones that can be assembled.
    pub fn repair(&mut self) {
        let (kind_a, kind_b) = pair_kinds(self.drive, self.reverse);
        let own = |kind| {
            if is_belt(self.drive) { self.size.kind } else { kind }
        };
        for (teeth, kind) in self.teeth.iter_mut().zip([own(kind_a), own(kind_b)]) {
            let (least, most) = teeth_limits(kind);
            *teeth = (*teeth).clamp(least, most);
        }
        let [a, b] = self.teeth;
        match self.drive {
            Drive::Internal => self.teeth[1] = b.max(a + RING_CLEARANCE),
            Drive::Planetary => {
                self.teeth[1] = (a + 24..=teeth_limits(kind_b).1)
                    .filter(|&ring| planets_fit(a, ring, self.planets))
                    .min_by_key(|ring| ring.abs_diff(b))
                    .unwrap_or(b);
            }
            _ => {}
        }
    }

    fn parts(&self) -> [Gear; 2] {
        let [mut a, mut b] = pair(self.drive, self.reverse, &self.size, self.teeth);
        a.geometry.helix = self.helix;
        // Not negated: that would show a spur gear as -0°.
        b.geometry.helix = 0.0 - self.helix;
        if let GearKind::PlanetSet { planets } = &mut b.kind {
            *planets = self.planets;
        }
        [a, b]
    }
}

/// The driving part of this kind of drive could be `gear`.
fn meshes_by_kind(drive: Drive, gear: &Gear) -> bool {
    let has_helix = gear.geometry.helix != 0.0;
    match drive {
        Drive::Helical => gear.kind == GearKind::Cylindrical && has_helix,
        Drive::Herringbone => gear.kind == GearKind::Herringbone,
        _ if is_belt(drive) => {
            let (kind, _) = pair_kinds(drive, false);
            std::mem::discriminant(&kind) == std::mem::discriminant(&gear.kind)
        }
        Drive::Worm => matches!(gear.kind, GearKind::Worm { .. }),
        Drive::Bevel => false,
        _ => gear.kind == GearKind::Cylindrical && !has_helix,
    }
}

/// Places where this kind of drive can go when `base` is the part to connect to.
/// Empty when it can go nowhere near `base`.
pub fn places(mechanism: &Mechanism, drive: Drive, base: Option<GearId>) -> Vec<Place> {
    if mechanism.gears.is_empty() {
        return vec![Place::Start];
    }
    let Some(gear) = base.and_then(|id| mechanism.gear(id)) else {
        return vec![];
    };
    let mut mates = mechanism.meshes.iter().filter(|m| m.driver == gear.id || m.driven == gear.id);
    let mesh = meshes_by_kind(drive, gear)
        && match drive {
            // These surround the gear or its whole width.
            Drive::Internal | Drive::Planetary | Drive::Worm => mates.next().is_none(),
            _ if is_belt(drive) => mates.next().is_none(),
            _ => mates.all(|m| mechanism.mesh_relation(*m).is_none_or(|r| !matches!(r, Relation::Internal | Relation::Planetary))),
        };
    let mut found = vec![];
    if mesh {
        found.push(Place::Mesh(gear.id));
    }
    // Shafts that lie in the drawing plane carry nothing else.
    if mechanism.is_upright(gear.shaft) {
        found.push(Place::Shaft(gear.id));
    }
    found
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum BuildError {
    #[error("bu tür seçili parçaya bağlanamıyor; başka bir parça seçin")]
    NoPlace,
    #[error("bu ölçülerle dişli oluşmuyor")]
    InvalidSize,
}

/// Adds the parts and returns their ids; the last one is the newest shaft's.
/// Tries directions and layers until nothing collides. When nothing is free, the
/// best try is kept, and [`check()`] reports what is wrong with it.
pub fn add(mechanism: &mut Mechanism, spec: &DesignSpec, addition: &Addition, place: Place) -> Result<Vec<GearId>, BuildError> {
    let base = match place {
        Place::Start => None,
        Place::Mesh(id) | Place::Shaft(id) => Some(id),
    };
    if !places(mechanism, addition.drive, base).contains(&place) {
        return Err(BuildError::NoPlace);
    }
    let mut addition = *addition;
    let base = base.and_then(|id| mechanism.gear(id)).cloned();
    if let (Place::Mesh(_), Some(base)) = (place, &base) {
        addition.adopt(base);
    }
    let [mut first, mut second] = addition.parts();
    if let (Place::Mesh(_), Some(base)) = (place, &base) {
        first = base.clone();
        second.geometry.helix = 0.0 - base.geometry.helix;
    }
    for gear in [&first, &second] {
        if !crate::kind::is_valid(gear.kind, &gear.geometry) || !gear.face_width.is_finite() || gear.face_width <= 0.0 {
            return Err(BuildError::InvalidSize);
        }
    }

    // Layers, and heights where the base has one of its own.
    let layers: Vec<(i32, Option<f64>)> = match (place, &base) {
        (Place::Shaft(_), Some(base)) => {
            let reach = mechanism.gears.len() as i32 + 1;
            if let Some(center) = base.axial_center {
                let top = mechanism.gears.iter().map(|g| g.layer).max().unwrap_or(0);
                let step = (base.length() + first.length()) / 2.0 + 1.0;
                (0..reach)
                    .flat_map(|n| [1.0, -1.0].map(|side| side * (step + f64::from(n) * step)))
                    .map(|away| (top + 1, Some(center + away)))
                    .collect()
            } else {
                // The layers of other frames have heights that mean nothing here.
                let frame = mechanism.frame(base.shaft);
                let taken: BTreeSet<i32> = mechanism.gears.iter().filter(|g| mechanism.frame(g.shaft) != frame).map(|g| g.layer).collect();
                (1..=reach).flat_map(|n| [base.layer + n, base.layer - n]).filter(|layer| !taken.contains(layer)).map(|layer| (layer, None)).collect()
            }
        }
        (_, base) => vec![base.as_ref().map_or((0, None), |b| (b.layer, b.axial_center))],
    };
    let adds_shaft = matches!(place, Place::Mesh(_)) || !addition.is_single();
    let ahead = base.as_ref().map_or(0.0, |b| heading(mechanism, b.shaft));
    let angles: Vec<f64> = match addition.angle {
        _ if !adds_shaft => vec![0.0],
        Some(angle) => vec![angle],
        None => (0..12)
            .map(|i| {
                let side = if i % 2 == 0 { 1.0 } else { -1.0 };
                ahead + side * f64::from((i + 1) / 2) * FRAC_PI_6
            })
            .collect(),
    };

    let mut best: Option<(usize, Mechanism, Vec<GearId>)> = None;
    'search: for (layer, height) in layers {
        for &angle in &angles {
            let mut trial = mechanism.clone();
            let mut ids = vec![];
            let driver = match (place, &base) {
                (Place::Mesh(_), Some(base)) => base.id,
                (_, base) => {
                    let shaft = match base {
                        Some(base) => base.shaft,
                        None => start_shaft(&mut trial, spec),
                    };
                    let id = trial.add_element(shaft, first.kind, first.geometry, first.face_width, layer);
                    ids.push(id);
                    id
                }
            };
            if adds_shaft {
                let from = trial.gear_position(driver).unwrap_or_default();
                let at = from.polar(comfortable_distance(&first, &second), angle);
                let name = free_shaft_name(&trial);
                let frame = trial.gear(driver).and_then(|g| trial.frame(g.shaft));
                let shaft = trial.add_shaft(name, ShaftRole::Intermediate, at, false);
                if let Some(shaft) = trial.shaft_mut(shaft) {
                    shaft.frame = frame;
                }
                let id = trial.add_element(shaft, second.kind, second.geometry, second.face_width, layer);
                trial.add_mesh(driver, id);
                ids.push(id);
            }
            for gear in trial.gears.iter_mut().filter(|g| ids.contains(&g.id)) {
                gear.axial_center = height;
            }
            let faults = faults(&trial, spec);
            if best.as_ref().is_none_or(|b| faults < b.0) {
                best = Some((faults, trial, ids));
            }
            if faults == 0 {
                break 'search;
            }
        }
    }
    let (_, built, ids) = best.ok_or(BuildError::NoPlace)?;
    *mechanism = built;
    Ok(ids)
}

/// Things that stop the mechanism, whatever the wanted output speeds are.
pub(crate) fn faults(mechanism: &Mechanism, spec: &DesignSpec) -> usize {
    check(mechanism, spec, &Motion::solve(mechanism, spec))
        .iter()
        .filter(|p| p.severity() == Severity::Error && !matches!(p, Problem::OutputNotDriven(_) | Problem::OutputDirection(_)))
        .count()
}

/// Direction in which the train has been going, so that it stays stretched out.
pub(crate) fn heading(mechanism: &Mechanism, shaft: ShaftId) -> f64 {
    let at = |id| mechanism.shaft(id).map(|s| s.position);
    mechanism
        .meshes
        .iter()
        .filter_map(|m| mechanism.pair(*m))
        .find(|(_, driven)| driven.shaft == shaft)
        .and_then(|(driver, _)| Some((at(driver.shaft)?, at(shaft)?)))
        .filter(|(from, to)| from.distance(*to) > 1e-6)
        .map_or(0.0, |(from, to)| from.angle_to(to))
}

fn start_shaft(mechanism: &mut Mechanism, spec: &DesignSpec) -> ShaftId {
    let name = spec.inputs.first().map_or("Motor", |i| i.name.as_str());
    mechanism.add_shaft(name, ShaftRole::Input(0), Point::default(), false)
}

pub(crate) fn free_shaft_name(mechanism: &Mechanism) -> String {
    (2..).map(|n| format!("Mil {n}")).find(|name| mechanism.shafts.iter().all(|s| s.name != *name)).unwrap_or_default()
}

/// Spec of a design built by hand: one motor, no wanted output speeds.
pub fn empty_spec() -> DesignSpec {
    DesignSpec {
        inputs: vec![InputSpec { name: "Motor".into(), rpm: 1500.0, clockwise: true, power_w: None, position: None }],
        outputs: vec![],
        ..DesignSpec::default()
    }
}

/// Removes a gear and everything that no motor would reach any more. Without its
/// motor shaft the largest rest gets the motor. Returns the names of the other
/// parts that went.
pub fn remove(mechanism: &mut Mechanism, spec: &mut DesignSpec, id: GearId) -> Vec<String> {
    let mut gone = BTreeSet::from([id]);
    for mesh in &mechanism.meshes {
        if mesh.driver != id && mesh.driven != id {
            continue;
        }
        match mechanism.mesh_relation(*mesh) {
            // Neither half works with anything else.
            Some(Relation::Bevel) => gone.extend([mesh.driver, mesh.driven]),
            Some(Relation::Internal | Relation::Planetary | Relation::Rack | Relation::Worm) if mesh.driver == id => {
                gone.insert(mesh.driven);
            }
            _ => {}
        }
    }
    let before: Vec<(GearId, String)> = mechanism.gears.iter().filter(|g| g.id != id).map(|g| (g.id, g.name.clone())).collect();
    drop_gears(mechanism, |g| !gone.contains(&g));

    let is_input = |role| matches!(role, ShaftRole::Input(_));
    if !mechanism.shafts.iter().any(|s| is_input(s.role)) {
        let largest = mechanism
            .shafts
            .iter()
            .filter(|s| mechanism.is_upright(s.id))
            .map(|s| (reachable(mechanism, vec![s.id]).len(), s.id))
            .max_by_key(|(count, shaft)| (*count, std::cmp::Reverse(*shaft)));
        if let Some((_, shaft)) = largest {
            set_motor(mechanism, spec, 0, shaft);
        }
    }
    let motors = mechanism.shafts.iter().filter(|s| is_input(s.role)).map(|s| s.id).collect();
    let driven = reachable(mechanism, motors);
    let kept: BTreeSet<GearId> = mechanism.gears.iter().filter(|g| driven.contains(&g.shaft)).map(|g| g.id).collect();
    drop_gears(mechanism, |g| kept.contains(&g));
    drop_missing_outputs(mechanism, spec);
    before.into_iter().filter(|(id, _)| mechanism.gear(*id).is_none()).map(|(_, name)| name).collect()
}

fn drop_gears(mechanism: &mut Mechanism, keep: impl Fn(GearId) -> bool) {
    mechanism.gears.retain(|g| keep(g.id));
    mechanism.meshes.retain(|m| keep(m.driver) && keep(m.driven));
    let gears = &mechanism.gears;
    mechanism.shafts.retain(|s| s.standalone.is_some() || gears.iter().any(|g| g.shaft == s.id));
    renew_anchors(mechanism);
}

/// A frame is named after one of its shafts. When that one goes, another takes its place.
fn renew_anchors(mechanism: &mut Mechanism) {
    while let Some((id, lost)) = mechanism.shafts.iter().find_map(|s| {
        let frame = s.frame?;
        (mechanism.frame(frame.anchor) != Some(frame)).then_some((s.id, frame))
    }) {
        for shaft in &mut mechanism.shafts {
            if shaft.frame == Some(lost) {
                shaft.frame = Some(crate::TrainFrame { anchor: id, ..lost });
            }
        }
    }
}

/// Shafts linked to the starting axes by meshes in either direction.
pub fn reachable(mechanism: &Mechanism, from: Vec<ShaftId>) -> BTreeSet<ShaftId> {
    let mut found: BTreeSet<ShaftId> = from.iter().copied().collect();
    let mut queue = VecDeque::from(from);
    while let Some(shaft) = queue.pop_front() {
        for (a, b) in mechanism.meshes.iter().filter_map(|m| mechanism.pair(*m)) {
            for (from, to) in [(a.shaft, b.shaft), (b.shaft, a.shaft)] {
                if from == shaft && relation(a.kind, b.kind).is_some() && found.insert(to) {
                    queue.push_back(to);
                }
            }
        }
    }
    found
}

/// Takes out everything that is linked to `shafts`, with its motors and outputs.
pub fn remove_train(mechanism: &mut Mechanism, spec: &mut DesignSpec, shafts: &[ShaftId]) {
    let group = reachable(mechanism, shafts.to_vec());
    let gone: BTreeSet<GearId> = mechanism.gears.iter().filter(|g| group.contains(&g.shaft)).map(|g| g.id).collect();
    mechanism.gears.retain(|g| !gone.contains(&g.id));
    mechanism.meshes.retain(|m| !gone.contains(&m.driver) && !gone.contains(&m.driven));
    mechanism.shafts.retain(|s| !group.contains(&s.id));
    drop_missing_outputs(mechanism, spec);
    for index in (0..spec.inputs.len()).rev() {
        let role = ShaftRole::Input(index);
        if mechanism.shafts.iter().any(|s| s.role == role) || spec.outputs.iter().any(|o| o.input == index) {
            continue;
        }
        spec.inputs.remove(index);
        for output in spec.outputs.iter_mut().filter(|o| o.input > index) {
            output.input -= 1;
        }
        for shaft in &mut mechanism.shafts {
            if let ShaftRole::Input(n) = &mut shaft.role
                && *n > index
            {
                *n -= 1;
            }
        }
    }
}

/// Outputs whose shaft is gone are no longer asked for.
fn drop_missing_outputs(mechanism: &mut Mechanism, spec: &mut DesignSpec) {
    for index in (0..spec.outputs.len()).rev() {
        if mechanism.shafts.iter().any(|s| s.role == ShaftRole::Output(index)) {
            continue;
        }
        spec.outputs.remove(index);
        for shaft in &mut mechanism.shafts {
            if let ShaftRole::Output(n) = &mut shaft.role
                && *n > index
            {
                *n -= 1;
            }
        }
    }
}

/// Moves motor `index` to another shaft. An output there is no longer an output.
pub fn set_motor(mechanism: &mut Mechanism, spec: &mut DesignSpec, index: usize, target: ShaftId) {
    let Some(input) = spec.inputs.get(index) else {
        return;
    };
    let motor_name = input.name.clone();
    let freed = free_shaft_name(mechanism);
    for shaft in &mut mechanism.shafts {
        if shaft.id == target {
            shaft.role = ShaftRole::Input(index);
            shaft.name.clone_from(&motor_name);
        } else if shaft.role == ShaftRole::Input(index) {
            shaft.role = ShaftRole::Intermediate;
            shaft.name.clone_from(&freed);
        }
    }
    drop_missing_outputs(mechanism, spec);
}

/// Shafts a motor can turn: everything but the shafts of worm wheels, bevel
/// wheels and racks, and those that already have one.
pub fn motor_shafts(mechanism: &Mechanism) -> Vec<ShaftId> {
    mechanism.shafts.iter().filter(|s| mechanism.is_upright(s.id) && !matches!(s.role, ShaftRole::Input(_))).map(|s| s.id).collect()
}
