//! A gearbox between two shafts whose places and angle are given.
//!
//! The motor shaft stands at the origin, perpendicular to the drawing plane. The
//! output shaft passes it at `distance` along Y and runs in the direction
//! `(sin angle, 0, cos angle)`. Moving a shaft along its own axis changes nothing,
//! so distance and angle describe the arrangement completely.
//!
//! [`Lines`] turns the whole arrangement to the directions the user gave.
//!
//! Parallel shafts are joined by the ordinary search, shafts on one line by a
//! planetary set or a train that comes back to its start. For the others the last
//! stage is a bevel or worm pair. Its driver stands parallel to the motor shaft
//! wherever the output shaft can be reached, and spur gears or a belt lead there.

use std::f64::consts::{FRAC_PI_2, PI};

use gear_analysis::{Analysis, settle};
use gear_core::build::pair;
use gear_core::kind::{fitting_distance, reach, sizes};
use gear_core::space::{AXES, Turn, V3, angle_between, cross, dot, unit};
use gear_core::{DesignSpec, Direction, Drive, Gear, GearKind, Mechanism, Motion, Point, Severity, ShaftRole, check};

use super::special::{Stage, combinations, is_strong};
use super::{Candidate, STANDARD_MODULES, SynthError, Train, module, synthesize, tooth_gear, trains};

/// Lines closer than this lie on each other, in mm.
const TOUCHING: f64 = 0.01;
/// Angles closer than this are equal, in radians.
const SAME_ANGLE: f64 = 1e-4;
/// Smallest angle that bevel gears can bridge.
const LEAST_ANGLE_DEG: f64 = 20.0;
/// Combinations of tooth numbers looked at for each way to build the gearbox.
const PLANS: usize = 150;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TwoShafts {
    /// Shortest distance between the lines of the shafts in mm.
    pub distance: f64,
    /// Angle between the shafts in radians, 0 to pi. Beyond a right angle the
    /// shafts cross the other way round.
    pub angle: f64,
}

impl TwoShafts {
    pub fn is_parallel(&self) -> bool {
        self.angle < SAME_ANGLE || PI - self.angle < SAME_ANGLE
    }

    fn is_square(&self) -> bool {
        (self.angle - FRAC_PI_2).abs() < SAME_ANGLE
    }

    /// The arrangement of the motor and output shafts of a mechanism.
    pub fn of(mechanism: &Mechanism) -> Option<Self> {
        let find = |role| mechanism.shafts.iter().find(|s| s.role == role);
        let (a, b) = (find(ShaftRole::Input(0))?, find(ShaftRole::Output(0))?);
        let wheel = mechanism.gears.iter().filter(|g| g.shaft == b.id).find_map(|g| mechanism.lying_wheel(g.id));
        let Some(wheel) = wheel else {
            return Some(Self { distance: a.position.distance(b.position), angle: 0.0 });
        };
        let [x, y, z] = wheel.direction();
        let flat = x.hypot(y);
        let (dx, dy) = (wheel.center.x - a.position.x, wheel.center.y - a.position.y);
        let side = (x * dy - y * dx) / flat;
        // Seen so that the output shaft passes on the positive side.
        let up = if side < 0.0 { -z } else { z };
        Some(Self { distance: side.abs(), angle: flat.atan2(up) })
    }

    fn matches(&self, other: &Self) -> bool {
        let same = |angle: f64| (self.angle - angle).abs() < SAME_ANGLE;
        // Lines that meet, or never cross, look the same from both sides.
        let mirrored = (self.distance < TOUCHING || self.is_parallel()) && same(PI - other.angle);
        (self.distance - other.distance).abs() < TOUCHING && (same(other.angle) || mirrored)
    }
}

/// Two shafts by their directions in space.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lines {
    /// Unit vectors.
    pub motor: V3,
    pub output: V3,
    /// Shortest distance between the lines in mm.
    pub distance: f64,
    /// The output shaft passes the motor shaft on the opposite side.
    pub other_side: bool,
}

impl Lines {
    pub fn place(&self) -> TwoShafts {
        let angle = angle_between(self.motor, self.output);
        TwoShafts {
            distance: self.distance,
            // From the other side the shafts cross the other way round.
            angle: if self.other_side { PI - angle } else { angle },
        }
    }

    /// Unit vector from the motor shaft to the output shaft, perpendicular to both.
    /// Parallel shafts leave it open; then it points up as far as possible.
    pub fn offset(&self) -> V3 {
        let common = if self.place().is_parallel() { None } else { unit(cross(self.motor, self.output)) };
        let beside = |axis: V3| {
            let along = dot(axis, self.motor);
            let across = std::array::from_fn(|i| axis[i] - along * self.motor[i]);
            (along.abs() < 0.9).then(|| unit(across)).flatten()
        };
        let side = common.or_else(|| beside(AXES[1])).or_else(|| beside(AXES[2])).unwrap_or(AXES[0]);
        if self.other_side { side.map(|v| -v) } else { side }
    }

    /// Takes the arrangement of [`gearbox`] to these lines.
    fn turn(&self) -> Turn {
        let up = self.offset();
        Turn::from_axes([cross(up, self.motor), up, self.motor])
    }
}

/// Designs that turn the output of `spec` as wanted, together with the request
/// they answer. The one with the fewest gears comes first, then the smallest. Only the first input and output are used. Belts and
/// chains appear only when they are named in `extras`.
pub fn gearbox(spec: &DesignSpec, lines: &Lines, extras: &[Drive], max_candidates: usize) -> Result<(DesignSpec, Vec<Candidate>), SynthError> {
    gearbox_for(spec, lines, extras, max_candidates, Drive::Auto)
}

/// Restrict the final transmission before ranking, so a cheaper family cannot
/// displace all candidates of the requested kind.
pub(super) fn gearbox_for(
    spec: &DesignSpec,
    lines: &Lines,
    extras: &[Drive],
    max_candidates: usize,
    requested: Drive,
) -> Result<(DesignSpec, Vec<Candidate>), SynthError> {
    let invalid = |text: &str| Err(SynthError::InvalidSpec(text.into()));
    let place = lines.place();
    let mut spec = spec.clone();
    spec.inputs.truncate(1);
    spec.outputs.truncate(1);
    let ([input], [output]) = (&mut spec.inputs[..], &mut spec.outputs[..]) else {
        return Err(SynthError::Empty);
    };
    (input.position, output.position) = (None, None);
    (output.input, output.drive) = (0, Drive::Auto);
    super::validate(&spec)?;
    if !place.distance.is_finite() || place.distance < 0.0 {
        return invalid("Miller arasındaki uzaklık sıfır ya da daha büyük olmalı.");
    }
    let from_parallel = place.angle.min(PI - place.angle).to_degrees();
    if !place.angle.is_finite() || from_parallel < 0.0 || (!place.is_parallel() && from_parallel < LEAST_ANGLE_DEG - 1e-6) {
        return invalid("Bu açıda dişli yapılamıyor. Miller paralel olmalı ya da aralarında 20° ile 160° arasında bir açı bulunmalı.");
    }

    if place.is_parallel() && place.distance >= TOUCHING {
        spec.inputs[0].position = Some(Point::new(0.0, 0.0));
        spec.outputs[0].position = Some(Point::new(0.0, place.distance));
    }
    let compatible = match requested {
        Drive::Auto => true,
        Drive::Worm => place.is_square(),
        Drive::Bevel => !place.is_parallel(),
        Drive::Spur => place.is_parallel(),
        Drive::Helical | Drive::Herringbone => place.is_parallel() && place.distance >= TOUCHING,
        _ => false,
    };
    if !compatible {
        return invalid("Seçilen dişli türü bu mil yerleşimine uygun değil. Mil yönlerini değiştirin veya Otomatik seçin.");
    }
    let mut trouble = None;
    let mut found = if !place.is_parallel() {
        at_an_angle(&spec, place, extras, requested)
    } else if place.distance < TOUCHING {
        on_one_line(&spec, requested)
    } else {
        // "Auto" would take a belt for long distances by itself.
        let mut all = Vec::new();
        for drive in std::iter::once(Drive::Spur).chain(extras.iter().copied()) {
            if requested != Drive::Auto && drive != requested {
                continue;
            }
            let mut one = spec.clone();
            one.outputs[0].drive = drive;
            match synthesize(&one, max_candidates) {
                Ok(designs) => all.extend(designs),
                Err(error) => trouble = trouble.or(Some(error)),
            }
        }
        all
    };
    if let Some(error) = trouble.filter(|_| found.is_empty()) {
        return Err(error);
    }
    if found.is_empty() {
        let reason = if place.is_parallel() {
            "Aynı eksendeki miller için hızı ya da dönüş yönünü değiştirin veya milleri birbirinden ayırın."
        } else {
            "Hızı, dönüş yönünü ya da miller arasındaki uzaklığı değiştirin; motor gücü yüksekse daha güçlü bir malzeme seçin."
        };
        return Err(SynthError::NoSolution { output: spec.outputs[0].name.clone(), reason: reason.into() });
    }
    found.sort_by(|a, b| {
        let fewer = a.gear_count().cmp(&b.gear_count());
        fewer.then(bulk(a).total_cmp(&bulk(b)))
    });
    found.truncate(max_candidates);
    for candidate in &mut found {
        candidate.mechanism.turn = lines.turn();
    }
    spec.outputs[0].drive = requested;
    Ok((spec, found))
}

/// Decides between gearboxes with equally many gears.
fn bulk(candidate: &Candidate) -> f64 {
    let gears = &candidate.mechanism.gears;
    gears.iter().map(Gear::outer_radius).sum()
}

/// Accepts a mechanism that runs, is strong enough with its real shafts and
/// still has them where they were asked for.
fn finish(spec: &DesignSpec, place: TwoShafts, mut mechanism: Mechanism, error: f64) -> Option<Candidate> {
    let works = |m: &Mechanism| {
        let motion = Motion::solve(m, spec);
        check(m, spec, &motion).iter().all(|p| p.severity() != Severity::Error).then_some(motion)
    };
    works(&mechanism)?;
    settle(&mut mechanism, spec, false);
    let motion = works(&mechanism)?;
    let fits = Analysis::new(&mechanism, spec, &motion).is_safe() && TwoShafts::of(&mechanism).is_some_and(|p| place.matches(&p));
    fits.then(|| Candidate { mechanism, ratio_errors: vec![error] })
}

/// Smallest standard module that is strong enough, and the ones after it.
fn modules(spec: &DesignSpec, train: &Train) -> impl Iterator<Item = f64> {
    let least = module(spec, 0, train).unwrap_or(f64::INFINITY);
    STANDARD_MODULES.into_iter().filter(move |m| *m >= least)
}

fn on_one_line(spec: &DesignSpec, requested: Drive) -> Vec<Candidate> {
    let place = TwoShafts { distance: 0.0, angle: 0.0 };
    let mut planetary = spec.clone();
    planetary.outputs[0].drive = Drive::Planetary;
    let mut found = if requested == Drive::Auto { synthesize(&planetary, 1).unwrap_or_default() } else { Vec::new() };
    found.retain(|c| TwoShafts::of(&c.mechanism).is_some_and(|p| place.matches(&p)));

    let wants = |direction| [direction, Direction::Any].contains(&spec.outputs[0].direction);
    let returning = wants(Direction::SameAsInput)
        .then(|| first_returning(spec, place, false))
        .flatten()
        .or_else(|| wants(Direction::OppositeToInput).then(|| first_returning(spec, place, true)).flatten());
    found.extend(returning);
    if found.is_empty() {
        // Every stage reverses the direction.
        let ways = [(3, Direction::OppositeToInput), (4, Direction::SameAsInput)];
        found.extend(ways.into_iter().filter(|(_, direction)| wants(*direction)).find_map(|(stages, _)| first_round_trip(spec, place, stages)));
    }
    found
}

/// Three or four stages around side shafts and back to the line, for speeds that
/// two stages cannot reach.
fn first_round_trip(spec: &DesignSpec, place: TwoShafts, stages: usize) -> Option<Candidate> {
    let target = spec.outputs[0].rpm / spec.inputs[0].rpm;
    let mut plans = trains(spec, &super::pairs(spec), stages, target);
    plans.sort_by_key(|t| t.pairs.iter().map(|(a, b)| a + b).sum::<u32>());
    let home = Point::new(0.0, 0.0);
    // Where circles around `a` and `b` meet.
    let meet = |a: Point, ra: f64, b: Point, rb: f64, side: f64| {
        let d = a.distance(b);
        let cos = (d * d + ra * ra - rb * rb) / (2.0 * d * ra);
        (cos.abs() < 0.98).then(|| a.polar(ra, a.angle_to(b) + side * cos.acos()))
    };
    plans.iter().take(PLANS).find_map(|train| {
        modules(spec, train).take(2).find_map(|m| {
            let length = |k: usize| {
                let (a, b) = train.pairs[k];
                f64::from(a + b) / 2.0 * m
            };
            let first = Point::new(0.0, length(0));
            let mut points = vec![first];
            if stages == 3 {
                points.push(meet(first, length(1), home, length(2), 1.0)?);
            } else {
                let least = (length(0) - length(1)).abs().max((length(2) - length(3)).abs());
                let most = (length(0) + length(1)).min(length(2) + length(3));
                let across = (least + most) / 2.0;
                let second = meet(first, length(1), home, across, 1.0)?;
                points.push(second);
                points.push(meet(second, length(2), home, length(3), 1.0)?);
            }
            points.push(home);
            let gear = |teeth| tooth_gear(train, teeth, m, false);
            let mut chain = Chain::new(spec, gear(train.pairs[0].0));
            for (k, (&(a, b), at)) in train.pairs.iter().zip(points).enumerate() {
                if k > 0 {
                    chain.next_stage(gear(a), k as i32);
                }
                chain.mesh(gear(b), k as i32, at, k + 1 == stages);
            }
            finish(spec, place, chain.mechanism, train.error)
        })
    })
}

/// Two stages through a shaft beside the line and back. An idler in the second
/// stage reverses the output.
fn first_returning(spec: &DesignSpec, place: TwoShafts, reversed: bool) -> Option<Candidate> {
    let target = spec.outputs[0].rpm / spec.inputs[0].rpm;
    let teeth = spec.min_teeth.max(18)..=spec.max_teeth;
    let allowed = |a: u32, b: u32| teeth.contains(&b) && f64::from(a.max(b)) <= spec.max_stage_ratio * f64::from(a.min(b));
    let mut plans: Vec<Train> = Vec::new();
    let mut add = |[a, b, c, d]: [u32; 4]| {
        if !allowed(a, b) || !allowed(c, d) {
            return;
        }
        let error = f64::from(a * c) / f64::from(b * d) / target - 1.0;
        if error.abs() <= spec.ratio_tolerance {
            plans.push(Train { pairs: vec![(a, b), (c, d)], error, ..Train::default() });
        }
    };
    for a in teeth.clone() {
        for b in teeth.clone() {
            let second = target * f64::from(b) / f64::from(a);
            if reversed {
                // The gears of the second stage must not touch each other.
                for c in teeth.clone().take_while(|c| c + 18 + 5 <= a + b) {
                    let d = (f64::from(c) / second).round();
                    if d < 1000.0 && c + d as u32 + 5 <= a + b {
                        add([a, b, c, d as u32]);
                    }
                }
            } else {
                let c = (f64::from(a + b) * second / (1.0 + second)).round() as u32;
                if teeth.contains(&c) && c < a + b {
                    add([a, b, c, a + b - c]);
                }
            }
        }
    }
    plans.sort_by_cached_key(|t| {
        let size: u32 = t.pairs[0].0 + t.pairs[0].1;
        ((t.error.abs() * 200.0) as u32, size, t.error.abs().to_bits())
    });
    plans.truncate(PLANS);
    plans.into_iter().find_map(|mut train| {
        let [(a, b), (c, d)] = train.pairs[..] else {
            return None;
        };
        let between = f64::from(a + b) / 2.0;
        if reversed {
            let least = (a + b).saturating_sub(c + d) / 2 + 2;
            train.idlers = 1;
            train.size = least.max(18).max(c.max(d).div_ceil(4));
        }
        modules(spec, &train).take(3).find_map(|m| {
            let gear = |teeth| tooth_gear(&train, teeth, m, false);
            let side = Point::new(0.0, between * m);
            let home = Point::new(0.0, 0.0);
            let mut chain = Chain::new(spec, gear(a));
            chain.mesh(gear(b), 0, side, false);
            chain.next_stage(gear(c), 1);
            if reversed {
                let size = train.size;
                let (r, s) = (f64::from(c + size) / 2.0 * m, f64::from(size + d) / 2.0 * m);
                let distance = between * m;
                let cos = (distance * distance + r * r - s * s) / (2.0 * distance * r);
                if cos.abs() >= 1.0 {
                    return None;
                }
                let at = side.polar(r, side.angle_to(home) + cos.acos());
                chain.mesh(gear(size), 1, at, false);
            }
            chain.mesh(gear(d), 1, home, true);
            finish(spec, place, chain.mechanism, train.error)
        })
    })
}

/// Builds a mechanism from the motor on.
struct Chain<'a> {
    spec: &'a DesignSpec,
    mechanism: Mechanism,
    last: gear_core::GearId,
}

impl<'a> Chain<'a> {
    fn new(spec: &'a DesignSpec, first: Gear) -> Self {
        let mut mechanism = Mechanism::default();
        let home = Point::new(0.0, 0.0);
        let shaft = mechanism.add_shaft(&spec.inputs[0].name, ShaftRole::Input(0), home, true);
        let last = mechanism.add_element(shaft, first.kind, first.geometry, first.face_width, 0);
        Self { spec, mechanism, last }
    }

    /// Adds a gear that runs with the last one, on a new shaft.
    fn mesh(&mut self, gear: Gear, layer: i32, at: Point, is_output: bool) {
        let m = &mut self.mechanism;
        let shaft = if is_output {
            m.add_shaft(&self.spec.outputs[0].name, ShaftRole::Output(0), at, true)
        } else {
            let name = format!("Ara mil {}", m.shafts.len());
            m.add_shaft(name, ShaftRole::Intermediate, at, false)
        };
        let id = m.add_element(shaft, gear.kind, gear.geometry, gear.face_width, layer);
        if let Some(added) = m.gear_mut(id) {
            added.tilt = gear.tilt;
        }
        m.add_mesh(self.last, id);
        self.last = id;
    }

    /// Adds a gear beside the last one on the same shaft.
    fn next_stage(&mut self, gear: Gear, layer: i32) {
        let m = &mut self.mechanism;
        let Some(shaft) = m.gear(self.last).map(|g| g.shaft) else {
            return;
        };
        self.last = m.add_element(shaft, gear.kind, gear.geometry, gear.face_width, layer);
    }
}

/// Which way the output shaft leaves its wheel, along X.
#[derive(Clone, Copy)]
struct Turnoff {
    side: f64,
    /// Bevel pinion under or over the wheel; left-handed worm.
    mirrored: bool,
    tilt: f64,
    /// Sign of the speed of the wheel for a motor that turns positively.
    sign: f64,
}

/// What leads from the motor to the driver of the last stage.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Lead {
    Spur(usize),
    /// One spur stage with an even number of idlers, which bridge a distance.
    Row,
    /// Belt or chain.
    Loop(Drive),
}

struct Plan {
    train: Train,
    belt: Option<Stage>,
    last: Stage,
    turnoff: Turnoff,
}

impl Plan {
    /// Whether the gears before the last stage span the distance with the largest
    /// teeth there are.
    fn reaches(&self, place: TwoShafts) -> bool {
        let largest = STANDARD_MODULES.into_iter().fold(0.0, f64::max);
        let teeth: u32 = self.train.pairs.iter().map(|(a, b)| a + b).sum();
        let idlers = self.train.idlers as f64 * f64::from(self.train.size);
        let span = (f64::from(teeth) / 2.0 + idlers) * largest / self.train.helix.cos();
        span >= self.lead_distance(place).abs() - 1e-6
    }

    /// Where the driver of the last stage has to be, along Y.
    fn lead_distance(&self, place: TwoShafts) -> f64 {
        let Stage { driver, driven } = &self.last;
        if matches!(driver.kind, GearKind::Worm { .. }) {
            place.distance - self.turnoff.side * (driver.pitch_radius() + driven.pitch_radius())
        } else {
            place.distance
        }
    }

    fn size(&self) -> f64 {
        // Teeth stand in for the size of gears without a module yet.
        let teeth: u32 = self.train.pairs.iter().map(|(a, b)| a + b).sum();
        let idlers = self.train.idlers as f64 * f64::from(self.train.size);
        self.last.size() + self.belt.as_ref().map_or(0.0, Stage::size) + f64::from(teeth) / 2.0 + idlers
    }
}

fn at_an_angle(spec: &DesignSpec, place: TwoShafts, extras: &[Drive], requested: Drive) -> Vec<Candidate> {
    let mut found = Vec::new();
    for drive in [Drive::Bevel, Drive::Worm] {
        if requested != Drive::Auto && drive != requested {
            continue;
        }
        if drive == Drive::Worm && !place.is_square() {
            continue;
        }
        // The wheel on either side of the motor shaft: they turn the output in
        // opposite ways, so both are offered.
        for side in [1.0, -1.0] {
            let first = |leads: &[Lead]| {
                leads.iter().find_map(|&lead| plans(spec, place, drive, lead, side).iter().find_map(|plan| build(spec, place, plan)))
            };
            let gears = first(&[Lead::Spur(0), Lead::Spur(1), Lead::Spur(2), Lead::Spur(3)]);
            let is_direct = gears.as_ref().is_some_and(|c| c.mechanism.gears.len() == 2);
            if !is_direct {
                found.extend(first(&[Lead::Row]));
                for &drive in extras {
                    found.extend(first(&[Lead::Loop(drive)]));
                }
            }
            found.extend(gears);
        }
    }
    found
}

fn turnoffs(drive: Drive, place: TwoShafts) -> Vec<Turnoff> {
    let mut all = Vec::new();
    for side in [1.0, -1.0] {
        for mirrored in [false, true] {
            let mut tilt = side * (FRAC_PI_2 - place.angle);
            if tilt.abs() < SAME_ANGLE {
                tilt = 0.0;
            }
            all.push(Turnoff { side, mirrored, tilt, sign: if mirrored { -1.0 } else { 1.0 } });
        }
    }
    if drive == Drive::Worm {
        all.iter_mut().for_each(|t| t.tilt = 0.0);
    }
    all
}

/// Tooth numbers worth trying for one way to build the gearbox, best first.
fn plans(spec: &DesignSpec, place: TwoShafts, drive: Drive, lead: Lead, side: f64) -> Vec<Plan> {
    let target = spec.outputs[0].rpm / spec.inputs[0].rpm;
    let (stages, sign) = match lead {
        Lead::Spur(n) => (n, if n % 2 == 0 { 1.0 } else { -1.0 }),
        Lead::Row => (1, -1.0),
        Lead::Loop(_) => (1, 1.0),
    };
    // Only a shaft that passes the motor shaft can be reached without a lead.
    if stages == 0 && drive == Drive::Bevel && place.distance >= TOUCHING {
        return Vec::new();
    }
    let wanted = match spec.outputs[0].direction {
        Direction::Any => None,
        Direction::SameAsInput => Some(1.0),
        Direction::OppositeToInput => Some(-1.0),
    };
    let mut teeth = combinations(drive, target);
    if stages == 0 {
        teeth.retain(|(_, r)| (r / target - 1.0).abs() <= spec.ratio_tolerance);
        teeth.sort_by_key(|((a, b), r)| (((r / target - 1.0).abs() * 200.0) as u32, a + b));
    } else {
        // A worm does most of the work itself.
        let ideal = if drive == Drive::Worm { (target * 2.0).min(1.0 / 8.0) } else { target.powf(1.0 / (stages + 1) as f64) };
        let away = |r: f64| ((r / ideal).ln().abs() * 20.0) as u32;
        teeth.sort_by_key(|((a, b), r)| (away(*r), a + b));
    }
    teeth.truncate(40);

    let pairs = super::pairs(spec);
    let belts = match lead {
        Lead::Loop(drive) => combinations(drive, target),
        _ => Vec::new(),
    };
    let mut plans = Vec::new();
    for turnoff in turnoffs(drive, place).into_iter().filter(|t| t.side == side) {
        if wanted.is_some_and(|w| w != sign * turnoff.sign) {
            continue;
        }
        for &((a, b), _) in &teeth {
            for last in last_stages(spec, place, drive, turnoff, [a, b], stages == 0) {
                let rest = target / last.ratio();
                match lead {
                    Lead::Spur(0) => plans.push(Plan { train: Train { error: 1.0 / rest - 1.0, ..Train::default() }, belt: None, last, turnoff }),
                    Lead::Spur(n) => {
                        for train in trains(spec, &pairs, n, rest).into_iter().take(3) {
                            plans.push(Plan { train, belt: None, last: last.clone(), turnoff });
                        }
                    }
                    Lead::Row => {
                        for train in trains(spec, &pairs, 1, rest).into_iter().take(2) {
                            plans.extend(row(spec, place, &train).map(|train| Plan { train, belt: None, last: last.clone(), turnoff }));
                        }
                    }
                    Lead::Loop(drive) => {
                        let close = belts.iter().filter(|(_, r)| (r / rest - 1.0).abs() <= spec.ratio_tolerance);
                        let smallest = close.min_by_key(|((a, b), _)| a + b);
                        let Some(&((a, b), r)) = smallest else {
                            continue;
                        };
                        plans.push(Plan {
                            train: Train { error: r / rest - 1.0, ..Train::default() },
                            belt: belt(spec, drive, [a, b]),
                            last: last.clone(),
                            turnoff,
                        });
                    }
                }
            }
        }
    }
    if matches!(lead, Lead::Loop(_)) {
        plans.retain(|p| p.belt.is_some());
    }
    // Small gears that cannot reach the output shaft must not crowd out the others.
    plans.retain(|p| p.belt.is_some() || p.reaches(place));
    plans.sort_by(|a, b| a.size().total_cmp(&b.size()));
    plans.truncate(PLANS);
    plans
}

/// Adds as few idlers as the distance needs. Bevel wheels meet the output shaft at
/// the full distance; for worms the difference is small enough to be made up by the
/// direction of the row.
fn row(spec: &DesignSpec, place: TwoShafts, train: &Train) -> Option<Train> {
    let (a, b) = *train.pairs.first()?;
    let least = spec.min_teeth.max(18).max(a.max(b).div_ceil(5));
    let most = spec.max_teeth.min(5 * a.min(b));
    let mut row = train.clone();
    row.size = least;
    row.idlers = 2;
    modules(spec, &row).find_map(|m| {
        let missing = place.distance / m - f64::from(a + b) / 2.0;
        (2..=14).step_by(2).find_map(|idlers| {
            let size = (1.1 * missing / idlers as f64).ceil();
            if size < f64::from(least) || size > f64::from(most) {
                return None;
            }
            let mut row = train.clone();
            (row.idlers, row.size) = (idlers, size as u32);
            Some(row)
        })
    })
}

/// The smallest belt or chain that carries the motor power.
fn belt(spec: &DesignSpec, drive: Drive, teeth: [u32; 2]) -> Option<Stage> {
    sizes(pair_kind(drive))
        .iter()
        .map(|size| {
            let [driver, driven] = pair(drive, false, size, teeth);
            Stage { driver, driven }
        })
        .find(|stage| is_strong(spec, 0, stage, true))
}

/// The last pair in the smallest sizes that are strong enough. Without a lead a
/// worm must fill the distance exactly, which its own diameter allows.
fn last_stages(spec: &DesignSpec, place: TwoShafts, drive: Drive, turnoff: Turnoff, teeth: [u32; 2], direct: bool) -> Vec<Stage> {
    let kind = pair_kind(drive);
    let mut found = Vec::new();
    for size in sizes(kind) {
        let [mut driver, mut driven] = pair(drive, false, &size, teeth);
        match &mut driver.kind {
            GearKind::BevelPinion { above } => {
                *above = turnoff.mirrored;
                driven.kind = GearKind::BevelWheel { above: turnoff.mirrored };
                driven.tilt = turnoff.tilt;
            }
            GearKind::Worm { quotient, left_hand, .. } => {
                *left_hand = turnoff.mirrored;
                if direct {
                    *quotient = 2.0 * place.distance / size.module - f64::from(teeth[1]);
                    if !(7.0..=20.0).contains(quotient) {
                        continue;
                    }
                }
            }
            _ => {}
        }
        let is_possible = drive != Drive::Bevel || gear_core::kind::bevel_fits(&driver, &driven);
        let stage = Stage { driver, driven };
        if is_possible && is_strong(spec, 0, &stage, false) {
            found.push(stage);
            // Larger ones help when the shaft turns out thick.
            if found.len() == 3 {
                break;
            }
        }
    }
    found
}

fn pair_kind(drive: Drive) -> GearKind {
    gear_core::build::pair_kinds(drive, false).0
}

/// Puts the parts of a plan in their places.
fn build(spec: &DesignSpec, place: TwoShafts, plan: &Plan) -> Option<Candidate> {
    let turnoff = plan.turnoff;
    let Stage { driver, driven } = &plan.last;
    let heading = if turnoff.side > 0.0 { 0.0 } else { PI };
    let is_worm = matches!(driver.kind, GearKind::Worm { .. });
    let offset = driver.pitch_radius() + driven.pitch_radius();
    let y = plan.lead_distance(place);
    let length = plan.last.comfortable_distance();
    let shaft_end = |from: Point| {
        if is_worm {
            let along = (length * length - offset * offset).max(0.0).sqrt();
            Point::new(from.x + turnoff.side * along, place.distance)
        } else {
            from.polar(length, heading)
        }
    };

    let home = Point::new(0.0, 0.0);
    if plan.belt.is_none() && plan.train.pairs.is_empty() {
        if y.abs() > 1e-6 {
            return None;
        }
        let mut chain = Chain::new(spec, driver.clone());
        chain.mesh(driven.clone(), 0, shaft_end(home), true);
        return finish(spec, place, chain.mechanism, plan.train.error);
    }

    // The steps before it, as pairs of gears and their distances.
    let mut leads: Vec<Vec<(Gear, Gear, f64)>> = Vec::new();
    if let Some(belt) = &plan.belt {
        let mut distance = belt.comfortable_distance();
        let step = PI * belt.driver.geometry.module;
        for n in 0..6 {
            if distance >= y.abs() {
                break;
            }
            let wanted = y.abs() + f64::from(n) * step;
            distance = fitting_distance(&belt.driver, &belt.driven, wanted);
        }
        leads.push(vec![(belt.driver.clone(), belt.driven.clone(), distance)]);
    } else {
        for m in modules(spec, &plan.train) {
            let gear = |teeth| tooth_gear(&plan.train, teeth, m, false);
            let mut links = plan.train.pairs.clone();
            if plan.train.idlers > 0 {
                // Every idler is driven by one link and drives the next.
                let (size, last) = (plan.train.size, links.pop()?);
                links.push((last.0, size));
                links.extend((1..plan.train.idlers).map(|_| (size, size)));
                links.push((size, last.1));
            }
            let steps: Vec<(Gear, Gear, f64)> = links
                .into_iter()
                .filter_map(|(a, b)| {
                    let (a, b) = (gear(a), gear(b));
                    let distance = reach(&a, &b)?.distance;
                    Some((a, b, distance))
                })
                .collect();
            if steps.iter().map(|s| s.2).sum::<f64>() >= y.abs() {
                leads.push(steps);
                if leads.len() == 2 {
                    break;
                }
            }
        }
    }

    for steps in &leads {
        let total: f64 = steps.iter().map(|s| s.2).sum();
        if total < y.abs() {
            continue;
        }
        let x = (total * total - y * y).max(0.0).sqrt();
        for side in [turnoff.side, -turnoff.side] {
            let direction = home.angle_to(Point::new(side * x, y));
            // The last stage goes beyond the others, or under all of them.
            let idles = plan.train.idlers > 0;
            let above = if idles { 1 } else { steps.len() as i32 };
            for layer in [above, -1] {
                let mut chain = Chain::new(spec, steps[0].0.clone());
                let mut at = home;
                for (k, (a, b, distance)) in steps.iter().enumerate() {
                    let own = if idles { 0 } else { k as i32 };
                    if k > 0 && !idles {
                        chain.next_stage(a.clone(), own);
                    }
                    at = at.polar(*distance, direction);
                    chain.mesh(b.clone(), own, at, false);
                }
                chain.next_stage(driver.clone(), layer);
                chain.mesh(driven.clone(), layer, shaft_end(at), true);
                let done = finish(spec, place, chain.mechanism, plan.train.error);
                if done.is_some() {
                    return done;
                }
            }
        }
    }
    None
}
