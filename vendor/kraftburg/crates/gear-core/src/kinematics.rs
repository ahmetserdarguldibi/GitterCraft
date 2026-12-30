//! Shaft speeds and gear angles.

use std::collections::{BTreeMap, VecDeque};
use std::f64::consts::{PI, TAU};

use gear_geometry::Point;
use gear_geometry::drives::{strand_angle, strand_length};

use crate::{
    DesignSpec, Gear, GearId, GearKind, Mechanism, Mesh, Relation, ShaftId, ShaftRole,
    check::mesh_issue,
    kind::{lying_wheel, relation, speed_ratio, within_pitch},
};

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Motion {
    /// Signed speed in rpm, positive counter-clockwise; mm/s for a rack. Shafts
    /// that no input drives are absent.
    speeds: BTreeMap<ShaftId, f64>,
    /// Which input (index into `DesignSpec::inputs`) drives each shaft.
    sources: BTreeMap<ShaftId, usize>,
    /// The mesh `(driver, driven)` through which each shaft receives power.
    feeds: BTreeMap<ShaftId, (GearId, GearId)>,
    /// Mounting angle of each gear so that teeth interleave.
    offsets: BTreeMap<GearId, f64>,
    /// Meshes that would force a shaft to turn at two speeds at once.
    pub conflicts: Vec<Mesh>,
}

impl Motion {
    pub fn solve(mechanism: &Mechanism, spec: &DesignSpec) -> Self {
        let mut motion = Self::default();
        let mut queue = VecDeque::new();
        for shaft in &mechanism.shafts {
            if let ShaftRole::Input(index) = shaft.role
                && let Some(input) = spec.inputs.get(index)
            {
                let sign = if input.clockwise { -1.0 } else { 1.0 };
                motion.speeds.insert(shaft.id, sign * input.rpm);
                motion.sources.insert(shaft.id, index);
                queue.push_back(shaft.id);
            }
        }
        let meshes: Vec<Mesh> = mechanism.meshes.iter().copied().filter(|m| mesh_issue(mechanism, *m).is_none()).collect();

        while let Some(shaft) = queue.pop_front() {
            for gear in mechanism.gears.iter().filter(|g| g.shaft == shaft) {
                for mesh in &meshes {
                    let other = if mesh.driver == gear.id {
                        mesh.driven
                    } else if mesh.driven == gear.id {
                        mesh.driver
                    } else {
                        continue;
                    };
                    motion.transmit(mechanism, *mesh, gear.id, other, &mut queue);
                }
            }
        }
        motion
    }

    fn transmit(&mut self, mechanism: &Mechanism, mesh: Mesh, from: GearId, to: GearId, queue: &mut VecDeque<ShaftId>) {
        let (Some(a), Some(b)) = (mechanism.gear(from), mechanism.gear(to)) else {
            return;
        };
        let (Some(pos_a), Some(pos_b)) = (mechanism.gear_position(from), mechanism.gear_position(to)) else {
            return;
        };
        let forward = mesh.driver == from;
        let (driver, driven) = if forward { (a, b) } else { (b, a) };
        let Some(ratio) = speed_ratio(driver, driven) else {
            return;
        };
        let speed = self.speeds[&a.shaft] * if forward { ratio } else { 1.0 / ratio };
        match self.speeds.get(&b.shaft) {
            Some(known) if (known - speed).abs() > 1e-6 * speed.abs().max(1.0) => {
                if !self.conflicts.contains(&mesh) {
                    self.conflicts.push(mesh);
                }
                return;
            }
            Some(_) => {}
            None => {
                self.speeds.insert(b.shaft, speed);
                self.feeds.insert(b.shaft, (from, to));
                self.sources.insert(b.shaft, self.sources[&a.shaft]);
                queue.push_back(b.shaft);
            }
        }
        let known = *self.offsets.entry(from).or_insert(0.0);
        // The rules below are written for the driver; between two external gears
        // they hold in both directions.
        self.offsets.entry(to).or_insert_with(|| mounting_angle(a, b, pos_a, pos_b, known));
    }

    pub fn speed(&self, shaft: ShaftId) -> Option<f64> {
        self.speeds.get(&shaft).copied()
    }

    /// The gears `(driver, driven)` that turn this shaft; `None` for inputs.
    pub fn feed(&self, shaft: ShaftId) -> Option<(GearId, GearId)> {
        self.feeds.get(&shaft).copied()
    }

    /// Index of the input that drives this shaft.
    pub fn source(&self, shaft: ShaftId) -> Option<usize> {
        self.sources.get(&shaft).copied()
    }

    /// Gear angle in radians after `seconds` of running.
    pub fn gear_angle(&self, mechanism: &Mechanism, gear: GearId, seconds: f64) -> f64 {
        let speed = mechanism.gear(gear).and_then(|g| self.speed(g.shaft)).unwrap_or(0.0);
        let offset = self.offsets.get(&gear).copied().unwrap_or(0.0);
        // Whole turns are removed first to keep precision during long runs.
        offset + (speed / 60.0 * seconds).fract() * TAU
    }
}

/// Mounting angle of `b` that makes its teeth fit into those of `a`.
///
/// Angles of lying wheels turn counter-clockwise seen from the free shaft end and
/// start at the direction from the wheel centre to the pitch point.
fn mounting_angle(a: &Gear, b: &Gear, pos_a: Point, pos_b: Point, offset_a: f64) -> f64 {
    let (za, zb) = (f64::from(a.geometry.teeth), f64::from(b.geometry.teeth));
    let line = pos_a.angle_to(pos_b);
    match relation(a.kind, b.kind) {
        // Tooth phases of both gears on the centre line must add up to half a
        // pitch: a tooth of one gear faces a gap of the other.
        None | Some(Relation::External) => {
            let phase_a = za * (offset_a - line) / TAU;
            line + PI + TAU * (0.5 - phase_a) / zb
        }
        // Angle zero of a ring is a tooth space, so equal phases fit.
        Some(Relation::Internal) => {
            let contact = line + PI;
            contact + za * (offset_a - contact) / zb
        }
        // The carrier may stand anywhere; the ring is placed to suit it.
        Some(Relation::Planetary | Relation::Rack) => 0.0,
        Some(Relation::Bevel) => {
            let sign = if a.kind == (GearKind::BevelPinion { above: true }) { -1.0 } else { 1.0 };
            (sign * za * (offset_a - line) + PI) / zb
        }
        Some(Relation::Worm) => {
            let sign = match a.kind {
                GearKind::Worm { left_hand: true, .. } => -1.0,
                _ => 1.0,
            };
            let toward_wheel = lying_wheel(a, b, pos_a, pos_b).map_or(line, |w| w.axis + PI / 2.0);
            (sign * za * (offset_a - toward_wheel) - PI) / zb
        }
        // The gaps of both wheels must match the same belt teeth or rollers.
        Some(Relation::Belt | Relation::Chain) => {
            let (ra, rb) = (a.pitch_radius(), b.pitch_radius());
            let distance = pos_a.distance(pos_b);
            let leaves = line + strand_angle(ra, rb, distance);
            let straight = strand_length(ra, rb, distance) / (PI * a.geometry.module);
            let phase = straight + (offset_a + PI / za - leaves) * za / TAU;
            within_pitch(leaves - PI / zb + phase * TAU / zb, zb)
        }
    }
}

/// Where the planets of a set stand and how far they have turned.
pub struct PlanetPoses {
    /// Direction from the centre and own angle of each planet.
    pub planets: Vec<(f64, f64)>,
    /// Angle of the fixed ring.
    pub ring: f64,
}

pub fn planet_poses(sun: &Gear, set: &Gear, sun_angle: f64, carrier_angle: f64) -> PlanetPoses {
    let GearKind::PlanetSet { planets } = set.kind else {
        return PlanetPoses { planets: Vec::new(), ring: 0.0 };
    };
    let (zs, zr) = (f64::from(sun.geometry.teeth), f64::from(set.geometry.teeth));
    let zp = (zr - zs) / 2.0;
    let planets: Vec<_> = (0..planets)
        .map(|k| {
            let direction = carrier_angle + TAU * f64::from(k) / f64::from(planets);
            // A tooth of the sun faces a gap of the planet.
            let own = direction + PI + (PI - zs * (sun_angle - direction)) / zp;
            (direction, own)
        })
        .collect();
    let ring = planets.first().map_or(0.0, |(direction, own)| direction + zp * (own - direction) / zr);
    PlanetPoses { planets, ring: within_pitch(ring, zr) }
}

/// How far a belt or chain has moved: the position, in pitches after it leaves
/// the driver on the left strand, of a gap of the driver.
pub fn belt_phase(driver: &Gear, driven: &Gear, from: Point, to: Point, angle: f64) -> f64 {
    let teeth = f64::from(driver.geometry.teeth);
    let distance = from.distance(to);
    let leaves = from.angle_to(to) + strand_angle(driver.pitch_radius(), driven.pitch_radius(), distance);
    -(angle + PI / teeth - leaves) * teeth / TAU
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kind::{belt_pitches, fitting_distance, reach};
    use gear_geometry::GearGeometry;
    use gear_geometry::drives::loop_point;

    fn gear(kind: GearKind, teeth: u32, module: f64) -> Gear {
        let geometry = GearGeometry { teeth, module, pressure_angle: 20f64.to_radians(), profile_shift: 0.0, helix: 0.0 };
        Gear::loose(kind, geometry, 10.0)
    }

    fn same_phase(a: f64, b: f64, pitch: f64) {
        let off = (a - b).rem_euclid(pitch);
        assert!(off.min(pitch - off) < 1e-6 * pitch, "{a} {b} {pitch}");
    }

    /// Teeth that fit at the start must still fit after any amount of turning, so
    /// speed ratios, directions and mounting angles all agree.
    #[test]
    fn teeth_stay_in_step() {
        use GearKind::*;
        let worm = |left_hand| Worm { quotient: 10.0, left_hand };
        let from = Point::new(3.0, -2.0);
        for (a, b, za, zb) in [
            (Cylindrical, Cylindrical, 18, 41),
            (Cylindrical, Ring, 18, 61),
            (BevelPinion { above: false }, BevelWheel { above: false }, 18, 31),
            (BevelPinion { above: true }, BevelWheel { above: true }, 18, 31),
            (worm(false), WormWheel, 2, 41),
            (worm(true), WormWheel, 2, 41),
            (TimingPulley, TimingPulley, 18, 41),
            (Sprocket, Sprocket, 17, 41),
        ] {
            let (a, b) = (gear(a, za, 2.0), gear(b, zb, 2.0));
            let wanted = reach(&a, &b).unwrap().distance;
            let to = from.polar(fitting_distance(&a, &b, wanted), 0.7);
            let ratio = speed_ratio(&a, &b).unwrap();
            let start = mounting_angle(&a, &b, from, to, 0.3);
            for turn in [0.01, 0.5, 2.0, 40.0] {
                let now = mounting_angle(&a, &b, from, to, 0.3 + turn);
                same_phase(start + turn * ratio, now, TAU / f64::from(zb));
            }
        }
    }

    /// Chain rollers sit at whole pitches; every one must lie in a gap of both
    /// wheels.
    #[test]
    fn rollers_fall_into_the_gaps_of_both_wheels() {
        for kind in [GearKind::TimingPulley, GearKind::Sprocket] {
            let (a, b) = (gear(kind, 19, 4.0), gear(kind, 45, 4.0));
            let from = Point::new(5.0, 9.0);
            let to = from.polar(fitting_distance(&a, &b, 400.0), 2.0);
            let pitch = PI * 4.0;
            let (z, r) = ([19.0, 45.0], [a.pitch_radius(), b.pitch_radius()]);
            for angle in [0.0, 0.1, 5.0] {
                let other = mounting_angle(&a, &b, from, to, angle);
                let phase = belt_phase(&a, &b, from, to, angle);
                let count = belt_pitches(&a, &b, from.distance(to));
                assert!((count - count.round()).abs() < 1e-6);
                let mut seated = [0, 0];
                for k in 0..count.round() as i32 {
                    let at = phase + f64::from(k);
                    let (p, _) = loop_point(z, r, [from, to], pitch, at);
                    for (i, (center, own, z, r)) in [(from, angle, z[0], r[0]), (to, other, z[1], r[1])].into_iter().enumerate() {
                        // Clearly on the wheel, not just at the start of a strand.
                        let (next, _) = loop_point(z_pair(19, 45), r_pair(&a, &b), [from, to], pitch, at + 0.01);
                        if (center.distance(p) - r).abs() < 1e-9 && (center.distance(next) - r).abs() < 1e-9 {
                            same_phase(center.angle_to(p), own + PI / z, TAU / z);
                            seated[i] += 1;
                        }
                    }
                }
                assert!(seated[0] >= 7 && seated[1] >= 22, "{seated:?}");
            }
        }
    }

    fn z_pair(a: u32, b: u32) -> [f64; 2] {
        [f64::from(a), f64::from(b)]
    }

    fn r_pair(a: &Gear, b: &Gear) -> [f64; 2] {
        [a.pitch_radius(), b.pitch_radius()]
    }
}
