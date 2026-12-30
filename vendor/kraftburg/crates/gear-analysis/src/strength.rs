//! Forces and stresses in one pair of drive elements.
//!
//! Gears: Lewis bending stress `Ft / (b m Y)` with the full load on one tooth, and
//! Hertz stress at the pitch point. Helical and bevel gears are replaced by their
//! virtual spur gears. Loads include the application factor and the Barth velocity
//! factor. Belts and chains: pull against a permissible pull. This is meant for
//! sizing; it does not replace ISO 6336, ISO 10300, DIN 3996 or a belt catalogue.

use std::f64::consts::{PI, TAU};

use gear_core::kind::{CHAINS, TIMING_BELTS, VSection, cones, wrap};
use gear_core::{Gear, GearKind, LoadKind, Material, MaterialData, Relation, relation};

/// Smallest acceptable safety against tooth breakage and flank damage.
pub const REQUIRED_BENDING: f64 = 1.5;
pub const REQUIRED_CONTACT: f64 = 1.1;
/// Smallest acceptable safety of a belt against its permissible pull.
pub const REQUIRED_PULL: f64 = 1.2;
/// Smallest acceptable safety of a chain against its breaking load.
pub const REQUIRED_CHAIN: f64 = 8.0;

/// Part of the bending strength left when the load reverses every turn, as on
/// idlers and planets.
const REVERSED_BENDING: f64 = 0.7;
/// Planets never share the load perfectly.
const PLANET_SHARE: f64 = 1.2;
/// Part of the flank strength left under the sliding contact of a worm.
const SLIDING_CONTACT: f64 = 0.6;
/// Friction coefficient assumed between worm and wheel.
const WORM_FRICTION: f64 = 0.08;

/// Forces at the mesh, in newtons, without the load factors. For a worm they act
/// on the wheel, for planets on one planet.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Forces {
    /// Along the pitch circle; for belts and chains the useful pull.
    pub tangential: f64,
    pub radial: f64,
    pub axial: f64,
    /// Sum of the three components.
    pub normal: f64,
    /// Pitch line velocity in m/s.
    pub velocity: f64,
}

impl Forces {
    fn new(tangential: f64, radial: f64, axial: f64, velocity: f64) -> Self {
        Self { tangential, radial, axial, normal: tangential.hypot(radial).hypot(axial), velocity }
    }
}

/// Belts and chains have no Hertz stress; their second value is infinite or, for
/// chains, the safety of the joints.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Safety {
    pub bending_stress: f64,
    pub bending: f64,
    pub contact_stress: f64,
    pub contact: f64,
    pub required_bending: f64,
    pub required_contact: f64,
}

impl Safety {
    pub fn is_enough(&self) -> bool {
        self.margin() >= 1.0
    }

    /// Lowest safety relative to its requirement; 1 is just enough.
    pub fn margin(&self) -> f64 {
        (self.bending / self.required_bending).min(self.contact / self.required_contact)
    }

    fn worst(self, other: Self) -> Self {
        if other.margin() < self.margin() { other } else { self }
    }
}

/// What runs through the driver.
#[derive(Clone, Copy, Debug)]
pub struct Operation {
    /// N·mm
    pub torque: f64,
    pub rpm: f64,
    pub material: Material,
    pub load: LoadKind,
    /// The teeth of driver and driven are loaded from both sides.
    pub reversed: [bool; 2],
}

/// The two tooth flanks at the pitch point and their load.
struct Flanks {
    /// Tangential load including all factors.
    load: f64,
    /// Cosine of the transverse pressure angle.
    cos: f64,
    /// Sum of the curvatures in 1/mm.
    curvature: f64,
    width: f64,
}

impl Flanks {
    fn hertz(&self, a: MaterialData, b: MaterialData) -> f64 {
        let softness = |m: MaterialData| (1.0 - m.poisson.powi(2)) / m.elasticity;
        let modulus = 1.0 / (softness(a) + softness(b));
        (self.load / self.cos / self.width * modulus / PI * self.curvature).sqrt()
    }
}

/// Safety of a tooth. `teeth` is the number of its virtual spur gear.
fn tooth(flanks: &Flanks, teeth: f64, module: f64, width: f64, reversed: bool, own: MaterialData, mate: MaterialData) -> Safety {
    let form = PI * (0.154 - 0.912 / teeth);
    let bending_stress = flanks.load / (width * module * form);
    let contact_stress = flanks.hertz(own, mate);
    let reversal = if reversed { REVERSED_BENDING } else { 1.0 };
    Safety {
        bending_stress,
        bending: own.bending_strength * reversal / bending_stress,
        contact_stress,
        contact: own.contact_strength / contact_stress,
        required_bending: REQUIRED_BENDING,
        required_contact: REQUIRED_CONTACT,
    }
}

/// Forces and safety of driver `a` and driven `b`. `None` when the two cannot run
/// together at this distance.
pub fn analyze_pair(a: &Gear, b: &Gear, distance: f64, op: &Operation) -> Option<(Forces, [Safety; 2])> {
    match relation(a.kind, b.kind)? {
        Relation::External | Relation::Internal | Relation::Rack => parallel(a, b, distance, op, relation(a.kind, b.kind)?),
        Relation::Planetary => planetary(a, b, op),
        Relation::Bevel => Some(bevel(a, b, op)),
        Relation::Worm => Some(worm(a, b, op)),
        Relation::Belt | Relation::Chain => Some(belt(a, b, distance, op)),
    }
}

fn speed_at(radius: f64, rpm: f64) -> f64 {
    radius / 1000.0 * rpm.abs() * PI / 30.0
}

fn factors(op: &Operation, velocity: f64) -> f64 {
    op.load.factor() * (6.1 + velocity) / 6.1
}

fn parallel(a: &Gear, b: &Gear, distance: f64, op: &Operation, relation: Relation) -> Option<(Forces, [Safety; 2])> {
    let (ga, gb) = (&a.geometry, &b.geometry);
    let (base_a, base_b) = (ga.base_radius(), gb.base_radius());
    let cos = if relation == Relation::External { (base_a + base_b) / distance } else { ga.transverse_angle().cos() };
    if !(cos > 0.0 && cos < 1.0) {
        return None;
    }
    let angle = cos.acos();
    // Operating pitch radius of `a`; both gears roll on their pitch circles.
    let radius = base_a / cos;
    let velocity = speed_at(radius, op.rpm);
    let tangential = op.torque.abs() / radius;
    let axial = if a.kind == GearKind::Herringbone { 0.0 } else { tangential * ga.helix.tan().abs() };
    let forces = Forces::new(tangential, tangential * angle.tan(), axial, velocity);

    let curve = |base: f64| 1.0 / (base * angle.tan());
    let mate = match relation {
        Relation::External => curve(base_b),
        // The ring curves the other way; a rack is flat.
        Relation::Internal => -curve(base_b),
        _ => 0.0,
    };
    let base_helix = (ga.helix.tan() * ga.transverse_angle().cos()).atan();
    let flanks = Flanks {
        load: tangential * factors(op, velocity),
        cos,
        curvature: (curve(base_a) + mate) * base_helix.cos(),
        width: a.face_width.min(b.face_width),
    };

    let virtual_teeth = |g: &Gear| match g.kind {
        // Tooth roots of rings and racks are at least as thick as this.
        GearKind::Ring | GearKind::Rack => f64::INFINITY,
        _ => f64::from(g.geometry.teeth) / g.geometry.helix.cos().powi(3),
    };
    let safety = |g: &Gear, mate: &Gear, reversed| {
        tooth(&flanks, virtual_teeth(g), g.geometry.module, g.face_width, reversed, g.material_data(op.material), mate.material_data(op.material))
    };
    Some((forces, [safety(a, b, op.reversed[0]), safety(b, a, op.reversed[1])]))
}

fn planetary(sun: &Gear, set: &Gear, op: &Operation) -> Option<(Forces, [Safety; 2])> {
    let GearKind::PlanetSet { planets } = set.kind else {
        return None;
    };
    let (zs, zr) = (sun.geometry.teeth, set.geometry.teeth);
    if zr <= zs + 1 {
        return None;
    }
    let mut planet = sun.clone();
    planet.geometry.teeth = (zr - zs) / 2;
    planet.grade = set.grade.clone();
    planet.face_width = set.face_width;
    let mut ring = set.clone();
    ring.kind = GearKind::Ring;
    let share = PLANET_SHARE / f64::from(planets);
    let (z_sun, z_planet, z_ring) = (f64::from(zs), f64::from(planet.geometry.teeth), f64::from(zr));
    // Teeth meet with the speed relative to the turning carrier.
    let relative = op.rpm * z_ring / (z_sun + z_ring);
    let inner = Operation { torque: op.torque * share, rpm: relative, reversed: [false, true], ..*op };
    let distance = sun.geometry.pitch_radius() + planet.geometry.pitch_radius();
    let (forces, [on_sun, on_planet]) = parallel(sun, &planet, distance, &inner, Relation::External)?;
    // The planet passes the same tangential force on to the ring.
    let outer = Operation { torque: inner.torque * z_planet / z_sun, rpm: relative * z_sun / z_planet, reversed: [true, false], ..*op };
    let (_, [again, on_ring]) = parallel(&planet, &ring, 0.0, &outer, Relation::Internal)?;
    Some((forces, [on_sun, on_planet.worst(again).worst(on_ring)]))
}

/// Pitch cone angle of the pinion and mean radius of a tooth relative to its
/// outer end.
pub fn cone(pinion: &Gear, wheel: &Gear) -> (f64, f64) {
    let shape = cones(pinion, wheel);
    let (angle, length) = (shape.angles[0], shape.length);
    let width = pinion.face_width.min(wheel.face_width).min(length / 3.0);
    (angle, 1.0 - width / (2.0 * length))
}

fn bevel(a: &Gear, b: &Gear, op: &Operation) -> (Forces, [Safety; 2]) {
    let (cone_a, mean) = cone(a, b);
    let cone_b = cones(a, b).angles[1];
    let alpha = a.geometry.pressure_angle;
    let radius = a.pitch_radius() * mean;
    let velocity = speed_at(radius, op.rpm);
    let tangential = op.torque.abs() / radius;
    let forces = Forces::new(tangential, tangential * alpha.tan() * cone_a.cos(), tangential * alpha.tan() * cone_a.sin(), velocity);
    let curve = |g: &Gear, cone: f64| cone.cos() / (g.pitch_radius() * mean * alpha.sin());
    let length = a.pitch_radius() / cone_a.sin();
    let width = a.face_width.min(b.face_width).min(length / 3.0);
    let flanks = Flanks { load: tangential * factors(op, velocity), cos: alpha.cos(), curvature: curve(a, cone_a) + curve(b, cone_b), width };

    let safety = |g: &Gear, mate: &Gear, cone: f64, reversed| {
        let teeth = f64::from(g.geometry.teeth) / cone.cos();
        tooth(&flanks, teeth, g.geometry.module * mean, width, reversed, g.material_data(op.material), mate.material_data(op.material))
    };
    (forces, [safety(a, b, cone_a, op.reversed[0]), safety(b, a, cone_b, op.reversed[1])])
}

/// Lead angle of a worm.
pub fn lead_angle(worm: &Gear) -> f64 {
    (f64::from(worm.geometry.teeth) * worm.geometry.module / (2.0 * worm.pitch_radius())).atan()
}

/// Share of the power that arrives at the wheel. Below 0.5 the wheel usually
/// cannot turn the worm backwards.
pub fn worm_efficiency(worm: &Gear) -> f64 {
    let lead = lead_angle(worm);
    let friction = (WORM_FRICTION / worm.geometry.pressure_angle.cos()).atan();
    lead.tan() / (lead + friction).tan()
}

fn worm(a: &Gear, b: &Gear, op: &Operation) -> (Forces, [Safety; 2]) {
    let lead = lead_angle(a);
    let alpha = a.geometry.pressure_angle;
    let ratio = f64::from(b.geometry.teeth) / f64::from(a.geometry.teeth);
    // Losses are ignored here, which overestimates the load on the wheel.
    let tangential = op.torque.abs() * ratio / b.pitch_radius();
    let forces = Forces::new(
        tangential,
        tangential * alpha.tan() / lead.cos(),
        op.torque.abs() / a.pitch_radius(),
        speed_at(b.pitch_radius(), op.rpm / ratio),
    );
    let sliding = speed_at(a.pitch_radius(), op.rpm) / lead.cos();
    let width = b.face_width.min(1.4 * a.pitch_radius());
    let flanks = Flanks {
        load: tangential * factors(op, sliding),
        cos: alpha.cos(),
        // Straight thread flanks against the wheel.
        curvature: 1.0 / (b.pitch_radius() * alpha.sin()),
        width,
    };
    // Without an override the worm is steel.
    let (steel, own) = (a.material_data(Material::Steel), b.material_data(op.material));
    let module = a.geometry.module;
    let teeth = f64::from(b.geometry.teeth);
    let derate = |mut s: Safety| {
        s.contact *= SLIDING_CONTACT;
        s
    };
    let thread = tooth(&flanks, f64::INFINITY, module, width, false, steel, own);
    let wheel = tooth(&flanks, teeth, module, width, false, own, steel);
    (forces, [derate(thread), derate(wheel)])
}

/// Permissible useful pull in N, a cautious estimate for each type of belt.
fn permissible_pull(small: &Gear, wrap: f64) -> f64 {
    match small.kind {
        GearKind::VPulley(section) => {
            let belts = (small.face_width / section.groove_spacing()).round();
            let one = match section {
                VSection::Spz => 180.0,
                VSection::Spa => 260.0,
                VSection::Spb => 450.0,
                VSection::Spc => 850.0,
            };
            one * belts * wrap / PI
        }
        GearKind::TimingPulley => {
            let pitch = PI * small.geometry.module;
            let nearest = TIMING_BELTS.iter().zip([6.0, 12.0, 22.0, 40.0]).min_by(|a, b| (a.0.0 - pitch).abs().total_cmp(&(b.0.0 - pitch).abs()));
            let per_width = nearest.map_or(0.0, |(_, pull)| pull);
            // Fewer than six teeth in mesh cannot carry the full pull.
            let teeth = (f64::from(small.geometry.teeth) * wrap / TAU).floor();
            per_width * small.face_width * (1.0 - 0.2 * (6.0 - teeth).max(0.0)).max(0.1)
        }
        _ => 6.0 * small.face_width * wrap / PI,
    }
}

fn belt(a: &Gear, b: &Gear, distance: f64, op: &Operation) -> (Forces, [Safety; 2]) {
    let velocity = speed_at(a.pitch_radius(), op.rpm);
    let pull = op.torque.abs() / a.pitch_radius();
    let forces = Forces::new(pull, 0.0, 0.0, velocity);
    let load = pull * op.load.factor();
    let small = if a.pitch_radius() <= b.pitch_radius() { a } else { b };
    let safety = if a.kind == GearKind::Sprocket {
        let pitch = PI * a.geometry.module;
        let chain = CHAINS.iter().min_by(|x, y| (x.pitch - pitch).abs().total_cmp(&(y.pitch - pitch).abs())).unwrap_or(&CHAINS[0]);
        // Joints wear faster at speed, so less pressure is allowed (MPa).
        let allowed = 25.0 / (1.0 + velocity / 3.0);
        Safety {
            bending_stress: load / chain.pin_area,
            bending: chain.breaking_load / load,
            contact_stress: load / chain.pin_area,
            contact: allowed * chain.pin_area / load,
            required_bending: REQUIRED_CHAIN,
            required_contact: 1.0,
        }
    } else {
        // Centrifugal force uses up the belt's strength at high speed.
        let limit = 30.0;
        let speed = (limit / velocity.max(limit)).powi(2);
        let allowed = permissible_pull(small, wrap(a, b, distance)) * speed;
        Safety {
            bending_stress: load / small.face_width,
            bending: allowed / load,
            contact_stress: 0.0,
            contact: f64::INFINITY,
            required_bending: REQUIRED_PULL,
            required_contact: 1.0,
        }
    };
    (forces, [safety, safety])
}

/// Force on the shafts for each newton of useful pull, from the pretension.
pub(crate) fn shaft_pull(kind: GearKind) -> f64 {
    match kind {
        GearKind::Sprocket => 1.2,
        GearKind::TimingPulley => 1.5,
        GearKind::VPulley(_) => 2.0,
        _ => 3.0,
    }
}

/// Torque in N·mm of a shaft that carries `power_w` at `rpm`.
pub fn torque(power_w: f64, rpm: f64) -> f64 {
    power_w * 30_000.0 / (PI * rpm.abs())
}
