//! Kinds of drive elements and how two of them work together.
//!
//! In a pair the driver always comes first. Shafts are perpendicular to the
//! drawing plane, except the one turned by a bevel or worm wheel: it lies in the
//! plane and ends at the position stored for it. The shaft of a bevel wheel can also
//! be tilted out of the plane; its position then tells its heading and length. A rack has no shaft at all; the
//! position is the point where it touches the pitch circle of its pinion.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use gear_geometry::drives::{distance_for_pitches, internal_center_distance, loop_pitches, ring_root_radius, smallest_wrap};
use gear_geometry::{GearGeometry, Point, center_distance};
use serde::{Deserialize, Serialize};

use crate::{Gear, GearId, Mechanism, Mesh, STANDARD_MODULES, ShaftId};

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub enum GearKind {
    /// Spur gear, or helical gear when the geometry has a helix angle.
    #[default]
    Cylindrical,
    /// Two mirrored helical halves.
    Herringbone,
    /// Internal gear.
    Ring,
    /// Planets on a turning carrier inside a fixed ring. `geometry` is the ring.
    PlanetSet {
        planets: u32,
    },
    /// `above`: the pinion sits above the output shaft, which reverses it.
    BevelPinion {
        above: bool,
    },
    BevelWheel {
        above: bool,
    },
    /// `teeth` are the starts; the pitch diameter is `quotient * module`.
    Worm {
        quotient: f64,
        left_hand: bool,
    },
    WormWheel,
    Rack,
    /// Smooth and V-belt pulleys: `teeth` is the pitch diameter in mm and the
    /// module is 1.
    FlatPulley,
    VPulley(VSection),
    /// Module is belt pitch / pi.
    TimingPulley,
    /// Module is chain pitch / pi.
    Sprocket,
}

/// Narrow V-belt sections after ISO 4184.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum VSection {
    Spz,
    Spa,
    Spb,
    Spc,
}

impl VSection {
    pub const ALL: [Self; 4] = [Self::Spz, Self::Spa, Self::Spb, Self::Spc];

    pub fn name(self) -> &'static str {
        ["SPZ", "SPA", "SPB", "SPC"][self as usize]
    }

    /// Distance between neighbouring grooves in mm.
    pub fn groove_spacing(self) -> f64 {
        [12.0, 15.0, 19.0, 25.5][self as usize]
    }

    /// Height of the belt in mm.
    pub fn height(self) -> f64 {
        [8.0, 10.0, 14.0, 18.0][self as usize]
    }

    pub fn smallest_diameter(self) -> u32 {
        [63, 90, 140, 224][self as usize]
    }
}

/// Pitches of the timing belts (HTD) with the widths offered, in mm.
pub const TIMING_BELTS: [(f64, [f64; 3]); 4] =
    [(3.0, [6.0, 9.0, 15.0]), (5.0, [9.0, 15.0, 25.0]), (8.0, [20.0, 30.0, 50.0]), (14.0, [40.0, 55.0, 85.0])];

/// Roller chains after ISO 606.
#[derive(Clone, Copy, Debug)]
pub struct Chain {
    pub name: &'static str,
    pub pitch: f64,
    pub inner_width: f64,
    pub roller_diameter: f64,
    /// Tensile strength in N.
    pub breaking_load: f64,
    /// Bearing area of a pin in mm².
    pub pin_area: f64,
}

const fn chain(name: &'static str, pitch: f64, inner_width: f64, roller_diameter: f64, breaking_load: f64, pin_area: f64) -> Chain {
    Chain { name, pitch, inner_width, roller_diameter, breaking_load, pin_area }
}

pub const CHAINS: [Chain; 8] = [
    chain("05B", 8.0, 3.0, 5.0, 4_400.0, 11.0),
    chain("06B", 9.525, 5.72, 6.35, 8_900.0, 28.0),
    chain("08B", 12.7, 7.75, 8.51, 17_800.0, 50.0),
    chain("10B", 15.875, 9.65, 10.16, 22_200.0, 67.0),
    chain("12B", 19.05, 11.68, 12.07, 28_900.0, 89.0),
    chain("16B", 25.4, 17.02, 15.88, 60_000.0, 210.0),
    chain("20B", 31.75, 19.56, 19.05, 95_000.0, 295.0),
    chain("24B", 38.1, 25.4, 25.4, 160_000.0, 554.0),
];

/// Smallest wrap angle that lets a belt or chain drive its small pulley well.
pub const SMALLEST_WRAP: f64 = 120.0 * PI / 180.0;

/// Smallest tooth difference that lets a pinion turn freely inside a ring.
pub const RING_CLEARANCE: u32 = 10;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Relation {
    External,
    Internal,
    Planetary,
    Bevel,
    Worm,
    Rack,
    /// Flat, V or timing belt.
    Belt,
    Chain,
}

/// How `driver` turns `driven`, or `None` when they do not belong together.
pub fn relation(driver: GearKind, driven: GearKind) -> Option<Relation> {
    use GearKind::*;
    Some(match (driver, driven) {
        (Cylindrical, Cylindrical) | (Herringbone, Herringbone) => Relation::External,
        (Cylindrical, Ring) => Relation::Internal,
        (Cylindrical, PlanetSet { .. }) => Relation::Planetary,
        (BevelPinion { above: a }, BevelWheel { above: b }) if a == b => Relation::Bevel,
        (Worm { .. }, WormWheel) => Relation::Worm,
        (Cylindrical, Rack) => Relation::Rack,
        (FlatPulley, FlatPulley) | (TimingPulley, TimingPulley) => Relation::Belt,
        (VPulley(a), VPulley(b)) if a == b => Relation::Belt,
        (Sprocket, Sprocket) => Relation::Chain,
        _ => return None,
    })
}

/// A buildable size of an element, weakest first in [`sizes`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Size {
    pub kind: GearKind,
    pub module: f64,
    pub face_width: f64,
}

/// Standard sizes of this kind of element.
pub fn sizes(kind: GearKind) -> Vec<Size> {
    let size = |kind, module, face_width| Size { kind, module, face_width };
    match kind {
        GearKind::FlatPulley => [20.0, 30.0, 40.0, 50.0, 70.0, 100.0, 150.0, 200.0].map(|w| size(kind, 1.0, w)).to_vec(),
        GearKind::VPulley(_) => VSection::ALL
            .into_iter()
            .flat_map(|s| (1..=4).map(move |belts| size(GearKind::VPulley(s), 1.0, f64::from(belts) * s.groove_spacing())))
            .collect(),
        GearKind::TimingPulley => TIMING_BELTS.into_iter().flat_map(|(pitch, widths)| widths.map(|w| size(kind, pitch / PI, w))).collect(),
        GearKind::Sprocket => CHAINS.iter().map(|c| size(kind, c.pitch / PI, 0.93 * c.inner_width)).collect(),
        _ => STANDARD_MODULES.into_iter().map(|m| size(kind, m, 10.0 * m)).collect(),
    }
}

/// Tooth numbers (or diameters) that make sense for this kind.
pub fn teeth_limits(kind: GearKind) -> (u32, u32) {
    match kind {
        GearKind::Worm { .. } => (1, 6),
        GearKind::WormWheel => (20, 200),
        GearKind::Ring | GearKind::PlanetSet { .. } => (24, 400),
        GearKind::BevelPinion { .. } | GearKind::BevelWheel { .. } => (12, 200),
        GearKind::FlatPulley => (20, 400),
        GearKind::VPulley(section) => (section.smallest_diameter(), 400),
        GearKind::TimingPulley => (12, 200),
        GearKind::Sprocket => (11, 150),
        _ => (6, 400),
    }
}

/// Planets need whole teeth, equal spacing and room between each other.
pub fn planets_fit(sun: u32, ring: u32, planets: u32) -> bool {
    if ring < sun + 24 || !(ring - sun).is_multiple_of(2) || planets < 2 {
        return false;
    }
    let planet = (ring - sun) / 2;
    let gap = f64::from(sun + planet) * (PI / f64::from(planets)).sin();
    (sun + ring).is_multiple_of(planets) && gap > f64::from(planet) + 2.0
}

impl Gear {
    /// Radius on which the element rolls or carries its belt or chain.
    pub fn pitch_radius(&self) -> f64 {
        let g = &self.geometry;
        match self.kind {
            GearKind::Worm { quotient, .. } => quotient * g.module / 2.0,
            GearKind::Sprocket => PI * g.module / (2.0 * (PI / f64::from(g.teeth)).sin()),
            _ => g.pitch_radius(),
        }
    }

    /// Outermost radius, including the rim of a ring and the belt or chain.
    pub fn outer_radius(&self) -> f64 {
        let g = &self.geometry;
        match self.kind {
            GearKind::Ring | GearKind::PlanetSet { .. } => ring_root_radius(g) + self.rim(),
            GearKind::Worm { .. } => self.pitch_radius() + g.module,
            GearKind::FlatPulley => self.pitch_radius() + 3.0,
            GearKind::VPulley(section) => self.pitch_radius() + 0.4 * section.height(),
            GearKind::TimingPulley | GearKind::Sprocket => self.pitch_radius() + 0.5 * PI * g.module,
            _ => g.tip_radius(),
        }
    }

    /// Radius of the solid body under the teeth; the shaft must fit inside.
    pub fn body_radius(&self) -> f64 {
        let g = &self.geometry;
        match self.kind {
            // These sit on a disc, not on the tooth rim.
            GearKind::Ring | GearKind::PlanetSet { .. } => 0.6 * g.pitch_radius(),
            GearKind::Worm { .. } => self.pitch_radius() - 1.2 * g.module,
            GearKind::FlatPulley => 0.9 * self.pitch_radius(),
            GearKind::VPulley(section) => self.pitch_radius() - 0.9 * section.height(),
            GearKind::TimingPulley | GearKind::Sprocket => self.pitch_radius() - PI * g.module / 2.0,
            // The teeth taper towards the apex.
            GearKind::BevelPinion { .. } | GearKind::BevelWheel { .. } => 0.7 * g.root_radius(),
            _ => g.root_radius(),
        }
    }

    /// The element is a disc in the drawing plane, centred on its shaft.
    pub fn is_upright(&self) -> bool {
        !matches!(self.kind, GearKind::BevelWheel { .. } | GearKind::WormWheel | GearKind::Rack)
    }

    /// Room needed along the shafts.
    fn thickness(&self) -> f64 {
        match self.kind {
            GearKind::BevelWheel { .. } | GearKind::WormWheel => (2.0 * self.outer_radius()).max(self.length()),
            // Room for the disc or carrier.
            GearKind::Ring | GearKind::PlanetSet { .. } => 1.6 * self.face_width,
            _ => self.length(),
        }
    }

    pub fn is_belt_or_chain(&self) -> bool {
        matches!(self.kind, GearKind::FlatPulley | GearKind::VPulley(_) | GearKind::TimingPulley | GearKind::Sprocket)
    }
}

/// Pitch cones of a bevel pair.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cones {
    /// Cone angles of the driver and the driven wheel; together they are the angle
    /// between the shafts.
    pub angles: [f64; 2],
    /// Distance from the common apex to the outer ends of the teeth.
    pub length: f64,
}

impl Cones {
    /// Distance along its shaft from the apex to the large end of a gear.
    pub fn height(&self, index: usize) -> f64 {
        self.length * self.angles[index].cos()
    }
}

/// Smallest angle between the shafts of a bevel pair, and the widest cone. A
/// wider one is almost flat or even hollow.
const LEAST_SHAFT_ANGLE: f64 = 20.0 * PI / 180.0;
const WIDEST_CONE: f64 = 80.0 * PI / 180.0;

pub fn cones(driver: &Gear, driven: &Gear) -> Cones {
    let above = driver.kind == (GearKind::BevelPinion { above: true });
    let between = FRAC_PI_2 - if above { driven.tilt } else { -driven.tilt };
    let (a, b) = (f64::from(driver.geometry.teeth), f64::from(driven.geometry.teeth));
    let own = (a * between.sin()).atan2(b + a * between.cos());
    Cones { angles: [own, between - own], length: driver.pitch_radius() / own.sin() }
}

/// The angle between the shafts of a bevel pair suits its tooth numbers.
pub fn bevel_fits(driver: &Gear, driven: &Gear) -> bool {
    let [a, b] = cones(driver, driven).angles;
    a + b >= LEAST_SHAFT_ANGLE - 1e-9 && a.max(b) <= WIDEST_CONE + 1e-9
}

/// Speed of `driven` for each unit of speed of `driver`, positive when both turn
/// counter-clockwise. Shafts in the drawing plane are seen from their free end.
/// For a rack: mm/s for each rpm.
pub fn speed_ratio(driver: &Gear, driven: &Gear) -> Option<f64> {
    let (a, b) = (f64::from(driver.geometry.teeth), f64::from(driven.geometry.teeth));
    Some(match relation(driver.kind, driven.kind)? {
        Relation::External => -a / b,
        Relation::Internal | Relation::Belt | Relation::Chain => a / b,
        Relation::Planetary => a / (a + b),
        Relation::Bevel => match driver.kind {
            GearKind::BevelPinion { above: true } => -a / b,
            _ => a / b,
        },
        Relation::Worm => match driver.kind {
            GearKind::Worm { left_hand: true, .. } => -a / b,
            _ => a / b,
        },
        Relation::Rack => PI * 2.0 * driver.pitch_radius() / 60.0,
    })
}

/// Distance the two shaft positions need.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reach {
    pub distance: f64,
    /// Otherwise the distance is a minimum.
    pub exact: bool,
}

/// `None` when the two elements do not belong together.
pub fn reach(driver: &Gear, driven: &Gear) -> Option<Reach> {
    let (a, b) = (driver.pitch_radius(), driven.pitch_radius());
    let exact = |distance| Reach { distance, exact: true };
    let at_least = |distance| Reach { distance, exact: false };
    Some(match relation(driver.kind, driven.kind)? {
        Relation::External => exact(center_distance(&driver.geometry, &driven.geometry).unwrap_or(a + b)),
        Relation::Internal => exact(internal_center_distance(&driver.geometry, &driven.geometry)),
        Relation::Planetary => exact(0.0),
        Relation::Rack => exact(a),
        Relation::Bevel => at_least(cones(driver, driven).height(1) + 5.0 * driven.geometry.module),
        Relation::Worm => at_least((a + b).hypot(driven.face_width / 2.0 + 5.0 * driven.geometry.module)),
        Relation::Belt | Relation::Chain => {
            let room = driver.outer_radius() + driven.outer_radius() + 3.0;
            // Keeps SMALLEST_WRAP on the small pulley.
            at_least(room.max((a - b).abs() / (FRAC_PI_2 - SMALLEST_WRAP / 2.0).sin()))
        }
    })
}

/// Length of the belt or chain in pitches; for smooth and V-belts one pitch is
/// pi mm.
pub fn belt_pitches(driver: &Gear, driven: &Gear, distance: f64) -> f64 {
    let (z, r) = belt_data(driver, driven);
    loop_pitches(z, r, distance, PI * driver.geometry.module)
}

fn belt_data(driver: &Gear, driven: &Gear) -> ([f64; 2], [f64; 2]) {
    ([driver, driven].map(|g| f64::from(g.geometry.teeth)), [driver.pitch_radius(), driven.pitch_radius()])
}

/// Distance near `wanted` at which a toothed belt or a chain closes with whole
/// teeth or links. Chains get an even number of links. Smooth belts fit always.
pub fn fitting_distance(driver: &Gear, driven: &Gear, wanted: f64) -> f64 {
    let step = match driver.kind {
        GearKind::Sprocket => 2.0,
        GearKind::TimingPulley => 1.0,
        _ => return wanted,
    };
    let least = reach(driver, driven).map_or(0.0, |r| r.distance);
    let wanted = wanted.max(least);
    let (z, r) = belt_data(driver, driven);
    let pitch = PI * driver.geometry.module;
    let count = (loop_pitches(z, r, wanted, pitch) / step).round() * step;
    [count, count + step].into_iter().filter_map(|n| distance_for_pitches(z, r, pitch, n)).find(|d| *d >= least - 1e-9).unwrap_or(wanted)
}

/// Distance for shafts that may be anywhere.
pub fn comfortable_distance(driver: &Gear, driven: &Gear) -> f64 {
    let Some(needed) = reach(driver, driven) else {
        return 0.0;
    };
    if needed.exact {
        needed.distance
    } else if driver.is_belt_or_chain() {
        let larger = driver.pitch_radius().max(driven.pitch_radius());
        let wanted = (1.2 * needed.distance).max(2.5 * larger);
        fitting_distance(driver, driven, wanted)
    } else {
        1.2 * needed.distance
    }
}

/// Wrap angle on the small pulley of a belt or chain.
pub fn wrap(driver: &Gear, driven: &Gear, distance: f64) -> f64 {
    smallest_wrap(driver.pitch_radius(), driven.pitch_radius(), distance)
}

/// A wheel on a shaft that lies in the drawing plane or is tilted out of it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LyingWheel {
    pub driver: GearId,
    pub center: Point,
    /// Direction from the wheel to the free end of its shaft.
    pub axis: f64,
    pub shaft_end: Point,
    /// Angle of the shaft to the drawing plane.
    pub tilt: f64,
    /// Heights of the wheel and the shaft end over the middle of the layer.
    pub rise: [f64; 2],
}

impl LyingWheel {
    /// Unit vector towards the free end of the shaft, within the mechanism.
    pub fn direction(&self) -> [f64; 3] {
        let (sin, cos) = self.tilt.sin_cos();
        [cos * self.axis.cos(), cos * self.axis.sin(), sin]
    }

    /// Length of the shaft from the wheel to its free end.
    pub fn length(&self) -> f64 {
        let along = self.center.distance(self.shaft_end);
        along.hypot(self.rise[1] - self.rise[0])
    }
}

/// Where the wheel sits when its driver is at `from` and its shaft ends at `to`.
pub fn lying_wheel(driver: &Gear, driven: &Gear, from: Point, to: Point) -> Option<LyingWheel> {
    let direction = from.angle_to(to);
    let (center, axis) = match relation(driver.kind, driven.kind)? {
        Relation::Bevel => {
            let (sin, cos) = driven.tilt.sin_cos();
            let (near, far) = (cones(driver, driven).height(1), from.distance(to));
            return Some(LyingWheel {
                driver: driver.id,
                center: from.polar(near * cos, direction),
                axis: direction,
                shaft_end: from.polar(far * cos, direction),
                tilt: driven.tilt,
                rise: [near * sin, far * sin],
            });
        }
        Relation::Worm => {
            let offset = driver.pitch_radius() + driven.pitch_radius();
            let side = (offset / from.distance(to)).clamp(-1.0, 1.0).acos();
            let side = direction + side;
            (from.polar(offset, side), side - FRAC_PI_2)
        }
        _ => return None,
    };
    Some(LyingWheel { driver: driver.id, center, axis, shaft_end: to, tilt: 0.0, rise: [0.0; 2] })
}

impl Mechanism {
    pub fn pair(&self, mesh: Mesh) -> Option<(&Gear, &Gear)> {
        Some((self.gear(mesh.driver)?, self.gear(mesh.driven)?))
    }

    pub fn mesh_relation(&self, mesh: Mesh) -> Option<Relation> {
        let (a, b) = self.pair(mesh)?;
        relation(a.kind, b.kind)
    }

    /// The mesh that drives this gear.
    pub fn driving_mesh(&self, gear: GearId) -> Option<Mesh> {
        self.meshes.iter().copied().find(|m| m.driven == gear)
    }

    /// Placement of a bevel or worm wheel.
    pub fn lying_wheel(&self, gear: GearId) -> Option<LyingWheel> {
        let (a, b) = self.pair(self.driving_mesh(gear)?)?;
        lying_wheel(a, b, self.gear_position(a.id)?, self.gear_position(b.id)?)
    }

    /// The shaft is perpendicular to the drawing plane.
    pub fn is_upright(&self, shaft: ShaftId) -> bool {
        self.gears.iter().filter(|g| g.shaft == shaft).all(Gear::is_upright)
    }

    /// Something in this mechanism cannot be shown in a plain front view.
    pub fn needs_solid_view(&self) -> bool {
        let is_flat = |g: &Gear| matches!(g.kind, GearKind::Cylindrical | GearKind::Herringbone) || g.is_belt_or_chain();
        !self.turn.is_none()
            || self.shafts.iter().any(|s| s.standalone.is_some() || s.mounted.is_some())
            || !self.gears.iter().all(is_flat)
            || self.meshes.iter().any(|m| self.mesh_relation(*m).is_some_and(|r| r != Relation::External))
    }

    /// Room above and below the middle of the layer that a tilted bevel wheel and
    /// its pinion need; `None` when it is not tilted.
    fn tilted_reach(&self, gear: &Gear) -> Option<f64> {
        let wheel = self.lying_wheel(gear.id).filter(|w| w.tilt != 0.0)?;
        let cones = cones(self.gear(wheel.driver)?, gear);
        let back = 2.0 * gear.geometry.module;
        let (sin, cos) = wheel.tilt.sin_cos();
        let own = wheel.rise[0].abs() + gear.outer_radius() * cos + back * sin.abs();
        Some(own.max(cones.height(0) + back))
    }

    /// Centre of every layer along the upright shafts, in mm, as `(layer, z)`.
    pub fn layer_positions(&self) -> std::collections::BTreeMap<i32, f64> {
        let mut widths = std::collections::BTreeMap::<i32, f64>::new();
        for gear in &self.gears {
            let width = widths.entry(gear.layer).or_default();
            let needed = self.tilted_reach(gear).map_or(gear.thickness(), |r| 2.0 * r);
            *width = width.max(needed);
        }
        let fixed: std::collections::BTreeMap<_, _> = self.gears.iter().filter_map(|g| g.axial_center.map(|z| (g.layer, z))).collect();
        let mut position = self.layer_shift;
        widths
            .into_iter()
            .map(|(layer, width)| {
                let gap = (0.1 * width).max(1.0);
                let center = position + width / 2.0;
                position += width + gap;
                (layer, fixed.get(&layer).copied().unwrap_or(center))
            })
            .collect()
    }

    /// Lowest and highest point of a gear on an upright shaft whose layer is at `z`.
    pub fn upright_extent(&self, gear: &Gear, z: f64) -> [f64; 2] {
        if let GearKind::BevelPinion { above } = gear.kind
            && let Some(wheel) = self.meshes.iter().find(|m| m.driver == gear.id).and_then(|m| self.gear(m.driven))
        {
            let shape = cones(gear, wheel);
            let end = shape.height(0);
            let near = end - gear.face_width * shape.angles[0].cos();
            let far = end + 2.0 * gear.geometry.module;
            return if above { [z + near, z + far] } else { [z - far, z - near] };
        }
        let half = gear.thickness() / 2.0;
        [z - half, z + half]
    }

    /// Straight parts that lie in the layer of this gear besides its disc: belts,
    /// racks and lying wheels with their shafts. Each is a line with a radius.
    pub(crate) fn flat_parts(&self, gear: &Gear) -> Vec<(Point, Point, f64)> {
        let mut parts = Vec::new();
        let Some(position) = self.gear_position(gear.id) else {
            return parts;
        };
        // Tilted ones leave the layer; `check` looks at them in space.
        if let Some(wheel) = self.lying_wheel(gear.id).filter(|w| w.tilt == 0.0) {
            let r = gear.outer_radius();
            parts.push((wheel.center.polar(r, wheel.axis + FRAC_PI_2), wheel.center.polar(-r, wheel.axis + FRAC_PI_2), gear.face_width / 2.0));
            parts.push((wheel.center, wheel.shaft_end, self.shaft_radius(gear.shaft)));
        }
        if let Some(mesh) = self.driving_mesh(gear.id)
            && let Some((driver, _)) = self.pair(mesh)
            && let Some(from) = self.gear_position(driver.id)
        {
            let line = from.angle_to(position);
            match relation(driver.kind, gear.kind) {
                Some(Relation::Rack) => {
                    let module = gear.geometry.module;
                    let half = PI * module * f64::from(gear.geometry.teeth) / 2.0;
                    let depth = 1.25 * module + gear.rim();
                    let middle = position.polar(depth / 2.0, line);
                    parts.push((middle.polar(half, line + FRAC_PI_2), middle.polar(-half, line + FRAC_PI_2), depth / 2.0));
                }
                Some(Relation::Belt | Relation::Chain) => {
                    let (a, b) = (driver.pitch_radius(), gear.pitch_radius());
                    let angle = gear_geometry::drives::strand_angle(a, b, from.distance(position));
                    let half = driver.outer_radius() - a;
                    for side in [line + angle, line - angle] {
                        parts.push((from.polar(a, side), position.polar(b, side), half));
                    }
                }
                _ => {}
            }
        }
        parts
    }
}

/// Brings an angle into the range of one pitch.
pub(crate) fn within_pitch(angle: f64, teeth: f64) -> f64 {
    angle.rem_euclid(TAU / teeth)
}

pub(crate) fn distance_to_segment(p: Point, a: Point, b: Point) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let length = dx * dx + dy * dy;
    let t = if length > 0.0 { (((p.x - a.x) * dx + (p.y - a.y) * dy) / length).clamp(0.0, 1.0) } else { 0.0 };
    p.distance(Point::new(a.x + t * dx, a.y + t * dy))
}

/// Checks the parts of a geometry that do not depend on the mate.
pub fn is_valid(kind: GearKind, g: &GearGeometry) -> bool {
    let (least, most) = teeth_limits(kind);
    let extras = match kind {
        GearKind::Worm { quotient, .. } => (5.0..=30.0).contains(&quotient),
        GearKind::PlanetSet { planets } => (2..=6).contains(&planets),
        _ => true,
    };
    let can_be_helical = matches!(kind, GearKind::Cylindrical | GearKind::Herringbone);
    extras
        && (least..=most).contains(&g.teeth)
        && (0.05..=100.0).contains(&g.module)
        && (10f64.to_radians()..=35f64.to_radians()).contains(&g.pressure_angle)
        && (-1.0..=1.0).contains(&g.profile_shift)
        && g.helix.abs() <= if can_be_helical { 45f64.to_radians() + 1e-9 } else { 0.0 }
}
