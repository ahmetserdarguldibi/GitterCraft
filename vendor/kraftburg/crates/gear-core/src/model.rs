//! The mechanism: shafts, the gears on them and the meshes between gears.

use crate::{BodySizes, GearKind, Turn};
use gear_geometry::{GearGeometry, Point};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct ShaftId(pub u32);

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct GearId(pub u32);

/// What a shaft is for. Indices refer to `DesignSpec::inputs` / `outputs`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ShaftRole {
    Input(usize),
    Output(usize),
    Intermediate,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct TrainFrame {
    pub anchor: ShaftId,
    pub turn: Turn,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Shaft {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub frame: Option<TrainFrame>,
    /// Kinematic axis without a physical shaft.
    #[serde(default)]
    pub axis_only: bool,
    /// Datum gear, positive end, outward projection in mm.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub face_mate: Option<(GearId, bool, f64)>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub standalone: Option<StandaloneShaft>,
    /// Original finite cylinder of a manually placed shaft, in the train frame.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mounted: Option<MountedShaft>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ramps: Vec<SpeedRamp>,
    pub id: ShaftId,
    pub name: String,
    pub role: ShaftRole,
    pub position: Point,
    /// The user fixed this position; automatic layout must not move it.
    pub pinned: bool,
    /// Diameter in mm; `None` until it has been calculated.
    #[serde(default)]
    pub diameter: Option<f64>,
    /// The user chose the diameter; sizing must not change it.
    #[serde(default)]
    pub diameter_fixed: bool,
    /// Relative delivered load at a terminal shaft or explicit output.
    #[serde(default = "unity")]
    pub output_weight: f64,
    /// Efficiency of the current stage feeding this shaft.
    #[serde(default = "unity")]
    pub stage_efficiency: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Gear {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub manufacturing: Option<crate::catalog::Manufacturing>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rating: Option<Box<RatingInput>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub grade: Option<Box<Grade>>,
    pub id: GearId,
    pub name: String,
    pub shaft: ShaftId,
    #[serde(default)]
    pub kind: GearKind,
    pub geometry: GearGeometry,
    pub face_width: f64,
    /// Bore, hub and web chosen by the user.
    #[serde(default, skip_serializing_if = "BodySizes::is_plain")]
    pub sizes: BodySizes,
    /// Of a bevel wheel: angle in radians between its shaft and the drawing plane,
    /// positive towards the viewer.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub tilt: f64,
    /// Axial slot. Only gears on the same layer can touch.
    pub layer: i32,
    /// User-set axial center in the train frame. Meshing teeth share this plane.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axial_center: Option<f64>,
    /// Automatic adjustment must not change this gear.
    pub locked: bool,
}

fn is_zero(value: &f64) -> bool {
    *value == 0.0
}

/// Two gears intended to run together.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Mesh {
    pub driver: GearId,
    pub driven: GearId,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Mechanism {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub duty: Vec<DutyStep>,
    pub shafts: Vec<Shaft>,
    pub gears: Vec<Gear>,
    pub meshes: Vec<Mesh>,
    /// How the drawing plane, and with it everything, stands in space.
    #[serde(default, skip_serializing_if = "Turn::is_none")]
    pub turn: Turn,
    /// Axial datum for trains fitted to finite, pre-existing shafts.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub layer_shift: f64,
}

impl Gear {
    /// An element that belongs to no mechanism yet, for calculations.
    pub fn loose(kind: GearKind, geometry: GearGeometry, face_width: f64) -> Self {
        Self {
            id: GearId(0),
            name: String::new(),
            shaft: ShaftId(0),
            kind,
            geometry,
            face_width,
            sizes: BodySizes::default(),
            tilt: 0.0,
            axial_center: None,
            layer: 0,
            manufacturing: None,
            rating: None,
            grade: None,
            locked: false,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct StandaloneShaft {
    pub axis: [f64; 3],
    pub length: f64,
    pub z: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct MountedShaft {
    pub center: [f64; 3],
    pub axis: [f64; 3],
    pub length: f64,
}

impl Mechanism {
    pub fn frame(&self, id: ShaftId) -> Option<TrainFrame> {
        self.shaft(id)?.frame
    }

    pub fn shaft_turn(&self, id: ShaftId) -> Turn {
        self.frame(id).map_or(self.turn, |f| f.turn)
    }

    pub fn add_shaft(&mut self, name: impl Into<String>, role: ShaftRole, position: Point, pinned: bool) -> ShaftId {
        let id = ShaftId(self.shafts.iter().map(|s| s.id.0 + 1).max().unwrap_or(0));
        self.shafts.push(Shaft {
            axis_only: false,
            face_mate: None,
            frame: None,
            standalone: None,
            mounted: None,
            id,
            name: name.into(),
            role,
            position,
            pinned,
            diameter: None,
            ramps: Vec::new(),
            diameter_fixed: false,
            output_weight: 1.0,
            stage_efficiency: 1.0,
        });
        id
    }

    /// Adds an unlocked spur or helical gear named `G1`, `G2`, ...
    pub fn add_gear(&mut self, shaft: ShaftId, geometry: GearGeometry, face_width: f64, layer: i32) -> GearId {
        self.add_element(shaft, GearKind::Cylindrical, geometry, face_width, layer)
    }

    pub fn add_element(&mut self, shaft: ShaftId, kind: GearKind, geometry: GearGeometry, face_width: f64, layer: i32) -> GearId {
        let id = GearId(self.gears.iter().map(|g| g.id.0 + 1).max().unwrap_or(0));
        self.gears.push(Gear {
            id,
            name: format!("G{}", id.0 + 1),
            shaft,
            kind,
            geometry,
            face_width,
            sizes: BodySizes::default(),
            tilt: 0.0,
            axial_center: None,
            layer,
            manufacturing: None,
            rating: None,
            grade: None,
            locked: false,
        });
        id
    }

    pub fn add_mesh(&mut self, driver: GearId, driven: GearId) {
        self.meshes.push(Mesh { driver, driven });
    }

    pub fn shaft(&self, id: ShaftId) -> Option<&Shaft> {
        self.shafts.iter().find(|s| s.id == id)
    }

    pub fn shaft_mut(&mut self, id: ShaftId) -> Option<&mut Shaft> {
        self.shafts.iter_mut().find(|s| s.id == id)
    }

    pub fn gear(&self, id: GearId) -> Option<&Gear> {
        self.gears.iter().find(|g| g.id == id)
    }

    pub fn gear_mut(&mut self, id: GearId) -> Option<&mut Gear> {
        self.gears.iter_mut().find(|g| g.id == id)
    }

    pub fn gear_position(&self, id: GearId) -> Option<Point> {
        self.shaft(self.gear(id)?.shaft).map(|s| s.position)
    }

    /// Shaft radius for collision checks and drawing. Until the diameter has
    /// been calculated it is estimated: 2.5 modules of the largest gear, or a
    /// tenth of a pulley when there is no gear.
    pub fn shaft_radius(&self, id: ShaftId) -> f64 {
        if let Some(diameter) = self.shaft(id).and_then(|s| s.diameter) {
            return diameter / 2.0;
        }
        let largest = |belts: bool, estimate: fn(&Gear) -> f64| {
            self.gears.iter().filter(|g| g.shaft == id && g.is_belt_or_chain() == belts).map(estimate).reduce(f64::max)
        };
        largest(false, |g| 2.5 * g.geometry.module).or_else(|| largest(true, |g| (0.1 * g.pitch_radius()).min(12.0))).unwrap_or(0.0)
    }

    /// Lowest and highest layer the shaft passes through.
    pub fn shaft_layers(&self, id: ShaftId) -> Option<(i32, i32)> {
        let layers = || self.gears.iter().filter(|g| g.shaft == id).map(|g| g.layer);
        Some((layers().min()?, layers().max()?))
    }
}

fn unity() -> f64 {
    1.0
}

/// A nonzero-speed, steady equivalent of one repeated operating condition.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DutyStep {
    pub name: String,
    pub seconds: f64,
    pub repeats: u32,
    pub speed_factor: f64,
    pub torque_factor: f64,
    pub reverse: bool,
}

impl DutyStep {
    pub fn valid(&self) -> bool {
        self.repeats > 0 && [self.seconds, self.speed_factor, self.torque_factor].iter().all(|v| v.is_finite() && *v > 0.0)
    }
}

/// Traceability fields never imply a strength value.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Grade {
    pub name: String,
    pub treatment: String,
    pub hardness: String,
    pub source: String,
    pub conditions: String,
    pub data: crate::MaterialData,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fatigue: Option<FatigueData>,
}

impl Gear {
    pub fn material_data(&self, default: crate::Material) -> crate::MaterialData {
        self.grade.as_ref().map_or_else(|| default.data(), |g| g.data)
    }
}

/// Two or more points per curve, with common cycle counts. No extrapolation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FatigueData {
    pub cycles: Vec<f64>,
    pub bending_mpa: Vec<f64>,
    pub contact_mpa: Vec<f64>,
}

impl FatigueData {
    pub fn aligned(&self) -> bool {
        (2..=256).contains(&self.cycles.len()) && self.cycles.len() == self.bending_mpa.len() && self.cycles.len() == self.contact_mpa.len()
    }
    pub fn valid(&self) -> bool {
        self.aligned()
            && self.cycles.iter().chain(&self.bending_mpa).chain(&self.contact_mpa).all(|v| v.is_finite() && *v > 0.0)
            && self.cycles.windows(2).all(|v| v[0] < v[1])
            && self.bending_mpa.windows(2).all(|v| v[0] > v[1])
            && self.contact_mpa.windows(2).all(|v| v[0] > v[1])
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SpeedRamp {
    pub inertia: f64,
    pub start_rpm: f64,
    pub end_rpm: f64,
    pub seconds: f64,
    pub resistance_nm: f64,
    pub repeats: u32,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RatingInput {
    pub source: String,
    /// ISO: Y product, KF product, Z product without ZE, KH product.
    pub iso: [f64; 4],
    #[serde(default)]
    pub limits_mpa: [f64; 2],
    /// AGMA D04: Ko Kv Ks KH, KB, YJ, ZR, ZI.
    pub agma: [f64; 5],
    /// Wear coefficient, hardness MPa, cumulative sliding distance mm.
    pub wear: [f64; 3],
    pub test_limit_n: f64,
}
