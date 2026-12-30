//! What the user asks for. No gear knowledge is needed to fill this in.

use gear_geometry::Point;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct InputSpec {
    pub name: String,
    /// Speed magnitude, always positive.
    pub rpm: f64,
    pub clockwise: bool,
    /// Drive power in watts, when known.
    pub power_w: Option<f64>,
    /// Fixed shaft position in mm; `None` lets the program choose.
    pub position: Option<Point>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Direction {
    Any,
    SameAsInput,
    OppositeToInput,
}

/// What should connect an output to its input.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Drive {
    /// The program decides.
    #[default]
    Auto,
    Spur,
    Helical,
    Herringbone,
    Internal,
    Planetary,
    Bevel,
    Worm,
    Rack,
    FlatBelt,
    VBelt,
    TimingBelt,
    Chain,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OutputSpec {
    pub name: String,
    /// Index into `DesignSpec::inputs`.
    pub input: usize,
    /// Desired speed magnitude, always positive. For a rack in mm/s.
    pub rpm: f64,
    #[serde(default)]
    pub drive: Drive,
    pub direction: Direction,
    pub position: Option<Point>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Material {
    PrintedPlastic,
    Pom,
    Brass,
    Steel,
    /// Values entered by the user.
    Custom(MaterialData),
}

/// Nominal values for preliminary sizing. The strengths are deliberately low
/// estimates for long life at room temperature, not values from a standard;
/// real parts need data from the material supplier.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct MaterialData {
    /// Tooth root strength in MPa for loads in one direction, to be compared
    /// with the Lewis stress (which has no notch factor).
    pub bending_strength: f64,
    /// Flank strength in MPa, to be compared with the Hertz stress.
    pub contact_strength: f64,
    /// Young's modulus in MPa.
    pub elasticity: f64,
    pub poisson: f64,
}

impl MaterialData {
    pub fn is_valid(&self) -> bool {
        [self.bending_strength, self.contact_strength, self.elasticity].iter().all(|v| v.is_finite() && *v > 0.0)
            && (0.0..0.5).contains(&self.poisson)
    }
}

impl Material {
    pub fn data(self) -> MaterialData {
        let (bending_strength, contact_strength, elasticity, poisson) = match self {
            Self::PrintedPlastic => (15.0, 20.0, 2_500.0, 0.36),
            Self::Pom => (35.0, 45.0, 2_800.0, 0.38),
            Self::Brass => (90.0, 200.0, 100_000.0, 0.34),
            Self::Steel => (190.0, 400.0, 206_000.0, 0.30),
            Self::Custom(data) => return data,
        };
        MaterialData { bending_strength, contact_strength, elasticity, poisson }
    }
}

/// How evenly the machine runs.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum LoadKind {
    #[default]
    Smooth,
    ModerateShock,
    HeavyShock,
}

impl LoadKind {
    /// Application factor that multiplies the nominal load.
    pub fn factor(self) -> f64 {
        match self {
            Self::Smooth => 1.0,
            Self::ModerateShock => 1.25,
            Self::HeavyShock => 1.75,
        }
    }
}

/// Drive power assumed when the user does not know it, in watts.
pub const DEFAULT_POWER_W: f64 = 10.0;

impl InputSpec {
    pub fn assumed_power_w(&self) -> f64 {
        self.power_w.unwrap_or(DEFAULT_POWER_W)
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DesignSpec {
    pub inputs: Vec<InputSpec>,
    pub outputs: Vec<OutputSpec>,
    pub material: Material,
    #[serde(default)]
    pub load: LoadKind,
    /// Allowed relative speed error, e.g. 0.01 for 1 %.
    pub ratio_tolerance: f64,
    /// Forces this module instead of automatic sizing.
    pub module: Option<f64>,
    pub min_teeth: u32,
    pub max_teeth: u32,
    pub max_stage_ratio: f64,
}

impl Default for DesignSpec {
    fn default() -> Self {
        Self {
            inputs: vec![InputSpec { name: "Motor".into(), rpm: 1500.0, clockwise: true, power_w: None, position: None }],
            outputs: vec![OutputSpec {
                name: "Çıkış 1".into(), input: 0, rpm: 300.0, drive: Drive::Auto, direction: Direction::Any, position: None
            }],
            material: Material::Pom,
            load: LoadKind::default(),
            ratio_tolerance: 0.01,
            module: None,
            min_teeth: 18,
            max_teeth: 100,
            max_stage_ratio: 5.0,
        }
    }
}

/// ISO 54 series 1 modules plus common series 2 values, in mm.
pub const STANDARD_MODULES: [f64; 17] = [0.5, 0.6, 0.8, 1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 16.0, 20.0];
