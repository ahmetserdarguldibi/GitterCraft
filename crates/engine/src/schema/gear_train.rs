//! Contracts and reply types for `cmd/gear_train.rs`: drawn round faces named as shafts, and the
//! gear pairs between them.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// Name the outside of a drawn round face as a shaft. It is found by the face's lasting name, so
/// the shaft follows the design as it changes. One undo step.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct ShaftAssignParams {
    /// A point on the round face, [x, y, z] in the world.
    pub circle: [f64; 3],
    /// The occurrence the face is on (default: the one there).
    #[serde(default)]
    pub occurrence: Option<serde_json::Value>,
    /// The body the face is on, when several meet there.
    #[serde(default)]
    pub body: Option<String>,
    /// The exact placement, for a part placed more than once.
    #[serde(default)]
    pub path: Option<Vec<u64>>,
    /// The shaft's name (default: `Shaft 1`, `Shaft 2`, …).
    #[serde(default)]
    pub name: Option<String>,
}

/// Take a shaft's name back; the drawn part stays. Refused while gears are on it.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct ShaftRemoveParams {
    /// The shaft's name.
    pub shaft: String,
}

/// The shafts and the gear pairs of the design.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct TrainListParams {}

/// The gear pairs that fit between two shafts. Changes nothing.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PairOptionsParams {
    #[serde(default)]
    pub face_width: Option<f64>,
    /// The shaft that drives, by name.
    pub input: String,
    /// The shaft that is driven, by name.
    pub output: String,
    /// Speed of the input in turns per minute.
    pub input_rpm: f64,
    /// Speed wanted at the output in turns per minute. It turns against the input.
    pub output_rpm: f64,
    /// Helical teeth instead of straight ones (default false).
    #[serde(default)]
    pub helical: Option<bool>,
    /// Optional motor power in W for Kraftburg rating and ranking.
    #[serde(default)]
    pub power_w: Option<f64>,
    #[serde(default)]
    pub material: Option<String>,
}

/// Put a gear pair between two parallel shafts: two gears, each turning about its shaft, coupled
/// by their tooth counts. One undo step.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PairCreateParams {
    /// The shaft that drives, by name.
    pub input: String,
    /// The shaft that is driven, by name.
    pub output: String,
    /// Speed of the input in turns per minute.
    pub input_rpm: f64,
    /// Speed wanted at the output in turns per minute. It turns against the input.
    pub output_rpm: f64,
    /// Helical teeth instead of straight ones (default false).
    #[serde(default)]
    pub helical: Option<bool>,
    /// Optional motor power in W for Kraftburg rating and ranking.
    #[serde(default)]
    pub power_w: Option<f64>,
    #[serde(default)]
    pub material: Option<String>,
    /// Which of the pairs `gear.pair.options` lists, from 0 (default 0, the best).
    #[serde(default)]
    pub option: Option<u32>,
    /// Width of the gears in millimetres (default: 8 modules, or less where the shafts share less).
    #[serde(default)]
    pub face_width: Option<f64>,
}

/// Rebuild gear pairs whose shafts moved, changed size or turned. One undo step.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PairUpdateParams {
    /// One pair, by the id `gear.train.list` gives (default: every pair that needs it).
    #[serde(default)]
    pub pair: Option<u64>,
}

/// A shaft as it is now.
#[derive(Debug, Serialize, JsonSchema)]
pub struct ShaftRow {
    pub name: String,
    /// Diameter in millimetres.
    pub diameter: Option<f64>,
    /// Length of the round face in millimetres.
    pub length: Option<f64>,
    /// The axis in the world.
    pub axis: Option<[f64; 3]>,
    /// Why it cannot be read, when its face is gone.
    pub problem: Option<String>,
}

/// One way to fill the distance.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct PairOption {
    pub safety: Option<[f64; 3]>,
    /// Standard module, square to the teeth.
    pub normal_module: f64,
    /// Module in the plane of the gear, as `gear.insert` takes it.
    pub module: f64,
    pub teeth: [u32; 2],
    pub profile_shift: [f64; 2],
    pub pressure_angle: f64,
    /// Of the first gear, in degrees.
    pub helix_angle: f64,
    /// Speed the output gets, in turns per minute.
    pub output_rpm: f64,
}

/// What `gear.pair.options` answers.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PairOptionsResult {
    /// Between the axes, in millimetres.
    pub distance: f64,
    /// The stretch both shafts cover, in millimetres.
    pub overlap: f64,
    pub options: Vec<PairOption>,
}

/// A gear pair in the design.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PairRow {
    pub pair: u64,
    pub input: String,
    pub output: String,
    /// The gears' components.
    pub gears: [u64; 2],
    pub teeth: [u32; 2],
    pub module: f64,
    pub output_rpm: f64,
    /// The shafts changed since the gears were made: `gear.pair.update` rebuilds them.
    pub outdated: bool,
}

/// What `gear.train.list` answers.
#[derive(Debug, Serialize, JsonSchema)]
pub struct TrainListResult {
    pub shafts: Vec<ShaftRow>,
    pub pairs: Vec<PairRow>,
}

/// What `gear.shaft.remove` answers.
#[derive(Debug, Serialize, JsonSchema)]
pub struct ShaftRemoved {
    pub removed: String,
}

/// What `gear.pair.update` answers.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PairsUpdated {
    /// The pairs that were rebuilt.
    pub updated: Vec<PairRow>,
}

/// Kraftburg design requests, all lengths in mm.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct DesignRequest {
    pub max_mm: Option<[f64; 3]>,
    pub input_rpm: f64,
    pub output_rpm: f64,
    pub power_w: f64,
    pub material: Option<String>,
    pub drive: Option<String>,
    pub distance: Option<f64>,
    pub module: Option<f64>,
}
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct ProjectRequest {
    pub assembly: Option<bool>,
    pub housing: Option<bool>,
    pub project: String,
    pub link: Option<String>,
    pub update: Option<bool>,
}
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct ExportRequest {
    pub component: Option<u64>,
}
#[derive(Debug, Serialize, Deserialize, JsonSchema)]
pub struct ProjectResult {
    pub project: String,
    pub report: serde_json::Value,
    pub components: Vec<u64>,
    pub link: Option<String>,
}
