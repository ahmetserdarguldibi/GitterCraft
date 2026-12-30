//! Inputs shared by the five regional structure commands.
use super::types::{AngleExpr, FeatureCommon, LengthExpr, NumberExpr, feature_common};
#[derive(Debug, serde::Deserialize, schemars::JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct StructureParams {
    pub profile: Option<String>,
    pub caps: Option<String>,
    pub operation: Option<String>,
    pub columns: Option<u16>,
    pub controls: Option<Vec<u16>>,
    pub weave_json: Option<String>,
    pub rows: Option<u16>,
    pub tile: Option<u16>,
    /// Existing body, mutually exclusive with the three domain dimensions.
    pub body: Option<String>,
    pub domain_x: Option<LengthExpr>,
    pub domain_y: Option<LengthExpr>,
    pub domain_z: Option<LengthExpr>,
    /// Coordinates of the anchor of a new domain, zero when omitted.
    pub position_x: Option<LengthExpr>,
    pub position_y: Option<LengthExpr>,
    pub position_z: Option<LengthExpr>,
    /// The point of a new domain the position is given for: empty (lowest corner), Center, Bottom or Top.
    pub anchor: Option<String>,
    pub face: Option<super::types::Point3>,
    pub pattern: String,
    pub heights: Option<Vec<u8>>,
    pub canvas: Option<String>,
    pub equation: Option<String>,
    pub section: Option<String>,
    pub placement: Option<String>,
    pub plies: Option<u8>,
    pub gap: Option<LengthExpr>,
    pub axis: Option<String>,
    pub blend: Option<String>,
    pub sampling: Option<LengthExpr>,
    pub wall: Option<LengthExpr>,
    pub wire_width: Option<LengthExpr>,
    pub offset_u: Option<LengthExpr>,
    pub offset_v: Option<LengthExpr>,
    pub grading: Option<String>,
    pub level: Option<NumberExpr>,
    /// Relative material percentage, zero selects physical thickness.
    pub density: Option<NumberExpr>,
    /// Optional second target for graded material.
    pub density_end: Option<NumberExpr>,
    pub phase: Option<String>,
    pub pitch: LengthExpr,
    pub thickness: LengthExpr,
    pub skin: Option<LengthExpr>,
    pub angle: Option<AngleExpr>,
    pub start: Option<NumberExpr>,
    pub end: Option<NumberExpr>,
    pub gradient: Option<NumberExpr>,
    #[serde(flatten, deserialize_with = "feature_common")]
    pub common: FeatureCommon,
}

/// Session-local compute preferences. Empty input only reads the settings.
#[derive(Debug, serde::Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Compute {
    pub backend: Option<String>,
    pub chunk_mib: Option<u32>,
}

#[derive(Debug, serde::Serialize, schemars::JsonSchema)]
pub struct ComputeInfo {
    pub backend: String,
    pub chunk_mib: u32,
    pub available: bool,
    pub gpu_slabs: u64,
    pub fallback_slabs: u64,
}

/// Sampling interval in millimetres for a voxel or hybrid design.
#[derive(Debug, serde::Deserialize, serde::Serialize, schemars::JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct GridSpacing {
    /// Null restores automatic spacing.
    pub spacing: Option<f64>,
}

#[derive(Debug, serde::Deserialize, schemars::JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct GridQuery {
    pub body: String,
    pub point: Option<[f64; 3]>,
}

#[derive(Debug, serde::Serialize, schemars::JsonSchema)]
pub struct GridReport {
    pub dimensions: [usize; 3],
    pub origin_mm: [f64; 3],
    pub spacing_mm: [f64; 3],
    pub material_fraction: Option<f64>,
    pub axis_chords_mm: Option<[f64; 3]>,
}

#[derive(Debug, serde::Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Compression {
    pub body: String,
    pub young_gpa: f64,
    pub poisson: f64,
    pub strain_percent: f64,
    pub results_folder: Option<String>,
}

#[derive(Debug, serde::Serialize, schemars::JsonSchema)]
pub struct CompressionReport {
    /// Peak nodal stress along Z in XY display bins. The lower left bin is first.
    pub stress_xy_mpa: Option<Vec<Vec<Option<f64>>>>,
    pub body: String,
    pub reaction_n: f64,
    pub travel_mm: f64,
    pub max_von_mises_mpa: f64,
    pub results_folder: Option<String>,
    pub nodes: usize,
    pub elements: usize,
}

#[derive(Debug, serde::Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Transfer {
    pub body: String,
    pub name: Option<String>,
}

#[derive(Debug, serde::Serialize, schemars::JsonSchema)]
pub struct TransferReport {
    pub id: String,
    pub name: String,
    pub triangles: u32,
    pub sha256: String,
}

#[derive(Debug, serde::Deserialize, schemars::JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct DoeQuery {}

#[derive(Debug, serde::Deserialize, serde::Serialize, schemars::JsonSchema)]
pub struct DoeInput {
    pub feature: u64,
    pub name: String,
    pub key: String,
    pub label: String,
    pub value: String,
    pub choices: Vec<String>,
}

#[derive(Debug, serde::Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PrintQuery {
    pub body: String,
    pub layer_mm: f64,
    pub process: String,
}
#[derive(Debug, serde::Serialize, schemars::JsonSchema)]
pub struct PrintReport {
    pub process: String,
    pub layers: usize,
    pub occupied: usize,
    pub peak_mm2: f64,
    pub volume_mm3: f64,
    pub contact_mm2: f64,
    pub unsupported_mm2: f64,
    pub isolated_samples: usize,
}

#[derive(Debug, serde::Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct WeaveQuery {
    pub body: String,
}

#[derive(Debug, serde::Serialize, schemars::JsonSchema)]
pub struct WeaveSummary {
    pub reference_mm3: f64,
    pub material_mm3: f64,
    pub material_percent: f64,
    pub porosity_percent: Option<f64>,
    pub sections_z_reference_material: Vec<[f64; 3]>,
    pub profile_z_percent: Vec<(f64, Option<f64>)>,
}
