//! Contracts and result types for the commands in `cmd/file.rs` that start a design: `file.new`
//! (#13305).
//!
//! The handler validates the mode and grid spacing together before replacing the active design.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// Start a new, empty design and make it the current one. Without `new_tab` it replaces the
/// design that is open (save it first: this does not ask). A name you give is kept by Save As.
/// Not an undo step.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct NewDesignParams {
    /// "cad" (default), "voxel" or "hybrid". Hybrid retains CAD solids alongside voxel grids.
    #[serde(default)]
    pub mode: Option<String>,
    /// Positive grid spacing in millimetres for voxel or hybrid mode. Default 0.5.
    #[serde(default)]
    pub voxel_spacing: Option<f64>,
    /// The design's name. Default: "Untitled". A name other than "Untitled" (and not blank) is
    /// the user's own, so Save As offers it as the file name.
    #[serde(default)]
    pub name: Option<String>,
    /// true opens the new design in a tab of its own, after the active one, and shows it: the
    /// design that was open stays open, as it was, and every command after this one acts on the
    /// new design. It always opens a tab, even when the active design is empty. Only a window with
    /// design tabs has them: the command line and headless servers refuse it. Default: false.
    #[serde(default)]
    pub new_tab: Option<bool>,
}

/// What `file.new` returns.
#[derive(Debug, Serialize, JsonSchema)]
pub struct NewDesignResult {
    /// The new design's name: the `name` given, else "Untitled".
    pub name: String,
    /// With `new_tab`: the new design's id, as `document.list` and `document.revision` give it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub document_id: Option<String>,
    /// In the warn parameter-check mode: what the call's parameters got wrong.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_warnings: Vec<String>,
}
