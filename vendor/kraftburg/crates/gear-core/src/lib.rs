//! Mechanism model, kinematics, checks and editing. No UI code belongs here.

pub mod body;
pub mod build;
pub mod catalog;
pub mod check;
mod connect;
pub mod edit;
pub mod imported;
pub mod kind;
pub mod kinematics;
pub mod layout;
pub mod model;
pub mod project;
pub mod space;
pub mod spec;

pub use body::{BodyIssue, BodySizes, Holes, Hub, set_body};
pub use check::{AssemblyIssue, MeshIssue, Problem, Severity, check, mesh_issue};
pub use connect::{ConnectError, Connected, connect};
pub use edit::{EditError, EditMode, EditReport, adapt_all, edit_gear};
pub use gear_geometry::{GearGeometry, Point};
pub use imported::{Imported, seat};
pub use kind::{GearKind, Relation, VSection, relation};
pub use kinematics::Motion;
pub use layout::{move_shaft, relayout};
pub use model::*;
pub use project::Project;
pub use space::{Aim, AimError, Turn, aim_shaft};
pub use spec::*;
