//! Solid models of all parts with exact surfaces, written as STEP and STL.
//!
//! [`body`] holds the boundary representation, [`shapes`] builds the parts,
//! [`step`] and [`stl`] write them. The STL mesh comes from the same faces as the
//! STEP file, so both always describe the same part.

pub mod body;
pub mod double_helix;
pub mod housing;
pub mod shapes;
mod spline;
pub mod splined;
pub mod step;
pub mod stepped;
pub mod stl;
mod triangulate;

pub use body::Body;

pub type V3 = [f64; 3];

/// Rotation (columns are the images of the axes) followed by a shift.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placement {
    pub axes: [V3; 3],
    pub origin: V3,
}

impl Placement {
    pub fn apply(&self, p: V3) -> V3 {
        std::array::from_fn(|i| self.origin[i] + (0..3).map(|k| self.axes[k][i] * p[k]).sum::<f64>())
    }
}

/// A named part and all the places where it is used.
pub struct Part {
    pub name: String,
    pub body: Body,
    pub places: Vec<Placement>,
}
