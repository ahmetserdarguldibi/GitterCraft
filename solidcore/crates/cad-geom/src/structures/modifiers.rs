//! Ordered Weave maps in millimetres with the lower stock corner at the origin.
//! The axial parameter follows the undeformed point throughout the stack.
//! Semantics from the owner's Gitterburg `weave_shape` and `weave_ffd` tools.
use crate::det;
use cad_values::Vec3;
use std::f64::consts::{PI, TAU};

/// One validated transformation of the carrier and its yarn samples.
#[derive(Clone, Debug, PartialEq, serde::Deserialize, serde::Serialize)]
pub enum Modifier {
    /// Constant-curvature bend about Y in radians.
    Bend(f64),
    /// Rotation of the upper section about local Z in radians.
    Twist(f64),
    /// Signed change in transverse dimensions at the upper end, percent.
    Taper(f64),
    /// Percentage expansion at mid-height.
    Bulge(f64),
    /// Percentage reduction at mid-height.
    Pinch(f64),
    /// Amplitude of one complete lateral oscillation in mm.
    Wave(f64),
    /// Interpolating cubic free-form deformation in local stock coordinates.
    Ffd {
        /// Number of control nodes in X, Y and Z.
        dimensions: [usize; 3],
        /// XYZ displacements in mm ordered by X, then Y, with Z fastest.
        offsets: Vec<[f64; 3]>,
    },
}

impl Modifier {
    /// Reject invalid document and command parameters before generating strands.
    pub fn validate(&self) -> Result<(), &'static str> {
        let valid = match self {
            Self::Bend(a) => (-PI..=PI).contains(a),
            Self::Twist(a) => (-2. * TAU..=2. * TAU).contains(a),
            Self::Taper(p) => (-95.0..=300.).contains(p),
            Self::Bulge(p) => (0.0..=300.).contains(p),
            Self::Pinch(p) => (0.0..=95.).contains(p),
            Self::Wave(a) => (-1000.0..=1000.).contains(a),
            Self::Ffd {
                dimensions,
                offsets,
            } => {
                if !valid_grid(*dimensions, offsets)
                    || !offsets
                        .iter()
                        .flatten()
                        .all(|v| (-10000.0..=10000.).contains(v))
                {
                    return Err(
                        "Use a 2 to 7 node FFD grid per axis and one XYZ displacement per node within ±10000 mm",
                    );
                }
                true
            }
        };
        if valid {
            Ok(())
        } else {
            Err("Weave deformation exceeds the allowed range")
        }
    }

    /// Map a point through this modifier on a nondegenerate stock.
    #[must_use]
    pub fn apply(&self, p: Vec3, span: [f64; 3]) -> Vec3 {
        apply_all(std::slice::from_ref(self), p, span)
    }

    pub(super) fn at(&self, p: Vec3, [w, d, h]: [f64; 3], t: f64) -> Vec3 {
        let cx = w * 0.5;
        let cy = d * 0.5;
        let x = p.x - cx;
        let y = p.y - cy;
        let scale = |delta| Vec3::new(p.x + x * delta, p.y + y * delta, p.z);
        match *self {
            Self::Bend(angle) => {
                // Sinc form avoids a division by zero and cancellation at
                // tiny angles. Outside the stock, extend along the tangent.
                let theta = angle * t;
                if theta == 0. {
                    return p;
                }
                let (sin, cos) = det::sin_cos(theta);
                let half = det::sin(0.5 * theta);
                let along = h * t;
                let tail = p.z - along;
                let shift = along * (2. * half) * (half / theta);
                Vec3::new(
                    cx + x * cos + shift + tail * sin,
                    p.y,
                    along * (sin / theta) - x * sin + tail * cos,
                )
            }
            Self::Twist(angle) => {
                let (sin, cos) = det::sin_cos(angle * t);
                Vec3::new(cx + x * cos - y * sin, cy + x * sin + y * cos, p.z)
            }
            Self::Taper(amount) => scale(amount * t / 100.),
            Self::Bulge(amount) | Self::Pinch(amount) => {
                let s = if t == 1. { 0. } else { det::sin(PI * t) };
                let sign = if matches!(self, Self::Pinch(_)) {
                    -1.
                } else {
                    1.
                };
                scale(sign * amount * s * s / 100.)
            }
            Self::Wave(amount) => {
                let wave = if t == 1. || t == 0.5 {
                    0.
                } else {
                    det::sin(TAU * t)
                };
                Vec3::new(p.x + amount * wave, p.y, p.z)
            }
            Self::Ffd {
                dimensions,
                ref offsets,
            } => warp(p, [w, d, h], dimensions, offsets),
        }
    }
}

/// Evaluate a validated stack in feature order. FFD samples the current
/// position, while the axial modifiers retain the original material height.
#[must_use]
pub fn apply_all(modifiers: &[Modifier], p: Vec3, span: [f64; 3]) -> Vec3 {
    let [w, d, h] = span;
    if !(w > 0. && d > 0. && h > 0.) {
        return p;
    }
    let t = (p.z / h).clamp(0., 1.);
    modifiers.iter().fold(p, |q, m| m.at(q, span, t))
}

fn valid_grid([nx, ny, nz]: [usize; 3], offsets: &[[f64; 3]]) -> bool {
    [nx, ny, nz].into_iter().all(|n| (2..=7).contains(&n)) && offsets.len() == nx * ny * nz
}

// Cubic Hermite interpolation with centered slopes inside the cage and
// one-sided slopes at its boundaries. At most four control points per axis.
fn weights(n: usize, t: f64) -> [(usize, f64); 4] {
    let u = t.clamp(0., 1.) * (n - 1) as f64;
    let left = (u as usize).min(n - 2);
    let right = left + 1;
    let v = u - left as f64;
    let a = v * (1. - v) * (1. - v);
    let b = v * v * (v - 1.);
    let s = v * v * (3. - 2. * v);
    let mut lo = 1. - s;
    let mut hi = s;
    let before = if left == 0 {
        lo -= a;
        hi += a;
        0.
    } else {
        hi += a * 0.5;
        -a * 0.5
    };
    let after = if right == n - 1 {
        lo -= b;
        hi += b;
        0.
    } else {
        lo -= b * 0.5;
        b * 0.5
    };
    [
        (left.saturating_sub(1), before),
        (left, lo),
        (right, hi),
        ((right + 1).min(n - 1), after),
    ]
}

fn warp(p: Vec3, [w, d, h]: [f64; 3], dims: [usize; 3], offsets: &[[f64; 3]]) -> Vec3 {
    if !valid_grid(dims, offsets) {
        return p;
    }
    let [nx, ny, nz] = dims;
    let u = weights(nx, p.x / w);
    let v = weights(ny, p.y / d);
    let t = weights(nz, p.z / h);
    let mut delta = Vec3::ZERO;
    for (i, a) in u {
        for (j, b) in v {
            if a * b == 0. {
                continue;
            }
            for (k, c) in t {
                if let Some(&[dx, dy, dz]) = offsets.get((i * ny + j) * nz + k) {
                    let coefficient = a * b * c;
                    delta.x += dx * coefficient;
                    delta.y += dy * coefficient;
                    delta.z += dz * coefficient;
                }
            }
        }
    }
    Vec3::new(p.x + delta.x, p.y + delta.y, p.z + delta.z)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ordered_maps_preserve_material_height() {
        let p = Vec3::new(6., 5., 10.);
        let bend = Modifier::Bend(PI * 0.5);
        let twist = Modifier::Twist(PI * 0.5);
        let span = [10.; 3];
        let radius = 20. / PI;
        let a = apply_all(&[bend.clone(), twist.clone()], p, span);
        let b = apply_all(&[twist, bend], p, span);
        assert!(
            (a.x - 5.).abs() < 1e-12
                && (a.y - 5. - radius).abs() < 1e-12
                && (a.z - radius + 1.).abs() < 1e-12
        );
        assert!(
            (b.x - 5. - radius).abs() < 1e-12
                && (b.y - 6.).abs() < 1e-12
                && (b.z - radius).abs() < 1e-12
        );
    }

    #[test]
    fn free_form_maps_reproduce_affine_displacements() {
        let mut offsets = Vec::new();
        for i in 0..2 {
            for j in 0..4 {
                for k in 0..7 {
                    offsets.push([f64::from(i) * 2., f64::from(j), f64::from(k) * 0.5]);
                }
            }
        }
        let m = Modifier::Ffd {
            dimensions: [2, 4, 7],
            offsets,
        };
        assert!(m.validate().is_ok());
        for n in 0..=30 {
            let v = f64::from(n) / 30.;
            let p = Vec3::new(v, 1. - v, v * v);
            let q = m.apply(p, [1.; 3]);
            assert!((q.x - 3. * p.x).abs() < 1e-12);
            assert!((q.y - 4. * p.y).abs() < 1e-12);
            assert!((q.z - 4. * p.z).abs() < 1e-12);
        }
    }

    #[test]
    fn invalid_deformations_are_rejected() {
        for m in [
            Modifier::Pinch(100.),
            Modifier::Bend(f64::NAN),
            Modifier::Ffd {
                dimensions: [usize::MAX; 3],
                offsets: vec![],
            },
            Modifier::Ffd {
                dimensions: [2, 2, 2],
                offsets: vec![[0.; 3]; 7],
            },
        ] {
            assert!(m.validate().is_err());
        }
    }
}
