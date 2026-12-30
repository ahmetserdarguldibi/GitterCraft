//! Coordinate transforms and spatial transitions for periodic material fields.

use super::Layer;
use crate::det::{cos, exp};
use std::f64::consts::TAU;

#[derive(Clone, Copy, Debug, Default)]
enum Gradient {
    #[default]
    Axial,
    Cylindrical,
    Spherical,
}

#[derive(Clone, Copy, Debug, Default)]
enum Mix {
    #[default]
    Linear,
    Fixed(f64),
    Periodic(f64),
    Sigmoid(f64),
    Smooth,
    Threshold(f64),
    Partition(f64),
    RFunction,
    Nested(f64),
    Radial(f64),
}

/// Evaluated lattice modifiers retained while replaying the feature tree.
#[derive(Clone, Debug, Default)]
pub struct Variation {
    pub(super) periods: Option<[f64; 3]>,
    pub(super) final_periods: Option<[f64; 3]>,
    shift: [f64; 3],
    shear: Option<(usize, f64)>,
    gradient: Gradient,
    mix: Mix,
    smoothing: f64,
}

impl Variation {
    /// Apply one feature in local lattice axes. Inputs are in mm or unitless.
    pub fn adjust(&mut self, tool: &str, layer: &Layer) -> Result<(), &'static str> {
        match tool {
            "Anisotropic pitch" | "Graded pitch" => {
                let periods = [layer.pitch, layer.wire_width, layer.thickness];
                if !periods.iter().all(|v| (0.001..=1e6).contains(v)) {
                    return Err("Set each lattice period between 0.001 and 1000000 mm");
                }
                let end = [layer.offset_u, layer.offset_v, layer.gap];
                if tool == "Graded pitch" && !end.iter().all(|v| (0.001..=1e6).contains(v)) {
                    return Err("Set the three final periods in mm");
                }
                self.final_periods = (tool == "Graded pitch").then_some(end);
                self.periods = Some(periods);
            }
            "Cell shear" => {
                if !layer.angle.is_finite() || layer.angle.abs() >= 89_f64.to_radians() {
                    return Err("Keep the shear angle below 89 degrees");
                }
                let axis = match layer.axis.as_str() {
                    "X" => 0,
                    "Y" => 1,
                    "Z" => 2,
                    _ => return Err("Choose X, Y or Z for shear"),
                };
                self.shear = Some((axis, crate::det::tan(layer.angle)));
            }
            "Phase shift" => {
                let shift = [layer.offset_u, layer.offset_v, layer.gap];
                if !shift.iter().all(|v| (-1e6..=1e6).contains(v)) {
                    return Err("Set finite phase shifts within one million mm");
                }
                self.shift = shift;
            }
            "Cylindrical gradient" => self.gradient = Gradient::Cylindrical,
            "Spherical gradient" => self.gradient = Gradient::Spherical,
            "Fixed blend" if (0.0..=100.).contains(&layer.level) => {
                self.mix = Mix::Fixed(layer.level / 100.);
            }
            "Fixed blend" => return Err("Use a blend percentage from 0 to 100"),
            "Periodic blend" if (1.0..=100.).contains(&layer.level) => {
                self.mix = Mix::Periodic(layer.level);
            }
            "Periodic blend" => return Err("Use a cycle count from 1 to 100"),
            "Sigmoid blend" if (0.1..=100.).contains(&layer.level) => {
                self.mix = Mix::Sigmoid(layer.level);
            }
            "Sigmoid blend" => return Err("Use a transition steepness from 0.1 to 100"),
            "Smooth blend" => self.mix = Mix::Smooth,
            "Nested blend" if (1.0..=8.).contains(&layer.level) => {
                self.mix = Mix::Nested(layer.level);
            }
            "Partition blend" if (0.0..=100.).contains(&layer.level) => {
                self.mix = Mix::Partition(layer.level * 0.01);
            }
            "Threshold blend" if (0.0..=100.).contains(&layer.level) => {
                self.mix = Mix::Threshold(layer.level * 0.01);
            }
            "Radial blend" if (0.1..=100.).contains(&layer.level) => {
                self.gradient = Gradient::Spherical;
                self.mix = Mix::Radial(100. / layer.level);
            }
            "R-function blend" => self.mix = Mix::RFunction,
            "Nested blend" => return Err("Use a nested cell ratio from 1 to 8"),
            "Threshold blend" | "Partition blend" | "Radial blend" => {
                return Err("Use a transition position or radial size in percent");
            }
            "Smooth junction" if (0.0001..=1e6).contains(&layer.gap) => self.smoothing = layer.gap,
            "Smooth junction" => {
                return Err("Set the junction width between 0.0001 and 1000000 mm");
            }
            _ => return Err("Unknown lattice modifier"),
        }
        Ok(())
    }

    /// Polynomial smooth CSG for positive-inside fields. Outside the requested
    /// transition band the exact min or max is preserved. The caller clips
    /// composed volume lattices against the original stock.
    pub fn compose(&self, operation: &str, previous: f64, current: f64) -> Option<f64> {
        if self.smoothing == 0. {
            return None;
        }
        let join = |a: f64, b: f64| {
            let overlap = (self.smoothing - (a - b).abs()).max(0.);
            a.max(b) + 0.25 * overlap * overlap / self.smoothing
        };
        match operation {
            "Union" => Some(join(previous, current)),
            "Intersect" => Some(-join(-previous, -current)),
            "Subtract" => Some(-join(-previous, current)),
            _ => None,
        }
    }

    /// Smallest pitch the sampler must resolve, including the base pitch.
    pub fn minimum_pitch(&self, pitch: f64) -> f64 {
        self.periods
            .into_iter()
            .chain(self.final_periods)
            .flatten()
            .fold(pitch, f64::min)
            / self.ratio()
    }

    pub(super) fn ratio(&self) -> f64 {
        if let Mix::Nested(n) = self.mix { n } else { 1. }
    }
    // Signed material in units of the primary pitch, positive inside.
    pub(super) fn fusion(&self, a: f64, b: f64, t: f64) -> f64 {
        match self.mix {
            Mix::Nested(n) => a.min(b / n),
            Mix::RFunction => a + b + (a * a + b * b).sqrt(),
            Mix::Threshold(level) => a + (b - a) * t + (t - level) * 0.25,
            _ => a + (b - a) * self.blend(t),
        }
    }

    fn sheared(&self, point: [f64; 3]) -> [f64; 3] {
        let [x, y, z] = point;
        match self.shear {
            Some((0, t)) => [x, y + t * x, z + t * x],
            Some((1, t)) => [x + t * y, y, z + t * y],
            Some((2, t)) => [x + t * z, y + t * z, z],
            _ => point,
        }
    }

    /// Accumulate the reciprocal of a linearly varying pitch exactly.
    /// Outside the stock, extend the terminal period instead of crossing zero.
    pub fn phases(&self, point: [f64; 3], pitch: f64, span: [f64; 3]) -> [f64; 3] {
        let (Some(start), Some(end)) = (self.periods, self.final_periods) else {
            return self.coordinates(point, pitch);
        };
        let point = self.sheared(point);
        let mut phases = [0.; 3];
        for ((out, (&q, (h, (a, b)))), shift) in phases
            .iter_mut()
            .zip(
                point
                    .iter()
                    .zip(span.into_iter().zip(start.into_iter().zip(end))),
            )
            .zip(self.shift)
        {
            let d = q * pitch - shift;
            let x = d.clamp(0., h);
            let delta = b - a;
            *out = if delta == 0. {
                d / a
            } else {
                h / delta * crate::det::ln_1p(x / h * delta / a)
                    + (d - x) / if d < 0. { a } else { b }
            };
        }
        phases
    }

    /// Map pitch coordinates into the shifted, anisotropic local frame.
    pub fn coordinates(&self, point: [f64; 3], pitch: f64) -> [f64; 3] {
        let point = self.sheared(point);
        if self.periods.is_none() && self.shift == [0.; 3] {
            return point;
        }
        let [x, y, z] = point;
        let [a, b, c] = self.shift;
        let [u, v, w] = self.periods.unwrap_or([pitch; 3]);
        [
            (x * pitch - a) / u,
            (y * pitch - b) / v,
            (z * pitch - c) / w,
        ]
    }

    /// Position across the active region, measured in the selected local frame.
    pub fn fraction(&self, q: [f64; 3], span: [f64; 3], t: f64) -> f64 {
        let [x, y, z] = q;
        let [u, v, w] = span;
        let square = |a: f64| a * a;
        let mut radius = square(2. * x - u) + square(2. * y - v);
        let mut diagonal = square(u) + square(v);
        match self.gradient {
            Gradient::Axial => return t,
            Gradient::Cylindrical => {}
            Gradient::Spherical => {
                radius += square(2. * z - w);
                diagonal += square(w);
            }
        }
        if diagonal > 0. {
            (radius / diagonal).sqrt().min(1.)
        } else {
            0.
        }
    }

    /// Relative contribution of the secondary pattern, from zero to one.
    pub fn blend(&self, t: f64) -> f64 {
        let t = t.clamp(0., 1.);
        match self.mix {
            Mix::Linear | Mix::Nested(_) | Mix::RFunction | Mix::Threshold(_) => t,
            Mix::Partition(p) => {
                if t < p {
                    0.
                } else {
                    1.
                }
            }
            Mix::Radial(k) => 1. - exp(-k * k * t * t),
            Mix::Fixed(weight) => weight,
            Mix::Periodic(cycles) => 0.5 - 0.5 * cos(TAU * cycles * t),
            Mix::Smooth => t * t * t * (10. + t * (6. * t - 15.)),
            Mix::Sigmoid(k) => {
                // Normalization gives exact endpoints even at low steepness.
                let sigmoid = |p: f64| 1. / (1. + exp(k * (0.5 - p)));
                (sigmoid(t) - sigmoid(0.)) / (sigmoid(1.) - sigmoid(0.))
            }
        }
        .clamp(0., 1.)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn smooth_csg_preserves_separated_surfaces() {
        let v = Variation {
            smoothing: 2.,
            ..Default::default()
        };
        assert_eq!(v.compose("Union", 0., 0.), Some(0.5));
        assert_eq!(v.compose("Intersect", 0., 0.), Some(-0.5));
        assert_eq!(v.compose("Subtract", 1., -1.), Some(0.5));
        assert_eq!(v.compose("Union", -2., 1.), Some(1.));
        assert_eq!(Variation::default().compose("Union", 0., 0.), None);
    }
    #[test]
    fn shear_maps_both_transverse_coordinates() {
        let mut v = Variation::default();
        let mut layer = super::super::tests::layer("tune", "Cell shear");
        layer.angle = 45_f64.to_radians();
        for (axis, target) in [
            ("X", [1., 3., 4.]),
            ("Y", [3., 2., 5.]),
            ("Z", [4., 5., 3.]),
        ] {
            layer.axis = axis.into();
            v.adjust("Cell shear", &layer).unwrap();
            let p = v.phases([1., 2., 3.], 4., [20.; 3]);
            assert!(
                p.into_iter()
                    .zip(target)
                    .all(|(a, b)| (a - b).abs() < 1e-12)
            );
        }
        layer.angle = 89_f64.to_radians();
        assert!(v.adjust("Cell shear", &layer).is_err());
    }
    #[test]
    fn graded_pitch_integrates_the_reciprocal() {
        let v = Variation {
            periods: Some([2., 4., 2.]),
            final_periods: Some([4., 2., 2.]),
            ..Default::default()
        };
        let [x, y, z] = v.phases([5.; 3], 2., [10.; 3]);
        assert!((x - 5. * crate::det::ln(2.)).abs() < 1e-10 && (x - y).abs() < 1e-10);
        assert_eq!(z, 5.);
    }
    #[test]
    fn anisotropic_coordinates_use_physical_offsets() {
        let v = Variation {
            periods: Some([2., 4., 8.]),
            shift: [1., -2., 3.],
            ..Default::default()
        };
        assert_eq!(v.coordinates([0.75, 0.5, 2.75], 4.), [1.; 3]);
        assert_eq!(v.minimum_pitch(4.), 2.);
        let p = [0.3, -1., 2.];
        assert_eq!(Variation::default().coordinates(p, 0.7), p);
    }
    #[test]
    fn gradient_preserves_equal_physical_radii() {
        let mut v = Variation {
            gradient: Gradient::Cylindrical,
            ..Default::default()
        };
        let span = [6., 8., 12.];
        assert_eq!(v.fraction([3., 4., 12.], span, 0.9), 0.);
        assert_eq!(v.fraction([5., 4., 0.], span, 0.), 0.4);
        assert_eq!(v.fraction([3., 6., 12.], span, 0.), 0.4);
        v.gradient = Gradient::Spherical;
        assert_eq!(v.fraction(span, span, 0.), 1.);
        assert_eq!(
            v.fraction([3., 4., 8.], span, 0.),
            v.fraction([5., 4., 6.], span, 0.)
        );
    }
    #[test]
    fn blend_endpoints_and_symmetry() {
        let mut v = Variation::default();
        for m in [
            Mix::Linear,
            Mix::Smooth,
            Mix::Sigmoid(0.1),
            Mix::Sigmoid(100.),
        ] {
            v.mix = m;
            assert_eq!(v.blend(0.), 0.);
            assert_eq!(v.blend(1.), 1.);
            assert!((v.blend(0.25) + v.blend(0.75) - 1.).abs() < 1e-12);
        }
        v.mix = Mix::Periodic(2.);
        assert_eq!(v.blend(0.25), 1.);
        assert_eq!(v.blend(0.5), 0.);
        v.mix = Mix::Fixed(0.3);
        assert_eq!(v.blend(0.98), 0.3);
    }
}
