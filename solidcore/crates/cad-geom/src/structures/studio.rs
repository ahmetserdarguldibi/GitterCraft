//! Editable relief and weave controls in normalized carrier coordinates.
use super::{Layer, Point};
use crate::det;
use std::sync::Arc;

/// Independent radial layouts at the two ends of the carrier.
#[derive(Clone, Copy, Debug, Default)]
pub struct End {
    /// 0 open, 1 ring, 2 spokes, 3 concentric grid, 4 plate.
    pub kind: u16,
    /// Number of concentric annuli.
    pub rings: u16,
    /// Inner bore as a fraction of the diameter.
    pub bore: f64,
    /// Plate thickness in mm.
    pub thickness: f64,
}

/// Extra fields retained while replaying the feature stack.
#[derive(Clone, Debug, Default)]
pub struct Studio {
    pub(super) advanced: super::advanced::Settings,
    /// Custom TPMS field at a periodic grid of sites.
    pub field: Option<Arc<Scalar>>,
    /// Seed, iterations, volume percentile and Gaussian sigma in hundredths.
    pub porous: Option<[u16; 4]>,
    /// Reference solver grid resolution and signed threshold in thousandths (biased by 32768).
    pub reference_pores: Option<[u16; 2]>,
    /// Optional six coefficients for the finite reaction or spinodal solver.
    pub pore_physics: Vec<u16>,
    /// Target material percentage. Zero preserves physical thickness.
    pub density: f64,
    /// Optional target at the far end of a graded layer.
    pub density_end: f64,
    /// Brush radius, hardness and dab centres.
    masks: Vec<(f64, f64, bool, Vec<[f64; 2]>)>,
    /// Map in the original grid frame.
    mapping: u16,
    /// Width, height, joint width in mm.
    brick: Option<[f64; 3]>,
    /// Per-brick offsets in hundredths of the relief.
    bricks: Vec<[u16; 3]>,
    /// Fixed coating beneath the relief.
    coating: f64,
    /// Single segments and guides in the unwrapped chart.
    pub strokes: Vec<Vec<[f64; 2]>>,
    /// XZ and YZ guide curves, indexed by height.
    pub guides: [Vec<[f64; 2]>; 2],
    /// Independent bottom and top end layouts.
    pub ends: Option<[End; 2]>,
    /// Changes to the crossing at a selected cell.
    pub crossings: Vec<[u16; 3]>,
    /// Strap centre heights and width, as percentages.
    pub straps: Vec<[u16; 2]>,
}

fn points(data: &[u16], min: usize) -> Result<Vec<[f64; 2]>, &'static str> {
    if data.len() < min * 2
        || data.len() > 192
        || !data.len().is_multiple_of(2)
        || data.iter().any(|v| *v > 1000)
    {
        return Err("Use pairs of U and V values from 0 to 1000");
    }
    Ok(data
        .as_chunks::<2>()
        .0
        .iter()
        .map(|p| p.map(|q| f64::from(q) * 0.001))
        .collect())
}

impl Studio {
    /// Add a tool to the appropriate current material or network.
    pub fn adjust(&mut self, family: &str, change: &Layer) -> Result<(), &'static str> {
        let tool = change.pattern.as_str();
        let values = change.design.cage.as_slice();
        let length = |v: f64| (0.0001..=100000.).contains(&v);
        match (family, tool) {
            ("texture", "Paint mask" | "Erase mask") => {
                if !(0.1..=100.).contains(&change.level)
                    || !(0.0..=100.).contains(&change.gradient)
                    || self.masks.len() >= 32
                {
                    return Err("Check radius and hardness and use at most 32 mask strokes");
                }
                self.masks.push((
                    change.level * 0.01,
                    change.gradient * 0.01,
                    tool == "Erase mask",
                    points(values, 1)?,
                ));
            }
            ("texture", "Projection") => {
                let &[mode @ 0..=5] = values else {
                    return Err("Select a texture projection");
                };
                self.mapping = mode;
            }
            ("texture", "Brick layout") => {
                if !length(change.pitch)
                    || !length(change.thickness)
                    || !(0.0..=1e4).contains(&change.gap)
                {
                    return Err("Set positive brick dimensions and a nonnegative joint");
                }
                self.brick = Some([change.pitch, change.thickness, change.gap]);
            }
            ("texture", "Brick height") => {
                let &[col, row, h @ 0..=100] = values else {
                    return Err("Use a brick column, row and height percentage");
                };
                if self.brick.is_none() || self.bricks.len() >= 256 {
                    return Err("Apply Brick layout first and edit up to 256 bricks");
                }
                self.bricks.push([col, row, h]);
            }
            ("texture", "Coating") if length(change.thickness) => self.coating = change.thickness,
            ("porous", "Pore solver") => {
                let &[
                    seed,
                    iterations @ 1..=500,
                    fraction @ 1..=99,
                    sigma @ 10..=6400,
                    ref options @ ..,
                ] = values
                else {
                    return Err(
                        "Use seed, 1–500 iterations, 1–99 percent material and 10–400 hundredths sigma",
                    );
                };
                self.pore_physics.clear();
                self.reference_pores = match options {
                    [] | [0, _] if sigma <= 400 => None,
                    &[res @ 8..=128, threshold, ref tail @ ..]
                        if tail.is_empty() || tail.len() == 6 =>
                    {
                        self.pore_physics.extend_from_slice(tail);
                        Some([res, threshold])
                    }
                    _ => {
                        return Err(
                            "Use 8 to 128 pore samples per edge or zero for the legacy solver",
                        );
                    }
                };
                self.porous = Some([seed, iterations, fraction, sigma]);
            }
            ("network", "Yarn sketch") if self.strokes.len() < 32 => {
                self.strokes.push(points(values, 2)?);
            }
            ("network", "Guide X" | "Guide Y") => {
                let mut guide = points(values, 2)?;
                guide.sort_by(|a, b| a[1].total_cmp(&b[1]));
                if guide.windows(2).any(|w| matches!(w,[a,b] if a[1]==b[1])) {
                    return Err("Use distinct heights for each guide point");
                }
                if let Some(slot) = self.guides.get_mut(usize::from(tool == "Guide Y")) {
                    *slot = guide;
                }
            }
            ("network", "Crossing edit") => {
                let &[col, row, mode @ 0..=5] = values else {
                    return Err("Choose a crossing and operation");
                };
                if self.crossings.len() >= 256 {
                    return Err("At most 256 crossing edits");
                }
                self.crossings.push([col, row, mode]);
            }
            ("network", "End layout") => {
                let &[a, b, c, d, e, f] = values else {
                    return Err("Specify both end layouts");
                };
                let end = |kind: u16, rings: u16, hole: u16| {
                    if kind > 4
                        || !(1..=12).contains(&rings)
                        || hole > 95
                        || !length(change.thickness)
                    {
                        return Err("Use 1–12 rings, 0–95 percent bore and a positive thickness");
                    }
                    Ok(End {
                        kind,
                        rings,
                        bore: f64::from(hole) / 100.,
                        thickness: change.thickness,
                    })
                };
                self.ends = Some([end(a, b, c)?, end(d, e, f)?]);
            }
            ("network", "Strap band") => {
                let &[t @ 0..=100, w @ 1..=100] = values else {
                    return Err("Set centre and width as percentages");
                };
                if self.straps.len() >= 16 || t * 2 < w || t * 2 + w > 200 {
                    return Err("Keep up to 16 bands inside the sleeve");
                }
                self.straps.push([t, w]);
            }
            _ => return Err("Select a compatible structure and check tool dimensions"),
        }
        Ok(())
    }

    pub(super) fn pad(&self) -> f64 {
        self.coating
    }

    fn mask(&self, uv: [f64; 2]) -> f64 {
        let [x, y] = uv;
        let mut value = if self.masks.first().is_some_and(|s| !s.2) {
            0.
        } else {
            1.
        };
        for (radius, hard, erase, stroke) in &self.masks {
            let mut d2 = f64::INFINITY;
            let mut prior = None;
            for &[u, v] in stroke {
                let [a, b] = prior.unwrap_or([u, v]);
                let (dx, dy) = (u - a, v - b);
                let k =
                    (((x - a) * dx + (y - b) * dy) / (dx * dx + dy * dy).max(1e-15)).clamp(0., 1.);
                let (du, dv) = (x - a - k * dx, y - b - k * dy);
                d2 = d2.min(du * du + dv * dv);
                prior = Some([u, v]);
            }
            let f = ((1. - d2.sqrt() / radius) / (1. - hard).max(1e-6)).clamp(0., 1.);
            let weight = f * f * (3. - 2. * f);
            value = if *erase {
                value * (1. - weight)
            } else {
                value + (1. - value) * weight
            };
        }
        value
    }

    pub(super) fn texture(
        &self,
        l: &Layer,
        q: Point,
        span: Point,
        uv: [f64; 2],
        tile: [f64; 2],
        height: f64,
    ) -> f64 {
        let [x, y, z] = q;
        let [sx, sy, sz] = span;
        let [a, b, c] = [x - sx * 0.5, y - sy * 0.5, z - sz * 0.5];
        let relief = |[u, v]: [f64; 2]| {
            if let Some([w, h, joint]) = self.brick {
                let yy = v * l.pitch;
                let row = (yy / (h + joint)).floor();
                let xx = u * l.pitch + row.rem_euclid(2.) * (w + joint) * 0.5;
                let col = (xx / (w + joint)).floor();
                let edge = |s: f64, d: f64| (s.rem_euclid(d + joint) - d * 0.5).abs() - d * 0.5;
                let bevel = (-edge(xx, w).max(edge(yy, h)) / (0.08 * w.min(h))).clamp(0., 1.);
                let scale = self
                    .bricks
                    .iter()
                    .rev()
                    .find(|[i, j, _]| f64::from(*i) == col && f64::from(*j) == row)
                    .map_or(1., |[_, _, n]| f64::from(*n) * 0.01);
                return bevel * scale;
            }
            if l.heights.is_empty() {
                return super::relief(&l.pattern, u, v);
            }
            let row = 63 - (v.rem_euclid(1.) * 64.).min(63.) as usize;
            let col = (u.rem_euclid(1.) * 64.).min(63.) as usize;
            f64::from(l.heights.get(row * 64 + col).copied().unwrap_or_default()) / 255.
        };
        let (sin, cos) = det::sin_cos(l.angle);
        let at = |u: f64, v: f64| {
            relief([
                (u * cos - v * sin - l.offset_u) / l.pitch,
                (u * sin + v * cos - l.offset_v) / l.pitch,
            ])
        };
        let mag = (a * a + b * b).sqrt();
        let value = match self.mapping {
            1 => at(det::atan2(b, a) * sx * 0.5, z),
            2 => at(det::atan2(b, a) * sx * 0.5, det::atan2(c, mag) * sz * 0.5),
            3 => {
                let [wx, wy, wz] = [a / sx, b / sy, c / sz].map(|t| t * t * t * t);
                (at(y, z) * wx + at(x, z) * wy + at(x, y) * wz) / (wx + wy + wz).max(1e-16)
            }
            4 => (at(x, y) + at(y, z) + at(z, x)) / 3.,
            5 => at(mag, z),
            _ => relief(tile),
        };
        (self.coating + value * height) * self.mask(uv)
    }
}

/// Bounded cache for a user expression in periodic coordinates.
#[derive(Debug, Clone)]
pub struct Scalar(Vec<f64>);
impl Scalar {
    /// Evaluate a dimensionless expression once per grid site, independent of mesh sampling.
    pub fn evaluate<E>(mut f: impl FnMut(Point) -> Result<f64, E>) -> Result<Self, E> {
        let mut data = Vec::with_capacity(24 * 24 * 24);
        for i in 0..24 * 24 * 24 {
            let p = [i % 24, i / 24 % 24, i / 576].map(|n| f64::from(n) / 24.);
            data.push(f(p)?);
        }
        Ok(Self(data))
    }
    pub(super) fn value(&self, p: Point) -> (f64, f64) {
        let [x, y, z] = p.map(|v| v.rem_euclid(1.) * 24.);
        let [a, b, c] = [x, y, z].map(|t| t.floor() as usize);
        let (u, v, w) = (x.fract(), y.fract(), z.fract());
        let mut f = 0.;
        let mut grad = [0.; 3];
        for (i, wi, di) in [(a, 1. - u, -1.), (a + 1, u, 1.)] {
            for (j, wj, dj) in [(b, 1. - v, -1.), (b + 1, v, 1.)] {
                for (k, wk, dk) in [(c, 1. - w, -1.), (c + 1, w, 1.)] {
                    let n = self
                        .0
                        .get(i % 24 + 24 * (j % 24 + 24 * (k % 24)))
                        .copied()
                        .unwrap_or_default();
                    f += wi * wj * wk * n;
                    for (component, d) in
                        grad.iter_mut()
                            .zip([di * wj * wk, wi * dj * wk, wi * wj * dk])
                    {
                        *component += 24. * d * n;
                    }
                }
            }
        }
        let g = grad
            .into_iter()
            .map(|d| d * d)
            .sum::<f64>()
            .sqrt()
            .max(1e-8);
        (f, g)
    }
    pub(super) fn distance(&self, p: Point, level: f64, phase: &str) -> f64 {
        let (f, g) = self.value(p);
        let d = (f - level) / g;
        match phase {
            "Positive" => -d,
            "Negative" => d,
            _ => d.abs(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::network::{Paths, adjust};
    use super::super::tests::layer;
    use super::*;
    #[test]
    fn studio_mask_falloff_and_per_brick_edits() {
        let mut texture = layer("texture", "Diamond");
        let mut tool = layer("tune", "Paint mask");
        tool.design.cage = vec![200, 500, 800, 500];
        tool.level = 10.;
        tool.gradient = 50.;
        adjust(&mut texture, &tool).unwrap();
        assert_eq!(texture.design.studio.mask([0.5, 0.5]), 1.);
        assert_eq!(texture.design.studio.mask([0.5, 0.8]), 0.);
        assert!((texture.design.studio.mask([0.5, 0.575]) - 0.5).abs() < 1e-9);
        tool.pattern = "Erase mask".into();
        tool.design.cage = vec![500, 500];
        adjust(&mut texture, &tool).unwrap();
        assert_eq!(texture.design.studio.mask([0.5, 0.5]), 0.);
        tool.pattern = "Brick layout".into();
        tool.gap = 0.25;
        adjust(&mut texture, &tool).unwrap();
        let evaluate = |t: &Layer| {
            t.design
                .studio
                .texture(t, [1.; 3], [6.; 3], [0.3, 0.5], [0.5, 0.125], 1.)
        };
        assert_eq!(evaluate(&texture), 1.);
        tool.pattern = "Brick height".into();
        tool.design.cage = vec![0, 0, 25];
        adjust(&mut texture, &tool).unwrap();
        assert_eq!(evaluate(&texture), 0.25);
        for mode in 0..=5 {
            tool.pattern = "Projection".into();
            tool.design.cage = vec![mode];
            adjust(&mut texture, &tool).unwrap();
            assert!(evaluate(&texture).is_finite());
        }
    }

    #[test]
    fn studio_paths_plate_bore_and_guides() {
        let mut yarn = layer("network", "Woven");
        yarn.design.profile = "Cylinder".into();
        yarn.design.divisions = [8, 6];
        yarn.thickness = 0.6;
        let mut tool = layer("tune", "End layout");
        tool.design.cage = vec![4, 3, 25, 3, 2, 10];
        adjust(&mut yarn, &tool).unwrap();
        let paths = Paths::build(&yarn, [12.; 3], 0.15, 128 << 20, None).unwrap();
        assert!(paths.sample([6., 6., 0.5], &yarn, 0.15) < 0.);
        assert!(paths.sample([9., 6., 0.5], &yarn, 0.15) > 0.);
        assert!(paths.sample([9., 6., 2.], &yarn, 0.15) < 0.);
        tool.design.cage = vec![1, 1, 0, 0, 2, 0];
        adjust(&mut yarn, &tool).unwrap();
        for (op, values) in [
            ("Guide X", vec![500, 0, 750, 500, 500, 1000]),
            ("Yarn sketch", vec![0, 0, 0, 1000]),
            ("Crossing edit", vec![0, 0, 1]),
            ("Wrap angle", vec![]),
            ("Strap band", vec![50, 20]),
        ] {
            tool.pattern = op.into();
            tool.design.cage = values;
            tool.angle = 5.;
            adjust(&mut yarn, &tool).unwrap();
        }
        let paths = Paths::build(&yarn, [12.; 3], 0.15, 128 << 20, None).unwrap();
        assert!(paths.sample([15., 6., 6.], &yarn, 0.15) > 0.);
        tool.pattern = "Crossing edit".into();
        tool.design.cage = vec![8, 1, 1];
        assert!(adjust(&mut yarn, &tool).is_err());
    }

    #[test]
    fn studio_periodic_field_and_solver_replay() {
        let f = Scalar::evaluate(|[x, _, _]| Ok::<_, ()>(x - 0.5)).unwrap();
        assert!(f.distance([0.5, 0.4, 0.2], 0., "").abs() < 1e-12);
        assert!((f.distance([1.75, 0.4, 0.2], 0., "") - 0.25).abs() < 1e-12);
        let field = |seed| {
            super::super::porosity::configured("Reaction-Diffusion", Some([seed, 30, 35, 125]))
                .unwrap()
                .0
        };
        assert_eq!(field(1), field(1));
        assert_ne!(field(1), field(2));
        let mut truss = layer("truss", "BCC");
        truss.blend = "Gyroid".into();
        let mut tool = layer("tune", "Nested blend");
        for (name, level) in [
            ("Nested blend", 3.),
            ("Threshold blend", 60.),
            ("R-function blend", 0.),
            ("Partition blend", 50.),
            ("Radial blend", 40.),
        ] {
            tool.pattern = name.into();
            tool.level = level;
            adjust(&mut truss, &tool).unwrap();
            assert!(truss.core(0.6, 0.4, 0.1, 0.5, 1.).is_finite());
        }
    }
}
