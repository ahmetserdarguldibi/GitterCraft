//! Physical shells and independent, percentile-calibrated material regions.
use super::{FieldEvaluator, Layer, MEMORY, Point, patterns, porosity};
use crate::det;
use std::f64::consts::{PI, TAU};

pub(super) const TOOLS: &[&str] = &[
    "Gradient axis",
    "Helical gradient",
    "Material region",
    "Implicit surface",
    "Parametric surface",
    "Volume match",
    "Zero surface",
    "RBF field",
    "Angular field",
];
#[derive(Clone, Debug, Default)]
pub(super) struct Settings {
    pub ramps: Vec<Ramp>,
    pub regions: Vec<Region>,
    pub volume: bool,
    pub open: bool,
    pub radial: Option<[f64; 2]>,
    shell: Option<Shell>,
}
impl Settings {
    pub fn simple(&self) -> bool {
        self.ramps.is_empty()
            && self.regions.is_empty()
            && self.shell.is_none()
            && !self.volume
            && self.radial.is_none()
    }
}
#[derive(Clone, Copy, Debug)]
pub(super) struct Ramp {
    axis: usize,
    angle: f64,
    pub density: [f64; 2],
    pub middle: Option<f64>,
}
impl Ramp {
    pub fn coordinate(self, q: Point, span: Point) -> f64 {
        let [x, y, z] = q;
        let [w, d, h] = span;
        if self.angle > 0. {
            let phase = z / h * self.angle;
            let delta = det::atan2(y - d * 0.5, x - w * 0.5) - phase + PI;
            let (s, c) = det::sin_cos(delta);
            (phase + det::atan2(s, c)) / self.angle
        } else {
            match self.axis {
                0 => x / w,
                1 => y / d,
                _ => z / h,
            }
        }
    }
}
#[derive(Clone, Debug)]
pub(super) struct Region {
    pub name: String,
    pub pitch: f64,
    pub density: f64,
    start: f64,
    end: f64,
    mode: u16,
    ratio: f64,
    offset: Point,
}
impl Region {
    pub fn raw(
        &self,
        field: Option<FieldEvaluator<f32>>,
        pore: Option<&porosity::Field>,
        point: Point,
        pitch: f64,
        phase: &str,
    ) -> f64 {
        let [a, b, c] = super::combine(point, self.offset, |x, d| (x * pitch + d) / self.pitch);
        if let Some(f) = field {
            let [x, y, z] = [a, b, c].map(|v| (v * TAU) as f32);
            let r = f64::from(f(x, y, z));
            if phase.is_empty() { r.abs() } else { r }
        } else if let Some(p) = pore {
            p.distance(a, b, c)
        } else {
            super::lattice(&self.name, a, b, c)
        }
    }
    pub fn mix(&self, a: f64, b: f64, t: f64) -> f64 {
        let f = ((t - self.start) / (self.end - self.start)).clamp(0., 1.);
        let w = match self.mode {
            1 => f * f * (3. - 2. * f),
            2 => 0.5 - 0.5 * det::cos(PI * f),
            3 => {
                if f < 0.5 {
                    0.
                } else {
                    1.
                }
            }
            4 => self.ratio,
            5 => return a.max(b),
            6 => return a.min(b),
            7 => return a.min(-b),
            8 => f * f * f * (10. + f * (-15. + 6. * f)),
            _ => f,
        };
        a + (b - a) * w
    }
}
#[derive(Clone, Copy, Debug)]
struct Shell {
    kind: u16,
    repeat: [u16; 3],
    samples: usize,
    min: f64,
    max: f64,
    scale: f64,
}
pub(super) fn adjust(l: &mut Layer, m: &Layer) -> Result<(), &'static str> {
    if !matches!(l.family.as_str(), "tpms" | "truss") {
        return Err("Select a TPMS or truss generator");
    }
    let studio = &mut l.design.studio;
    if m.pattern == "Angular field" && l.family == "tpms" {
        studio.field = Some(
            m.design
                .studio
                .field
                .clone()
                .ok_or("Missing periodic equation")?,
        );
        return Ok(());
    }
    let settings = &mut studio.advanced;
    let data = m.design.cage.as_slice();
    let tool = m.pattern.as_str();
    if matches!(tool, "Implicit surface" | "Parametric surface") {
        let &[kind, x, y, z, count] = data else {
            return Err("Specify surface 0–2, three repeat counts and samples");
        };
        let sampled = tool == "Parametric surface";
        let (min, max) = if m.offset_u == 0. && m.offset_v == 0. {
            (-1.5, 1.5)
        } else {
            (m.offset_u, m.offset_v)
        };
        if l.family != "tpms"
            || kind > 2
            || !(0.000001..=1e6).contains(&m.pitch)
            || [x, y, z].iter().any(|&n| !(1..=128).contains(&n))
            || !(8..=512).contains(&count)
            || !(min >= -32. && max <= 32. && min < max)
            || studio.density != 0.
            || studio.field.is_some()
        {
            return Err(
                "Choose a thickness-controlled TPMS, positive scale, repeats 1–128, samples 8–512 and increasing limits within ±32",
            );
        }
        settings.shell = Some(Shell {
            kind,
            repeat: [x, y, z],
            samples: if sampled { usize::from(count) } else { 0 },
            min,
            max,
            scale: m.pitch,
        });
        return Ok(());
    }
    if matches!(tool, "Zero surface" | "RBF field")
        && l.family == "tpms"
        && settings.shell.is_none()
        && settings.regions.is_empty()
        && settings.ramps.is_empty()
        && l.blend.is_empty()
    {
        if tool == "RBF field" {
            if !(1e-6..=1e6).contains(&m.pitch) || !m.level.is_finite() {
                return Err("Invalid Gaussian width or level");
            }
            settings.radial = Some([m.pitch, m.level]);
        }
        settings.open = tool == "Zero surface";
        return Ok(());
    }
    if studio.density <= 0. || settings.shell.is_some() {
        return Err("Set a base material percentage before applying this modifier");
    }
    match tool {
        "Volume match" => settings.volume = true,
        "Gradient axis" | "Helical gradient" => {
            let &[axis, a, b, ref extra @ ..] = data else {
                return Err("Specify axis 0–2, start and end in hundredths of a percent");
            };
            let middle = match extra {
                [] => None,
                [v] if (1..10000).contains(v) => Some(f64::from(*v) / 100.),
                _ => return Err("Choose a middle density between zero and 100 percent"),
            };
            let angle = if tool == "Helical gradient" {
                m.angle
            } else {
                0.
            };
            if axis > 2
                || !(1..10000).contains(&a)
                || !(1..10000).contains(&b)
                || (tool == "Helical gradient" && (axis != 2 || !(0.001..=1000.).contains(&angle)))
            {
                return Err("Use a valid gradient direction, densities and positive Z helix angle");
            }
            settings.ramps.retain(|r| r.axis != usize::from(axis));
            settings.ramps.push(Ramp {
                axis: usize::from(axis),
                angle,
                middle,
                density: [a, b].map(|v| f64::from(v) / 100.),
            });
        }
        "Material region" => {
            let (mode, ratio) = match data {
                [] => (0, 0.),
                [4, w] if *w <= 10000 => (4, f64::from(*w) / 10000.),
                [i] if *i <= 8 && *i != 4 => (*i, 0.),
                _ => return Err("Invalid material transition"),
            };
            if settings.regions.len() >= 15
                || !(m.level > 0.
                    && m.level < 100.
                    && m.pitch >= 0.001
                    && m.pitch <= 1e6
                    && m.start >= 0.
                    && m.start < m.end
                    && m.end <= 100.)
                || m.blend == "Beam graph"
                || !["tpms", "truss", "porous"]
                    .iter()
                    .any(|f| patterns(f).contains(&m.blend.as_str()))
            {
                return Err("Select a material, pitch, percent and valid transition interval");
            }
            settings.regions.push(Region {
                name: m.blend.clone(),
                pitch: m.pitch,
                density: m.level,
                start: m.start / 100.,
                end: m.end / 100.,
                mode,
                ratio,
                offset: [m.offset_u, m.offset_v, m.gap],
            });
        }
        _ => return Err("Unknown material modifier"),
    }
    Ok(())
}

pub(super) struct Surface {
    config: Shell,
    span: Point,
    points: Vec<Point>,
}
impl Surface {
    pub fn build(l: &Layer, span: Point, budget: &mut usize) -> Result<Option<Self>, &'static str> {
        let Some(config) = l.design.studio.advanced.shell else {
            return Ok(None);
        };
        let mut surface = Self {
            config,
            span,
            points: vec![],
        };
        let n = config.samples;
        if n > 0 {
            let count = config
                .repeat
                .into_iter()
                .try_fold(n * n, |v, k| v.checked_mul(usize::from(k)))
                .ok_or(MEMORY)?;
            let bytes = count.checked_mul(size_of::<Point>()).ok_or(MEMORY)?;
            if count > 2_000_000 || bytes > *budget / 4 {
                return Err(MEMORY);
            }
            *budget -= bytes;
            surface
                .points
                .try_reserve_exact(count)
                .map_err(|_| MEMORY)?;
            let param = |i| config.min + (config.max - config.min) * i as f64 / (n - 1) as f64;
            let [nx, ny, nz] = config.repeat;
            let cell = super::combine(span, config.repeat, |d, k| d / f64::from(k));
            for i in 0..n {
                for j in 0..n {
                    let (u, v) = (param(i), param(j));
                    let (s, c) = det::sin_cos(u);
                    let point = match config.kind {
                        0 => [
                            u - u * u * u / 3. + u * v * v,
                            v - v * v * v / 3. + v * u * u,
                            u * u - v * v,
                        ],
                        1 => [det::cosh(v) * c, det::cosh(v) * s, v],
                        _ => [v * c, v * s, u],
                    }
                    .map(|v| v * config.scale);
                    for x in 0..nx {
                        for y in 0..ny {
                            for z in 0..nz {
                                let offset = super::combine(cell, [x, y, z], |d, k| {
                                    d * (0.5 + f64::from(k))
                                });
                                surface
                                    .points
                                    .push(super::combine(point, offset, |p, d| p + d));
                            }
                        }
                    }
                }
            }
            partition(&mut surface.points, 0);
        }
        Ok(Some(surface))
    }
    pub fn distance(&self, q: Point) -> f64 {
        if !self.points.is_empty() {
            return nearest(&self.points, q, 0, f64::INFINITY).sqrt();
        }
        let config = self.config;
        let cell = super::combine(self.span, config.repeat, |d, k| d / f64::from(k));
        let local = |x: f64, d: f64, n: u16| {
            ((if n == 1 { x } else { x.rem_euclid(d) }) - 0.5 * d) / config.scale
        };
        let [x, y, z] = q;
        let [a, b, c] = cell;
        let [nx, ny, nz] = config.repeat;
        let p = [local(x, a, nx), local(y, b, ny), local(z, c, nz)];
        let f = |[x, y, z]: Point| match config.kind {
            0 => enneper(x, y, z),
            1 => (x * x + y * y).sqrt() - det::cosh(z.clamp(-80., 80.)),
            _ => x * det::sin(z) - y * det::cos(z),
        };
        let h = 1e-5;
        let grad = p
            .iter()
            .enumerate()
            .map(|(i, _)| {
                let mut a = p;
                let mut b = p;
                if let (Some(plus), Some(minus)) = (a.get_mut(i), b.get_mut(i)) {
                    *plus += h;
                    *minus -= h;
                }
                let d = (f(a) - f(b)) / (2. * h);
                d * d
            })
            .sum::<f64>()
            .sqrt();
        config.scale * f(p).abs() / grad.max(1e-9)
    }
}
fn component([x, y, z]: Point, axis: usize) -> f64 {
    match axis % 3 {
        0 => x,
        1 => y,
        _ => z,
    }
}
fn partition(p: &mut [Point], axis: usize) {
    if p.len() < 2 {
        return;
    }
    let (left, _, right) = p.select_nth_unstable_by(p.len() / 2, |&a, &b| {
        component(a, axis).total_cmp(&component(b, axis))
    });
    partition(left, axis + 1);
    partition(right, axis + 1);
}
fn nearest(p: &[Point], q: Point, axis: usize, best: f64) -> f64 {
    let (left, tail) = p.split_at(p.len() / 2);
    let Some((&mid, right)) = tail.split_first() else {
        return best;
    };
    let delta = super::combine(q, mid, |a, b| a - b);
    let bound = best.min(delta.iter().map(|d| d * d).sum());
    let d = component(delta, axis);
    let (near, far) = if d < 0. { (left, right) } else { (right, left) };
    let v = nearest(near, q, axis + 1, bound);
    if d * d < v {
        nearest(far, q, axis + 1, v)
    } else {
        v
    }
}
fn enneper(x: f64, y: f64, z: f64) -> f64 {
    let (a, b, c) = (x * x, y * y, z * z);
    let d = a - b;
    729. * d * d * d + 1215. * (a * a + b * b) * z * c + 4374. * (a * a - b * b) * c
        - 729. * (a * a + b * b) * z
        + 6318. * a * b * z * c
        + 1458. * a * b * z
        + 432. * d * c * c * c
        + 3888. * (a + b) * z * c * c
        + 6480. * d * c * c
        - 3888. * (a + b) * z * c
        - 64. * z * c * c * c * c
        + 1152. * z * c * c * c
        - 5184. * z * c * c
}
