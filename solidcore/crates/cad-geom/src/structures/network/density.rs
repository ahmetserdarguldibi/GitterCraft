//! Fixed-count meridian redistribution, adapted from the owner's
//! Gitterburg `weave_density` and `weave_surfaces` routines.
use super::{Design, TAU, Vec3};
use crate::vec_geom::Vec3Geom;

const N: usize = 1024;

pub(super) fn valid(&[lo, hi, a, b, center, width]: &[u16; 6]) -> bool {
    lo < hi
        && hi <= 100
        && (10..=1000).contains(&a)
        && (10..=1000).contains(&b)
        && center <= 360
        && (1..=360).contains(&width)
}

pub(super) fn weight(bands: &[[u16; 6]], angle: f64, height: f64) -> f64 {
    let mut mass = 1.;
    for band in bands {
        let [lo, hi, a, b, center, width] = band.map(f64::from);
        if (lo..hi).contains(&height) {
            let distance = ((angle - center + 180.).rem_euclid(360.) - 180.).abs();
            let coverage = if width == 360. {
                1.
            } else {
                (4. - 8. * distance / width).clamp(0., 1.)
            };
            let ramp = (a + (b - a) * (height - lo) / (hi - lo)) * 0.01;
            mass *= 1. + coverage * (ramp - 1.);
        }
    }
    mass.clamp(0.05, 20.)
}

// Evaluate tangent gradients before averaging directions. Averaging tangents
// first would cancel the normal components of opposite meridians.
fn metric(d: &Design, surface: &impl Fn(f64, f64) -> Vec3) -> Vec<f64> {
    if d.density_mode == 0 {
        return vec![1.; N];
    }
    let count = if matches!(d.profile.as_str(), "Sphere" | "Cylinder" | "Box") {
        8
    } else {
        usize::from(d.divisions[0])
    };
    let mut arcs = vec![0.; N];
    let mut turns = vec![0.; N];
    for i in 0..count {
        let s = i as f64 / count as f64;
        let mut p = surface(s, 0.);
        let mut tangent = Vec::with_capacity(N);
        for (k, arc) in arcs.iter_mut().enumerate() {
            let q = surface(s, (k + 1) as f64 / N as f64);
            let length = (q - p).len().max(1e-12);
            *arc += length / count as f64;
            tangent.push((q - p) * (1. / length));
            p = q;
        }
        if d.density_mode == 2 {
            for (i, turn) in turns.iter_mut().enumerate() {
                let a = i.saturating_sub(1);
                let b = (i + 1).min(N - 1);
                if let (Some(first), Some(last)) = (tangent.get(a), tangent.get(b)) {
                    *turn += (*last - *first).len() / ((b - a) * count) as f64;
                }
            }
        }
    }
    let radius = arcs.iter().sum::<f64>() / TAU;
    for (arc, turn) in arcs.iter_mut().zip(turns) {
        *arc += turn * radius;
    }
    arcs
}

pub(super) struct Rows {
    rows: Vec<Vec<f64>>,
    divisions: u16,
}

impl Rows {
    pub(super) fn new(d: &Design, height: f64, surface: impl Fn(f64, f64) -> Vec3) -> Self {
        let [u, v] = d.divisions;
        let mut rows = Vec::new();
        if d.density_mode != 0 || !d.density_bands.is_empty() || d.layout.axial() {
            let metric = metric(d, &surface);
            let z = (0..=N)
                .map(|i| surface(0., i as f64 / N as f64).z)
                .collect::<Vec<_>>();
            let sectors = d.density_bands.iter().any(|b| matches!(b,[..,w] if *w<360));
            let columns = if !sectors {
                1
            } else if d.wrap.is_some_and(|w| w < 1.) {
                u + 1
            } else {
                u
            };
            for i in 0..columns {
                let angle =
                    360. * d.layout.map(4, f64::from(i) / f64::from(u)) * d.wrap.unwrap_or(1.);
                let mut cumulative = Vec::with_capacity(N + 1);
                let mut total = 0.;
                cumulative.push(total);
                for (pair, arc) in z.windows(2).zip(&metric) {
                    if let &[a, b] = pair {
                        let h = 0.5 * (a + b) / height;
                        let t = (cumulative.len() as f64 - 0.5) / N as f64;
                        total +=
                            arc * weight(&d.density_bands, angle, 100. * h) * d.layout.mass(h, t);
                        cumulative.push(total);
                    }
                }
                let mut values = vec![0.];
                for j in 1..v {
                    let target = total * f64::from(j) / f64::from(v);
                    let k = cumulative.partition_point(|a| *a < target);
                    if let (Some(lo), Some(hi)) =
                        (cumulative.get(k.saturating_sub(1)), cumulative.get(k))
                    {
                        values.push((k as f64 - 1. + (target - lo) / (hi - lo)) / N as f64);
                    }
                }
                values.push(1.);
                rows.push(values);
            }
        }
        Self { rows, divisions: v }
    }

    pub(super) fn at(&self, i: u16, j: u16) -> f64 {
        self.rows
            .get(usize::from(i) % self.rows.len().max(1))
            .and_then(|row| row.get(usize::from(j)))
            .copied()
            .unwrap_or_else(|| f64::from(j) / f64::from(self.divisions))
    }

    pub(super) fn patch(&self, i: u16, j: u16, s: f64, t: f64) -> f64 {
        let edge = |col| (1. - t) * self.at(col, j) + t * self.at(col, j + 1);
        (1. - s) * edge(i) + s * edge(i + 1)
    }
}
