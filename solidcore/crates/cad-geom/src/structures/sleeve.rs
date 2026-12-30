//! Fit a sleeve to a scalar stock and keep openings aligned to yarn stations.
use super::{Point, network::Design, voxel::Volume};
use crate::det;
use std::f64::consts::TAU;

const RAYS: usize = 128;
const BANDS: usize = 64;

pub(super) struct Envelope(Vec<f64>);

impl Envelope {
    // Follow each ray from the outside, so a hollow stock gives its outer
    // contour. A section without a crossing is not a valid radial sleeve.
    pub(super) fn scan(stock: &Volume, [x, y, z]: Point) -> Result<Self, &'static str> {
        let low = stock.bounds.min;
        let [sx, sy, sz] = stock.spacing;
        let radius = (x * x + y * y).sqrt() * 0.5;
        let count = (radius * 2. / sx.min(sy)).ceil();
        if !(1.0..=2048.).contains(&count) || z < 2. * sz {
            return Err(
                "Use a stock at least two cells high and at most 2048 cells across its diagonal",
            );
        }
        let mut values = Vec::new();
        values
            .try_reserve_exact(RAYS * (BANDS + 1))
            .map_err(|_| super::MEMORY)?;
        for j in 0..=BANDS {
            let h = low.z + (z * j as f64 / BANDS as f64).clamp(sz * 0.5, z - sz * 0.5);
            for i in 0..RAYS {
                let (sn, cs) = det::sin_cos(TAU * i as f64 / RAYS as f64);
                let inside = |r: f64| {
                    stock.sample([low.x + 0.5 * x + r * cs, low.y + 0.5 * y + r * sn, h]) > 0.
                };
                let step = radius / count;
                let Some(k) = (1..=count as usize)
                    .rev()
                    .find(|k| inside(*k as f64 * step))
                else {
                    return Err("Incomplete radial section. Use a continuous stock along Z");
                };
                let mut a = k as f64 * step;
                let mut b = a + step;
                for _ in 0..12 {
                    let m = 0.5 * (a + b);
                    if inside(m) {
                        a = m;
                    } else {
                        b = m;
                    }
                }
                values.push((a + b) * 0.5);
            }
        }
        Ok(Self(values))
    }

    pub(super) fn radius(&self, turns: f64, t: f64) -> f64 {
        let u = (turns.rem_euclid(1.) * RAYS as f64).min(RAYS as f64);
        let v = t.clamp(0., 1.) * BANDS as f64;
        let i = u as usize % RAYS;
        let row = |j: usize| {
            let get = |k| self.0.get(j * RAYS + k).copied().unwrap_or_default();
            get(i) * (1. - u.fract()) + get((i + 1) % RAYS) * u.fract()
        };
        row(v as usize) * (1. - v.fract()) + row((v as usize + 1).min(BANDS)) * v.fract()
    }
}

/// A rectangular or oval opening, aligned to the nearest yarn cells.
#[derive(Clone, Debug)]
pub struct Opening {
    pub(super) oval: bool,
    pub(super) percentages: [u16; 4],
}

pub(super) struct Mask {
    columns: u16,
    open: bool,
    removed: Vec<bool>,
}
impl Mask {
    pub(super) fn new(d: &Design) -> Result<Self, &'static str> {
        let [u, v] = d.divisions;
        let open = d.wrap.is_some_and(|w| w < 1.);
        let mut removed = vec![false; usize::from(u) * usize::from(v)];
        for cut in &d.openings {
            let [cx, cy, w, h] = cut.percentages.map(f64::from);
            let score = |i: u16, j: u16| {
                if d.straps.is_some() && (i == 0 || i + 1 == u) {
                    return f64::INFINITY;
                }
                let dx = ((f64::from(i) + 0.5) * 100. / f64::from(u) - cx).abs();
                let a = 2. * if open { dx } else { dx.min(100. - dx) } / w;
                let b = 2. * ((f64::from(j) + 0.5) * 100. / f64::from(v) - cy).abs() / h;
                if cut.oval { a * a + b * b } else { a.max(b) }
            };
            let mut nearest = f64::INFINITY;
            for j in 0..v {
                for i in 0..u {
                    nearest = nearest.min(score(i, j));
                }
            }
            for j in 0..v {
                for i in 0..u {
                    if score(i, j) <= nearest.max(1.)
                        && let Some(cell) =
                            removed.get_mut(usize::from(j) * usize::from(u) + usize::from(i))
                    {
                        *cell = true;
                    }
                }
            }
        }
        if removed.iter().all(|x| *x) {
            return Err("The openings remove the whole sleeve");
        }
        Ok(Self {
            columns: u,
            open,
            removed,
        })
    }

    pub(super) fn cut(&self, i: i32, j: i32) -> bool {
        let u = i32::from(self.columns);
        if j < 0 || (self.open && !(0..u).contains(&i)) {
            return false;
        }
        self.removed
            .get((j * u + i.rem_euclid(u)) as usize)
            .copied()
            .unwrap_or(false)
    }
}
