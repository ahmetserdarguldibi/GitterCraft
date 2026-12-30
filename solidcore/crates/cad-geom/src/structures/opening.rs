//! Body-wide morphological opening with a ball or an axis-aligned octahedron.
use super::super::{MEMORY, filled};
use super::{Output, Volume};
use std::collections::VecDeque;

const INVALID: &str = "Invalid voxel dimensions";
type Hull = VecDeque<(f64, f64, f64)>;

// The lower envelope of equal-curvature parabolas gives the squared
// distance transform of a row. Keep only their visible intervals.
fn row(
    data: &mut [f32],
    start: usize,
    stride: usize,
    n: usize,
    h: f64,
    hull: &mut Hull,
    bevel: bool,
) -> Result<(), &'static str> {
    let line = |j: usize| start + j * stride;
    if bevel {
        for reverse in [false, true] {
            let mut last = f32::INFINITY;
            for j in 0..n {
                let value = data
                    .get_mut(line(if reverse { n - 1 - j } else { j }))
                    .ok_or(INVALID)?;
                last = value.min(last + h as f32);
                *value = last;
            }
        }
        return Ok(());
    }
    hull.clear();
    for j in 0..n {
        let x = h * j as f64;
        let y = f64::from(*data.get(line(j)).ok_or(INVALID)?);
        if !y.is_finite() {
            continue;
        }
        let mut cut = f64::NEG_INFINITY;
        while let Some(&(u, v, lo)) = hull.back() {
            cut = (x + u) * 0.5 + (y - v) / (2. * (x - u));
            if cut > lo {
                break;
            }
            hull.pop_back();
        }
        if hull.is_empty() {
            cut = f64::NEG_INFINITY;
        }
        hull.push_back((x, y, cut));
    }
    for j in 0..n {
        let x = h * j as f64;
        while hull.get(1).is_some_and(|&(_, _, lo)| x >= lo) {
            hull.pop_front();
        }
        if let Some(&(u, v, _)) = hull.front() {
            *data.get_mut(line(j)).ok_or(INVALID)? = (v + (x - u) * (x - u)) as f32;
        }
    }
    Ok(())
}

impl Volume {
    fn distance_map(&self, data: &mut [f32], bevel: bool) -> Result<(), &'static str> {
        let [nx, ny, nz] = self.n;
        let [a, b, c] = self.spacing;
        let mut hull = VecDeque::new();
        if !bevel {
            hull.try_reserve_exact(nx.max(ny).max(nz))
                .map_err(|_| MEMORY)?;
        }
        for (n, stride, h) in [(nx, 1, a), (ny, nx, b), (nz, nx * ny, c)] {
            for offset in (0..data.len()).step_by(n * stride) {
                for i in 0..stride {
                    row(data, offset + i, stride, n, h, &mut hull, bevel)?;
                }
            }
        }
        if !bevel {
            for v in data {
                *v = v.sqrt();
            }
        }
        Ok(())
    }

    /// Open every exterior corner. A bevel uses the grid-axis L1 metric.
    /// Thin branches unable to contain the structuring element may disappear.
    pub fn opening(
        &self,
        r: f64,
        bevel: bool,
        step: f64,
        available: Option<u64>,
    ) -> Result<(Self, Output), &'static str> {
        let h = self.spacing.into_iter().fold(0., f64::max);
        if !r.is_finite() || r < 2. * h || self.data.is_empty() {
            return Err("Use a size of at least two grid intervals");
        }
        let n = self.data.len();
        let budget = available.unwrap_or(512 << 20);
        if n as u64 > budget / 32 {
            return Err(MEMORY);
        }
        let mut d = filled(n, f32::INFINITY)?;
        for (v, &s) in d.iter_mut().zip(&self.data) {
            if s <= 0. {
                *v = 0.;
            }
        }
        self.distance_map(&mut d, bevel)?;
        let mut any = false;
        for v in &mut d {
            if f64::from(*v) + h * 1e-5 >= r {
                *v = 0.;
                any = true;
            } else {
                *v = f32::INFINITY;
            }
        }
        if !any {
            return Err("No material can accommodate the selected corner size");
        }
        self.distance_map(&mut d, bevel)?;
        for (v, &s) in d.iter_mut().zip(&self.data) {
            *v = s.min(r as f32 - *v);
        }
        let changed = Volume {
            data: d.into(),
            patches: std::sync::OnceLock::default(),
            n: self.n,
            bounds: self.bounds,
            origin: self.origin,
            spacing: self.spacing,
            exact: None,
        };
        changed.structure(&[], step, Some(budget.saturating_sub(n as u64 * 4)))
    }
}
