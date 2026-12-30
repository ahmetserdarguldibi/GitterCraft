//! Cubic B-splines through given points.

use crate::V3;

/// Positions of the points along the curve from 0 to 1, by chord length.
pub fn parameters(points: &[V3]) -> Vec<f64> {
    let mut at = vec![0.0];
    for pair in points.windows(2) {
        let d: f64 = (0..3).map(|i| (pair[1][i] - pair[0][i]).powi(2)).sum();
        at.push(at[at.len() - 1] + d.sqrt());
    }
    let length = at[at.len() - 1];
    at.iter().map(|t| t / length).collect()
}

/// Everything about a spline but its control points.
#[derive(Clone, Debug)]
pub struct Basis {
    pub degree: usize,
    /// Full knot vector with repeated ends.
    pub knots: Vec<f64>,
    /// Inverse of the interpolation matrix.
    inverse: Vec<Vec<f64>>,
}

impl Basis {
    pub fn new(at: &[f64]) -> Self {
        let n = at.len();
        let degree = 3.min(n - 1);
        let mut knots = vec![0.0; degree + 1];
        // Averaging keeps the system solvable for any spacing.
        for j in 1..n - degree {
            knots.push(at[j..j + degree].iter().sum::<f64>() / degree as f64);
        }
        knots.extend(vec![1.0; degree + 1]);
        let matrix = at.iter().map(|&t| row(degree, &knots, n, t)).collect();
        Self { degree, inverse: invert(matrix), knots }
    }

    pub fn control_points(&self, points: &[V3]) -> Vec<V3> {
        self.inverse.iter().map(|row| std::array::from_fn(|i| row.iter().zip(points).map(|(k, p)| k * p[i]).sum())).collect()
    }

    /// Distinct knots and how often each occurs.
    pub fn knot_groups(&self) -> (Vec<f64>, Vec<usize>) {
        let (mut values, mut counts) = (Vec::<f64>::new(), Vec::new());
        for &k in &self.knots {
            if values.last() == Some(&k) {
                *counts.last_mut().unwrap_or(&mut 0) += 1;
            } else {
                values.push(k);
                counts.push(1);
            }
        }
        (values, counts)
    }

    #[cfg(test)]
    pub fn evaluate(&self, control: &[V3], t: f64) -> V3 {
        let row = row(self.degree, &self.knots, control.len(), t);
        std::array::from_fn(|i| row.iter().zip(control).map(|(k, p)| k * p[i]).sum())
    }
}

/// Values of all `n` basis functions at `t`.
fn row(degree: usize, knots: &[f64], n: usize, t: f64) -> Vec<f64> {
    let span = (degree..n).rev().find(|&i| t >= knots[i]).unwrap_or(degree);
    let mut values = vec![0.0; n];
    values[span] = 1.0;
    for d in 1..=degree {
        for i in span - d..=span {
            let ratio = |low: usize, high: usize, x: f64| {
                let width = knots[high] - knots[low];
                if width > 0.0 { x / width } else { 0.0 }
            };
            let left = ratio(i, i + d, t - knots[i]) * values[i];
            let right = if i < span { ratio(i + 1, i + d + 1, knots[i + d + 1] - t) * values[i + 1] } else { 0.0 };
            values[i] = left + right;
        }
    }
    values
}

/// Gauss-Jordan elimination with row exchange.
fn invert(mut a: Vec<Vec<f64>>) -> Vec<Vec<f64>> {
    let n = a.len();
    for (i, row) in a.iter_mut().enumerate() {
        row.extend((0..n).map(|j| if i == j { 1.0 } else { 0.0 }));
    }
    for c in 0..n {
        let best = (c..n).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs())).unwrap_or(c);
        a.swap(c, best);
        let lead = a[c][c];
        for v in &mut a[c] {
            *v /= lead;
        }
        let pivot = a[c].clone();
        for (r, row) in a.iter_mut().enumerate() {
            let k = row[c];
            if r != c && k != 0.0 {
                for (v, p) in row.iter_mut().zip(&pivot) {
                    *v -= k * p;
                }
            }
        }
    }
    a.into_iter().map(|row| row[n..].to_vec()).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn follows_a_helix_closely() {
        let helix = |t: f64| [20.0 * t.cos(), 20.0 * t.sin(), 3.0 * t];
        let points: Vec<V3> = (0..=64).map(|i| helix(f64::from(i) * 0.19635)).collect();
        let basis = Basis::new(&parameters(&points));
        let control = basis.control_points(&points);
        for i in 0..500 {
            let t = f64::from(i) / 499.0;
            let p = basis.evaluate(&control, t);
            let q = helix(t * 64.0 * 0.19635);
            let off: f64 = (0..3).map(|i| (p[i] - q[i]).powi(2)).sum::<f64>().sqrt();
            assert!(off < 1e-3, "{off}");
        }
    }

    /// Turns the splines of a gear back into points between the given ones and
    /// compares them with a much finer outline.
    #[test]
    fn flank_splines_follow_the_involute() {
        use gear_geometry::GearGeometry;
        for (module, teeth) in [(1.0, 12), (2.0, 24), (5.0, 80)] {
            let gear = GearGeometry { module, teeth, pressure_angle: 20_f64.to_radians(), profile_shift: 0.0, helix: 0.0 };
            let fine = gear.outline_curves(4000, 0.05 * module);
            for (curve, exact) in gear.outline_curves(12, 0.05 * module).iter().zip(&fine).take(5) {
                let points: Vec<_> = curve.iter().map(|p| [p.x, p.y, 0.0]).collect();
                let basis = Basis::new(&parameters(&points));
                let control = basis.control_points(&points);
                for i in 0..=200 {
                    let p = basis.evaluate(&control, f64::from(i) / 200.0);
                    let off = exact
                        .windows(2)
                        .map(|w| {
                            let (dx, dy) = (w[1].x - w[0].x, w[1].y - w[0].y);
                            let (x, y) = (p[0] - w[0].x, p[1] - w[0].y);
                            let t = ((x * dx + y * dy) / (dx * dx + dy * dy)).clamp(0.0, 1.0);
                            (x - t * dx).hypot(y - t * dy)
                        })
                        .fold(f64::INFINITY, f64::min);
                    assert!(off < 1e-3 * module, "m {module} z {teeth}: {off}");
                }
            }
        }
    }
}
