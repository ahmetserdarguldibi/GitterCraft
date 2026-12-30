//! Interpolating Weave density functions and inverse cumulative distributions.
const SAMPLES: usize = 2048;
const INVALID: &str = "Check density axis, interpolation, endpoints and relative weights";

#[derive(Clone, Debug)]
pub(super) struct Curve {
    // Piecewise coefficients in normalized interval coordinates.
    pieces: Vec<[f64; 6]>,
    cumulative: Vec<f64>,
}

fn endpoint([a, b]: [f64; 2], [c, d]: [f64; 2]) -> f64 {
    let slope = ((2. * a + c) * b - a * d) / (a + c);
    if slope.signum() != b.signum() {
        0.
    } else if b.signum() != d.signum() && slope.abs() > 3. * b.abs() {
        3. * b
    } else {
        slope
    }
}

fn pchip([a, b]: [f64; 2], [c, d]: [f64; 2]) -> f64 {
    if b * d <= 0. {
        0.
    } else {
        3. * (a + c) / ((a + 2. * c) / b + (2. * a + c) / d)
    }
}

// Natural or not-a-knot end conditions. A periodic spline identifies
// the first and last moments. At most 101 knots are admitted.
fn moments(intervals: &[[f64; 2]], periodic: bool, bspline: bool) -> Option<Vec<f64>> {
    let n = intervals.len();
    let size = if periodic { n } else { n + 1 };
    let mut matrix = vec![vec![0.; size + 1]; size];
    for (i, row) in matrix.iter_mut().enumerate() {
        if !periodic && (i == 0 || i == n) {
            if !bspline {
                *row.get_mut(i)? = 1.;
            } else if n == 2 {
                *row.get_mut(i)? = 1.;
                *row.get_mut(1)? = -1.;
            } else {
                let start = if i == 0 { 0 } else { n - 2 };
                let [a, _] = *intervals.get(start)?;
                let [b, _] = *intervals.get(start + 1)?;
                row.get_mut(start..start + 3)?
                    .copy_from_slice(&[b, -a - b, a]);
            }
            continue;
        }
        let prev = (i + n - 1) % n;
        let [a, b] = *intervals.get(prev)?;
        let [c, d] = *intervals.get(i)?;
        *row.get_mut(prev)? += a;
        *row.get_mut(i)? += 2. * (a + c);
        *row.get_mut((i + 1) % size)? += c;
        *row.get_mut(size)? = 6. * (d - b);
    }
    for i in 0..size {
        let pivot = matrix.get_mut(i)?;
        let scale = *pivot.get(i)?;
        if scale.abs() < 1e-14 {
            return None;
        }
        for v in &mut *pivot {
            *v /= scale;
        }
        let pivot = pivot.clone();
        for (j, row) in matrix.iter_mut().enumerate() {
            if i == j {
                continue;
            }
            let scale = *row.get(i)?;
            if scale != 0. {
                for (v, a) in row.iter_mut().zip(&pivot) {
                    *v -= scale * a;
                }
            }
        }
    }
    let mut result = matrix
        .iter()
        .map(|row| row.last().copied())
        .collect::<Option<Vec<_>>>()?;
    if periodic {
        result.push(*result.first()?);
    }
    Some(result)
}

impl Curve {
    pub(super) fn new(controls: &[u16]) -> Result<(u16, Self), &'static str> {
        let &[axis, method, ref rows @ ..] = controls else {
            return Err(INVALID);
        };
        let (pairs, remainder) = rows.as_chunks::<2>();
        let (Some(&[0, start]), Some(&[10000, end])) = (pairs.first(), pairs.last()) else {
            return Err(INVALID);
        };
        let periodic = matches!(axis, 4 | 6);
        if axis > 6
            || method > 3
            || !remainder.is_empty()
            || !(2..=101).contains(&pairs.len())
            || periodic && start != end
            || pairs.iter().any(|[_, y]| !(10..=1000).contains(y))
        {
            return Err(INVALID);
        }
        let knots = pairs
            .iter()
            .map(|&[x, y]| [f64::from(x) * 0.0001, f64::from(y) * 0.01])
            .collect::<Vec<_>>();
        let mut curve = Self::interpolate(&knots, method, periodic)?;
        let mut total = 0.;
        curve.cumulative.push(0.);
        for i in 0..SAMPLES {
            total += curve.at((i as f64 + 0.5) / SAMPLES as f64);
            curve.cumulative.push(total);
        }
        Ok((axis, curve))
    }

    pub(super) fn interpolate(
        knots: &[[f64; 2]],
        method: u16,
        periodic: bool,
    ) -> Result<Self, &'static str> {
        if !(2..=101).contains(&knots.len()) || method > 3 {
            return Err(INVALID);
        }
        let mut spans = Vec::new();
        for pair in knots.windows(2) {
            let &[[x, y], [a, b]] = pair else {
                return Err(INVALID);
            };
            if a - x < 0.01 - 1e-12 {
                return Err(INVALID);
            }
            spans.push([a - x, (b - y) / (a - x)]);
        }
        let n = spans.len();
        let moment = if method >= 2 && n > 1 {
            moments(&spans, periodic, method == 3).ok_or(INVALID)?
        } else {
            vec![]
        };
        let interval = |i: usize| spans.get(i).copied().ok_or(INVALID);
        let slope = |i: usize| -> Result<f64, &'static str> {
            Ok(if !periodic && i == 0 {
                endpoint(interval(0)?, interval(1)?)
            } else if !periodic && i == n {
                endpoint(interval(n - 1)?, interval(n - 2)?)
            } else {
                pchip(interval((i + n - 1) % n)?, interval(i % n)?)
            })
        };
        let mut pieces = Vec::new();
        for (i, (&[x, y], &[h, s])) in knots.iter().zip(&spans).enumerate() {
            let (a, b) = if method == 0 || n == 1 {
                (0., 0.)
            } else if method == 1 {
                let m = slope(i)?;
                let k = slope(i + 1)?;
                ((3. * s - 2. * m - k) * h, (m + k - 2. * s) * h)
            } else {
                let m = moment.get(i).ok_or(INVALID)?;
                let k = moment.get(i + 1).ok_or(INVALID)?;
                (m * h * h / 2., (k - m) * h * h / 6.)
            };
            pieces.push([x, h, y, s * h - a - b, a, b]);
        }
        Ok(Self {
            pieces,
            cumulative: Vec::new(),
        })
    }

    pub(super) fn at(&self, t: f64) -> f64 {
        self.value(t).clamp(0.1, 10.)
    }

    pub(super) fn value(&self, t: f64) -> f64 {
        self.tangent(t)[0]
    }

    pub(super) fn tangent(&self, t: f64) -> [f64; 2] {
        let i = self.pieces.partition_point(|a| a[0] <= t).saturating_sub(1);
        let Some(&[x, h, y, m, a, b]) = self.pieces.get(i) else {
            return [1., 0.];
        };
        let u = ((t - x) / h).clamp(0., 1.);
        [
            y + u * (m + u * (a + u * b)),
            (m + u * (2. * a + 3. * u * b)) / h,
        ]
    }

    pub(super) fn map(&self, t: f64) -> f64 {
        if !(0.0..1.).contains(&t) {
            return t;
        }
        let target = t * self.cumulative.last().copied().unwrap_or(1.);
        let i = self
            .cumulative
            .partition_point(|&a| a < target)
            .saturating_sub(1);
        let (Some(a), Some(b)) = (self.cumulative.get(i), self.cumulative.get(i + 1)) else {
            return t;
        };
        (i as f64 + (target - a) / (b - a)) / SAMPLES as f64
    }
}
