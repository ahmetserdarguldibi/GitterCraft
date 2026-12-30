//! Integrate a linear positive half-space in the same six tetrahedra as
//! `contour()`. Vary only the amplitudes, never the sign at a sampled site.
use super::{Grid, filled, voxel};

fn fraction(mut v: [f64; 4]) -> f64 {
    let mut n = 0;
    for i in 0..4 {
        if v.get(i).is_some_and(|&a| a > 0.) {
            v.swap(i, n);
            n += 1;
        }
    }
    let [a, b, c, d] = v;
    let t = |x: f64, y: f64| (x / (x - y)).clamp(0.001, 0.999);
    match n {
        0 => 0.,
        4 => 1.,
        1 => t(a, b) * t(a, c) * t(a, d),
        3 => 1. - t(d, a) * t(d, b) * t(d, c),
        _ => {
            let (p, q, r, s) = (t(a, c), t(a, d), t(b, d), t(b, c));
            p * q + p * r * (1. - q) + r * s * (1. - p)
        }
    }
}
fn integral([nx, ny, nz]: [usize; 3], data: &[f64]) -> f64 {
    let z = nx * ny;
    let at = |i: usize| data.get(i).copied().unwrap_or(-1.);
    let mut sum = 0.;
    for k in 0..nz - 1 {
        for j in 0..ny - 1 {
            for i in 0..nx - 1 {
                let u = k * z + j * nx + i;
                let v = u + 1 + nx + z;
                let a = at(u);
                let d = at(v);
                if (a > 0.) == (d > 0.)
                    && [1, nx, z, 1 + nx, 1 + z, nx + z]
                        .iter()
                        .all(|s| (at(u + s) > 0.) == (a > 0.))
                {
                    if a > 0. {
                        sum += 6.;
                    }
                    continue;
                }
                for (r, s) in [(1, nx), (nx, z), (z, 1), (nx, 1), (z, nx), (1, z)] {
                    sum += fraction([a, at(u + r), at(u + r + s), d]);
                }
            }
        }
    }
    sum / 6.
}
pub(super) fn solve(
    grid: &Grid,
    data: &mut [f32],
    stock: &voxel::Field<'_>,
    density: f64,
) -> Result<Vec<f64>, &'static str> {
    let mut depth = filled(data.len(), 0.)?;
    for (i, d) in depth.iter_mut().enumerate() {
        *d = stock(grid.point(i));
    }
    let target = integral(grid.n, &depth) * density / 100.;
    if !target.is_finite() || target <= 0. {
        return Err("No stock for volume matching");
    }
    let mut output = filled(data.len(), 0.)?;
    let mut lo = 0.0001;
    let mut hi = 10000.;
    for _ in 0..24 {
        let scale = f64::sqrt(lo * hi);
        for ((v, &d), &s) in output.iter_mut().zip(&depth).zip(data.iter()) {
            let value = f64::from(s);
            *v = if value > 0. {
                (value * scale).min(d)
            } else if d >= 0. {
                value / scale
            } else {
                value
            };
        }
        let volume = integral(grid.n, &output);
        if (volume - target).abs() < target * 1e-5 {
            for (out, &v) in data.iter_mut().zip(&output) {
                *out = v as f32;
            }
            return Ok(output);
        }
        if volume < target {
            lo = scale;
        } else {
            hi = scale;
        }
    }
    Err("Target volume unreachable at this resolution. Decrease sampling spacing")
}
