//! Continuous fields in cell coordinates. Positive distance is outside a
//! sheet or yarn. Angles and lengths are converted by the layer exactly once.
use super::{FieldEvaluator, FieldGradient, Point, combine, grid, radial};
use std::f64::consts::{PI, TAU};

fn dot([x, y, z]: Point, [a, b, c]: Point) -> f64 {
    x * a + y * b + z * c
}

/// Project onto successive tangent planes of F = level. Reproject the
/// original point at every step, so the fixed point has a normal offset.
/// Near a critical point a tangent plane may be arbitrarily far away.
/// Retain the best regular projection and never jump to a distant cell.
pub(super) fn sheet(
    field: FieldEvaluator<FieldGradient>,
    p: Point,
    level: f64,
    phase: &str,
) -> f64 {
    let eval = |[x, y, z]: Point| {
        let arg = |v: f64, partials| FieldGradient {
            value: v * TAU,
            partials,
        };
        let f = field(
            arg(x, [1., 0., 0.]),
            arg(y, [0., 1., 0.]),
            arg(z, [0., 0., 1.]),
        );
        (f.value - level, f.partials)
    };
    let (initial, mut normal) = eval(p);
    let first = initial / (TAU * dot(normal, normal).sqrt().max(0.01));
    match phase {
        "Positive" => return -first,
        "Negative" => return first,
        _ => {}
    }
    if initial == 0. {
        return 0.;
    }
    let mut delta = [0.; 3];
    let mut residual = initial;
    let mut best = None;
    let mut score = f64::INFINITY;
    for _ in 0..6 {
        let norm2 = dot(normal, normal);
        if norm2 < 1e-12 {
            break;
        }
        let scale = (dot(delta, normal) - residual / TAU) / norm2;
        let mut next = normal.map(|v| v * scale);
        // Near stationary points divide only in a local neighbourhood.
        // A full Newton jump there can land across a different sheet.
        let mut shift = combine(next, delta, |a, b| a - b);
        let size = dot(shift, shift).sqrt();
        if size > 0.1 {
            shift = shift.map(|v| v * 0.1 / size);
            next = combine(delta, shift, |a, b| a + b);
        }
        if dot(shift, shift) < 1e-16 {
            break;
        }
        let (value, n) = eval(combine(p, next, |a, b| a + b));
        let err = value.abs() / (TAU * dot(n, n).sqrt().max(0.01));
        // Penalise residual and tangential drift, not just changes in length.
        let loss = err + 0.05 * dot(shift, shift).sqrt();
        if loss < score {
            best = Some((next, value, err));
            score = loss;
        }
        if err < 1e-8 && dot(shift, shift) < 1e-10 {
            break;
        }
        delta = next;
        normal = n;
        residual = value;
    }
    let Some((next, value, err)) = best else {
        return first.abs();
    };
    let travel = dot(next, next).sqrt();
    if value * initial < 0. && err > 1e-5 {
        // Crossing bracketed. A large residual divided by a small
        // gradient on the far side is not a distance correction.
        let (mut lo, mut hi) = (0., 1.);
        for _ in 0..12 {
            let mid = (lo + hi) * 0.5;
            if eval(combine(p, next, |a, d| a + mid * d)).0 * initial > 0. {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        travel * (lo + hi) * 0.5
    } else {
        travel + err.copysign(value * initial)
    }
}

fn above(name: &str, i: f64, j: f64) -> bool {
    match name {
        "Twill" => (i - j).rem_euclid(4.) < 2.,
        "Basket" => ((i / 2.).floor() + (j / 2.).floor()).rem_euclid(2.) == 0.,
        "Satin" => (i - 2. * j).rem_euclid(5.) != 0.,
        _ => (i + j).rem_euclid(2.) == 0.,
    }
}

/// Distance in the vertical plane to the cosine centreline joining two
/// crossings. Its tangent is horizontal at both ends. The nearest point
/// satisfies (C(t)-p) dot C'(t) = 0. Bracket Newton steps in the span.
fn normal_distance(s: f64, h: f64, start: f64, end: f64) -> f64 {
    if start == end {
        return (h - start).abs();
    }
    let k = (end - start) * 0.5;
    let (mut lo, mut hi) = (0., 1.);
    let mut t = s;
    let mut best = radial(s, h - start).min(radial(1. - s, h - end));
    for _ in 0..9 {
        let (sn, cs) = crate::det::sin_cos(PI * t);
        let dz = start + k * (1. - cs) - h;
        let slope = k * PI * sn;
        let derivative = t - s + dz * slope;
        best = best.min(radial(t - s, dz));
        if derivative.abs() < 1e-10 {
            break;
        }
        if derivative > 0. {
            hi = t;
        } else {
            lo = t;
        }
        let curvature = 1. + slope * slope + dz * k * PI * PI * cs;
        let candidate = t - derivative / curvature;
        t = if curvature > 0. && candidate > lo && candidate < hi {
            candidate
        } else {
            (lo + hi) * 0.5
        };
    }
    best
}

#[derive(Clone, Copy)]
pub(super) struct Sweep {
    warp: [f64; 2],
    weft: Option<[f64; 2]>,
    binder: Option<f64>,
}
impl Sweep {
    pub(super) fn at(name: &str, x: f64, y: f64, h: f64, r: f64) -> Self {
        if name == "Helical" {
            return Self {
                warp: [grid(y - x) * std::f64::consts::FRAC_1_SQRT_2, h.abs()],
                weft: None,
                binder: None,
            };
        }
        let z = |i, j, warp| {
            if above(name, i, j) == warp {
                2. * r
            } else {
                0.
            }
        };
        let (i, j) = (x.floor(), y.floor());
        let warp = [
            grid(y),
            normal_distance(x - i, h, z(i, y.round(), true), z(i + 1., y.round(), true)),
        ];
        let weft = [
            grid(x),
            normal_distance(
                y - j,
                h,
                z(x.round(), j, false),
                z(x.round(), j + 1., false),
            ),
        ];
        Self {
            warp,
            weft: Some(weft),
            binder: (name == "3D").then(|| radial(grid(x), grid(y))),
        }
    }
    pub(super) fn distance(self, section: &str, aspect: f64) -> f64 {
        let cross = |[u, v]: [f64; 2]| match section {
            "Rectangle" => (u / aspect).max(v),
            "Ellipse" => radial(u / aspect, v),
            _ => radial(u, v),
        };
        let d = cross(self.warp).min(self.weft.map_or(f64::INFINITY, cross));
        d.min(self.binder.unwrap_or(f64::INFINITY))
    }
}
