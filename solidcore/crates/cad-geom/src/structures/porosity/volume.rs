//! One endpoint-inclusive field over the stock, with z contiguous. The seed,
//! threshold and iteration count belong to this grid, independent of display LOD.

use super::{Field, sample, stream::Stream};
use crate::det::{cbrt, exp, sin_cos, sqrt};
use crate::structures::Layer;

pub(super) type Shape = [usize; 3];
const MAX_EDGE: usize = 128;

pub(super) fn at<T: Copy + Default>(data: &[T], index: usize) -> T {
    data.get(index).copied().unwrap_or_default()
}

fn position(shape: Shape, index: usize, lengths: [f64; 3]) -> [f64; 3] {
    let coords = point(shape, index);
    [0, 1, 2].map(|d| {
        at(&lengths, d) * (at(&coords, d) as f64 / (at(&shape, d).saturating_sub(1) as f64))
    })
}

// Only nodes inside the stock enter the density quantile.
fn fraction(values: &[f64], active: &[bool], density: f64) -> Vec<bool> {
    let subset: Vec<_> = values
        .iter()
        .zip(active)
        .filter_map(|(&x, &on)| on.then_some(x))
        .collect();
    let cut = quantile(&subset, 1. - density);
    values.iter().map(|&v| v >= cut).collect()
}

fn mask(binary: &mut [bool], active: &[bool], shape: Shape) {
    let mut center = [0.; 3];
    let mut count = 0;
    let mut filled = 0;
    for (i, (cell, &on)) in binary.iter_mut().zip(active).enumerate() {
        *cell &= on;
        if on {
            count += 1;
            filled += usize::from(*cell);
            for (sum, x) in center.iter_mut().zip(point(shape, i)) {
                *sum += x as f64;
            }
        }
    }
    if count == 0 || (filled != 0 && filled != count) {
        return;
    }
    let means = center.map(|x| x / count as f64);
    let mut min_score = f64::INFINITY;
    let mut selected = None;
    for (i, _) in active.iter().enumerate().filter(|(_, on)| **on) {
        let d2 = point(shape, i)
            .into_iter()
            .zip(means)
            .map(|(v, m)| {
                let diff = v as f64 - m;
                diff * diff
            })
            .sum::<f64>();
        let score = if filled == 0 { d2 } else { -d2 };
        if score < min_score {
            min_score = score;
            selected = Some(i);
        }
    }
    if let Some(v) = selected.and_then(|i| binary.get_mut(i)) {
        *v = filled == 0;
    }
}

#[derive(Clone, Debug)]
pub(in crate::structures) struct Grid {
    pub(in crate::structures) shape: Shape,
    pub(in crate::structures) scale: [f64; 3],
    pub(in crate::structures) offset: [f64; 3],
    pub(in crate::structures) radius: f64,
}

impl Grid {
    pub(super) fn interpolate(&self, data: &[f64], p: [f64; 3]) -> f64 {
        let [_, b, c] = self.shape;
        let [xs, ys, zs] = [0, 1, 2].map(|i| {
            let last = at(&self.shape, i).saturating_sub(1);
            let pos = ((at(&p, i) + at(&self.offset, i)) * at(&self.scale, i))
                .max(0.)
                .min(last as f64);
            let base = pos as usize;
            [
                (base, 1. - pos.fract()),
                ((base + 1).min(last), pos.fract()),
            ]
        });
        let mut value = 0.;
        for (x, u) in xs {
            for (y, v) in ys {
                for (z, w) in zs {
                    value += u * v * w * sample(data, (x * b + y) * c + z);
                }
            }
        }
        self.radius + value
    }
}

pub(super) fn address([_, b, c]: Shape, [x, y, z]: Shape) -> usize {
    (x * b + y) * c + z
}

pub(super) fn point([_, b, c]: Shape, i: usize) -> Shape {
    [i / (b * c), (i / c) % b, i % c]
}

pub(super) fn generate(
    layer: &Layer,
    lengths: [f64; 3],
    [resolution, level]: [u16; 2],
    inside: impl Fn([f64; 3]) -> bool,
) -> Result<Field, &'static str> {
    let [seed, steps, percent, smooth] = layer
        .design
        .studio
        .porous
        .ok_or("Supply pore solver parameters")?;
    if !(8..=MAX_EDGE).contains(&usize::from(resolution))
        || !(1..=500).contains(&steps)
        || !(1..=99).contains(&percent)
        || !(10..=6400).contains(&smooth)
        || lengths.iter().any(|&v| !v.is_finite() || v <= 0.)
    {
        return Err("Check pore grid size, sampling lengths and solver parameters");
    }
    let scale = f64::from(resolution) / lengths.into_iter().fold(1e-6, f64::max);
    let mut shape =
        lengths.map(|length| ((length * scale).round_ties_even() as usize).clamp(8, MAX_EDGE));
    if layer.pattern == "Wang Tile" {
        shape = [usize::from(resolution); 3];
    }
    let physics = match layer.design.studio.pore_physics.as_slice() {
        [] => None,
        &[a, b, c, d, e, f] => Some([a, b, c, d, e, f]),
        _ => return Err("Supply six solver coefficients"),
    };
    let mut connectivity = (0, 4);
    let active: Vec<bool> = (0..shape.iter().product())
        .map(|i| inside(position(shape, i, lengths)))
        .collect();
    let mut rng = Stream::new(seed);
    let density = f64::from(percent) / 100.;
    let steps = usize::from(steps);
    let level = (f64::from(level) - 32768.) / 1000.;
    let mut binary = match layer.pattern.as_str() {
        "Voronoi Cell" | "Advanced Voronoi" | "Centroidal Voronoi" | "Weighted Voronoi" => {
            let advanced = layer.pattern != "Voronoi Cell";
            let weighted = matches!(
                layer.pattern.as_str(),
                "Advanced Voronoi" | "Weighted Voronoi"
            );
            let relax = matches!(
                layer.pattern.as_str(),
                "Advanced Voronoi" | "Centroidal Voronoi"
            );
            let span = if advanced {
                lengths.map(|x| x * layer.pitch)
            } else {
                lengths
            };
            let values = voronoi_gaps(
                &mut rng,
                shape,
                span,
                steps,
                if relax { usize::from(smooth / 100) } else { 0 },
                if weighted { Some(level) } else { None },
            )?;
            sheet(values, &active, density)?
        }
        "Stochastic Foam" => {
            let raw = (0..shape.iter().product())
                .map(|_| rng.normal(true) as f32)
                .collect();
            let mut data = gaussian(
                raw,
                shape,
                (f64::from(smooth) / 100.).max(0.25),
                Boundary::Reflect,
            );
            let mean = (data.iter().map(|&x| f64::from(x)).sum::<f64>() / data.len() as f64) as f32;
            for v in &mut data {
                *v = (*v - mean).abs();
            }
            sheet(data, &active, density)?
        }
        "Gaussian Random Field" | "Stochastic Foam (Reflect)" => {
            let reflect = layer.pattern.starts_with("Stochastic");
            let mode = if reflect {
                Boundary::Reflect
            } else {
                Boundary::Wrap
            };
            let raw = (0..shape.iter().product())
                .map(|_| rng.normal(true) as f32)
                .collect();
            threshold(
                gaussian(raw, shape, (f64::from(smooth) / 100.).max(0.25), mode),
                level,
            )
        }
        "Reaction-Diffusion" => {
            let coefficients = physics.unwrap_or([1600, 800, 367, 649, 10000, 300]);
            if coefficients[4] == 0 {
                return Err("Use a positive reaction-diffusion time step");
            }
            threshold(reaction(shape, &mut rng, steps, coefficients), level)
        }
        "Stochastic Reconstruction" => reconstruct(
            shape,
            &mut rng,
            steps.max(4),
            (1. - density).clamp(0.05, 0.95),
            layer.pitch.max(0.5),
        ),
        "Spinodal / Cahn-Hilliard" => {
            let [mobility, epsilon, dt, noise, method, direction] =
                physics.unwrap_or([1000, 500, 1000, 50, 0, 4]);
            if mobility == 0 || epsilon == 0 || dt == 0 || method > 2 || direction > 5 {
                return Err(
                    "Check spinodal mobility, interface width, time step and build direction",
                );
            }
            connectivity = (method, direction);
            let [mobility, epsilon, dt, noise] =
                [mobility, epsilon, dt, noise].map(|v| f64::from(v) / 1000.);
            let mut phi: Vec<_> = (0..shape.iter().product())
                .map(|_| noise * rng.normal(false))
                .collect();
            let mean = phi.iter().sum::<f64>() / phi.len() as f64;
            for v in &mut phi {
                *v = *v - mean + (2. * density - 1.);
            }
            let phi =
                super::evolve_with(phi, shape, steps.max(6), mobility * dt, epsilon * epsilon);
            fraction(&phi, &active, density)
        }
        "Wang Tile" => {
            let size = usize::from(smooth / 100);
            let n = usize::from(resolution);
            if size < 3 || size * 2 > n || smooth % 100 != 0 || !n.is_multiple_of(size) {
                return Err(
                    "Use at least two whole Wang tiles per axis, with a tile edge of at least 3 samples",
                );
            }
            wang(&mut rng, size, n / size, density, level, &active)
        }
        _ => return Err("Choose a finite porous field"),
    };
    mask(&mut binary, &active, shape);
    if connectivity.0 != 0 {
        super::connectivity::enforce(&mut binary, shape, connectivity.0, connectivity.1);
    }
    let scale =
        [0, 1, 2].map(|i| at(&shape, i).saturating_sub(1) as f64 * layer.pitch / at(&lengths, i));
    let half_step = 0.5 / scale.into_iter().fold(0., f64::max);
    let [x, y, _] = lengths.map(|v| 0.5 * v / layer.pitch);
    let (s, c) = sin_cos(layer.angle);
    let grid = Grid {
        shape,
        scale,
        offset: [x * (1. - c) + y * s, y * (1. - c) - x * s, 0.],
        radius: 0.5 * layer.thickness / layer.pitch,
    };
    let values = binary
        .into_iter()
        .map(|solid| if solid { -half_step } else { half_step })
        .collect();
    Ok(Field(values, Some(grid)))
}

fn sheet(data: Vec<f32>, active: &[bool], density: f64) -> Result<Vec<bool>, &'static str> {
    let mut values: Vec<_> = data
        .iter()
        .zip(active)
        .filter_map(|(&x, &on)| on.then_some(x))
        .collect();
    let cut = super::super::density::percentile(&mut values, density * 100.)? as f32;
    Ok(data.into_iter().map(|v| v <= cut).collect())
}

// The ordinary cell uses the gap between distances. In a power diagram
// the two distances are squared and each receives its own weight.
fn voronoi_gaps(
    rng: &mut Stream,
    shape: Shape,
    span: [f64; 3],
    count: usize,
    iterations: usize,
    weight: Option<f64>,
) -> Result<Vec<f32>, &'static str> {
    if !(2..=500).contains(&count) || iterations > 16 || weight.is_some_and(|w| w < 0.) {
        return Err("Use 2–500 sites, 0–16 relaxation steps and nonnegative power weights");
    }
    let n: usize = shape.iter().product();
    let stride = (n / 60000).max(1);
    if (n + n.div_ceil(stride) * iterations).saturating_mul(count) > 250_000_000 {
        return Err("Reduce Voronoi seed count, grid size or relaxation steps");
    }
    let mut sites: Vec<_> = (0..count)
        .map(|_| span.map(|extent| rng.single() * extent as f32))
        .collect();
    let weights: Vec<_> = (0..count)
        .map(|_| weight.map_or(0., |w| (w * rng.uniform()) as f32))
        .collect();
    let point = |i| position(shape, i, span).map(|v| v as f32);
    for _ in 0..iterations {
        let mut sums = vec![([0_f32; 3], 0_u32); count];
        for i in (0..n).step_by(stride) {
            let p = point(i);
            let mut best = f64::INFINITY;
            let mut label = 0;
            for (j, (&site, &w)) in sites.iter().zip(&weights).enumerate() {
                let [x, y, z] = super::super::combine(p, site, |x, y| f64::from(x) - f64::from(y));
                let d = x * x + y * y + z * z - f64::from(w);
                if d < best {
                    best = d;
                    label = j;
                }
            }
            if let Some((sum, k)) = sums.get_mut(label) {
                for (s, v) in sum.iter_mut().zip(p) {
                    *s += v;
                }
                *k += 1;
            }
        }
        for (site, (sum, k)) in sites.iter_mut().zip(sums) {
            if k > 0 {
                *site = sum.map(|v| v / k as f32);
            }
        }
    }
    Ok((0..n)
        .map(|i| {
            let p = point(i);
            let (mut a, mut b) = (f64::INFINITY, f64::INFINITY);
            for (&site, &w) in sites.iter().zip(&weights) {
                let [x, y, z] = super::super::combine(p, site, |x, y| f64::from(x) - f64::from(y));
                let d = x * x + y * y + z * z - f64::from(w);
                if d < a {
                    b = a;
                    a = d;
                } else if d < b {
                    b = d;
                }
            }
            if weight.is_some() {
                (b - a) as f32
            } else {
                sqrt(b) as f32 - sqrt(a) as f32
            }
        })
        .collect())
}

fn threshold(mut field: Vec<f32>, level: f64) -> Vec<bool> {
    let n = field.len() as f64;
    let mean = (field.iter().map(|&v| f64::from(v)).sum::<f64>() / n) as f32;
    for v in &mut field {
        *v -= mean;
    }
    let std = sqrt(field.iter().map(|&v| f64::from(v * v)).sum::<f64>() / n) as f32;
    let cut = level as f32 * if std > 1e-8 { std } else { 1. };
    field.into_iter().map(|v| v >= cut).collect()
}

fn quantile(field: &[f64], q: f64) -> f64 {
    let mut sorted = field.to_vec();
    sorted.sort_unstable_by(f64::total_cmp);
    let x = q * sorted.len().saturating_sub(1) as f64;
    let a = sample(&sorted, x.floor() as usize);
    let b = sample(&sorted, x.ceil() as usize);
    a + (b - a) * x.fract()
}

#[derive(Clone, Copy)]
enum Boundary {
    Wrap,
    Reflect,
    Nearest,
}

fn gaussian(mut data: Vec<f32>, shape: Shape, sigma: f64, mode: Boundary) -> Vec<f32> {
    let radius = (4. * sigma).round() as i32;
    let weights: Vec<_> = (-radius..=radius)
        .map(|i| {
            let d = f64::from(i) / sigma;
            exp(-0.5 * d * d)
        })
        .collect();
    let sum: f64 = weights.iter().sum();
    let [_, y, z] = shape;
    let mut out = vec![0.; data.len()];
    for (n, stride) in shape.into_iter().zip([y * z, z, 1]) {
        let m = n as i32;
        let taps: Vec<Vec<_>> = (0..m)
            .map(|j| {
                let mut row = vec![0.; n];
                for (delta, &w) in (-radius..=radius).zip(&weights) {
                    let x = j + delta;
                    let index = match mode {
                        Boundary::Wrap => x.rem_euclid(m),
                        Boundary::Reflect => {
                            let t = x.rem_euclid(2 * m);
                            t.min(2 * m - 1 - t)
                        }
                        Boundary::Nearest => x.clamp(0, m - 1),
                    };
                    if let Some(slot) = row.get_mut(index as usize) {
                        *slot += w / sum;
                    }
                }
                row.into_iter()
                    .enumerate()
                    .filter(|(_, w)| *w > 0.)
                    .map(|(i, w)| (i * stride, w))
                    .collect()
            })
            .collect();
        for (i, v) in out.iter_mut().enumerate() {
            let j = i / stride % n;
            let start = i - j * stride;
            *v = taps
                .get(j)
                .into_iter()
                .flatten()
                .map(|&(d, w)| f64::from(at(&data, start + d)) * w)
                .sum::<f64>() as f32;
        }
        std::mem::swap(&mut data, &mut out);
    }
    data
}

fn reaction(shape: Shape, rng: &mut Stream, steps: usize, coefficients: [u16; 6]) -> Vec<f32> {
    let [du, dv, feed, _, dt, noise] = coefficients.map(|v| f32::from(v) / 10000.);
    let loss = (f32::from(coefficients[2]) + f32::from(coefficients[3])) / 10000.;
    let len = shape.iter().product();
    let mut u: Vec<f32> = (0..len)
        .map(|_| 1. + noise * rng.normal(true) as f32)
        .collect();
    let mut v = vec![0f32; len];
    let spans = shape.map(|n| (n / 14).max(1));
    let count = (3. * cbrt(len as f64)).round() as usize;
    for _ in 0..count.max(6) {
        let center = [0, 1, 2].map(|axis| {
            let margin = at(&spans, axis) + 1;
            margin + rng.index(at(&shape, axis) - 2 * margin)
        });
        let radius = spans.map(|n| 1 + rng.index(n));
        let mut patch = Vec::new();
        let range = |a: usize| at(&center, a) - at(&radius, a)..=at(&center, a) + at(&radius, a);
        for x in range(0) {
            for y in range(1) {
                for z in range(2) {
                    let i = address(shape, [x, y, z]);
                    if let Some(cell) = v.get_mut(i) {
                        *cell = cell.max(0.22 + noise * rng.single());
                    }
                    patch.push(i);
                }
            }
        }
        for i in patch {
            if let Some(cell) = u.get_mut(i) {
                *cell = cell.min(0.48 + 0.08 * rng.single());
            }
        }
    }
    let [_, y, z] = shape;
    let neighbors: Vec<_> = (0..len)
        .map(|i| {
            let pair = |n: usize, s: usize| {
                let j = i / s % n;
                let start = i - j * s;
                [start + (j + n - 1) % n * s, start + (j + 1) % n * s]
            };
            [pair(shape[0], y * z), pair(y, z), pair(z, 1)]
        })
        .collect();
    let mut un = u.clone();
    let mut vn = v.clone();
    for _ in 0..steps {
        for ((&[[a, b], [c, d], [e, f]], (&x, &y)), (next_x, next_y)) in neighbors
            .iter()
            .zip(u.iter().zip(&v))
            .zip(un.iter_mut().zip(&mut vn))
        {
            let lap = |w: &[f32], center: f32| {
                at(w, a) + at(w, b) + at(w, c) + at(w, d) + at(w, e) + at(w, f) - 6. * center
            };
            let uvv = x * y * y;
            *next_x = (x + dt * (du * lap(&u, x) - uvv + feed * (1. - x))).clamp(0., 1.2);
            *next_y = (y + dt * (dv * lap(&v, y) + uvv - loss * y)).clamp(0., 1.2);
        }
        std::mem::swap(&mut u, &mut un);
        std::mem::swap(&mut v, &mut vn);
    }
    v.iter().zip(u).map(|(v, u)| v - 0.35 * u).collect()
}

struct Tile {
    sides: [usize; 6],
    cells: Vec<bool>,
}

fn wang(
    rng: &mut Stream,
    side: usize,
    count: usize,
    density: f64,
    bias: f64,
    active: &[bool],
) -> Vec<bool> {
    let band = (side / 4).max(1);
    let mut tiles = Vec::new();
    for _ in 0..18 {
        let sides = [0; 6].map(|_| rng.index(2));
        let input = (0..side * side * side).map(|_| rng.single()).collect();
        let mut field = gaussian(
            input,
            [side; 3],
            (side as f64 / 5.).max(0.75),
            Boundary::Wrap,
        );
        let variation = (0.3 * rng.uniform() - 0.15) as f32;
        for (i, cell) in field.iter_mut().enumerate() {
            let coords = point([side; 3], i);
            if coords.iter().all(|&x| x >= band && x < side - band) {
                *cell += variation;
            }
            for (d, x) in coords.into_iter().enumerate() {
                if x == 0 || x == side - 1 {
                    *cell += if at(&sides, d * 2 + usize::from(x != 0)) == 1 {
                        0.35
                    } else {
                        -0.35
                    };
                }
            }
        }
        let values: Vec<_> = field.iter().map(|&v| f64::from(v)).collect();
        let cut = quantile(&values, (0.52 + bias).clamp(0.08, 0.92));
        tiles.push(Tile {
            sides,
            cells: values.into_iter().map(|v| v >= cut).collect(),
        });
    }
    let n = count * side;
    let mut placed: Vec<usize> = Vec::new();
    let mut data = vec![0.; n * n * n];
    for i in 0..count * count * count {
        let p = point([count; 3], i);
        let back = [count * count, count, 1];
        let prev = [0, 1, 2].map(|d| {
            if at(&p, d) == 0 {
                None
            } else {
                placed.get(i - at(&back, d)).copied()
            }
        });
        let fits = |tile: &Tile| {
            prev.iter().enumerate().all(|(d, j)| {
                j.is_none_or(|t| {
                    tiles
                        .get(t)
                        .is_some_and(|other| at(&other.sides, 2 * d + 1) == at(&tile.sides, 2 * d))
                })
            })
        };
        let matched = tiles.iter().any(fits);
        let mut best = f64::NEG_INFINITY;
        let mut selected = 0;
        for (j, tile) in tiles.iter().enumerate() {
            if !matched || fits(tile) {
                let penalty = prev.iter().filter(|&&k| k == Some(j)).count() as f64 * 0.25;
                let score = rng.uniform() - penalty;
                if score > best {
                    best = score;
                    selected = j;
                }
            }
        }
        placed.push(selected);
        for (j, &solid) in tiles
            .get(selected)
            .into_iter()
            .flat_map(|t| &t.cells)
            .enumerate()
        {
            let local = point([side; 3], j);
            let pos = [0, 1, 2].map(|d| at(&p, d) * side + at(&local, d));
            if let Some(v) = data.get_mut(address([n; 3], pos)) {
                *v = f32::from(solid);
            }
        }
    }
    let field = gaussian(data, [n; 3], (side as f64 / 7.).max(0.6), Boundary::Nearest);
    let values: Vec<_> = field.into_iter().map(f64::from).collect();
    fraction(&values, active, (density + 0.15 * bias).clamp(0.05, 0.95))
}

// Squared Euclidean distance transform. On each line the squared distance is
// the lower envelope of parabolas f[j]+(x-j)^2. Sites enter in order of j.
pub(super) fn distance_transform(
    data: &mut Vec<f64>,
    shape: Shape,
    mut nearest: Option<&mut Vec<u32>>,
) {
    let mut output_ids = vec![0; if nearest.is_some() { data.len() } else { 0 }];
    let mut next = vec![0.; data.len()];
    let mut sites = [0usize; MAX_EDGE];
    let mut cuts = [f64::NEG_INFINITY; MAX_EDGE];
    for size in shape.into_iter().rev() {
        let rows = data.len() / size;
        for (i, row) in data.chunks_exact(size).enumerate() {
            let mut last = 0;
            sites[0] = 0;
            for j in 1..size {
                let mut start;
                loop {
                    let k = at(&sites, last);
                    start =
                        (at(row, j) - at(row, k)) / (2. * (j - k) as f64) + 0.5 * (j + k) as f64;
                    if last == 0 || start > at(&cuts, last) {
                        break;
                    }
                    last -= 1;
                }
                last += 1;
                if let Some(v) = sites.get_mut(last) {
                    *v = j;
                }
                if let Some(v) = cuts.get_mut(last) {
                    *v = start;
                }
            }
            let mut site = 0;
            for j in 0..size {
                while site < last && at(&cuts, site + 1) < j as f64 {
                    site += 1;
                }
                let k = at(&sites, site);
                let dist = j.abs_diff(k) as f64;
                if let Some(ids) = &nearest
                    && let Some(v) = output_ids.get_mut(j * rows + i)
                {
                    *v = at(ids, i * size + k);
                }
                if let Some(v) = next.get_mut(j * rows + i) {
                    *v = at(row, k) + dist * dist;
                }
            }
        }
        std::mem::swap(data, &mut next);
        if let Some(ids) = &mut nearest {
            std::mem::swap(*ids, &mut output_ids);
        }
    }
}

fn objective(data: &[bool], shape: Shape, porosity: f64, target: f64) -> f64 {
    let void = data.iter().filter(|&&v| !v).count();
    let mut dist: Vec<f64> = data.iter().map(|&v| if v { 0. } else { 1e6 }).collect();
    if void == data.len() {
        // With no foreground, use the external sample just before x=0.
        for (i, v) in dist.iter_mut().enumerate() {
            let [x, y, z] = point(shape, i);
            *v = ((x + 1) * (x + 1) + y * y + z * z) as f64;
        }
    } else {
        distance_transform(&mut dist, shape, None);
    }
    let diameter = 2. * dist.into_iter().map(sqrt).sum::<f64>() / void.max(1) as f64;
    let fraction = 1. - (data.len() - void) as f64 / data.len() as f64;
    (fraction - porosity).abs() + 0.35 * ((diameter - target).abs() / target.max(1.))
}

fn reconstruct(
    shape: Shape,
    rng: &mut Stream,
    steps: usize,
    porosity: f64,
    target: f64,
) -> Vec<bool> {
    let len = shape.iter().product();
    let mut data: Vec<_> = (0..len).map(|_| rng.uniform() >= porosity).collect();
    let mut best = objective(&data, shape, porosity, target);
    let batch = (len / 500).max(12);
    for _ in 0..steps {
        let mut proposal = data.clone();
        let offsets = shape.map(|n| (0..batch).map(|_| rng.index(n)).collect::<Vec<_>>());
        let [xs, ys, zs] = offsets;
        for ((x, y), z) in xs.into_iter().zip(ys).zip(zs) {
            let i = address(shape, [x, y, z]);
            if let Some(v) = proposal.get_mut(i) {
                *v = !at(&data, i);
            }
        }
        let score = objective(&proposal, shape, porosity, target);
        if score <= best {
            best = score;
            data = proposal;
        }
    }
    data
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::structures::tests::layer;

    // NumPy PCG64(42), NumPy quantile, SciPy ndimage/FFT using the generator
    // equations. FNV-1a over *all* 0/1 samples in x,y,z order tests arrangement
    // as well as volume. Mesh tessellation and rendered pixels are not inputs.
    fn observed(field: &Field) -> (usize, u64) {
        field
            .0
            .iter()
            .fold((0, 14695981039346656037u64), |(n, h), &v| {
                let solid = v < 0.;
                (
                    n + usize::from(solid),
                    (h ^ u64::from(solid)).wrapping_mul(1099511628211),
                )
            })
    }

    fn compare(name: &str, n: u16, steps: u16, expected: (usize, u64)) {
        let mut l = layer("porous", name);
        l.pitch = 3.;
        let sigma = if name == "Wang Tile" { 600 } else { 150 };
        l.design.studio.porous = Some([42, steps, 30, sigma]);
        l.design.studio.reference_pores = Some([n, 32768]);
        let field = super::super::for_layer(&l, [10.; 3], [0.; 3], None)
            .unwrap()
            .unwrap();
        assert_eq!(observed(&field), expected, "{name}");
    }

    #[test]
    fn seeded_power_diagrams_and_foam_match_reference_samples() {
        for (name, expected) in [
            ("Voronoi Cell", (1229, 8991130913447122198)),
            ("Advanced Voronoi", (1229, 13317990197223930976)),
            ("Centroidal Voronoi", (1229, 13475574939972409984)),
            ("Weighted Voronoi", (1229, 1789394441076133996)),
            ("Stochastic Foam", (1229, 1241858853475116070)),
        ] {
            let mut l = layer("porous", name);
            l.pitch = 1.;
            l.thickness = 0.25;
            l.design.studio.porous = Some([
                42,
                24,
                30,
                if name == "Stochastic Foam" { 160 } else { 200 },
            ]);
            l.design.studio.reference_pores = Some([16, 33118]);
            let field = super::super::for_layer(&l, [10.; 3], [0.; 3], None)
                .unwrap()
                .unwrap();
            assert_eq!(observed(&field), expected, "{name}");
            let (_, _, (_, triangles)) = crate::structures::voxel::generate_domain(
                cad_values::Vec3::new(10., 10., 10.),
                &l,
                Some(0.25),
                None,
            )
            .unwrap();
            assert!(!triangles.is_empty());
        }
    }

    #[test]
    fn gaussian_seams_and_reflected_faces() {
        compare("Gaussian Random Field", 24, 1, (6900, 15608244400941838545));
        compare(
            "Stochastic Foam (Reflect)",
            24,
            1,
            (6824, 6421668941549490399),
        );
    }

    #[test]
    fn gray_scott_default_volume() {
        compare("Reaction-Diffusion", 32, 90, (8769, 16907475572443619726));
    }

    #[test]
    fn extra_kinetics_and_legacy_replay() {
        let mut l = layer("porous", "Reaction-Diffusion");
        let mut change = layer("tune", "Pore solver");
        change.design.cage = vec![42, 18, 30, 150, 32, 32768, 1350, 710, 320, 550, 8500, 410];
        l.design.studio.adjust("porous", &change).unwrap();
        let field = generate(&l, [32., 12., 8.], [32, 32768], |_| true).unwrap();
        assert_eq!(observed(&field), (1136, 7147069207636517553));
        change.design.cage.truncate(6);
        l.design.studio.adjust("porous", &change).unwrap();
        assert!(l.design.studio.pore_physics.is_empty());
        let default = generate(&l, [32., 12., 8.], [32, 32768], |_| true).unwrap();
        assert_ne!(observed(&field), observed(&default));
    }

    #[test]
    fn adjusted_spinodal_fft_and_plate_connectivity() {
        // Independent SciPy FFT and face-connected labeling, Z- plate.
        let mut l = layer("porous", "Spinodal / Cahn-Hilliard");
        l.design.studio.porous = Some([42, 8, 30, 150]);
        for (n, y, method, expected) in [
            (32, 12., 0, (922, 5108556558342470153)),
            (32, 12., 2, (717, 4377054449871620618)),
            (32, 12., 1, (1046, 11279664383536543515)),
            (128, 8., 0, (2458, 7482995189529362333)),
            (128, 8., 2, (1115, 15739399046324507108)),
            (128, 8., 1, (3290, 4252923026380509665)),
        ] {
            l.design.studio.pore_physics = vec![835, 420, 750, 82, method, 5];
            let field = generate(&l, [f64::from(n), y, 8.], [n, 32768], |_| true).unwrap();
            assert_eq!(
                observed(&field),
                expected,
                "{n} samples, connectivity {method}"
            );
        }
        for coefficients in [
            vec![1; 4],
            vec![835, 420, 0, 82, 1, 4],
            vec![835, 420, 750, 82, 3, 4],
            vec![835, 420, 750, 82, 1, 6],
        ] {
            l.design.studio.pore_physics = coefficients;
            assert!(generate(&l, [8.; 3], [8, 32768], |_| true).is_err());
        }
    }

    #[test]
    fn reconstructed_volume() {
        compare(
            "Stochastic Reconstruction",
            24,
            60,
            (4147, 5881666516059422032),
        );
    }

    #[test]
    fn wang_six_face_matching() {
        compare("Wang Tile", 24, 1, (4147, 4268142088288738914));
    }

    #[test]
    fn cahn_hilliard_default_volume() {
        compare(
            "Spinodal / Cahn-Hilliard",
            28,
            200,
            (6586, 3550891852939996091),
        );
    }

    #[test]
    fn finite_box_interpolation_and_threshold() {
        let mut l = layer("porous", "Gaussian Random Field");
        l.design.studio.porous = Some([100, 1, 30, 85]);
        let field = generate(&l, [15., 12., 7.], [15, 32918], |_| true).unwrap();
        assert_eq!(observed(&field), (630, 14758012451609247171));
        // Sample the same grid with thickness/pitch deliberately far from 1/4.
        l.thickness = 0.1;
        let other = generate(&l, [15., 12., 7.], [15, 32918], |_| true).unwrap();
        for (i, &v) in field.0.iter().enumerate() {
            let [x, y, z] = point([15, 12, 8], i);
            let [a, b, c] =
                [15. * x as f64 / 14., 12. * y as f64 / 11., z as f64].map(|x| x / l.pitch);
            assert_eq!(
                other.distance(a, b, c) < l.thickness / (2. * l.pitch),
                v < 0.
            );
        }
    }

    #[test]
    fn unequal_fourier_axes() {
        let mut l = layer("porous", "Spinodal / Cahn-Hilliard");
        l.design.studio.porous = Some([42, 6, 30, 150]);
        let field = generate(&l, [12., 10., 8.], [12, 32768], |_| true).unwrap();
        assert_eq!(observed(&field), (288, 18172664729037650213));
    }

    #[test]
    fn invalid_wang_layout_or_unbounded_grid() {
        let mut l = layer("porous", "Wang Tile");
        l.design.studio.porous = Some([42, 1, 30, 600]);
        for n in [0, 7, 11, 25, 65, u16::MAX] {
            assert!(generate(&l, [10.; 3], [n, 32768], |_| true).is_err());
        }
    }

    #[test]
    fn shifted_stock_quantile_uses_only_interior_cells() {
        let mut l = layer("porous", "Spinodal / Cahn-Hilliard");
        l.axis = "X".into();
        l.design.studio.porous = Some([42, 6, 30, 150]);
        l.design.studio.reference_pores = Some([12, 32768]);
        let stock = |p: [f64; 3]| 8. - p[0];
        let f = super::super::for_layer(&l, [8., 12., 10.], [4., -2., 1.], Some(&stock))
            .unwrap()
            .unwrap();
        // First four of eight x samples inside. ceil(30% of 4*12*10)=144.
        assert_eq!(observed(&f).0, 144);
        assert!(f.0.iter().enumerate().all(|(i, &v)| i % 8 < 4 || v > 0.));
    }

    #[test]
    fn finite_fields_generate_native_voxel_surfaces() {
        use crate::structures::voxel::generate_domain;
        use cad_values::Vec3;
        for name in [
            "Gaussian Random Field",
            "Stochastic Foam (Reflect)",
            "Reaction-Diffusion",
            "Stochastic Reconstruction",
            "Wang Tile",
            "Spinodal / Cahn-Hilliard",
        ] {
            let mut l = layer("porous", name);
            l.pitch = 3.;
            let sigma = if name == "Wang Tile" { 600 } else { 150 };
            l.design.studio.porous = Some([42, 8, 30, sigma]);
            l.design.studio.reference_pores = Some([12, 32768]);
            let (_, volume, (points, faces)) =
                generate_domain(Vec3::new(6., 6., 6.), &l, Some(0.25), None).unwrap();
            assert!(!faces.is_empty() && !points.is_empty(), "{name}");
            assert!(volume.grid().3.iter().all(|v| v.is_finite()));
            let ratio = volume.material_fraction().unwrap();
            assert!(ratio > 0. && ratio < 1., "{name}");
        }
    }
}
