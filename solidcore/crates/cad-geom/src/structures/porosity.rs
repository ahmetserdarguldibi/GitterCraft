//! Periodic cells and finite porous volumes, prepared once before sampling any slabs.

use crate::det::{cos, exp, ln, sin_cos};
use std::f64::consts::TAU;

mod connectivity;
mod stream;
pub(super) mod volume;

const N: usize = 16;
const LEN: usize = N * N * N;
const STRIDES: [usize; 3] = [1, N, N * N];

#[derive(Clone, Debug)]
pub(super) struct Field(pub(super) Vec<f64>, pub(super) Option<volume::Grid>);

pub(super) fn for_layer(
    layer: &super::Layer,
    span: [f64; 3],
    low: [f64; 3],
    stock: Option<&super::voxel::Field<'_>>,
) -> Result<Option<Field>, &'static str> {
    let studio = &layer.design.studio;
    if let Some(options) = studio.reference_pores {
        let axis = match layer.axis.as_str() {
            "X" | "-X" => 0,
            "Y" | "-Y" => 1,
            _ => 2,
        };
        let lengths = super::projected(span, axis);
        let active = |q| {
            stock.is_none_or(|sample| {
                // projected() cycles coordinates forward once for X, twice for Y.
                let local = super::projected(q, (4 - axis) % 3);
                let p = super::combine(low, local, |x, d| x + d);
                sample(p) >= 0.
            })
        };
        return volume::generate(layer, lengths, options, active).map(Some);
    }
    Ok(configured(&layer.pattern, studio.porous))
}

fn sample(data: &[f64], i: usize) -> f64 {
    data.get(i).copied().unwrap_or_default()
}

fn shift(i: usize, stride: usize, offset: usize) -> usize {
    let old = i.checked_div(stride).unwrap_or_default() % N;
    i - old * stride + ((old + offset) % N) * stride
}

impl Field {
    pub(super) fn distance(&self, x: f64, y: f64, z: f64) -> f64 {
        if let Some(grid) = &self.1 {
            return grid.interpolate(&self.0, [x, y, z]);
        }
        // A tile spans two pitches. Interpolate through the periodic seam.
        let nodes = |p: f64| {
            let u = p.rem_euclid(2.) * (N as f64 * 0.5);
            let base = u.floor() as usize;
            [(base % N, 1. - u.fract()), ((base + 1) % N, u.fract())]
        };
        let [xs, ys, zs] = [x, y, z].map(nodes);
        let mut sum = 0.;
        for (k, w) in zs {
            for (j, v) in ys {
                for (i, u) in xs {
                    sum += u * v * w * sample(&self.0, i + N * (j + N * k));
                }
            }
        }
        sum
    }
}

// Private stream per field. No process state or dependence on slab order.
struct Stream(u64);
impl Stream {
    fn uniform(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (f64::from((self.0 >> 32) as u32) + 0.5) / 4294967296.
    }
    fn normal(&mut self) -> f64 {
        (-2. * ln(self.uniform())).sqrt() * cos(TAU * self.uniform())
    }
}

pub(super) fn prepare(name: &str) -> Option<Field> {
    configured(name, None)
}

pub(super) fn configured(name: &str, params: Option<[u16; 4]>) -> Option<Field> {
    let [seed, iterations, volume, sigma] = params.unwrap_or([42, 0, 30, 150]);
    let steps = |default| {
        if iterations == 0 {
            default
        } else {
            usize::from(iterations)
        }
    };
    let mut rng = Stream(u64::from(seed));
    let (mut data, volume_cut) = match name {
        "Stochastic Foam (Reflect)" => (
            gaussian(
                (0..LEN).map(|_| rng.normal()).collect(),
                (f64::from(sigma) * 0.01).max(0.25),
                true,
            ),
            false,
        ),
        "Gaussian Random Field" => (
            smooth(
                (0..LEN).map(|_| rng.normal()).collect(),
                f64::from(sigma) * 0.01,
            ),
            false,
        ),
        "Reaction-Diffusion" => (reaction(&mut rng, steps(90)), false),
        "Wang Tile" => (wang(&mut rng), true),
        "Stochastic Reconstruction" => (reconstruct(&mut rng, steps(60)), true),
        "Spinodal / Cahn-Hilliard" => {
            let mut phase: Vec<_> = (0..LEN).map(|_| 0.05 * rng.normal()).collect();
            let mean = phase.iter().sum::<f64>() / LEN as f64;
            for value in &mut phase {
                *value += 2. * f64::from(volume) * 0.01 - 1. - mean;
            }
            (spinodal(phase, steps(200)), true)
        }
        _ => return None,
    };
    let mean = data.iter().sum::<f64>() / LEN as f64;
    let sigma = (data.iter().map(|v| (v - mean) * (v - mean)).sum::<f64>() / LEN as f64).sqrt();
    let threshold = if volume_cut || params.is_some() {
        let mut sorted = data.clone();
        sorted.sort_unstable_by(f64::total_cmp);
        sample(&sorted, LEN * (100 - usize::from(volume)) / 100)
    } else {
        mean
    };
    // At thickness/pitch = 1/4 the native threshold is recovered. A larger
    // thickness admits more material, as for the analytic structure layers.
    for v in &mut data {
        *v = 0.125 + (threshold - *v) * 0.25 / sigma.max(f64::EPSILON);
    }
    Some(Field(data, None))
}

fn smooth(data: Vec<f64>, sigma: f64) -> Vec<f64> {
    gaussian(data, sigma, false)
}

fn gaussian(mut data: Vec<f64>, sigma: f64, reflect: bool) -> Vec<f64> {
    let r = (4. * sigma).round() as usize;
    let kernel: Vec<_> = (0..=2 * r)
        .map(|i| {
            let d = i.abs_diff(r) as f64 / sigma;
            ((i + 2 * N - r % (2 * N)) % (2 * N), exp(-0.5 * d * d))
        })
        .collect();
    let mass = kernel.iter().map(|(_, w)| w).sum::<f64>();
    let mut out = vec![0.; LEN];
    for stride in STRIDES {
        for (i, v) in out.iter_mut().enumerate() {
            *v = kernel
                .iter()
                .map(|&(j, w)| {
                    // Half-sample reflection repeats the end sample at each boundary.
                    let index = if reflect {
                        let old = i / stride % N;
                        let k = (old + j) % (2 * N);
                        i - old * stride + k.min(2 * N - 1 - k) * stride
                    } else {
                        shift(i, stride, j)
                    };
                    w * sample(&data, index)
                })
                .sum::<f64>()
                / mass;
        }
        std::mem::swap(&mut data, &mut out);
    }
    data
}

fn reaction(rng: &mut Stream, steps: usize) -> Vec<f64> {
    let mut u: Vec<_> = (0..LEN).map(|_| 1. + 0.03 * rng.normal()).collect();
    let mut v = vec![0_f64; LEN];
    for _ in 0..3 * N {
        let [a, b, c] = STRIDES.map(|_| 2 + (rng.uniform() * (N - 4) as f64) as usize);
        for x in a - 1..=a + 1 {
            for y in b - 1..=b + 1 {
                for z in c - 1..=c + 1 {
                    let i = x + N * (y + N * z);
                    if let (Some(p), Some(q)) = (u.get_mut(i), v.get_mut(i)) {
                        *p = p.min(0.48 + 0.08 * rng.uniform());
                        *q = q.max(0.22 + 0.03 * rng.uniform());
                    }
                }
            }
        }
    }
    let mut next_u = vec![0.; LEN];
    let mut next_v = vec![0.; LEN];
    for _ in 0..steps {
        for (i, (p, q)) in next_u.iter_mut().zip(&mut next_v).enumerate() {
            let lap = |a: &[f64]| {
                STRIDES
                    .iter()
                    .map(|&s| sample(a, shift(i, s, 1)) + sample(a, shift(i, s, N - 1)))
                    .sum::<f64>()
                    - 6. * sample(a, i)
            };
            let a = sample(&u, i);
            let b = sample(&v, i);
            let uvv = a * b * b;
            *p = (a + 0.16 * lap(&u) - uvv + 0.0367 * (1. - a)).clamp(0., 1.2);
            *q = (b + 0.08 * lap(&v) + uvv - (0.0367 + 0.0649) * b).clamp(0., 1.2);
        }
        std::mem::swap(&mut next_u, &mut u);
        std::mem::swap(&mut next_v, &mut v);
    }
    v.iter().zip(u).map(|(b, a)| b - 0.35 * a).collect()
}

// Assign one binary label to each shared face, including wraparound. This
// constructs a compatible tile at every location without a search or retries.
fn wang(rng: &mut Stream) -> Vec<f64> {
    let faces: Vec<_> = (0..4 * 4 * 4 * 3)
        .map(|_| if rng.uniform() > 0.5 { 0.35 } else { -0.35 })
        .collect();
    let mut data = smooth((0..LEN).map(|_| rng.uniform()).collect(), 0.8);
    for (i, v) in data.iter_mut().enumerate() {
        let tile = (i % N) / 4 + 4 * ((i / N % N) / 4) + 16 * (i / (N * N) / 4);
        for (axis, (s, t)) in STRIDES.into_iter().zip([1, 4, 16]).enumerate() {
            let local = i.checked_div(s).unwrap_or_default() % 4;
            let face = match local {
                0 => tile,
                3 => {
                    if tile.checked_div(t).unwrap_or_default() % 4 == 3 {
                        tile - 3 * t
                    } else {
                        tile + t
                    }
                }
                _ => continue,
            };
            *v += sample(&faces, 3 * face + axis);
        }
        *v = f64::from(*v >= 0.5);
    }
    smooth(data, 0.6)
}

// Exact squared periodic distance transform, separable on the small tile.
fn objective(data: &[f64]) -> f64 {
    let mut d: Vec<_> = data
        .iter()
        .map(|v| if *v > 0. { 0. } else { f64::INFINITY })
        .collect();
    let mut out = vec![0.; LEN];
    for s in STRIDES {
        for (i, v) in out.iter_mut().enumerate() {
            *v = (0..N)
                .map(|j| {
                    let offset = j.min(N - j);
                    sample(&d, shift(i, s, j)) + (offset * offset) as f64
                })
                .fold(f64::INFINITY, f64::min);
        }
        std::mem::swap(&mut d, &mut out);
    }
    let count = data.iter().filter(|&&v| v == 0.).count() as f64;
    let diameter = 2. * d.into_iter().map(f64::sqrt).sum::<f64>() / count.max(1.);
    (count / LEN as f64 - 0.7).abs() + 0.35 * (diameter - 3.).abs() / 3.
}

fn reconstruct(rng: &mut Stream, steps: usize) -> Vec<f64> {
    let mut data: Vec<_> = (0..LEN).map(|_| f64::from(rng.uniform() >= 0.7)).collect();
    let mut cost = objective(&data);
    for _ in 0..steps {
        let mut trial = data.clone();
        for _ in 0..12 {
            if let Some(v) = trial.get_mut((rng.uniform() * LEN as f64) as usize) {
                *v = 1. - *v;
            }
        }
        let candidate = objective(&trial);
        if candidate <= cost {
            cost = candidate;
            data = trial;
        }
    }
    smooth(data, 1.)
}

// A separable orthonormal Hartley transform diagonalizes the same even
// Laplacian as the complex Fourier transform. Three cyclic axis rotations
// restore the original layout. Applying the transform twice is the identity.
struct Axis {
    size: usize,
    basis: Vec<f64>,
    fast: Option<RadixTwo>,
}

// Large power-of-two axes use a positive-sign FFT. Its real plus imaginary
// parts give the Hartley coefficient. Plans are shared across all iterations.
struct RadixTwo {
    order: Vec<usize>,
    stages: Vec<Vec<(f64, f64)>>,
    norm: f64,
}

impl RadixTwo {
    fn new(n: usize) -> Self {
        let bits = n.trailing_zeros();
        let order = (0..n)
            .map(|i| i.reverse_bits() >> (usize::BITS - bits))
            .collect();
        let stages = (0..bits)
            .map(|i| {
                let half = 1usize << i;
                (0..half)
                    .map(|j| sin_cos(TAU * j as f64 / (2 * half) as f64))
                    .collect()
            })
            .collect();
        Self {
            order,
            stages,
            norm: 1. / (n as f64).sqrt(),
        }
    }

    fn apply(&self, data: &[f64], scratch: &mut [f64]) {
        let n = self.order.len();
        let rows = data.len() / n;
        let mut work = vec![(0., 0.); n];
        for (row, values) in data.chunks_exact(n).enumerate() {
            for (value, &index) in work.iter_mut().zip(&self.order) {
                *value = (sample(values, index), 0.);
            }
            for stage in &self.stages {
                for piece in work.chunks_exact_mut(2 * stage.len()) {
                    let (low, high) = piece.split_at_mut(stage.len());
                    for ((a, b), &(s, c)) in low.iter_mut().zip(high).zip(stage) {
                        let real = c * b.0 - s * b.1;
                        let imag = s * b.0 + c * b.1;
                        *b = (a.0 - real, a.1 - imag);
                        *a = (a.0 + real, a.1 + imag);
                    }
                }
            }
            for (out, &(real, imag)) in scratch.iter_mut().skip(row).step_by(rows).zip(&work) {
                *out = (real + imag) * self.norm;
            }
        }
    }
}

impl Axis {
    fn new(size: usize) -> Self {
        if size >= 32 && size.is_power_of_two() {
            return Self {
                size,
                basis: Vec::new(),
                fast: Some(RadixTwo::new(size)),
            };
        }
        let basis = (0..size * size)
            .map(|j| {
                let (s, c) = sin_cos(TAU * ((j / size) * (j % size)) as f64 / size as f64);
                (s + c) / (size as f64).sqrt()
            })
            .collect();
        Self {
            size,
            basis,
            fast: None,
        }
    }
}

fn transform(data: &mut Vec<f64>, scratch: &mut Vec<f64>, axes: &[Axis; 3]) {
    for axis in axes.iter().rev() {
        if let Some(plan) = &axis.fast {
            plan.apply(data, scratch);
            std::mem::swap(data, scratch);
            continue;
        }
        for (row, coeff) in scratch
            .chunks_exact_mut(data.len() / axis.size)
            .zip(axis.basis.chunks_exact(axis.size))
        {
            for (v, line) in row.iter_mut().zip(data.chunks_exact(axis.size)) {
                *v = line.iter().zip(coeff).map(|(a, b)| a * b).sum();
            }
        }
        std::mem::swap(data, scratch);
    }
}

fn spinodal(phi: Vec<f64>, steps: usize) -> Vec<f64> {
    evolve(phi, [N; 3], steps)
}

fn evolve(phi: Vec<f64>, shape: [usize; 3], steps: usize) -> Vec<f64> {
    evolve_with(phi, shape, steps, 1., 0.25)
}

fn evolve_with(
    mut phi: Vec<f64>,
    shape: [usize; 3],
    steps: usize,
    mobility_dt: f64,
    epsilon_sq: f64,
) -> Vec<f64> {
    let axes = shape.map(Axis::new);
    let [_, y, z] = shape;
    let len = phi.len();
    let waves: Vec<_> = (0..len)
        .map(|i| {
            [y * z, z, 1]
                .into_iter()
                .zip(shape)
                .rev() // Accumulate fastest axis first, as for the original 16³ cell.
                .map(|(s, n)| {
                    let j = (i / s) % n;
                    let k = TAU * j.min(n - j) as f64 / n as f64;
                    k * k
                })
                .sum::<f64>()
        })
        .collect();
    let mut scratch = vec![0.; len];
    let mut spectrum = phi.clone();
    transform(&mut spectrum, &mut scratch, &axes);
    let mut bulk = vec![0.; len];
    for _ in 0..steps {
        let mut stabilization = 2_f64;
        for (&x, b) in phi.iter().zip(&mut bulk) {
            stabilization = stabilization.max(0.5 * (3. * x * x - 1.).abs());
            *b = x * x * x - x;
        }
        transform(&mut bulk, &mut scratch, &axes);
        for ((p, b), &q) in spectrum.iter_mut().zip(&bulk).zip(&waves) {
            let scale = mobility_dt * q;
            *p = (*p - scale * (b - stabilization * *p))
                / (1. + scale * (stabilization + epsilon_sq * q));
        }
        phi.copy_from_slice(&spectrum);
        transform(&mut phi, &mut scratch, &axes);
    }
    phi
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fast_hartley_matches_direct_coefficients_on_mixed_axes() {
        let shape = [32, 9, 128];
        let input: Vec<_> = (0..shape.iter().product::<usize>())
            .map(|i| crate::det::sin(0.147 * i as f64))
            .collect();
        let mut fast = input.clone();
        let mut scratch = vec![0.; input.len()];
        let axes = shape.map(Axis::new);
        transform(&mut fast, &mut scratch, &axes);
        for [u, v, w] in [[0, 0, 0], [31, 8, 127], [1, 6, 8], [4, 3, 64]] {
            let cas = |j: usize, k: usize, n: usize| {
                let (s, c) = sin_cos(TAU * (j * k) as f64 / n as f64);
                (s + c) / (n as f64).sqrt()
            };
            let reference = input
                .iter()
                .enumerate()
                .map(|(i, val)| {
                    val * cas(i / (9 * 128), u, 32) * cas(i / 128 % 9, v, 9) * cas(i % 128, w, 128)
                })
                .sum::<f64>();
            assert!((fast[(u * 9 + v) * 128 + w] - reference).abs() < 1e-10);
        }
        transform(&mut fast, &mut scratch, &axes);
        assert!(input.iter().zip(fast).all(|(a, b)| (a - b).abs() < 1e-12));
    }

    #[test]
    fn gitterburg_reference_foam() {
        // core.porous.stochastic_foam_field with identical supplied noise.
        let data = gaussian(
            (0..LEN)
                .map(|i| crate::det::sin(i as f64 * 0.143))
                .collect(),
            1.5,
            true,
        );
        let mean = data.iter().sum::<f64>() / LEN as f64;
        let std = (data.iter().map(|v| (v - mean) * (v - mean)).sum::<f64>() / LEN as f64).sqrt();
        for (i, value) in [
            (0, -0.8368613),
            (11, 5.8750753),
            (2056, -1.980668),
            (4095, 6.020424),
        ] {
            assert!(((data[i] - mean) / std - value).abs() < 1e-5);
        }
    }

    #[test]
    fn gaussian_preserves_constant_and_wraps_impulse() {
        assert!(
            smooth(vec![1.; LEN], 1.5)
                .iter()
                .all(|v| (1. - v).abs() < 1e-12)
        );
        let mut impulse = vec![0.; LEN];
        impulse[0] = 1.;
        let filtered = smooth(impulse, 1.5);
        assert!((filtered.iter().sum::<f64>() - 1.).abs() < 1e-12);
        assert_eq!(filtered[1], filtered[N - 1]);
    }

    #[test]
    fn spinodal_preserves_mean_and_advances_one_fourier_mode() {
        // A checkerboard is one Laplacian eigenmode and its cube is a
        // multiple of itself, so the spectral update has a closed form.
        let wave: Vec<_> = (0..LEN)
            .map(|i| if i % 2 == 0 { 0.25 } else { -0.25 })
            .collect();
        let result = spinodal(wave, 1);
        let k = TAU * 0.5;
        let q = k * k;
        let amplitude = 0.25 * (1. + q * (3. - 0.25 * 0.25)) / (1. + q * (2. + 0.25 * q));
        assert!((result[0] - amplitude).abs() < 1e-12);
        assert!((result[1] + amplitude).abs() < 1e-12);
        let mut rng = Stream(42);
        let initial: Vec<_> = (0..LEN).map(|_| rng.uniform()).collect();
        let mean = initial.iter().sum::<f64>() / LEN as f64;
        let after = spinodal(initial, 5);
        assert!((after.iter().sum::<f64>() / LEN as f64 - mean).abs() < 1e-12);
    }

    #[test]
    fn porous_tiles_are_periodic_and_resolve_both_phases() {
        for name in [
            "Gaussian Random Field",
            "Reaction-Diffusion",
            "Wang Tile",
            "Stochastic Reconstruction",
            "Spinodal / Cahn-Hilliard",
        ] {
            let field = prepare(name).unwrap();
            assert!(field.0.iter().all(|x| x.is_finite()), "{name}");
            assert_eq!(
                field.distance(-0.25, 0.125, 1.5),
                field.distance(1.75, 2.125, -0.5)
            );
            let mut count = 0;
            for i in 0..LEN {
                let [x, y, z] = STRIDES.map(|s| (i / s % N) as f64 / N as f64);
                count += usize::from(field.distance(x, y, z) < 0.125);
            }
            assert!((1..LEN).contains(&count), "{name}");
        }
        assert!(prepare("BCC").is_none());
    }
}
