//! Optional native compute backend. A failed job always replays the complete slab on CPU.
use super::{Boolean, Field, Grid, Primitive, Volume};
use cad_values::Vec3;
use std::sync::{Arc, RwLock};
/// Shader for accelerated primitive and retained-volume sampling.
pub const PROGRAM: &str = include_str!("scalar.wgsl");
/// A synchronous dispatch of one slab. Implementations may decline a job.
pub type Dispatch = dyn Fn(&[f32], &[f32], &[f32], &mut [f64]) -> bool + Send + Sync;
/// Device preference for this running application. `Gpu` also submits small
/// grids, with the same CPU safety path as `Auto`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Backend {
    /// Submit large supported grids.
    #[default]
    Auto,
    /// Evaluate all samples on the CPU.
    Cpu,
    /// Prefer device execution even below 32K samples.
    Gpu,
}

struct Device {
    dispatch: Option<Arc<Dispatch>>,
    backend: Backend,
    chunk_mib: u32,
    completed: u64,
    declined: u64,
}

static DEVICE: RwLock<Device> = RwLock::new(Device {
    dispatch: None,
    backend: Backend::Auto,
    chunk_mib: 4,
    completed: 0,
    declined: 0,
});

/// Register the active desktop device, or clear it after device loss.
pub fn install(device: Option<Arc<Dispatch>>) {
    if let Ok(mut slot) = DEVICE.write() {
        slot.dispatch = device;
    }
}

/// Choose the session backend and maximum size per GPU output buffer (1-64 MiB).
pub fn configure(backend: Backend, chunk_mib: u32) {
    if let Ok(mut slot) = DEVICE.write() {
        slot.backend = backend;
        slot.chunk_mib = chunk_mib.clamp(1, 64);
    }
}

/// Current backend preference and requested output chunk limit in MiB.
pub fn settings() -> (Backend, u32) {
    DEVICE
        .read()
        .map_or((Backend::Cpu, 4), |s| (s.backend, s.chunk_mib))
}

/// Whether a device callback is currently registered.
pub fn available() -> bool {
    DEVICE.read().is_ok_and(|s| s.dispatch.is_some())
}

/// Accepted and declined device submissions since startup. A declined job
/// replays the entire slab on CPU. CPU-only work does not count as a failure.
pub fn counters() -> (u64, u64) {
    DEVICE.read().map_or((0, 0), |s| (s.completed, s.declined))
}

pub(in crate::structures) fn device(samples: usize) -> Option<Arc<Dispatch>> {
    let slot = DEVICE.read().ok()?;
    if slot.backend == Backend::Cpu || (slot.backend == Backend::Auto && samples < 32768) {
        return None;
    }
    slot.dispatch.clone()
}
pub(in crate::structures) fn dispatch(
    d: &Dispatch,
    header: &[f32],
    left: &[f32],
    right: &[f32],
    out: &mut [f64],
) -> bool {
    let accepted = d(header, left, right, out) && out.iter().all(|x| x.is_finite());
    if let Ok(mut slot) = DEVICE.write() {
        if accepted {
            slot.completed = slot.completed.saturating_add(1);
        } else {
            slot.declined = slot.declined.saturating_add(1);
        }
    }
    accepted
}
// Lower the host's Trig expressions once per slab. Each TPMS is a sum of
// products of separate axis harmonics. Use 0 for one, 1..3 for sin(n*x)
// and 4..6 for cos(n*x). Expressions outside this basis stay on CPU.
use crate::structures::Trig;
#[derive(Clone, Copy, Default)]
struct Term {
    coefficient: f64,
    basis: [u8; 3],
}
#[derive(Clone, Copy, Default)]
struct Series {
    terms: [Term; 32],
    len: usize,
    angle: Option<(usize, f64)>,
}
impl Series {
    fn invalid() -> Self {
        Self {
            len: usize::MAX,
            ..Self::default()
        }
    }
    fn push(&mut self, t: Term) {
        if let Some(place) = self.terms.get_mut(self.len) {
            *place = t;
        }
        self.len = self.len.saturating_add(1);
    }
    fn terms(&self) -> Option<&[Term]> {
        if self.angle.is_some() {
            return None;
        }
        self.terms.get(..self.len)
    }
    fn angle(axis: usize, factor: f64) -> Self {
        Self {
            angle: Some((axis, factor)),
            ..Self::default()
        }
    }
    fn constant_value(&self) -> Option<f64> {
        match self.terms()? {
            [
                Term {
                    basis: [0, 0, 0],
                    coefficient,
                },
            ] => Some(*coefficient),
            _ => None,
        }
    }
    fn harmonic(self, offset: u8) -> Self {
        let Some((axis, n)) = self.angle else {
            return Self::invalid();
        };
        if n.fract() != 0. || !(1.0..=3.).contains(&n) {
            return Self::invalid();
        }
        let mut term = Term {
            coefficient: 1.,
            basis: [0; 3],
        };
        let Some(b) = term.basis.get_mut(axis) else {
            return Self::invalid();
        };
        *b = n as u8 + offset;
        let mut s = Self::default();
        s.push(term);
        s
    }
    fn append(mut self, rhs: Self, sign: f64) -> Self {
        let Some(terms) = rhs.terms() else {
            return Self::invalid();
        };
        if self.angle.is_some() {
            return Self::invalid();
        }
        for t in terms {
            self.push(Term {
                coefficient: sign * t.coefficient,
                ..*t
            });
        }
        self
    }
}
impl Trig for Series {
    fn constant(x: f64) -> Self {
        let mut s = Self::default();
        s.push(Term {
            coefficient: x,
            basis: [0; 3],
        });
        s
    }
    fn sin(self) -> Self {
        self.harmonic(0)
    }
    fn cos(self) -> Self {
        self.harmonic(3)
    }
}
impl std::ops::Add for Series {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        self.append(rhs, 1.)
    }
}
impl std::ops::Sub for Series {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        self.append(rhs, -1.)
    }
}
impl std::ops::Mul for Series {
    type Output = Self;
    fn mul(self, rhs: Self) -> Self {
        if let (Some((i, v)), Some(x)) = (self.angle, rhs.constant_value()) {
            return Self::angle(i, x * v);
        }
        if let (Some((i, v)), Some(x)) = (rhs.angle, self.constant_value()) {
            return Self::angle(i, x * v);
        }
        let (Some(left), Some(right)) = (self.terms(), rhs.terms()) else {
            return Self::invalid();
        };
        let mut result = Self::default();
        for x in left {
            for y in right {
                let mut term = *x;
                for (u, v) in term.basis.iter_mut().zip(y.basis) {
                    if *u != 0 && v != 0 {
                        return Self::invalid();
                    }
                    *u = (*u).max(v);
                }
                term.coefficient *= y.coefficient;
                result.push(term);
            }
        }
        result
    }
}
fn harmonics(name: &str) -> Option<Vec<f32>> {
    let field = crate::structures::evaluator::<Series>(name)?;
    let [x, y, z] = [0, 1, 2].map(|i| Series::angle(i, 1.));
    let expansion = field(x, y, z);
    let mut data = Vec::new();
    for term in expansion.terms()? {
        data.push(term.coefficient as f32);
        data.extend(term.basis.map(f32::from));
    }
    (!data.is_empty()).then_some(data)
}

fn kernel(
    layer: &super::Layer,
    tile: Option<&crate::structures::porosity::Field>,
) -> Option<(f32, Vec<f32>)> {
    if let Some(tile) = tile {
        // A finite pore field can have exactly 16³ samples too. Only a
        // periodic tile wraps at two pitches and stores X contiguously.
        let code = if let Some(grid) = &tile.1 {
            if grid.shape.iter().any(|n| !(2..=128).contains(n))
                || tile.0.len() != grid.shape.iter().product::<usize>()
            {
                return None;
            }
            38.
        } else if tile.0.len() == 4096 {
            29.
        } else {
            return None;
        };
        let mut data = Vec::new();
        data.try_reserve_exact(tile.0.len()).ok()?;
        data.extend(tile.0.iter().map(|v| *v as f32));
        return data.iter().all(|v| v.is_finite()).then_some((code, data));
    }
    let code = match (layer.family.as_str(), layer.pattern.as_str()) {
        ("tpms", name) => return Some((8., harmonics(name)?)),
        ("truss", "BCC") => 11.,
        ("truss", "Cubic") => 12.,
        ("truss", "FCC" | "Tetrahedral Truss") => 13.,
        ("truss", name @ ("Diamond Truss" | "Kelvin Cell")) => {
            let edges = crate::structures::truss::segments(name)?;
            let data = edges
                .flat_map(|(middle, delta)| middle.into_iter().chain(delta))
                .map(|v| v as f32)
                .collect();
            return Some((39., data));
        }
        ("truss", "BCC-Z") => 14.,
        ("truss", "FCC-Z") => 15.,
        ("truss", "Octet") => 16.,
        ("truss", "Kelvin") => 17.,
        ("truss", "Re-entrant") => 18.,
        ("truss", "Pyramidal Lattice") => 19.,
        ("truss", "X-Braced Cubic") => 20.,
        ("truss", "Octet Truss") => 21.,
        ("truss", "Rhombic Dodecahedron") => 22.,
        ("truss", "Kagome-type Lattice") => 23.,
        ("truss", "Chiral auxetic") => 24.,
        ("truss", "Diamond") => 25.,
        ("truss", "Beam graph") => {
            let graph = &layer.design.cage;
            if graph.is_empty() {
                return Some((28., vec![0.]));
            }
            if !graph.len().is_multiple_of(6) || graph.len() > 192 {
                return None;
            }
            return Some((28., graph.iter().map(|n| f32::from(*n) * 0.01).collect()));
        }
        ("porous", "Centroidal Voronoi") => 26.,
        ("porous", "Weighted Voronoi") => 27.,
        ("porous", "Voronoi") => 31.,
        ("porous", "Open cell") => 32.,
        ("porous", "Closed cell") => 33.,
        ("porous", "Stochastic") => 34.,
        ("porous", "Voronoi Cell") => 35.,
        ("porous", "Advanced Voronoi") => {
            return Some((
                36.,
                crate::structures::catalog::SITES
                    .into_iter()
                    .flatten()
                    .map(|v| v as f32)
                    .collect(),
            ));
        }
        ("porous", "Stochastic Foam") => 37.,
        _ => return None,
    };
    Some((code, vec![0.]))
}

// A 21-word material header can carry either a pair of calibrated
// thresholds or a finite grid transform. Never silently substitute the
// fixed-thickness field or the periodic solver for missing metadata.
fn material_options(
    layer: &super::Layer,
    tile: Option<&crate::structures::porosity::Field>,
    limits: Option<[f64; 2]>,
) -> Option<Vec<f32>> {
    let studio = &layer.design.studio;
    let finite = tile.and_then(|t| t.1.as_ref());
    if (studio.density != 0.) != limits.is_some()
        || studio.reference_pores.is_some() != finite.is_some()
    {
        return None;
    }
    let mut options = Vec::new();
    if let Some(pair) = limits {
        if tile.is_some() || !matches!(layer.family.as_str(), "tpms" | "truss") {
            return None;
        }
        options.extend(pair.map(|v| v as f32));
    } else if let Some(field) = finite {
        options.extend(field.shape.map(|n| n as f32));
        options.extend(field.scale.map(|v| v as f32));
        options.extend(field.offset.map(|v| v as f32));
        options.push(field.radius as f32);
    }
    options.iter().all(|v| v.is_finite()).then_some(options)
}

// Singular projections and ambiguous near-surface signs return zero and
// are recomputed by the f64 reference field in generate().
pub(in crate::structures) fn sheet(
    layer: &super::Layer,
    grid: &Grid,
    low: [f64; 3],
    span: [f64; 3],
    tile: Option<&crate::structures::porosity::Field>,
    limits: Option<[f64; 2]>,
    values: &mut [f64],
) -> bool {
    if layer.skin != 0.
        || layer.start != 0.
        || layer.end != 100.
        || !layer.blend.is_empty()
        || layer.design.variation.is_some()
        || !layer.design.operation.is_empty()
    {
        return false;
    }
    let Some(device) = device(values.len()) else {
        return false;
    };
    let Some(options) = material_options(layer, tile, limits) else {
        return false;
    };
    let Some((op, basis)) = kernel(layer, tile) else {
        return false;
    };
    let (axis, length) = match layer.axis.as_str() {
        "X" | "-X" => (0., span[0]),
        "Y" | "-Y" => (1., span[1]),
        "Z" | "-Z" => (2., span[2]),
        _ => return false,
    };
    let reverse = if layer.axis.starts_with('-') { 1. } else { 0. };
    let grade = match layer.grading.as_str() {
        "Smooth" => 1.,
        "Quadratic" => 2.,
        _ => 0.,
    };
    let phase = match layer.phase.as_str() {
        "Positive" => 1.,
        "Negative" => -1.,
        _ => 0.,
    };
    let (sin, cos) = crate::det::sin_cos(layer.angle);
    let [nx, ny, _] = grid.n;
    let plane = nx * ny;
    let rows = 16_777_216 / plane;
    if rows == 0 {
        return false;
    }
    for (i, part) in values.chunks_mut(plane * rows).enumerate() {
        let offset = super::combine(grid.point(i * rows * plane), low, |a, b| a - b);
        // Bound f32 drift from coordinate translation, rotation and folding.
        let extent = offset
            .into_iter()
            .zip(grid.spacing)
            .zip([nx, ny, part.len().div_ceil(plane)])
            .map(|((start, spacing), count)| start.abs() + spacing.abs() * count as f64)
            .fold(layer.pitch, f64::max);
        if extent * 32. * f64::from(f32::EPSILON) > grid.step * 0.005 {
            return false;
        }
        let mut h = vec![0., nx as f32, ny as f32];
        h.extend(grid.spacing.map(|s| s as f32));
        h.push(op);
        h.extend(offset.map(|v| v as f32));
        h.extend([
            layer.pitch as f32,
            layer.level as f32,
            layer.thickness as f32 * 0.5,
            axis,
            length as f32,
            reverse,
            grade,
            (layer.gradient / 100.) as f32,
            sin as f32,
            cos as f32,
            phase,
        ]);
        h.extend_from_slice(&options);
        if !h.iter().all(|v| v.is_finite()) || !dispatch(&*device, &h, &basis, &[0.], part) {
            return false;
        }
    }
    true
}
#[derive(Clone, Copy)]
pub(in crate::structures) enum Job<'a> {
    Shape(Primitive),
    Grid(&'a Volume, Option<(&'a Volume, Boolean)>),
}
impl Job<'_> {
    pub(in crate::structures) fn run(
        self,
        grid: &Grid,
        field: &Field<'_>,
        out: &mut [f64],
    ) -> bool {
        if out.len() > 16_777_216 {
            let [nx, ny, _] = grid.n;
            let plane = nx * ny;
            let rows = 16_777_216 / plane;
            if rows == 0 {
                return false;
            }
            for (i, part) in out.chunks_mut(rows * plane).enumerate() {
                let piece = Grid {
                    first: grid.first + i * rows,
                    n: [nx, ny, part.len() / plane],
                    ..*grid
                };
                if part.len() < 32768 && settings().0 != Backend::Gpu {
                    super::sample(field, &piece, part);
                } else if !self.run(&piece, field, part) {
                    return false;
                }
            }
            return true;
        }
        let Some(device) = device(out.len()) else {
            return false;
        };
        let [nx, ny, _] = grid.n;
        let [x, y, z] = grid.point(0);
        let offset = |p: Vec3| [(p.x - x) as f32, (p.y - y) as f32, (p.z - z) as f32];
        let mut h = vec![0., nx as f32, ny as f32];
        h.extend(grid.spacing.map(|a| a as f32));
        let mut first = &[0.][..];
        let mut second = &[0.][..];
        // Agree with the CPU field, which measures an unmodified primitive exactly.
        let job = match self {
            Self::Grid(
                Volume {
                    exact: Some(shape), ..
                },
                None,
            ) => Self::Shape(*shape),
            job => job,
        };
        match job {
            Self::Shape(shape) => match shape {
                Primitive::Block { low, size } => {
                    h.push(4.);
                    h.extend(offset(low));
                    h.extend([size.x as f32, size.y as f32, size.z as f32]);
                }
                Primitive::Ball { center, radius } => {
                    h.push(5.);
                    h.extend(offset(center));
                    h.push(radius as f32);
                }
                Primitive::Ring {
                    center,
                    major,
                    minor,
                } => {
                    h.push(6.);
                    h.extend(offset(center));
                    h.extend([major as f32, minor as f32]);
                }
                Primitive::Frustum {
                    base,
                    axis,
                    bottom,
                    top,
                    height,
                } => {
                    h.push(7.);
                    h.extend(offset(base));
                    h.extend([
                        bottom as f32,
                        top as f32,
                        height as f32,
                        axis.x as f32,
                        axis.y as f32,
                        axis.z as f32,
                    ]);
                }
            },
            Self::Grid(a, b) => {
                h.push(match b {
                    None => 0.,
                    Some((_, Boolean::Union)) => 1.,
                    Some((_, Boolean::Difference)) => 2.,
                    Some((_, Boolean::Intersection)) => 3.,
                });
                for v in std::iter::once(a).chain(b.map(|(v, _)| v)) {
                    if v.n.iter().any(|&n| n > 16_777_216) {
                        return false;
                    }
                    h.extend(offset(Vec3::from(v.origin)));
                    h.extend(v.spacing.map(|a| a as f32));
                    h.extend(v.n.map(|a| a as f32));
                }
                first = &a.data;
                if let Some((b, _)) = b {
                    second = &b.data;
                }
            }
        }
        if !h.iter().all(|x| x.is_finite()) || !dispatch(&*device, &h, first, second, out) {
            return false;
        }
        // Resolve near-zero signs in f64, including near-tangencies and sharp edges.
        let epsilon = grid.step * 0.002;
        for (i, v) in out.iter_mut().enumerate() {
            if !v.is_finite() {
                return false;
            }
            if v.abs() < epsilon {
                *v = field(grid.point(i));
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::structures::{FieldGradient, patterns, porosity, supported_fields, tests::layer};

    #[test]
    fn voxel_dispatch_density_requires_the_stock_thresholds() {
        for family in ["tpms", "truss"] {
            for name in patterns(family) {
                let mut l = layer(family, name);
                l.design.studio.density = 30.;
                l.design.studio.density_end = 60.;
                assert!(material_options(&l, None, None).is_none());
                assert!(material_options(&l, None, Some([0., f64::MAX])).is_none());
                let pair = material_options(&l, None, Some([-0.31, 0.42])).unwrap();
                assert_eq!(pair, [-0.31, 0.42]);
                let (op, basis) = kernel(&l, None).unwrap_or_else(|| panic!("{name}"));
                if matches!(name, "Diamond Truss" | "Kelvin Cell") {
                    assert_eq!(op, 39.);
                    assert!(!basis.is_empty());
                    assert_eq!(
                        basis.len(),
                        crate::structures::truss::segments(name).unwrap().count() * 6
                    );
                }
            }
        }
    }

    #[test]
    fn voxel_dispatch_finite_pores_do_not_wrap_like_equal_sized_tiles() {
        let mut l = layer("porous", "Gaussian Random Field");
        l.design.studio.porous = Some([42, 1, 30, 150]);
        let field = |l: &crate::structures::Layer| {
            porosity::for_layer(l, [4.; 3], [0.; 3], None)
                .unwrap()
                .unwrap()
        };
        let tile = field(&l);
        assert_eq!(kernel(&l, Some(&tile)).unwrap().0, 29.);
        l.design.studio.reference_pores = Some([16, 32768]);
        assert!(material_options(&l, Some(&tile), None).is_none());
        let mut finite = field(&l);
        assert_eq!(tile.0.len(), finite.0.len());
        assert_eq!(kernel(&l, Some(&finite)).unwrap().0, 38.);
        let data = material_options(&l, Some(&finite), None).unwrap();
        assert_eq!(data.len(), 10);
        assert_eq!(&data[..3], &[16.; 3]);
        finite.0.pop();
        assert!(kernel(&l, Some(&finite)).is_none());
    }

    #[test]
    fn voxel_dispatch_fourier_terms_preserve_all_host_fields() {
        // Evaluate the uploaded coefficient list independently. Test the
        // derivative in each direction even when a trigonometric factor is
        // exactly zero, where a logarithmic derivative would be undefined.
        for (name, host) in supported_fields::<FieldGradient>() {
            let terms = harmonics(name).unwrap();
            for p in [[0., 0., 0.], [-0.77, 1.2, 0.39], [2.11, 1.55, 3.89]] {
                let args = p.map(|value| FieldGradient {
                    value,
                    partials: [0.; 3],
                });
                let [mut x, mut y, mut z] = args;
                x.partials[0] = 1.;
                y.partials[1] = 1.;
                z.partials[2] = 1.;
                let reference = host(x, y, z);
                let mut actual = [0.; 4];
                for &[coefficient, a, b, c] in terms.as_chunks::<4>().0 {
                    let basis = |n: f32, t: f64| {
                        if n == 0. {
                            return (1., 0.);
                        }
                        let k = f64::from(if n <= 3. { n } else { n - 3. });
                        let (slope, value) = crate::det::sin_cos(k * t);
                        if n <= 3. {
                            (slope, k * value)
                        } else {
                            (value, -k * slope)
                        }
                    };
                    let (u, du) = basis(a, p[0]);
                    let (v, dv) = basis(b, p[1]);
                    let (w, dw) = basis(c, p[2]);
                    for (dst, factor) in
                        actual
                            .iter_mut()
                            .zip([u * v * w, du * v * w, u * dv * w, u * v * dw])
                    {
                        *dst += f64::from(coefficient) * factor;
                    }
                }
                let [i, j, k] = reference.partials;
                for (lhs, rhs) in actual.into_iter().zip([reference.value, i, j, k]) {
                    // Quantization of coefficients to f32, including harmonics up to order 3.
                    assert!((lhs - rhs).abs() < 2e-6, "{name}: {p:?}: {lhs} vs {rhs}");
                }
            }
        }
        let x = Series::angle(0, 1.).sin();
        assert!((x * x).terms().is_none());
        assert!(Series::angle(1, 4.).cos().terms().is_none());
    }
}
