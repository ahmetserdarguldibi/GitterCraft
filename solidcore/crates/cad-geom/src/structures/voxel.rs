//! Grid operands are retained separately from their display triangles.
//! Positive samples denote material. Off-grid queries use trilinear interpolation.
#[path = "compute.rs"]
pub mod compute;
pub use compute::{Dispatch, PROGRAM, install};
#[path = "dual.rs"]
mod dual;
#[path = "fields.rs"]
mod fields;
#[path = "fragments.rs"]
mod fragments;
pub use fields::{block, draft, loft, reach, revolve, sweep};
mod mesh_stock;
mod samples;
mod streamed;
pub use streamed::{SurfaceStore, generate_to_store};
#[path = "opening.rs"]
mod opening;
use super::{Grid, Layer, Output, Point, combine, generate};
use crate::Aabb3;
pub use mesh_stock::{from_mesh, import_thickness, weave_envelope};

pub(super) type Field<'a> = dyn Fn(Point) -> f64 + Sync + 'a;

#[derive(Debug, Default)]
/// Sampled scalar grid with a one-node exterior border.
pub struct Volume {
    /// Physical bounds of the input stock, in millimetres.
    pub bounds: Aabb3,
    pub(super) origin: Point,
    pub(super) spacing: Point,
    pub(super) n: [usize; 3],
    pub(super) data: samples::Samples,
    patches: std::sync::OnceLock<Patches>,
    /// The analytic solid these samples came from, while it is unmodified.
    pub(super) exact: Option<Primitive>,
}

pub(super) struct Builder<'a> {
    pub stock_only: bool,
    pub step: f64,
    pub field: Option<&'a Field<'a>>,
    pub unit_lipschitz: bool,
    pub fixed: bool,
    pub(super) job: Option<compute::Job<'a>>,
    pub grid: Volume,
}

// A distance field changes by at most the distance travelled. If the
// entire octant is outside the clamped band, a single value fills it.
// Subdivide only at the boundary. Arbitrary resampled fields do not
// have this bound and use the general row evaluator below.
pub(super) fn octants(
    field: &Field<'_>,
    grid: &Grid,
    values: &mut [f64],
    lo: [usize; 3],
    hi: [usize; 3],
) -> Result<(), &'static str> {
    let [nx, ny, _] = grid.n;
    let index = |[x, y, z]: [usize; 3]| x + nx * (y + ny * z);
    let [x, y, z] = lo;
    let [u, v, w] = hi;
    let mid = [x + (u - x) / 2, y + (v - y) / 2, z + (w - z) / 2];
    let p = grid.point(index(mid));
    let corner = grid.point(index(lo));
    let r = combine(p, corner, |a, b| (a - b) * (a - b))
        .iter()
        .sum::<f64>()
        .sqrt();
    let d = field(p);
    let fill = d.abs() > r + grid.step;
    if fill || (u - x) * (v - y) * (w - z) <= 64 {
        for k in z..w {
            for j in y..v {
                let start = index([x, j, k]);
                let row = values
                    .get_mut(start..start + (u - x))
                    .ok_or(super::MEMORY)?;
                if fill {
                    row.fill(d.signum() * grid.step);
                } else {
                    for (i, value) in row.iter_mut().enumerate() {
                        *value = field(grid.point(start + i));
                    }
                }
            }
        }
    } else {
        let [a, b, c] = mid;
        for (i, ii) in [(x, a), (a, u)] {
            for (j, jj) in [(y, b), (b, v)] {
                for (k, kk) in [(z, c), (c, w)] {
                    if i < ii && j < jj && k < kk {
                        octants(field, grid, values, [i, j, k], [ii, jj, kk])?;
                    }
                }
            }
        }
    }
    Ok(())
}

pub(super) fn sample(field: &Field<'_>, grid: &Grid, values: &mut [f64]) {
    #[cfg(not(target_arch = "wasm32"))]
    if values.len() >= 32768 {
        use rayon::prelude::*;
        values
            .par_iter_mut()
            .enumerate()
            .for_each(|(i, v)| *v = field(grid.point(i)));
        return;
    }
    for (i, v) in values.iter_mut().enumerate() {
        *v = field(grid.point(i));
    }
}

#[derive(Clone, Copy)]
/// Material combination rule.
pub enum Boolean {
    /// Keep either field.
    Union,
    /// Remove the second field from the first.
    Difference,
    /// Keep their overlap.
    Intersection,
}

/// Each undirected edge needs exactly two uses, with opposite directions.
fn check_surface((points, faces): &Output) -> Result<(), &'static str> {
    // Bound scratch space independently of triangle count. Each directed
    // edge belongs to the band of its larger endpoint. Coarse face ranges
    // make this linear on slab-ordered meshes without reordering any faces.
    const BAND: usize = 16384;
    const GROUP: usize = 512;
    let mut ranges = Vec::new();
    ranges
        .try_reserve_exact(faces.len().div_ceil(GROUP))
        .map_err(|_| super::MEMORY)?;
    for group in faces.chunks(GROUP) {
        let (mut lo, mut hi) = (usize::MAX, 0);
        for &[a, b, c] in group {
            lo = lo.min(a.min(b).min(c) as usize / BAND);
            hi = hi.max(a.max(b).max(c) as usize / BAND);
            let [x, y, z] = [a, b, c].map(|i| {
                points
                    .get(i as usize)
                    .copied()
                    .ok_or("Missing voxel vertex")
            });
            // A unit-vector length tolerance is not an area tolerance. Compare
            // twice the area with roundoff at the squared edge scale instead.
            let (x, y, z) = (x?, y?, z?);
            check_area([x, y, z])?;
        }
        ranges.push((lo, hi));
    }
    let validate = |band: usize| {
        let mut edges = Vec::new();
        edges
            .try_reserve_exact(points.len().min(BAND) * 6)
            .map_err(|_| super::MEMORY)?;
        for (group, &(lo, hi)) in faces.chunks(GROUP).zip(&ranges) {
            if band < lo || band > hi {
                continue;
            }
            for &[a, b, c] in group {
                for (u, v) in [(a, b), (b, c), (c, a)] {
                    let h = u.max(v);
                    if h as usize / BAND != band {
                        continue;
                    }
                    edges.try_reserve(1).map_err(|_| super::MEMORY)?;
                    edges.push(
                        ((u64::from(h) % BAND as u64) << 33)
                            | (u64::from(u.min(v)) << 1)
                            | u64::from(u < v),
                    );
                }
            }
        }
        validate_band(edges)
    };
    let bands = points.len().div_ceil(BAND);
    #[cfg(not(target_arch = "wasm32"))]
    {
        use rayon::prelude::*;
        for start in (0..bands).step_by(8) {
            super::stop::point()?;
            (start..bands.min(start + 8))
                .into_par_iter()
                .try_for_each(validate)?;
        }
    }
    #[cfg(target_arch = "wasm32")]
    for i in 0..bands {
        validate(i)?;
    }
    Ok(())
}

fn check_area([x, y, z]: [cad_values::Vec3; 3]) -> Result<(), &'static str> {
    use crate::vec_geom::Vec3Geom;
    let (u, v) = (y - x, z - x);
    let area = u.cross(v).len();
    if !area.is_finite() || area <= 16. * f64::EPSILON * crate::det::powi(u.len().max(v.len()), 2) {
        return Err("Degenerate grid triangle");
    }
    Ok(())
}

fn validate_band(mut edges: Vec<u64>) -> Result<(), &'static str> {
    #[cfg(not(target_arch = "wasm32"))]
    rayon::slice::ParallelSliceMut::par_sort_unstable(edges.as_mut_slice());
    #[cfg(target_arch = "wasm32")]
    edges.sort_unstable();
    let mut prev = None;
    for pair in edges.chunks(2) {
        let &[a, b] = pair else {
            return Err("Open or inconsistently oriented grid surface");
        };
        if a & 1 != 0 || b & 1 == 0 {
            return Err("Open or inconsistently oriented grid surface");
        }
        if a | 1 != b || prev == Some(a) {
            return Err("Non-manifold grid edge");
        }
        prev = Some(a);
    }
    Ok(())
}

// One directed zero crossing per exposed sample edge. Adjacent columns
// can change elevation by one sample on a sloping grid surface.
type Patches = Vec<(i8, usize, usize, usize)>;

/// An unchanged sampled surface and optional per-corner display normals.
pub type DisplaySurface = (
    Vec<cad_values::Vec3>,
    Vec<[u32; 3]>,
    Option<Vec<[cad_values::Vec3; 3]>>,
);

impl Volume {
    /// Retain the exact sampled facets for picking and export. Smooth only
    /// their display normals, with crease preservation at rectangular yarns.
    pub fn display_surface(
        &self,
        (positions, triangles): Output,
        layers: &[Layer],
        available: Option<u64>,
    ) -> DisplaySurface {
        let level = crate::simplify::Level {
            positions,
            triangles,
            error: 0.,
        };
        let bytes = (level.triangles.len() as u64).saturating_mul(1024);
        let normals = if available.is_some_and(|free| bytes > free / 2) {
            None
        } else if layers.iter().all(|l| {
            matches!(
                l.family.as_str(),
                "network" | "weaven" | "tpms" | "truss" | "porous"
            ) && l.section != "Rectangle"
        }) && let Some(corners) = self.field_normals(
            &level.positions,
            &level.triangles,
            matches!(layers, [l] if l.family == "network" && l.section == "Round"),
        ) {
            Some(corners)
        } else {
            let normals = level.smoothed().normals;
            let (corners, rest) = normals.as_chunks::<3>();
            (rest.is_empty() && corners.len() == level.triangles.len()).then(|| corners.to_vec())
        };
        (level.positions, level.triangles, normals)
    }
    fn patches(&self) -> Result<&Patches, &'static str> {
        if let Some(map) = self.patches.get() {
            return Ok(map);
        }
        let [nx, ny, _] = self.n;
        let strides = [1, nx, nx * ny];
        let mut map = std::collections::HashMap::new();
        let mut queue = Vec::new();
        let mut id = 0;
        let inside = |i: usize| self.data.get(i).is_some_and(|v| *v > 0.);
        let edge = |i: usize, step: isize| {
            inside(i) && i.checked_add_signed(step).is_some_and(|k| !inside(k))
        };
        for (i, &value) in self.data.iter().enumerate() {
            if value <= 0. {
                continue;
            }
            for (axis, &stride) in strides.iter().enumerate() {
                for sign in [-1i8, 1] {
                    let dir = sign * (axis as i8 + 1);
                    if map.contains_key(&(i, dir)) || !edge(i, isize::from(sign) * stride as isize)
                    {
                        continue;
                    }
                    id += 1;
                    queue.try_reserve(1).map_err(|_| super::MEMORY)?;
                    queue.push((i, dir));
                    while let Some((j, dir)) = queue.pop() {
                        if map.contains_key(&(j, dir)) {
                            continue;
                        }
                        map.try_reserve(1).map_err(|_| super::MEMORY)?;
                        map.insert((j, dir), id);
                        queue.try_reserve(16).map_err(|_| super::MEMORY)?;
                        let axis = dir.unsigned_abs() as usize - 1;
                        let out = isize::from(dir.signum())
                            * *strides.get(axis).ok_or(super::MEMORY)? as isize;
                        for (other, &side) in strides.iter().enumerate() {
                            if other == axis {
                                continue;
                            }
                            for step in [-(side as isize), side as isize] {
                                for h in [0, -out, out] {
                                    if let Some(next) = j.checked_add_signed(step + h)
                                        && edge(next, out)
                                        && !map.contains_key(&(next, dir))
                                    {
                                        queue.push((next, dir));
                                    }
                                }
                                // A smooth slope can switch dominant axes. Both
                                // tangent diagonals stay inside there, unlike a
                                // sharp right-angle corner or a cylinder cap.
                                let turn = step.signum() as i8 * (other as i8 + 1);
                                if edge(j, step)
                                    && j.checked_add_signed(step - out).is_some_and(inside)
                                    && j.checked_add_signed(out - step).is_some_and(inside)
                                    && !map.contains_key(&(j, turn))
                                {
                                    queue.push((j, turn));
                                }
                            }
                        }
                    }
                }
            }
        }
        // Group crossings by directed column for logarithmic lookups,
        // even when the relief spans many source grid cells.
        let mut patches = Vec::new();
        patches
            .try_reserve_exact(map.len())
            .map_err(|_| super::MEMORY)?;
        for ((i, dir), id) in map {
            let axis = dir.unsigned_abs() as usize - 1;
            let stride = *strides.get(axis).ok_or(super::MEMORY)?;
            let column = i - (i / stride % *self.n.get(axis).ok_or(super::MEMORY)?) * stride;
            patches.push((dir, column, i, id));
        }
        patches.sort_unstable();
        let _ = self.patches.set(patches);
        self.patches.get().ok_or(super::MEMORY)
    }

    /// Resolve a picked position on the original scalar stock, independent
    /// of the triangulation and the resolution of subsequent operations.
    pub fn face_at(&self, p: Point) -> Result<usize, &'static str> {
        let [nx, ny, _] = self.n;
        let strides = [1, nx, nx * ny];
        let mut best = None;
        let mut limit = self.spacing.iter().map(|h| h * h).sum::<f64>();
        for &(dir, _, i, id) in self.patches()? {
            let axis = dir.unsigned_abs() as usize - 1;
            let j = i
                .checked_add_signed(
                    isize::from(dir.signum()) * *strides.get(axis).ok_or(super::MEMORY)? as isize,
                )
                .ok_or(super::MEMORY)?;
            let a = f64::from(*self.data.get(i).ok_or(super::MEMORY)?);
            let b = f64::from(*self.data.get(j).ok_or(super::MEMORY)?);
            let mut q = [
                (i % nx) as f64,
                (i / nx % ny) as f64,
                (i / (nx * ny)) as f64,
            ];
            *q.get_mut(axis).ok_or(super::MEMORY)? += f64::from(dir.signum()) * a / (a - b);
            let x = combine(
                self.origin,
                combine(q, self.spacing, |u, h| u * h),
                |o, d| o + d,
            );
            let distance = combine(x, p, |a, b| crate::det::powi(a - b, 2))
                .iter()
                .sum::<f64>();
            if distance < limit || (distance == limit && best.is_some_and(|old| id < old)) {
                limit = distance;
                best = Some(id);
            }
        }
        best.ok_or("Reselect a point on the grid surface")
    }

    /// The trilinear field is linear between successive planes on an axis ray.
    pub(super) fn texture_crossings(
        &self,
        origin: Point,
        axis: usize,
    ) -> Option<Vec<(f64, Option<usize>)>> {
        let h = *self.spacing.get(axis)?;
        let start = *self.origin.get(axis)?;
        let mut p = origin;
        let mut hits = Vec::new();
        let mut prev = -h;
        for k in 0..*self.n.get(axis)? {
            let pos = start + k as f64 * h;
            *p.get_mut(axis)? = pos;
            let value = self.sample(p);
            if (prev > 0.) != (value > 0.) {
                let at = pos - h * value / (value - prev);
                let dir = (axis as i8 + 1) * if value > 0. { -1 } else { 1 };
                *p.get_mut(axis)? = at;
                hits.try_reserve(1).ok()?;
                hits.push((at - origin.get(axis)?, self.surface_id(p, dir)));
            }
            prev = value;
        }
        Some(hits)
    }

    pub(super) fn surface_id(&self, p: Point, dir: i8) -> Option<usize> {
        let map = self.patches.get()?;
        let axis = (dir.unsigned_abs() as usize).checked_sub(1)?;
        let mut q = combine(
            combine(p, self.origin, |x, o| x - o),
            self.spacing,
            |x, h| (x / h).round(),
        );
        let center = q
            .get(axis)?
            .clamp(0., self.n.get(axis)?.checked_sub(1)? as f64) as usize;
        *q.get_mut(axis)? = 0.;
        if q.iter().zip(self.n).any(|(&i, n)| i < 0. || i >= n as f64) {
            return None;
        }
        let [nx, ny, _] = self.n;
        let [x, y, z] = q.map(|v| v as usize);
        let column = x + nx * (y + ny * z);
        let index = column + center * *[1, nx, nx * ny].get(axis)?;
        let k = map.partition_point(|&(d, c, i, _)| (d, c, i) < (dir, column, index));
        [map.get(k), k.checked_sub(1).and_then(|j| map.get(j))]
            .into_iter()
            .flatten()
            .filter(|&&(d, c, _, _)| (d, c) == (dir, column))
            .min_by_key(|entry| entry.2.abs_diff(index))
            .map(|entry| entry.3)
    }

    /// Fraction of interior sample sites containing material. Excludes
    /// the artificial one-node exterior used by the contour extractor.
    pub fn material_fraction(&self) -> Option<f64> {
        let [nx, ny, nz] = self.n;
        if self.n.iter().any(|n| *n < 3) {
            return None;
        }
        let mut count = 0usize;
        for k in 1..nz - 1 {
            for j in 1..ny - 1 {
                let start = (k * ny + j) * nx;
                count += self
                    .data
                    .get(start + 1..start + nx - 1)?
                    .iter()
                    .filter(|v| **v > 0.)
                    .count();
            }
        }
        Some(count as f64 / ((nx - 2) * (ny - 2) * (nz - 2)) as f64)
    }

    /// Contiguous material lengths on the three axes through an interior
    /// point. These chords are not the global minimum wall thickness.
    pub fn chords(&self, p: Point) -> Option<Point> {
        if p.iter().any(|x| !x.is_finite()) || self.sample(p) <= 0. {
            return None;
        }
        let mut lengths = [0.; 3];
        for (axis, length) in lengths.iter_mut().enumerate() {
            let h = *self.spacing.get(axis)?;
            let x = *p.get(axis)?;
            let origin = *self.origin.get(axis)?;
            for sign in [-1., 1.] {
                let index = (x - origin) / h;
                let start = if sign < 0. {
                    index.ceil() - 1.
                } else {
                    index.floor() + 1.
                };
                let mut prev = x;
                let mut value = self.sample(p);
                for i in 0..*self.n.get(axis)? {
                    let mut q = p;
                    let next = origin + h * (start + sign * i as f64);
                    *q.get_mut(axis)? = next;
                    let d = self.sample(q);
                    if d <= 0. {
                        *length += (prev + (next - prev) * value / (value - d) - x).abs();
                        break;
                    }
                    prev = next;
                    value = d;
                }
            }
        }
        Some(lengths)
    }

    /// Sample count and x-fastest stream, without expanding packed pages.
    pub fn scalar_samples(&self) -> (usize, impl Iterator<Item = f32> + '_) {
        (self.data.len(), self.data.values())
    }

    /// NRRD scalar samples in x-fastest order, millimetres and positive inside.
    pub fn nrrd(&self) -> Result<Vec<u8>, &'static str> {
        let mut out = self.nrrd_header();
        out.try_reserve_exact(self.data.len().checked_mul(4).ok_or(super::MEMORY)?)
            .map_err(|_| super::MEMORY)?;
        for v in self.data.values() {
            out.extend_from_slice(&v.to_le_bytes());
        }
        Ok(out)
    }

    /// Prefix for streaming the unmodified grid in little-endian sample order.
    pub fn nrrd_header(&self) -> Vec<u8> {
        let [x, y, z] = self.n;
        let [a, b, c] = self.origin;
        let [u, v, w] = self.spacing;
        format!("NRRD0005\ntype: float\ndimension: 3\nspace dimension: 3\nsizes: {x} {y} {z}\nspace directions: ({u},0,0) (0,{v},0) (0,0,{w})\nspace units: \"mm\" \"mm\" \"mm\"\nspace origin: ({a},{b},{c})\nendian: little\nencoding: raw\nmaterial:=positive\n\n").into_bytes()
    }

    /// Resample a rigid transformation by inverse mapping.
    pub fn transformed(
        &self,
        m: &crate::affine::Matrix,
        inverse: &crate::affine::Matrix,
        step: f64,
        available: Option<u64>,
    ) -> Result<(Self, Output), &'static str> {
        let bounds = self
            .bounds
            .image_bounds(|p| super::Vec3::from(crate::affine::apply_point(m, [p.x, p.y, p.z])));
        build(
            bounds,
            &[],
            step,
            available,
            Some(&|p| self.sample(crate::affine::apply_point(inverse, p))),
            |_, _| None,
        )
    }

    /// Propagate the sampled distance to the boundary over 26 neighbours.
    /// This chamfer metric gives an approximate inner wall on curved surfaces.
    pub fn shell(
        &self,
        thickness: f64,
        step: f64,
        available: Option<u64>,
    ) -> Result<(Self, Output), &'static str> {
        if !thickness.is_finite() || thickness < step * 2. {
            return Err("Use at least two grid intervals for the wall");
        }
        let [nx, ny, _] = self.n;
        let n = self.data.len();
        let headroom = available.unwrap_or(512 << 20);
        if n as u64 > headroom / 32 {
            return Err(super::MEMORY);
        }
        let mut distances = super::filled(n, f32::INFINITY)?;
        for (out, &v) in distances.iter_mut().zip(&self.data) {
            if v <= 0. {
                *out = v;
            }
        }
        let mut forward = Vec::new();
        let [a, b, c] = self.spacing;
        for x in -1..=1isize {
            for y in -1..=1isize {
                for z in -1..=1isize {
                    let delta = x + y * nx as isize + z * (nx * ny) as isize;
                    if delta > 0 {
                        let length = (crate::det::powi(a * x as f64, 2)
                            + crate::det::powi(b * y as f64, 2)
                            + crate::det::powi(c * z as f64, 2))
                        .sqrt();
                        forward.push((delta as usize, length as f32));
                    }
                }
            }
        }
        // The outer plane of every axis is negative. Every positive node has all neighbours.
        for reverse in [false, true] {
            for j in 0..n {
                let i = if reverse { n - 1 - j } else { j };
                let mut d = *distances.get(i).ok_or(super::MEMORY)?;
                if d <= 0. {
                    continue;
                }
                for &(offset, h) in &forward {
                    let k = if reverse {
                        i.checked_add(offset)
                    } else {
                        i.checked_sub(offset)
                    };
                    if let Some(&v) = k.and_then(|k| distances.get(k)) {
                        let candidate = if v <= 0. {
                            self.data.get(i).copied().unwrap_or(0.).min(h)
                        } else {
                            v + h
                        };
                        d = d.min(candidate);
                    }
                }
                *distances.get_mut(i).ok_or(super::MEMORY)? = d;
            }
        }
        if !distances.iter().any(|&d| f64::from(d) > thickness) {
            return Err("No space for the inner cavity");
        }
        for (d, &v) in distances.iter_mut().zip(&self.data) {
            *d = v.min(thickness as f32 - *d);
        }
        let wall = Volume {
            data: distances.into(),
            patches: std::sync::OnceLock::default(),
            n: self.n,
            bounds: self.bounds,
            origin: self.origin,
            spacing: self.spacing,
            exact: None,
        };
        wall.structure(&[], step, Some(headroom.saturating_sub(n as u64 * 4)))
    }

    /// Interpolate at a point in millimetres. Positive denotes material.
    pub fn sample(&self, point: Point) -> f64 {
        let q = combine(
            combine(point, self.origin, |x, o| x - o),
            self.spacing,
            |d, h| d / h,
        );
        let exterior = -self.spacing[0].max(self.spacing[1]).max(self.spacing[2]);
        if q.iter()
            .zip(self.n)
            .any(|(&p, n)| p < 0. || p >= n.saturating_sub(1) as f64)
        {
            return exterior;
        }
        let [x, y, z] = q.map(|p| p as usize);
        let [u, v, w] = q.map(f64::fract);
        let [nx, ny, _] = self.n;
        let at = |i| self.data.value(i).map_or(exterior, f64::from);
        let lerp = |a, b, t| a + (b - a) * t;
        let row = |i| lerp(at(i), at(i + 1), u);
        let plane = |i| lerp(row(i), row(i + nx), v);
        let i = x + nx * (y + ny * z);
        lerp(plane(i), plane(i + nx * ny), w)
    }

    /// Depth inside the stock. An unmodified primitive is measured exactly, so
    /// a structure is trimmed by its real faces. Interpolating the samples
    /// would bevel every sharp stock edge by one coarse stock cell.
    pub(super) fn depth(&self, point: Point) -> f64 {
        self.exact
            .map_or_else(|| self.sample(point), |shape| shape.depth(point))
    }

    /// Outward lighting normals for round yarns. A centred difference over
    /// one sample on either side avoids bias from tetrahedral diagonals.
    pub fn yarn_normals(
        &self,
        points: &[cad_values::Vec3],
        faces: &[[u32; 3]],
    ) -> Option<Vec<[cad_values::Vec3; 3]>> {
        self.field_normals(points, faces, false)
    }

    fn field_normals(
        &self,
        points: &[cad_values::Vec3],
        faces: &[[u32; 3]],
        round_yarn: bool,
    ) -> Option<Vec<[cad_values::Vec3; 3]>> {
        use crate::vec_geom::Vec3Geom;
        use cad_values::Vec3;
        let (low, high) = (
            <[f64; 3]>::from(self.bounds.min),
            <[f64; 3]>::from(self.bounds.max),
        );
        // The trimmed face a coordinate lies on: -1 at the lower bound, 1 at the upper.
        let side = |v: f64, axis: usize| -> i8 {
            let (Some(&a), Some(&b), Some(&h)) =
                (low.get(axis), high.get(axis), self.spacing.get(axis))
            else {
                return 0;
            };
            i8::from((v - b).abs() < 0.1 * h) - i8::from((v - a).abs() < 0.1 * h)
        };
        let mut directions = Vec::new();
        directions.try_reserve_exact(points.len()).ok()?;
        for p in points {
            let [hx, hy, hz] = self.spacing;
            // On a trimmed face, read the pattern just inside it. At the rim itself the
            // difference would average the cut with the pattern and blur a sharp edge.
            let inward = |v: f64, axis: usize, h: f64| v - f64::from(side(v, axis)) * 1.5 * h;
            let [x, y, z] = [inward(p.x, 0, hx), inward(p.y, 1, hy), inward(p.z, 2, hz)];
            directions.push(
                Vec3::new(
                    (self.sample([x - hx, y, z]) - self.sample([x + hx, y, z])) / hx,
                    (self.sample([x, y - hy, z]) - self.sample([x, y + hy, z])) / hy,
                    (self.sample([x, y, z - hz]) - self.sample([x, y, z + hz])) / hz,
                )
                .normalized(),
            );
        }
        let mut normals = Vec::new();
        normals.try_reserve_exact(faces.len()).ok()?;
        for &[i, j, k] in faces {
            let [a, b, c] = [i, j, k].map(|index| index as usize);
            let p = *points.get(a)?;
            let (q, r) = (*points.get(b)?, *points.get(c)?);
            let face = (q - p).cross(r - p).normalized();
            let cut = [[p.x, q.x, r.x], [p.y, q.y, r.y], [p.z, q.z, r.z]]
                .into_iter()
                .enumerate()
                .any(|(axis, v)| {
                    let [a, b, c] = v.map(|v| side(v, axis));
                    a != 0 && a == b && b == c
                });
            let at = |index: usize| {
                if cut {
                    return face;
                }
                let normal = face?;
                // An axis-aligned triangle on a round yarn is not a planar
                // patch. Share its gradient with the neighbouring triangles.
                if !round_yarn
                    && normal.x.abs().max(normal.y.abs()).max(normal.z.abs()) > 0.999999999
                {
                    return Some(normal);
                }
                directions
                    .get(index)
                    .copied()
                    .flatten()
                    .filter(|v| v.x * normal.x + v.y * normal.y + v.z * normal.z > 0.15)
                    .or(face)
            };
            normals.push([at(a)?, at(b)?, at(c)?]);
        }
        Some(normals)
    }

    /// Origin, pitch, dimensions and X-fastest signed samples.
    pub fn grid(&self) -> (Point, Point, [usize; 3], &[f32]) {
        (self.origin, self.spacing, self.n, &self.data)
    }

    /// Compose regional structural layers over the original scalar stock.
    pub fn structure(
        &self,
        layers: &[Layer],
        step: f64,
        available: Option<u64>,
    ) -> Result<(Self, Output), &'static str> {
        self.structure_at(layers, step, available, false)
    }

    /// Explicit design spacing overrides the automatic refinement heuristic.
    pub fn structure_at(
        &self,
        layers: &[Layer],
        step: f64,
        available: Option<u64>,
        fixed: bool,
    ) -> Result<(Self, Output), &'static str> {
        compute_grid(
            self.bounds,
            layers,
            step,
            available,
            &|p| self.depth(p),
            compute::Job::Grid(self, None),
            fixed,
        )
    }

    /// Combine two scalar fields at the requested resolution.
    pub fn boolean(
        &self,
        other: &Self,
        op: Boolean,
        step: f64,
        available: Option<u64>,
    ) -> Result<(Self, Output), &'static str> {
        let bounds = match op {
            Boolean::Union => self.bounds.union(&other.bounds),
            _ => self.bounds,
        };
        let field = |p| {
            let (a, b) = (self.sample(p), other.sample(p));
            match op {
                Boolean::Union => a.max(b),
                Boolean::Difference => a.min(-b),
                Boolean::Intersection => a.min(b),
            }
        };
        compute_grid(
            bounds,
            &[],
            step,
            available,
            &field,
            compute::Job::Grid(self, Some((other, op))),
            false,
        )
    }
}

/// Closed analytic tools evaluated directly on lattice sites.
#[derive(Clone, Copy, Debug)]
pub enum Primitive {
    /// Axis-aligned rectangular solid.
    Block {
        /// Lower corner.
        low: cad_values::Vec3,
        /// Lengths along the world axes.
        size: cad_values::Vec3,
    },
    /// Solid sphere.
    Ball {
        /// Sphere center.
        center: cad_values::Vec3,
        /// Sphere radius.
        radius: f64,
    },
    /// Torus around the Z axis.
    Ring {
        /// Ring center.
        center: cad_values::Vec3,
        /// Centerline radius.
        major: f64,
        /// Tube radius.
        minor: f64,
    },
    /// Circular cylinder, cone or truncated cone.
    Frustum {
        /// Center of the bottom cap.
        base: cad_values::Vec3,
        /// Unit vector pointing towards the top cap.
        axis: cad_values::Vec3,
        /// Bottom radius.
        bottom: f64,
        /// Top radius.
        top: f64,
        /// Axial length.
        height: f64,
    },
}

impl Primitive {
    /// Signed depth below the surface, positive inside the solid.
    pub(super) fn depth(self, v: Point) -> f64 {
        use crate::vec_geom::Vec3Geom;
        use cad_values::Vec3;
        let p = Vec3::from(v);
        match self {
            Self::Block { low, size } => {
                let d = p - low;
                d.x.min(size.x - d.x)
                    .min(d.y.min(size.y - d.y))
                    .min(d.z.min(size.z - d.z))
            }
            Self::Ball { center, radius } => radius - (p - center).len(),
            Self::Ring {
                center,
                major,
                minor,
            } => {
                let d = p - center;
                minor - crate::det::hypot(crate::det::hypot(d.x, d.y) - major, d.z)
            }
            Self::Frustum {
                base,
                axis,
                bottom,
                top,
                height,
            } => {
                let d = p - base;
                let z = d.dot(axis);
                let radial = (d - axis * z).len();
                let side = ((bottom - radial) * height + z * (top - bottom))
                    / crate::det::hypot(height, top - bottom);
                side.min(z).min(height - z)
            }
        }
    }

    /// The slope normalization keeps each field 1-Lipschitz for octant pruning.
    pub fn evaluate(
        self,
        step: f64,
        available: Option<u64>,
    ) -> Result<(Volume, Output), &'static str> {
        use crate::vec_geom::Vec3Geom;
        use cad_values::Vec3;
        let around = |p: Vec3, r: Vec3| Aabb3 {
            min: p - r,
            max: p + r,
        };
        let bounds = match self {
            Self::Block { low, size } if size.x > 0. && size.y > 0. && size.z > 0. => Aabb3 {
                min: low,
                max: low + size,
            },
            Self::Ball { center, radius: r } if r > 0. => around(center, Vec3::new(r, r, r)),
            Self::Ring {
                center,
                major: r,
                minor: t,
            } if r > t && t > 0. => around(center, Vec3::new(r + t, r + t, t)),
            Self::Frustum {
                base,
                axis,
                bottom,
                top,
                height,
            } if height > 0.
                && bottom >= 0.
                && top >= 0.
                && bottom.max(top) > 0.
                && (axis.len() - 1.).abs() < 1e-9 =>
            {
                let width = |a: f64| (1. - a * a).max(0.).sqrt();
                let radial = Vec3::new(width(axis.x), width(axis.y), width(axis.z));
                around(base, radial * bottom).union(&around(base + axis * height, radial * top))
            }
            _ => return Err("Invalid voxel primitive dimensions"),
        };
        let field = |p: Point| self.depth(p);
        let (mut volume, mesh) = compute_grid(
            bounds,
            &[],
            step,
            available,
            &field,
            compute::Job::Shape(self),
            false,
        )?;
        volume.exact = Some(self);
        Ok((volume, mesh))
    }
}

/// Evaluate a sketch extrusion directly on the grid. Each closed profile
/// contributes the intersection of its signed planar distance and cap distances.
pub fn extrude(
    plane: &cad_values::Plane,
    regions: &[cad_values::Region2],
    start: f64,
    end: f64,
    step: f64,
    available: Option<u64>,
) -> Result<(Volume, Output), &'static str> {
    use crate::plane_geom::PlaneGeom;
    use crate::profile::{Region2Geom, Seg2Geom};
    use cad_values::{Vec2, Vec3};
    let mut bounds = Aabb3::EMPTY;
    for region in regions {
        for segment in &region.outer.segs {
            let b = segment.bounds();
            for x in [b.min.x, b.max.x] {
                for y in [b.min.y, b.max.y] {
                    let p = plane.to_world(Vec2::new(x, y));
                    for h in [start, end] {
                        bounds.add(p + plane.normal() * h);
                    }
                }
            }
        }
    }
    let field = |p| {
        let p = Vec3::from(p);
        let uv = plane.to_local(p);
        let z = plane.height(p);
        let sides = regions
            .iter()
            .map(|r| {
                let d = r
                    .loops()
                    .flat_map(|l| &l.segs)
                    .map(|seg| seg.distance_to(uv))
                    .fold(f64::INFINITY, f64::min);
                if r.contains(uv) { d } else { -d }
            })
            .fold(f64::NEG_INFINITY, f64::max);
        sides.min(z - start.min(end)).min(start.max(end) - z)
    };
    build_distance(
        bounds,
        &[],
        step,
        available,
        Some(&field),
        |_, _| None,
        true,
    )
}

/// Sample closed tool crossings on all three axes.
pub fn rasterize(
    bounds: Aabb3,
    step: f64,
    available: Option<u64>,
    ray: impl FnMut(Point, Point) -> Option<Vec<(f64, Option<usize>)>>,
) -> Result<(Volume, Output), &'static str> {
    build(bounds, &[], step, available, None, ray)
}

/// Build a bounded field without any CAD source, profile, or boolean operation.
/// Keep the original domain for subsequent overlays and parameter changes.
pub fn generate_domain(
    size: cad_values::Vec3,
    layer: &Layer,
    spacing: Option<f64>,
    available: Option<u64>,
) -> Result<(Volume, Volume, Output), &'static str> {
    generate_domain_at(cad_values::Vec3::ZERO, size, layer, spacing, available)
}

/// A coarse sample interval for a quick look at `layers` on stock of `size`, or none when
/// it would lose their sheets and struts. It resolves them, without smoothing their surface.
pub fn draft_spacing(size: cad_values::Vec3, layers: &[Layer]) -> Option<f64> {
    let mut coarse = f64::INFINITY;
    let mut limit = f64::INFINITY;
    for l in layers {
        let studio = &l.design.studio;
        if !matches!(l.family.as_str(), "tpms" | "truss" | "porous" | "weaven")
            || l.wall > 0.
            || studio.reference_pores.is_some()
            || !studio.advanced.simple()
        {
            return None;
        }
        let width = if l.phase.is_empty() && studio.density == 0. {
            l.thickness * l.aspect().min(1.) * (1. + l.gradient.min(0.) / 100.)
        } else {
            l.pitch / 4.
        };
        coarse = coarse.min(width / 1.5).min(l.pitch / 8.);
        limit = limit.min(width * 0.75).min(l.pitch / 5.);
    }
    let step = coarse.max(size.x.max(size.y).max(size.z) / 120.);
    (step.is_finite() && step > 1e-6 && step <= limit).then_some(step)
}

/// The points of a block that can carry its position. Empty is the lowest corner.
pub const ANCHORS: [&str; 4] = ["", "Center", "Bottom", "Top"];

/// The vector from the lowest corner of a block to one of its [`ANCHORS`].
pub fn anchor_offset(anchor: &str, size: cad_values::Vec3) -> Option<cad_values::Vec3> {
    let height = match anchor {
        "" => return Some(cad_values::Vec3::ZERO),
        "Center" => size.z * 0.5,
        "Bottom" => 0.,
        "Top" => size.z,
        _ => return None,
    };
    Some(cad_values::Vec3::new(size.x * 0.5, size.y * 0.5, height))
}

/// [`generate_domain`] with the lowest corner of its block at `low`. The pattern
/// follows the block, so a moved block carries the same structure.
pub fn generate_domain_at(
    low: cad_values::Vec3,
    size: cad_values::Vec3,
    layer: &Layer,
    spacing: Option<f64>,
    available: Option<u64>,
) -> Result<(Volume, Volume, Output), &'static str> {
    let step = spacing.unwrap_or(0.5);
    let stock = validated_stock(low, size, layer, spacing, available)?;
    let (grid, mesh) = stock.structure_at(
        std::slice::from_ref(layer),
        step,
        available,
        spacing.is_some(),
    )?;
    Ok((stock, grid, mesh))
}

/// Generate yarn paths in the same domain used for the finished solid.
pub fn domain_lines(
    low: cad_values::Vec3,
    size: cad_values::Vec3,
    layer: &Layer,
    spacing: Option<f64>,
    available: Option<u64>,
) -> Result<Vec<[cad_values::Vec3; 2]>, &'static str> {
    let stock = validated_stock(low, size, layer, spacing, available)?;
    super::network::Paths::centrelines(layer, &stock, spacing.unwrap_or(0.5), available)
}

fn validated_stock(
    low: cad_values::Vec3,
    size: cad_values::Vec3,
    layer: &Layer,
    spacing: Option<f64>,
    available: Option<u64>,
) -> Result<Volume, &'static str> {
    if !matches!(
        layer.family.as_str(),
        "tpms" | "truss" | "weaven" | "porous" | "texture" | "network"
    ) || layer.face.is_some()
        || [size.x, size.y, size.z]
            .into_iter()
            .any(|d| !(1e-6..=1e6).contains(&d))
        || [low.x, low.y, low.z]
            .into_iter()
            .any(|d| !(-1e6..=1e6).contains(&d))
    {
        return Err("Invalid voxel generation domain");
    }
    layer.validate()?;
    let step = spacing.unwrap_or(0.5);
    domain_stock(low, size, step, available)
}

fn domain_stock(
    low: cad_values::Vec3,
    size: cad_values::Vec3,
    step: f64,
    available: Option<u64>,
) -> Result<Volume, &'static str> {
    // This intermediate is never drawn. Keep the same analytic depth,
    // grid coordinates and samples without tessellating the unused box.
    if !(1e-6..=1e6).contains(&step) {
        return Err("Invalid mesh interval");
    }
    let shape = Primitive::Block { low, size };
    let bounds = Aabb3 {
        min: low,
        max: low + size,
    };
    let field = |p| shape.depth(p);
    let mut builder = Builder {
        stock_only: true,
        job: Some(compute::Job::Shape(shape)),
        fixed: false,
        unit_lipschitz: true,
        step,
        field: Some(&field),
        grid: Volume {
            bounds,
            exact: Some(shape),
            ..Default::default()
        },
    };
    let budget = usize::try_from(available.unwrap_or(512 << 20)).unwrap_or(usize::MAX) / 2;
    generate(bounds, &[], budget, |_, _| None, Some(&mut builder), None)?;
    let mut stock = builder.grid;
    stock.data.pack(step as f32);
    Ok(stock)
}

#[test]
fn sparse_stock_across_slab_boundaries_matches_dense_sampling() {
    use cad_values::Vec3;
    let low = Vec3::new(-2., 0.5, 1.);
    let size = Vec3::new(8., 8., 160.);
    let dense = domain_stock(low, size, 0.25, Some(128 << 20)).unwrap();
    let sparse = domain_stock(low, size, 0.25, Some(8 << 20)).unwrap();
    assert!(sparse.data.len() * 4 > 2 << 20);
    assert_eq!(dense.n, sparse.n);
    assert!(
        dense
            .data
            .values()
            .map(f32::to_bits)
            .eq(sparse.data.values().map(f32::to_bits))
    );
    assert_eq!(dense.nrrd().unwrap(), sparse.nrrd().unwrap());
}

fn compute_grid(
    bounds: Aabb3,
    layers: &[Layer],
    step: f64,
    available: Option<u64>,
    field: &Field<'_>,
    job: compute::Job<'_>,
    fixed: bool,
) -> Result<(Volume, Output), &'static str> {
    if !(1e-6..=1e6).contains(&step) {
        return Err("Invalid mesh interval");
    }
    let mut v = Builder {
        stock_only: false,
        job: Some(job),
        fixed,
        unit_lipschitz: matches!(job, compute::Job::Shape(_)),
        step,
        field: Some(field),
        grid: Volume {
            bounds,
            ..Volume::default()
        },
    };
    let budget = usize::try_from(available.unwrap_or(512 << 20)).unwrap_or(usize::MAX) / 2;
    let mut output = generate(bounds, layers, budget, |_, _| None, Some(&mut v), None)?;
    super::stop::point()?;
    fragments::drop_crumbs(&mut v.grid, &mut output, layers)?;
    v.grid.data.pack(step as f32);
    check_surface(&output)?;
    Ok((v.grid, output))
}

pub(super) fn build(
    bounds: Aabb3,
    layers: &[Layer],
    step: f64,
    available: Option<u64>,
    field: Option<&Field<'_>>,
    ray: impl FnMut(Point, Point) -> Option<Vec<(f64, Option<usize>)>>,
) -> Result<(Volume, Output), &'static str> {
    build_distance(bounds, layers, step, available, field, ray, false)
}

fn build_distance(
    bounds: Aabb3,
    layers: &[Layer],
    step: f64,
    available: Option<u64>,
    field: Option<&Field<'_>>,
    ray: impl FnMut(Point, Point) -> Option<Vec<(f64, Option<usize>)>>,
    unit_lipschitz: bool,
) -> Result<(Volume, Output), &'static str> {
    if !step.is_finite() || !(1e-6..=1e6).contains(&step) {
        return Err("Invalid voxel spacing in mm");
    }
    let mut v = Builder {
        stock_only: false,
        job: None,
        fixed: false,
        unit_lipschitz,
        step,
        field,
        grid: Volume {
            bounds,
            ..Volume::default()
        },
    };
    let budget = usize::try_from(available.unwrap_or(512 << 20)).unwrap_or(usize::MAX) / 2;
    let output = generate(bounds, layers, budget, ray, Some(&mut v), None)?;
    v.grid.data.pack(step as f32);
    check_surface(&output)?;
    Ok((v.grid, output))
}

#[test]
fn texture_grid_face_is_connected_and_oriented() {
    use cad_values::Vec3;
    let block = |x| {
        Primitive::Block {
            low: Vec3::new(x, 0., 0.),
            size: Vec3::new(4., 4., 4.),
        }
        .evaluate(0.25, None)
        .unwrap()
        .0
    };
    let (grid, _) = block(0.)
        .boolean(&block(6.), Boolean::Union, 0.25, None)
        .unwrap();
    let face = grid.face_at([2., 2., 4.]).unwrap();
    assert_eq!(grid.surface_id([1., 1., 4.], 3), Some(face));
    assert_eq!(grid.surface_id([1., 1., 6.], 3), Some(face));
    assert_ne!(grid.face_at([8., 2., 4.]).unwrap(), face);
    assert_ne!(grid.face_at([2., 2., 0.]).unwrap(), face);
    assert_ne!(grid.face_at([4., 2., 2.]).unwrap(), face);
    assert!(grid.face_at([5., 2., 4.]).is_err());
}

/// A trimmed structure keeps the stock's right angles. Its triangles lie on
/// the six faces or on the pattern, never on a bevel along a stock edge.
#[test]
fn voxel_block_structure_has_no_beveled_edges() {
    use cad_values::Vec3;
    let layer = Layer {
        pitch: 6.,
        ..super::tests::layer("tpms", "Gyroid")
    };
    let size = 12.;
    let (_, _, (points, faces)) =
        generate_domain(Vec3::new(size, size, size), &layer, None, None).unwrap();
    let mut bevel = 0.;
    for t in &faces {
        use crate::vec_geom::Vec3Geom;
        let [a, b, c] = t.map(|i| points[i as usize]);
        let m = (a + b + c) * (1. / 3.);
        let normal = (b - a).cross(c - a);
        let length = normal.len();
        // A bevel leans equally into two faces, runs along their common edge and
        // stays within one coarse stock cell of both.
        let mut leaning = 0;
        let mut along = false;
        for (n, v) in [(normal.x, m.x), (normal.y, m.y), (normal.z, m.z)] {
            let n = n.abs() / length;
            leaning += usize::from((n - 0.707).abs() < 0.05 && v.min(size - v) < 0.5);
            along |= n < 0.05;
        }
        if leaning == 2 && along {
            bevel += length / 2.;
        }
    }
    assert!(bevel < 0.5, "{bevel} mm² of bevel");
}

/// A gyroid cut to a cube leaves crumbs in two corners. They go from the surface and the
/// samples; the separate plies of a weave stay.
#[test]
fn voxel_structure_drops_loose_corner_crumbs() {
    use cad_values::Vec3;
    let pieces = |(points, faces): &Output| {
        let mut ids: Vec<usize> = (0..points.len()).collect();
        loop {
            let mut changed = false;
            for t in faces {
                let low = t.iter().map(|&i| ids[i as usize]).min().unwrap();
                for &i in t {
                    changed |= ids[i as usize] != low;
                    ids[i as usize] = low;
                }
            }
            if !changed {
                break;
            }
        }
        ids.iter().enumerate().filter(|(i, id)| i == *id).count()
    };
    let size = Vec3::new(12., 12., 12.);
    for (family, pattern) in [("tpms", "Gyroid"), ("porous", "Voronoi")] {
        let layer = Layer {
            pitch: 6.,
            thickness: 1.,
            ..super::tests::layer(family, pattern)
        };
        let (_, grid, output) = generate_domain(size, &layer, None, None).unwrap();
        assert_eq!(pieces(&output), 1, "{pattern}");
        if family == "tpms" {
            // The samples lost the crumbs too: both describe the same material.
            let (_, spacing, _, data) = grid.grid();
            let inside =
                data.iter().filter(|v| **v > 0.).count() as f64 * spacing.iter().product::<f64>();
            let solid: f64 = output
                .1
                .iter()
                .map(|t| {
                    use crate::vec_geom::Vec3Geom;
                    let [a, b, c] = t.map(|i| output.0[i as usize]);
                    a.dot(b.cross(c)) / 6.
                })
                .sum();
            assert!((inside / solid - 1.).abs() < 0.05, "{inside} {solid}");
        }
    }
    let weave = Layer {
        pitch: 6.,
        thickness: 1.,
        gap: 1.,
        placement: "Volume".into(),
        ..super::tests::layer("weaven", "Plain")
    };
    let (_, _, output) = generate_domain(size, &weave, None, None).unwrap();
    assert!(pieces(&output) > 1, "separate plies were removed");
}

/// Shading runs on across a side below a 30 degree turn, and breaks at a real edge.
#[test]
fn shading_runs_on_only_across_a_gentle_turn() {
    use cad_values::Vec3;
    let (up, x) = (Vec3::new(0., 0., 1.), Vec3::new(1., 0., 0.));
    assert!(lit_alike(up, Vec3::new(0.3, 0., 1.)));
    assert!(!lit_alike(up, Vec3::new(1., 0., 1.)) && !lit_alike(up, x));
    assert!(!lit_alike(up, Vec3::ZERO));
}

/// The rim between a cut face and the pattern is lit as a sharp edge: the cut keeps
/// its own normal up to the rim, and the pattern is lit as it is just inside.
#[test]
fn voxel_trimmed_rim_is_lit_sharp() {
    use crate::vec_geom::Vec3Geom;
    use cad_values::Vec3;
    let layer = Layer {
        pitch: 6.,
        ..super::tests::layer("tpms", "Gyroid")
    };
    let (_, grid, (points, faces)) =
        generate_domain(Vec3::new(6., 6., 6.), &layer, None, None).unwrap();
    let normals = grid.yarn_normals(&points, &faces).unwrap();
    let mut caps = 0;
    for (t, lit) in faces.iter().zip(&normals) {
        if t.iter().all(|&i| (points[i as usize].z - 6.).abs() < 1e-3) {
            caps += 1;
            assert!(
                lit.iter().all(|n| n.dot(Vec3::new(0., 0., 1.)) > 0.99),
                "{lit:?}"
            );
        }
    }
    assert!(caps > 100, "{caps}");
}

#[test]
fn texture_grid_curved_wall_stays_separate_from_caps() {
    use cad_values::Vec3;
    let (grid, _) = Primitive::Frustum {
        base: Vec3::ZERO,
        axis: Vec3::new(0., 0., 1.),
        bottom: 4.,
        top: 4.,
        height: 4.,
    }
    .evaluate(0.25, None)
    .unwrap();
    let wall = grid.face_at([4., 0., 2.]).unwrap();
    assert_eq!(grid.face_at([0., 4., 1.]).unwrap(), wall);
    assert_eq!(grid.face_at([-4., 0., 2.]).unwrap(), wall);
    assert_ne!(grid.face_at([0., 0., 4.]).unwrap(), wall);
}

/// Whether the lighting of `shown`, the display mesh of a grid surface, runs on from triangle `i`
/// to `j` at both `ends` of the side they share. A fold there is sampling noise on a round surface.
pub fn lit_across(
    shown: &cad_mesh::Mesh,
    [i, j]: [u32; 2],
    ends: [Option<&cad_values::Vec3>; 2],
) -> bool {
    let lit = |triangle: u32, at: &cad_values::Vec3| {
        let corners = shown.triangles.get(triangle as usize)?;
        let corner = corners
            .iter()
            .find(|c| shown.positions.get(**c as usize) == Some(at))?;
        shown.normals.get(*corner as usize).copied()
    };
    ends.iter().all(|at| {
        at.is_some_and(|at| {
            lit(i, at)
                .zip(lit(j, at))
                .is_some_and(|(n, m)| lit_alike(n, m))
        })
    })
}

/// Whether two shading normals turn by less than 30 degrees, so the lighting of a grid surface
/// runs on from one to the other. A zero or non-finite normal lights nothing alike.
fn lit_alike(a: cad_values::Vec3, b: cad_values::Vec3) -> bool {
    use crate::{det::DetMath, vec_geom::Vec3Geom};
    a.normalized()
        .zip(b.normalized())
        .is_some_and(|(a, b)| a.dot(b) > 30f64.to_radians().det_cos())
}

#[cfg(test)]
#[test]
fn streamed_slabs_match_indexed_mesh_and_abort_on_write_failure() {
    use cad_values::Vec3;
    #[derive(Default)]
    struct Records(Vec<Output>, bool);
    impl SurfaceStore for Records {
        fn reset(&mut self) -> Result<(), &'static str> {
            self.0.clear();
            Ok(())
        }
        fn append(&mut self, p: &[Vec3], f: &[[u32; 3]]) -> Result<(), &'static str> {
            if self.1 && !self.0.is_empty() {
                return Err("disk full");
            }
            self.0.push((p.to_vec(), f.to_vec()));
            Ok(())
        }
        fn read(&mut self, k: usize) -> Result<Output, &'static str> {
            Ok(self.0[k].clone())
        }
        fn count(&self) -> usize {
            self.0.len()
        }
    }
    let low = Vec3::new(-3.125, 0., 4.);
    let size = Vec3::new(12., 8., 9.);
    for (family, name) in [("tpms", "Gyroid"), ("truss", "BCC"), ("weaven", "Plain")] {
        let mut layer = super::tests::layer(family, name);
        layer.pitch = 4.;
        layer.thickness = 1.;
        let (vertices, faces) = generate_domain_at(low, size, &layer, Some(0.25), None)
            .unwrap()
            .2;
        let mut store = Records::default();
        let map = generate_to_store(low, size, &layer, 0.25, None, &mut store).unwrap();
        assert!(store.count() > 1);
        let index = |i: u32| map.as_ref().map_or(i, |m| m[i as usize]);
        let bits = |p: &Vec3| [p.x, p.y, p.z].map(f64::to_bits);
        let points = store
            .0
            .iter()
            .flat_map(|s| &s.0)
            .enumerate()
            .filter(|(i, _)| index(*i as u32) != u32::MAX)
            .map(|(_, p)| bits(p));
        assert!(points.eq(vertices.iter().map(bits)), "{name}");
        let triangles = store
            .0
            .iter()
            .flat_map(|s| &s.1)
            .map(|f| f.map(index))
            .filter(|f| !f.contains(&u32::MAX));
        assert!(triangles.eq(faces), "{name}");
        store.1 = true;
        assert_eq!(
            generate_to_store(low, size, &layer, 0.25, None, &mut store),
            Err("disk full")
        );
    }
}

#[cfg(test)]
#[test]
fn voxel_block_carries_its_structure_to_a_new_place() {
    use cad_values::Vec3;
    let size = Vec3::new(8., 6., 7.);
    let place = Vec3::new(-31.25, 40.5, 12.75);
    for (family, pattern) in [
        ("tpms", "Gyroid"),
        ("truss", "BCC"),
        ("porous", "Voronoi"),
        ("weaven", "Plain"),
        ("texture", "Diamond"),
    ] {
        let mut layer = super::tests::layer(family, pattern);
        layer.pitch = 4.;
        layer.thickness = 1.;
        let make = |low| {
            generate_domain_at(low, size, &layer, Some(0.5), None)
                .unwrap()
                .2
        };
        let ((home, faces), (moved, same)) = (make(Vec3::ZERO), make(place));
        assert_eq!(faces.len(), same.len(), "{family}");
        assert_eq!(home.len(), moved.len(), "{family}");
        for (a, b) in home.iter().zip(&moved) {
            let off = *b - *a - place;
            assert!(
                [off.x, off.y, off.z].iter().all(|d| d.abs() < 1e-3),
                "{family}: {a:?} {b:?}"
            );
        }
    }
    for anchor in ANCHORS {
        assert!(anchor_offset(anchor, size).is_some());
    }
    assert_eq!(anchor_offset("Top", size), Some(Vec3::new(4., 3., 7.)));
    assert_eq!(anchor_offset("Side", size), None);
    let layer = super::tests::layer("tpms", "Gyroid");
    assert!(generate_domain_at(Vec3::new(f64::NAN, 0., 0.), size, &layer, None, None).is_err());
}

#[cfg(test)]
#[test]
fn draft_is_coarse_closed_and_stoppable() {
    let size = cad_values::Vec3::new(12., 12., 12.);
    for (family, pattern) in [
        ("tpms", "Gyroid"),
        ("truss", "BCC"),
        ("porous", "Voronoi"),
        ("weaven", "Plain"),
    ] {
        let mut layer = super::tests::layer(family, pattern);
        layer.pitch = 6.;
        let step = draft_spacing(size, std::slice::from_ref(&layer)).unwrap();
        let exact = generate_domain(size, &layer, None, None).unwrap().2;
        // Every build checks that its surface is closed.
        let draft = generate_domain(size, &layer, Some(step), None).unwrap().2;
        assert!(
            draft.1.len() * 4 < exact.1.len(),
            "{family}: {} {}",
            draft.1.len(),
            exact.1.len()
        );
        let stopped = super::stop::watching(
            || true,
            || generate_domain(size, &layer, None, None).map(|_| ()),
        );
        assert_eq!(stopped, Err(super::stop::STOPPED));
        assert!(
            generate_domain(size, &layer, Some(step), None).is_ok(),
            "the check ends with its scope"
        );
    }
    // Sheets thinner than a coarse grid can show keep the exact interval.
    let mut thin = super::tests::layer("tpms", "Gyroid");
    thin.thickness = 0.1;
    assert_eq!(
        draft_spacing(cad_values::Vec3::new(200., 200., 200.), &[thin]),
        None
    );
}

/// Cells where two struts meet once sent the whole surface to linear crossings, and the rim of
/// every cut then ran in steps along the grid.
#[cfg(test)]
#[test]
fn voronoi_cuts_have_no_grid_steps() {
    let size = cad_values::Vec3::new(10., 10., 10.);
    let mut layer = super::tests::layer("porous", "Voronoi");
    (layer.pitch, layer.thickness) = (3., 0.6);
    let step = draft_spacing(size, std::slice::from_ref(&layer)).unwrap();
    let (_, grid, (points, faces)) = generate_domain(size, &layer, Some(step), None).unwrap();
    let h = grid.spacing[0];
    let at = |i: u32| points[i as usize];
    let mut sides = std::collections::HashMap::new();
    for f in faces
        .iter()
        .filter(|f| f.iter().all(|&i| at(i).z > size.z - 0.1 * h))
    {
        for (a, b) in [(f[0], f[1]), (f[1], f[2]), (f[2], f[0])] {
            *sides.entry((a.min(b), a.max(b))).or_insert(0) += 1;
        }
    }
    let mut rim: std::collections::HashMap<u32, Vec<u32>> = std::collections::HashMap::new();
    for (&(a, b), _) in sides.iter().filter(|(_, n)| **n == 1) {
        rim.entry(a).or_default().push(b);
        rim.entry(b).or_default().push(a);
    }
    let corner = |v: u32, ends: &[u32]| {
        let along = |e: u32| {
            let d = at(e) - at(v);
            (d.x.abs() < 0.02 * h, d.y.abs() < 0.02 * h)
        };
        let inner = [at(v).x, at(v).y].iter().all(|c| (h..10. - h).contains(c));
        inner
            && matches!(ends, &[a, b] if matches!((along(a), along(b)), ((true, false), (false, true)) | ((false, true), (true, false))))
    };
    let steps = rim.iter().filter(|(v, ends)| corner(**v, ends)).count();
    assert!(
        rim.len() > 100 && steps * 50 < rim.len(),
        "{steps} of {}",
        rim.len()
    );
}
