//! Slice the original, closed facets of a mesh import into a signed stock.
//! A BVH over facet bounds is shared by all scanlines, including slab overlaps.

use super::{Aabb3, Output, Point, Volume, rasterize};
use cad_values::Vec3;

/// Convert saved density controls to the thickness used by the host's signed
/// unit cell. Stratified samples avoid bias from periodic field symmetries.
pub fn import_thickness(name: &str, pitch: f64, percent: f64) -> Result<f64, &'static str> {
    const SIDE: usize = 20;
    const COUNT: usize = SIDE * SIDE * SIDE;
    if !(0.0..100.).contains(&percent) || percent == 0. || !(0.001..=1e6).contains(&pitch) {
        return Err("Check pitch and density in the project");
    }
    if let Some(diameter) = super::super::truss::diameter_for_density(name, pitch, percent) {
        return Ok(diameter);
    }
    let mut samples = Vec::with_capacity(COUNT);
    for i in 0..COUNT {
        let coordinate = |n: usize, delta: f64| ((n % SIDE) as f64 + delta) / SIDE as f64;
        let d = super::super::lattice(
            name,
            coordinate(i, 0.31),
            coordinate(i / SIDE, 0.73),
            coordinate(i / SIDE / SIDE, 0.47),
        );
        samples.push(d);
    }
    let rank = (percent * (COUNT - 1) as f64 / 100.).round() as usize;
    let (_, d, _) = samples.select_nth_unstable_by(rank, f64::total_cmp);
    if !(0.0..0.5).contains(d) || *d == 0. {
        return Err("Saved density needs a generated mesh or an explicit thickness");
    }
    Ok(2. * pitch * *d)
}

const MEMORY: &str = "Too many facets to voxelize in available memory";
const INVALID: &str = "Invalid mesh for voxel stock";

struct Facet {
    indices: [u32; 3],
    lo: Point,
    hi: Point,
}

struct Node {
    lo: Point,
    hi: Point,
    skip: usize,
    faces: std::ops::Range<usize>,
}

fn build_tree(
    faces: &mut [Facet],
    offset: usize,
    tree: &mut Vec<Node>,
) -> Result<(), &'static str> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for face in faces.iter() {
        for (((min, max), x), y) in lo.iter_mut().zip(&mut hi).zip(face.lo).zip(face.hi) {
            *min = min.min(x);
            *max = max.max(y);
        }
    }
    let here = tree.len();
    let leaf = faces.len() <= 8;
    tree.try_reserve(1).map_err(|_| MEMORY)?;
    tree.push(Node {
        lo,
        hi,
        skip: 0,
        faces: if leaf {
            offset..offset + faces.len()
        } else {
            0..0
        },
    });
    if !leaf {
        let [x, y, z] = super::combine(hi, lo, |u, v| u - v);
        let center = |face: &Facet| {
            let [a, b, c] = super::combine(face.lo, face.hi, |u, v| u + v);
            if x >= y && x >= z {
                a
            } else if y >= z {
                b
            } else {
                c
            }
        };
        let mid = faces.len() / 2;
        faces.select_nth_unstable_by(mid, |a, b| center(a).total_cmp(&center(b)));
        let (left, right) = faces.split_at_mut(mid);
        build_tree(left, offset, tree)?;
        build_tree(right, offset + mid, tree)?;
    }
    let end = tree.len();
    tree.get_mut(here).ok_or(INVALID)?.skip = end;
    Ok(())
}

fn project([x, y, z]: Point, axis: usize) -> Point {
    match axis {
        0 => [y, z, x],
        1 => [z, x, y],
        _ => [x, y, z],
    }
}

// Make the projected triangles half open. Adjacent faces on one sheet
// must count an edge once, even on the diagonal of a rectangular face.
fn crossing(points: [Point; 3], origin: Point) -> Option<f64> {
    let [a, mut b, mut c] = points.map(|p| super::combine(p, origin, |x, y| x - y));
    let edge = |[x, y, _]: Point, [u, v, _]: Point| x * v - y * u;
    let area = edge(a, b) + edge(b, c) + edge(c, a);
    if area == 0. {
        return None;
    }
    if area < 0. {
        std::mem::swap(&mut b, &mut c);
    }
    let weight = |l: Point, r: Point| {
        let w = edge(l, r);
        let [x, y, _] = l;
        let [u, v, _] = r;
        (w > 0. || w == 0. && (y < v || y == v && x > u)).then_some(w)
    };
    let (p, q, r) = (weight(b, c)?, weight(c, a)?, weight(a, b)?);
    Some((a[2] * p + b[2] * q + c[2] * r) / (p + q + r))
}

/// Rasterize a validated closed mesh body in millimetres. Input positions
/// come from the mesh feature itself, never from display tessellation.
pub fn from_mesh(
    positions: &[Vec3],
    triangles: &[[u32; 3]],
    step: f64,
    available: Option<u64>,
) -> Result<(Volume, Output), &'static str> {
    if triangles.is_empty() || positions.is_empty() || !(1e-6..=1e6).contains(&step) {
        return Err(INVALID);
    }
    let bytes = available.unwrap_or(512 << 20);
    let scratch = (triangles.len() as u64).checked_mul(160).ok_or(MEMORY)?;
    if scratch > bytes / 2 || triangles.len() > 8_000_000 {
        return Err(MEMORY);
    }
    let mut facets = Vec::new();
    facets
        .try_reserve_exact(triangles.len())
        .map_err(|_| MEMORY)?;
    let point = |i: u32| positions.get(i as usize).copied().map(Point::from);
    let mut bounds = Aabb3::EMPTY;
    for &indices in triangles {
        let mut local = Aabb3::EMPTY;
        for i in indices {
            let p = point(i).ok_or(INVALID)?;
            if !p.iter().all(|x| x.is_finite() && x.abs() <= 1e12) {
                return Err(INVALID);
            }
            local.add(Vec3::from(p));
        }
        bounds.add(local.min);
        bounds.add(local.max);
        facets.push(Facet {
            indices,
            lo: local.min.into(),
            hi: local.max.into(),
        });
    }
    let mut tree = Vec::new();
    tree.try_reserve_exact(triangles.len() / 2 + 1)
        .map_err(|_| MEMORY)?;
    build_tree(&mut facets, 0, &mut tree)?;
    let mut remaining = 500_000_000usize;
    rasterize(bounds, step, Some(bytes - scratch), |origin, dir| {
        let axis = dir.iter().position(|v| *v == 1.)?;
        let o = project(origin, axis);
        let [u, v, _] = o;
        let mut hits = Vec::new();
        let mut next = 0;
        while let Some(node) = tree.get(next) {
            let [u0, v0, _] = project(node.lo, axis);
            let [u1, v1, _] = project(node.hi, axis);
            remaining = remaining.checked_sub(1)?;
            if u < u0 || v < v0 || u > u1 || v > v1 {
                next = node.skip;
                continue;
            }
            next += 1;
            for f in facets.get(node.faces.clone())? {
                remaining = remaining.checked_sub(1)?;
                let [i, j, k] = f.indices;
                let points = [point(i)?, point(j)?, point(k)?].map(|p| project(p, axis));
                if let Some(d) = crossing(points, o) {
                    if hits.len() >= 100_000 {
                        return None;
                    }
                    hits.push((d, None));
                }
            }
        }
        hits.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        // A tangency at a silhouette gives two crossings and no material.
        let mut filtered: Vec<(f64, Option<usize>)> = Vec::new();
        for hit in hits {
            if filtered
                .last()
                .is_some_and(|p| (p.0 - hit.0).abs() < step * 1e-7)
            {
                filtered.pop();
            } else {
                filtered.push(hit);
            }
        }
        Some(filtered)
    })
}

/// Convert saved Weave dimensions to their enclosing carrier spans.
/// Round carriers store a diameter in X. Capsule Z excludes both caps,
/// and the torus uses a bore diameter in X and a tube diameter in Y.
pub fn weave_envelope(shape: &str, [x, y, z]: [f64; 3]) -> [f64; 3] {
    match shape {
        "Cube" | "Sphere" => [x, x, x],
        "Capsule" => [x, x, z + x],
        "Torus" => [x + 2. * y, x + 2. * y, y],
        "Cylinder" | "Cone" | "Spline" | "Hyperboloid" => [x, x, z],
        _ => [x, y, z],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn voxel_mesh_stock_weave_spans() {
        assert_eq!(weave_envelope("Sphere", [8., 9., 5.]), [8., 8., 8.]);
        assert_eq!(weave_envelope("Torus", [8., 2., 5.]), [12., 12., 2.]);
        assert_eq!(weave_envelope("Capsule", [8., 9., 5.]), [8., 8., 13.]);
    }

    #[test]
    fn voxel_mesh_stock_box_and_invalid_indices() {
        let points = [
            [0., 0., 0.],
            [4., 0., 0.],
            [4., 4., 0.],
            [0., 4., 0.],
            [0., 0., 4.],
            [4., 0., 4.],
            [4., 4., 4.],
            [0., 4., 4.],
        ]
        .map(Vec3::from);
        let faces = [
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [1, 2, 6],
            [1, 6, 5],
            [2, 3, 7],
            [2, 7, 6],
            [3, 0, 4],
            [3, 4, 7],
        ];
        let (grid, (_, mesh)) = from_mesh(&points, &faces, 0.5, None).unwrap();
        assert!(grid.sample([2., 2., 2.]) > 0. && grid.sample([4.25, 2., 2.]) < 0.);
        assert!(!mesh.is_empty());
        assert!(from_mesh(&points, &[[0, 1, 8]], 0.5, None).is_err());
        assert!(from_mesh(&points, &faces, 0.5, Some(512)).is_err());
    }
}
