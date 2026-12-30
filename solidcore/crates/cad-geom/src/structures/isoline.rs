//! Oriented cubical isosurface for sampled solids. A crossing belongs
//! to a grid edge, so neighbouring cubes share its exact refined point.
//! Each face contributes directed arcs. A bilinear saddle determines
//! the pairing on checkerboard faces, independently of the viewing side.
use super::{Grid, Mesh, Vec3, combine};
use crate::vec_geom::Vec3Geom;

pub(super) const INTERSECTION: &str = "Intersecting contours in a grid cell. Reduce sample spacing";

// Corners are binary xyz with x in the low bit. Face loops look
// counterclockwise from outside. The edge index at a corner is outgoing.
const SIDES: [([usize; 4], [usize; 4]); 6] = [
    ([0, 2, 3, 1], [4, 1, 5, 0]),
    ([4, 5, 7, 6], [2, 7, 3, 6]),
    ([0, 1, 5, 4], [0, 9, 2, 8]),
    ([2, 6, 7, 3], [10, 3, 11, 1]),
    ([0, 4, 6, 2], [8, 6, 10, 4]),
    ([1, 3, 7, 5], [5, 11, 7, 9]),
];
const ENDS: [(usize, usize); 12] = [
    (0, 1),
    (2, 3),
    (4, 5),
    (6, 7),
    (0, 2),
    (1, 3),
    (4, 6),
    (5, 7),
    (0, 4),
    (1, 5),
    (2, 6),
    (3, 7),
];
const INVALID: &str = "Inconsistent implicit contour";

#[derive(Clone, Copy, Default)]
struct Node {
    id: u32,
    point: Vec3,
    sides: usize,
}

fn at<T: Copy>(a: &[T], i: usize) -> Result<T, &'static str> {
    a.get(i).copied().ok_or(INVALID)
}

/// Join a contour to a single interior point, which preserves all its shared boundary arcs.
fn fan(nodes: &[Node], vertices: &mut Vec<Vec3>, faces: &mut Vec<[u32; 3]>) {
    let center = nodes.iter().fold(Vec3::ZERO, |p, n| p + n.point) / nodes.len() as f64;
    let id = vertices.len() as u32;
    vertices.push(center);
    for (a, b) in nodes.iter().zip(nodes.iter().cycle().skip(1)) {
        faces.push([a.id, b.id, id]);
    }
}

/// Whether two of a cell's triangles meet that share no corner. Each lies in the convex cell.
fn meet(vertices: &[Vec3], faces: &[[u32; 3]]) -> Result<bool, &'static str> {
    let points = |t: &[u32; 3]| -> Result<[Vec3; 3], &'static str> {
        let [a, b, c] = t.map(|id| at(vertices, id as usize));
        Ok([a?, b?, c?])
    };
    for (i, t) in faces.iter().enumerate() {
        for u in faces.iter().skip(i + 1) {
            if !t.iter().any(|v| u.contains(v))
                && !crate::retained_triangle::triangle_gap_exceeds_clearance(
                    points(t)?,
                    points(u)?,
                    0.,
                )
            {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

fn triangulate(
    nodes: &mut Vec<Node>,
    vertices: &mut Vec<Vec3>,
    faces: &mut Vec<[u32; 3]>,
) -> Result<(), &'static str> {
    // Clip well-shaped ears first. A diagonal on a shared cube face
    // would also belong to the neighbour and can give four incident faces.
    while nodes.len() > 3 {
        let mut best = None;
        let mut quality = 0.;
        let mut direction = Vec3::ZERO;
        let origin = nodes.first().ok_or(INVALID)?.point;
        for (a, b) in nodes.iter().zip(nodes.iter().cycle().skip(1)) {
            direction += (a.point - origin).cross(b.point - origin);
        }
        for (i, ((a, b), c)) in nodes
            .iter()
            .zip(nodes.iter().cycle().skip(1))
            .zip(nodes.iter().cycle().skip(2))
            .enumerate()
        {
            if a.sides & c.sides != 0 {
                continue;
            }
            let u = b.point - a.point;
            let v = c.point - a.point;
            let area = u.cross(v);
            let score = area.dot(direction) / (u.len2() + v.len2() + (u - v).len2());
            if score > quality {
                quality = score;
                best = Some((i + 1, [a.id, b.id, c.id]));
            }
        }
        if let Some((index, face)) = best {
            faces.push(face);
            let index = if index == nodes.len() { 0 } else { index };
            let mut cursor = 0;
            nodes.retain(|_| {
                cursor += 1;
                cursor != index + 1
            });
        } else {
            // Complex saddles can leave no admissible diagonal.
            fan(nodes, vertices, faces);
            return Ok(());
        }
    }
    let [a, b, c] = nodes.as_slice() else {
        return Err(INVALID);
    };
    faces.push([a.id, b.id, c.id]);
    Ok(())
}

/// How far crossings are drawn to the middle of their grid edges, in steps of `ROUNDS`, in the
/// cells whose contours would meet. Shared by the slabs of a grid, so both sides of a common
/// plane see the same points.
pub(super) type Pins = std::collections::HashMap<(usize, usize), u8>;
const ROUNDS: u8 = 4;

/// Contour a slab. Two sheets refined within one cell can meet there: only the crossings of such
/// a cell give way, step by step, and the rest of the surface keeps its exact points.
pub(super) fn extract(
    grid: &Grid,
    values: &[f64],
    refine: impl Fn(usize, usize, f64) -> f64 + Sync,
    pins: &mut Pins,
    mesh: &mut Mesh,
    reference: bool,
) -> Result<(), &'static str> {
    let [nx, ny, _] = grid.n;
    let plane = nx * ny;
    let offset = grid.first * plane;
    let (vertices, faces, below) = (mesh.vertices.len(), mesh.faces.len(), mesh.edges.clone());
    let layers = grid.n[2].saturating_sub(1);
    // Parallel layers both visit X/Y edges on their shared plane. Each edge
    // always runs from the lower sample to the higher one (ENDS), so even
    // the interpolation parameter has the same bits. Cache the unmodified
    // root, before the per-retry correction. No cache for vertical edges.
    #[cfg(all(not(target_arch = "wasm32"), target_has_atomic = "64"))]
    let roots = {
        use std::sync::atomic::AtomicU64;
        let mut cells = Vec::new();
        let count = plane
            .saturating_mul(layers.saturating_sub(1))
            .saturating_mul(2);
        if count > 0
            && count <= (mesh.budget / 512).min(1 << 20)
            && rayon::current_num_threads() > 1
            && cells.try_reserve_exact(count).is_ok()
        {
            cells.resize_with(count, || AtomicU64::new(f64::NAN.to_bits()));
        }
        cells
    };
    let exact_root = |u: usize, w: usize, t: f64| {
        #[cfg(all(not(target_arch = "wasm32"), target_has_atomic = "64"))]
        if !roots.is_empty()
            && (w == u + 1 || w == u + nx)
            && let Some(i) = u.checked_sub(plane)
            && let Some(slot) = roots.get(i * 2 + usize::from(w == u + nx))
        {
            use std::sync::atomic::Ordering::Relaxed;
            let saved = f64::from_bits(slot.load(Relaxed));
            if !saved.is_nan() {
                return saved;
            }
            let value = refine(u, w, t);
            slot.store(value.to_bits(), Relaxed);
            return value;
        }
        refine(u, w, t)
    };
    let mut start = 0;
    let mut split = 0;
    loop {
        let eased = |u: usize, w: usize, t: f64| {
            let exact = exact_root(u, w, t);
            let round = if pins.is_empty() {
                None
            } else {
                pins.get(&(offset + u, offset + w))
            };
            round.map_or(exact, |n| {
                exact + (0.5 - exact) * f64::from(*n) / f64::from(ROUNDS)
            })
        };
        // On a retry keep the prefix below the earliest correction, including
        // its shared edge IDs. A correction on a bottom face can also change
        // the preceding layer. Never reuse that layer without rebuilding it.
        let build = |k, part: &mut Mesh| {
            super::layer_cache::layer(
                grid,
                k,
                values,
                part,
                if reference { 3 } else { 2 },
                &eased,
                |out, edge| extract_layer(grid, values, edge, k, out, reference),
            )
        };
        super::by_layer(grid, mesh, start..split, build)?;
        let checkpoint =
            (split > 0).then(|| (mesh.vertices.len(), mesh.faces.len(), mesh.edges.clone()));
        super::by_layer(grid, mesh, split..layers, build)?;
        if mesh.crossed.is_empty() {
            return Ok(());
        }
        let offsets = [
            0,
            1,
            nx,
            nx + 1,
            plane,
            plane + 1,
            plane + nx,
            plane + nx + 1,
        ];
        let mut eases = false;
        let mut dirty = layers;
        for root in std::mem::take(&mut mesh.crossed) {
            let layer = root
                .checked_sub(offset)
                .and_then(|i| i.checked_div(plane))
                .ok_or(INVALID)?;
            dirty = dirty.min(layer.saturating_sub(1));
            for (a, b) in ENDS {
                let edge = (root + at(&offsets, a)?, root + at(&offsets, b)?);
                // The slab below already drew its top plane.
                if grid.first > 0 && edge.1 < offset + plane {
                    continue;
                }
                let round = pins.entry(edge).or_insert(0);
                if *round < ROUNDS {
                    *round += 1;
                    eases = true;
                }
            }
        }
        if !eases {
            return Err(INTERSECTION);
        }
        if let Some((nv, nf, seam)) = checkpoint.filter(|_| dirty >= split) {
            mesh.vertices.truncate(nv);
            mesh.faces.truncate(nf);
            mesh.edges = seam;
            start = split;
        } else {
            mesh.vertices.truncate(vertices);
            mesh.faces.truncate(faces);
            mesh.edges.clone_from(&below);
            start = 0;
        }
        split = dirty;
    }
}

// MC33 case 4. Two diagonally opposite material corners have identical
// boundary arcs for a tunnel and for two caps. Match the reference volume's
// X slice convention (its last array dimension is Z). The determinant of
// the bilinear YZ slice is quadratic in X. Test its stationary slice.
fn reference_tunnel(v: [f64; 8]) -> bool {
    let [a, b, c, d, e, f, g, h] = v;
    let [p, q, r, s] = [b - a, d - c, f - e, h - g];
    let curvature = p * s - q * r;
    if curvature == 0. {
        return false;
    }
    let x = (q * e + c * r - p * g - a * s) / (2. * curvature);
    if !(0. ..=1.).contains(&x) {
        return true;
    }
    let [u, w, y, z] = [a + p * x, c + q * x, e + r * x, g + s * x];
    (u > 0. && z > 0.) || (w > 0. && y > 0.)
}

fn extract_layer(
    grid: &Grid,
    values: &[f64],
    refine: &(impl Fn(usize, usize, f64) -> f64 + ?Sized),
    k: usize,
    mesh: &mut Mesh,
    reference: bool,
) -> Result<(), &'static str> {
    let [nx, ny, _] = grid.n;
    let offset = grid.first * nx * ny;
    let (mut nodes, mut loops, mut ends) = (Vec::new(), Vec::new(), Vec::new());
    let z = nx * ny;
    let offsets = [0, 1, nx, nx + 1, z, z + 1, z + nx, z + nx + 1];
    let masks = ENDS.map(|(i, j)| {
        let fixed = !(i ^ j) & 7;
        (fixed & i) | ((fixed & !i) << 3)
    });
    for j in 0..ny - 1 {
        for i in 0..nx - 1 {
            let root = k * z + j * nx + i;
            let v = offsets.map(|o| values.get(root + o).copied().unwrap_or(-grid.step));
            let positive = v.map(|s| s > 0.);
            if positive.iter().all(|s| *s == positive[0]) {
                continue;
            }
            let mut next = [None; 12];
            mesh.reserve_cell()?;
            let Mesh {
                vertices,
                faces,
                edges: crossings,
                ..
            } = mesh;
            let start_face = faces.len();
            for (corners, edges) in SIDES {
                let [a, b, c, d] = corners.map(|i| at(&v, i));
                let [a, b, c, d] = [a?, b?, c?, d?];
                let inside = |i: usize| at(&positive, at(&corners, i & 3)?);
                let alternate =
                    (a > 0.) == (c > 0.) && (b > 0.) == (d > 0.) && (a > 0.) != (b > 0.);
                // On an exact saddle keep material on opposite corners separate.
                let connected = alternate && if a > 0. { a * c > b * d } else { b * d > a * c };
                for t in 0..4 {
                    if inside(t)? || !inside(t + 1)? {
                        continue;
                    }
                    let mut end = (t + 1) & 3;
                    if connected {
                        end = (t + 3) & 3;
                    } else if !alternate {
                        while inside(end + 1)? {
                            end = (end + 1) & 3;
                        }
                    }
                    *next.get_mut(at(&edges, t)?).ok_or(INVALID)? = Some(at(&edges, end)?);
                }
            }
            loops.clear();
            ends.clear();
            for start in 0..12 {
                if at(&next, start)?.is_none() {
                    continue;
                }
                let mut e = start;
                loop {
                    let (a, b) = at(&ENDS, e)?;
                    let (u, w) = (root + at(&offsets, a)?, root + at(&offsets, b)?);
                    let (va, vb) = (at(&v, a)?, at(&v, b)?);
                    let id = *crossings
                        .entry((offset + u, offset + w))
                        .or_insert_with(|| {
                            let t = refine(u, w, va / (va - vb));
                            let [x, y, z] =
                                combine(grid.point(u), grid.point(w), |a, b| a + t * (b - a));
                            let id = vertices.len() as u32;
                            vertices.push(Vec3::new(x, y, z));
                            id
                        });
                    loops.push(Node {
                        id,
                        point: *vertices.get(id as usize).ok_or(INVALID)?,
                        sides: at(&masks, e)?,
                    });
                    e = next.get_mut(e).ok_or(INVALID)?.take().ok_or(INVALID)?;
                    if e == start {
                        break;
                    }
                }
                ends.push(loops.len());
            }
            if reference
                && let [a, b, c, d, e, f] = loops.as_slice()
                && ends == [3, 6]
                && positive.iter().filter(|&&p| p).count() == 2
                && positive
                    .iter()
                    .zip(positive.iter().rev())
                    .any(|(&a, &b)| a && b)
                && reference_tunnel(v)
            {
                // Parallel grid edges are opposite on the octahedron.
                // Each boundary edge joins the one non-parallel vertex
                // on the opposite ring. Retain both boundary windings.
                let axis = |node: &Node| (node.sides | (node.sides >> 3)) & 7;
                for (ring, other) in [([a, b, c], [d, e, f]), ([d, e, f], [a, b, c])] {
                    for (m, n) in ring.iter().zip(ring.iter().cycle().skip(1)) {
                        let tip = other
                            .iter()
                            .find(|t| axis(t) != axis(m) && axis(t) != axis(n))
                            .ok_or(INVALID)?;
                        faces.push([m.id, n.id, tip.id]);
                    }
                }
                continue;
            }
            // Separate loops through a saddle, or the folds of a long one, can meet in the cell.
            // A fan inside the same arcs often parts them.
            let start_vertex = vertices.len();
            let mut crossed = false;
            for fans in [false, true] {
                vertices.truncate(start_vertex);
                faces.truncate(start_face);
                let mut from = 0;
                for &to in &ends {
                    let contour = loops.get(from..to).ok_or(INVALID)?;
                    if fans && contour.len() > 3 {
                        fan(contour, vertices, faces);
                    } else {
                        nodes.clear();
                        nodes.extend_from_slice(contour);
                        triangulate(&mut nodes, vertices, faces)?;
                    }
                    from = to;
                }
                crossed = meet(vertices, faces.get(start_face..).ok_or(INVALID)?)?;
                if !crossed {
                    break;
                }
            }
            if crossed {
                mesh.crossed.push(offset + root);
            }
        }
    }
    Ok(())
}
