//! Loose crumbs left where a periodic pattern is cut by the faces of its stock, and
//! pinholes no wider than the sampling between struts that meet.
use super::{Volume, combine};
use crate::structures::{Layer, MEMORY, Output, filled};
use crate::vec_geom::Vec3Geom;
use cad_values::Vec3;

/// Largest share of the main piece that still counts as a crumb.
const SHARE: f64 = 0.02;

pub(super) struct Piece {
    volume: f64,
    low: Vec3,
    high: Vec3,
}

pub(super) fn root(parents: &mut [u32], mut i: u32) -> u32 {
    while let Some(&p) = parents.get(i as usize) {
        if p == i {
            break;
        }
        let up = parents.get(p as usize).copied().unwrap_or(p);
        if let Some(slot) = parents.get_mut(i as usize) {
            *slot = up;
        }
        i = up;
    }
    i
}

/// Remove closed pieces smaller than one pattern cell that hold a tiny share of the main
/// piece's material, and fill voids narrower than two sample intervals, in the surface and
/// in its samples alike. Real cavities and separate strands, networks or sheets stay. Density targets keep every sample they counted.
pub(super) fn drop_crumbs(
    grid: &mut Volume,
    surface: &mut Output,
    layers: &[Layer],
) -> Result<(), &'static str> {
    let eligible = |l: &Layer| {
        matches!(l.family.as_str(), "tpms" | "truss" | "porous") && l.design.studio.density == 0.
    };
    if layers.is_empty() || !layers.iter().all(eligible) {
        return Ok(());
    }
    let cell = layers.iter().map(|l| l.pitch).fold(0., f64::max);
    let (points, faces) = surface;
    let mut parents = Vec::new();
    parents
        .try_reserve_exact(points.len())
        .map_err(|_| MEMORY)?;
    parents.extend(0..u32::try_from(points.len()).map_err(|_| MEMORY)?);
    for &[a, b, c] in faces.iter() {
        for v in [b, c] {
            let (x, y) = (root(&mut parents, a), root(&mut parents, v));
            // The lower index leads, so pieces are found in vertex order.
            if let Some(slot) = parents.get_mut(x.max(y) as usize) {
                *slot = x.min(y);
            }
        }
    }
    let mut pieces = Pieces::new();
    for face in faces.iter() {
        let [Some(a), Some(b), Some(c)] = face.map(|i| points.get(i as usize).copied()) else {
            continue;
        };
        add(&mut pieces, root(&mut parents, face[0]), [a, b, c]);
    }
    candidates(&mut pieces, cell, grid);
    if pieces.is_empty() {
        return Ok(());
    }
    let mut seeds = Seeds::new();
    for (i, p) in (0u32..).zip(points.iter()) {
        seed(&mut seeds, &pieces, grid, root(&mut parents, i), *p);
    }
    let gone = remove(grid, &pieces, seeds, points.len())?;
    // Keep the order of the remaining vertices and triangles.
    let mut map = filled(points.len(), u32::MAX)?;
    let mut kept = 0u32;
    let mut next = 0u32;
    points.retain(|_| {
        let id = root(&mut parents, next);
        let keep = !gone.get(id as usize).copied().unwrap_or(false);
        if keep {
            if let Some(slot) = map.get_mut(next as usize) {
                *slot = kept;
            }
            kept += 1;
        }
        next += 1;
        keep
    });
    faces.retain_mut(|face| {
        *face = face.map(|i| map.get(i as usize).copied().unwrap_or(u32::MAX));
        !face.contains(&u32::MAX)
    });
    Ok(())
}

pub(super) type Pieces = std::collections::BTreeMap<u32, Piece>;
pub(super) type Seeds = std::collections::BTreeMap<u32, Vec<usize>>;

pub(super) fn add(pieces: &mut Pieces, id: u32, [a, b, c]: [Vec3; 3]) {
    let piece = pieces.entry(id).or_insert(Piece {
        volume: 0.,
        low: a,
        high: a,
    });
    piece.volume += a.dot(b.cross(c)) / 6.;
    for p in [a, b, c] {
        piece.low = Vec3::new(
            piece.low.x.min(p.x),
            piece.low.y.min(p.y),
            piece.low.z.min(p.z),
        );
        piece.high = Vec3::new(
            piece.high.x.max(p.x),
            piece.high.y.max(p.y),
            piece.high.z.max(p.z),
        );
    }
}
pub(super) fn candidates(pieces: &mut Pieces, cell: f64, grid: &Volume) {
    let main = pieces.values().map(|p| p.volume).fold(0., f64::max);
    pieces.retain(|_, p| {
        let size = p.high - p.low;
        let crumb =
            p.volume > 0. && p.volume < SHARE * main && size.x.max(size.y).max(size.z) < cell;
        let pinhole = p.volume < 0.
            && [size.x, size.y, size.z]
                .into_iter()
                .zip(grid.spacing)
                .all(|(d, h)| d < 2. * h);
        crumb || pinhole
    });
}
pub(super) fn seed(seeds: &mut Seeds, pieces: &Pieces, grid: &Volume, id: u32, p: Vec3) {
    // Seed each piece from the enclosed ends of the sample edges its surface crosses.
    let [nx, ny, _] = grid.n;

    let Some(piece) = pieces.get(&id) else { return };
    let solid = piece.volume > 0.;
    let at = combine(
        combine([p.x, p.y, p.z], grid.origin, |x, o| x - o),
        grid.spacing,
        |d, h| d / h,
    );
    for q in [
        at.map(|v| (v + 1e-6).floor()),
        at.map(|v| (v - 1e-6).ceil()),
    ] {
        let [x, y, z] = q.map(|v| v as usize);
        let node = x + nx * (y + ny * z);
        if grid.data.value(node).is_some_and(|v| (v > 0.) == solid) {
            seeds.entry(id).or_default().push(node);
        }
    }
}
pub(super) fn remove(
    grid: &mut Volume,
    pieces: &Pieces,
    seeds: Seeds,
    n: usize,
) -> Result<Vec<bool>, &'static str> {
    let [nx, ny, _] = grid.n;
    let mut seen = std::collections::BTreeSet::new();
    let mut gone = filled(n, false)?;
    for (id, mut queue) in seeds {
        let Some(piece) = pieces.get(&id) else {
            continue;
        };
        let mut nodes = Vec::new();
        let mut contained = true;
        while let Some(i) = queue.pop() {
            if grid
                .data
                .value(i)
                .is_none_or(|v| (v > 0.) != (piece.volume > 0.))
                || !seen.insert(i)
            {
                continue;
            }
            let index = [i % nx, i / nx % ny, i / (nx * ny)];
            let [x, y, z] = combine(
                combine(index, grid.spacing, |k, h| k as f64 * h),
                grid.origin,
                |d, o| d + o,
            );
            // Samples beyond the piece belong to a neighbour: leave this one alone.
            if x < piece.low.x
                || x > piece.high.x
                || y < piece.low.y
                || y > piece.high.y
                || z < piece.low.z
                || z > piece.high.z
            {
                contained = false;
                break;
            }
            nodes.push(i);
            for step in [1, nx, nx * ny] {
                queue.extend(i.checked_sub(step));
                queue.extend(i.checked_add(step));
            }
        }
        if !contained {
            continue;
        }
        for i in nodes {
            grid.data.flip(i);
        }
        if let Some(slot) = gone.get_mut(id as usize) {
            *slot = true;
        }
    }

    Ok(gone)
}
