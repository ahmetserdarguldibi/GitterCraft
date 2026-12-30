//! HEX8 elements from the trilinear scalar grid. One cell per positive cell
//! centre, shared nodes on every contact and a common diagonal for TET4 export.
use super::{MEMORY, filled, voxel::Volume};
use std::collections::HashMap;

const GRID: &str = "Use a nonempty grid with at most 50 million samples";
const ELEMENTS: &str = "Adjust the grid spacing to obtain between 1 and 800000 material cells";

/// Face-connected active grid in the body's frame.
#[derive(Debug)]
pub struct Mesh {
    /// Coordinates in millimetres.
    pub nodes: Vec<[f64; 3]>,
    /// Counterclockwise lower face followed by the matching upper face.
    pub hexes: Vec<[u32; 8]>,
    /// Axial distance between the supports.
    pub height_mm: f64,
}

impl Mesh {
    /// Six positively oriented tetrahedra around the low-to-high body diagonal.
    /// Opposite faces always use the same translated face diagonal.
    pub fn tets(&self) -> impl Iterator<Item = [u32; 4]> + '_ {
        self.hexes.iter().flat_map(|&[a, b, c, d, e, f, g, h]| {
            [
                [a, b, c, g],
                [a, c, d, g],
                [a, d, h, g],
                [a, h, e, g],
                [a, e, f, g],
                [a, f, b, g],
            ]
        })
    }
}

/// Resolve the material from grid values, independent of the display mesh.
pub fn mesh(volume: &Volume) -> Result<Mesh, &'static str> {
    let (origin, spacing, n, values) = (volume.origin, volume.spacing, volume.n, &volume.data);
    let [nx, ny, nz] = n;
    if n.iter().any(|&d| d < 3)
        || values.len() > 50_000_000
        || nx.checked_mul(ny).and_then(|xy| xy.checked_mul(nz)) != Some(values.len())
        || spacing.iter().any(|&h| !h.is_finite() || h <= 0.)
        || origin.iter().any(|v| !v.is_finite())
    {
        return Err(GRID);
    }
    let plane = nx * ny;
    let corners = [
        0,
        1,
        nx + 1,
        nx,
        plane,
        plane + 1,
        plane + nx + 1,
        plane + nx,
    ];
    // Keep the final row, column and plane empty so a flood cannot wrap.
    // One occupancy bit per sample, cleared as soon as it is queued.
    let mut mask = filled(values.len().div_ceil(64), 0u64)?;
    let mut count = 0;
    let mut seed = None;
    for k in 0..nz - 1 {
        super::stop::point()?;
        for j in 0..ny - 1 {
            let start = plane * k + nx * j;
            for i in start..start + nx - 1 {
                // At the midpoint all eight trilinear weights are 1/8.
                let mut sum = 0.;
                for offset in corners {
                    sum += f64::from(values.value(i + offset).ok_or(GRID)?);
                }
                if !sum.is_finite() {
                    return Err(GRID);
                }
                if sum > 0. {
                    *mask.get_mut(i / 64).ok_or(GRID)? |= 1u64 << (i % 64);
                    count += 1;
                    if count > 800_000 {
                        return Err(ELEMENTS);
                    }
                    seed = Some(i);
                }
            }
        }
    }
    let mut todo = Vec::new();
    todo.try_reserve_exact(count).map_err(|_| MEMORY)?;
    let first = seed.ok_or(ELEMENTS)?;
    // The checked grid size is below u32::MAX, including corner offsets.
    todo.push(u32::try_from(first).map_err(|_| GRID)?);
    *mask.get_mut(first / 64).ok_or(GRID)? &= !(1u64 << (first % 64));
    let mut ids = HashMap::new();
    let mut nodes = Vec::new();
    let mut hexes = Vec::new();
    hexes.try_reserve_exact(count).map_err(|_| MEMORY)?;
    let [ox, oy, oz] = origin;
    let [dx, dy, dz] = spacing;
    let mut bottom = f64::INFINITY;
    let mut top = f64::NEG_INFINITY;
    while let Some(i) = todo.pop() {
        let i = i as usize;
        for stride in [1, nx, plane] {
            for neighbour in [i.checked_sub(stride), i.checked_add(stride)]
                .into_iter()
                .flatten()
            {
                let bit = 1u64 << (neighbour % 64);
                if let Some(word) = mask.get_mut(neighbour / 64)
                    && *word & bit != 0
                {
                    *word &= !bit;
                    todo.push(u32::try_from(neighbour).map_err(|_| GRID)?);
                }
            }
        }
        let mut hex = [0; 8];
        for (slot, offset) in hex.iter_mut().zip(corners) {
            let key = i + offset;
            ids.try_reserve(1).map_err(|_| MEMORY)?;
            let id = ids
                .entry(u32::try_from(key).map_err(|_| GRID)?)
                .or_insert(nodes.len() as u32);
            if *id as usize == nodes.len() {
                let x = key.checked_rem(nx).ok_or(GRID)?;
                let y = key
                    .checked_rem(plane)
                    .and_then(|a| a.checked_div(nx))
                    .ok_or(GRID)?;
                let z = key.checked_div(plane).ok_or(GRID)?;
                let p = [ox + dx * x as f64, oy + dy * y as f64, oz + dz * z as f64];
                if p.iter().any(|v| !v.is_finite()) {
                    return Err(GRID);
                }
                bottom = bottom.min(p[2]);
                top = top.max(p[2]);
                nodes.try_reserve(1).map_err(|_| MEMORY)?;
                nodes.push(p);
            }
            *slot = *id;
        }
        hexes.push(hex);
    }
    if hexes.len() != count {
        return Err("Disconnected FEM mesh. Check the joints and grid spacing");
    }
    if !(top > bottom && (top - bottom).is_finite()) {
        return Err(GRID);
    }
    Ok(Mesh {
        nodes,
        hexes,
        height_mm: top - bottom,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::structures::voxel::{Boolean, Primitive};
    use cad_values::Vec3;

    fn cube(x: f64) -> Volume {
        Primitive::Block {
            low: Vec3::new(x, 0., 0.),
            size: Vec3::new(4., 4., 4.),
        }
        .evaluate(1., None)
        .unwrap()
        .0
    }

    #[test]
    fn axial_cells_share_nodes_and_tets_cover_one_voxel() {
        let volume = cube(0.);
        let (_, [dx, dy, dz], _, _) = volume.grid();
        let m = mesh(&volume).unwrap();
        assert_eq!(
            (m.nodes.len(), m.hexes.len(), m.tets().count()),
            (125, 64, 384)
        );
        assert_eq!(m.height_mm, 4. * dz);
        for [a, b, c, d] in m.tets() {
            let v = |id: u32| Vec3::from(m.nodes[id as usize]) - Vec3::from(m.nodes[a as usize]);
            use crate::vec_geom::Vec3Geom;
            assert!((v(b).cross(v(c)).dot(v(d)) - dx * dy * dz).abs() < 1e-12);
        }
    }

    #[test]
    fn detached_cells_are_refused() {
        let a = cube(0.);
        let b = cube(10.);
        let (pair, _) = a.boolean(&b, Boolean::Union, 1., None).unwrap();
        assert!(mesh(&pair).unwrap_err().contains("Disconnected"));
        assert!(mesh(&Volume::default()).is_err());
    }
}
