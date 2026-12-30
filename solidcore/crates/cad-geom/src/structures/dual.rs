//! Dual contouring for independent STL export of scalar grids.
//! Fit one vertex to the edge intersections in each active cell. Ambiguous
//! topology is rejected by the same incidence checks as the cubic contour.
use super::{Volume, check_surface};
use crate::vec_geom::Vec3Geom;
use cad_values::Vec3;

const BAD: &str = "Ambiguous dual contour. Use the regular mesh or decrease grid spacing";
const MEMORY: &str = super::super::MEMORY;

// Cells emit vertices in scan order. A block needs just the first ID and
// an occupancy bit per cell. Rank yields exactly the original vertex ID.
#[derive(Clone, Copy, Default)]
struct Active {
    first: u32,
    mask: u32,
}

impl Active {
    fn insert(&mut self, cell: usize, id: u32) {
        if self.mask == 0 {
            self.first = id;
        }
        self.mask |= 1 << (cell % 32);
    }

    fn get(self, cell: usize) -> Option<u32> {
        let bit = 1u32 << (cell % 32);
        if self.mask & bit == 0 {
            return None;
        }
        self.first.checked_add((self.mask & (bit - 1)).count_ones())
    }
}

#[test]
fn active_ids_keep_holes_and_block_boundaries() {
    let mut block = Active::default();
    for (i, cell) in [32, 34, 51, 63].into_iter().enumerate() {
        block.insert(cell, 500 + i as u32);
    }
    assert_eq!(block.get(32), Some(500));
    assert_eq!(block.get(33), None);
    assert_eq!(block.get(51), Some(502));
    assert_eq!(block.get(63), Some(503));
}

impl Volume {
    /// Fit constrained dual vertices and connect them around sign-changing edges.
    pub fn dual_mesh(&self, available: Option<u64>) -> Result<cad_mesh::Mesh, &'static str> {
        let [nx, ny, nz] = self.n;
        if nx < 3 || ny < 3 || nz < 3 {
            return Err(BAD);
        }
        let plane = nx.checked_mul(ny).ok_or(MEMORY)?;
        let mut budget = usize::try_from(available.unwrap_or(512 << 20)).unwrap_or(usize::MAX) / 2;
        let blocks = plane.div_ceil(32);
        budget = budget
            .checked_sub(blocks.checked_mul(2 * size_of::<Active>()).ok_or(MEMORY)?)
            .ok_or(MEMORY)?;
        let mut ids = super::super::filled(blocks * 2, Active::default())?;
        let slot = |s: usize| (s / plane % 2) * blocks + (s % plane) / 32;
        let mut vertices = Vec::new();
        let mut faces = Vec::new();
        let offset = [
            0,
            1,
            nx,
            nx + 1,
            plane,
            plane + 1,
            plane + nx,
            plane + nx + 1,
        ];
        for k in 0..nz - 1 {
            super::super::stop::point()?;
            let start = (k % 2) * blocks;
            ids.get_mut(start..start + blocks)
                .ok_or(BAD)?
                .fill(Active::default());
            for j in 0..ny - 1 {
                // Four parallel rows form a strip of cells. A homogeneous
                // run needs no QEF or corner gathers. Include the shared
                // endpoint in both runs, even at the last short block.
                let row = j * nx + k * plane;
                for first in (0..nx - 1).step_by(32) {
                    let end = (first + 32).min(nx - 1);
                    let positive = self.data.value(row + first).ok_or(BAD)? > 0.;
                    let mut mixed = false;
                    for offset in [0, nx, plane, plane + nx] {
                        let base = row + offset;
                        if (first..=end).any(|x| {
                            self.data
                                .value(base + x)
                                .is_none_or(|s| (s > 0.) != positive)
                        }) {
                            mixed = true;
                            break;
                        }
                    }
                    if !mixed {
                        continue;
                    }
                    for i in first..end {
                        let base = i + j * nx + k * plane;
                        let mut samples = [0.; 8];
                        for (v, o) in samples.iter_mut().zip(offset) {
                            *v = f64::from(self.data.value(base + o).ok_or(BAD)?);
                        }
                        if samples.iter().all(|v| (*v > 0.) == (samples[0] > 0.)) {
                            continue;
                        }
                        budget = budget.checked_sub(64).ok_or(MEMORY)?;
                        let id = u32::try_from(vertices.len()).map_err(|_| MEMORY)?;
                        if id == u32::MAX {
                            return Err(MEMORY);
                        }
                        ids.get_mut(slot(base)).ok_or(BAD)?.insert(base % plane, id);
                        let p = fit(samples)?;
                        let [x, y, z] = super::super::combine(
                            self.origin,
                            super::super::combine(
                                self.spacing,
                                [i as f64 + p.x, j as f64 + p.y, k as f64 + p.z],
                                |h, v| h * v,
                            ),
                            |o, d| o + d,
                        );
                        vertices.try_reserve(1).map_err(|_| MEMORY)?;
                        vertices.push(Vec3::new(x, y, z));
                        for (value, u, v) in [
                            (samples[1], nx, plane),
                            (samples[2], plane, 1),
                            (samples[4], 1, nx),
                        ] {
                            if (value > 0.) == (samples[0] > 0.) {
                                continue;
                            }
                            budget = budget.checked_sub(256).ok_or(MEMORY)?;
                            let lookup = |d| {
                                base.checked_sub(d)
                                    .and_then(|s| ids.get(slot(s))?.get(s % plane))
                                    .ok_or(BAD)
                            };
                            let [a, b, c] = [lookup(u)?, lookup(u + v)?, lookup(v)?];
                            let (a, c) = if samples[0] > 0. { (a, c) } else { (c, a) };
                            faces.try_reserve(2).map_err(|_| MEMORY)?;
                            faces.extend([[id, a, b], [id, b, c]]);
                        }
                    }
                }
            }
        }
        if faces.is_empty() || faces.len() > u32::MAX as usize {
            return Err(BAD);
        }
        // STL stores f32 coordinates. Validate after conversion so that
        // triangles collapsing at file precision fail before writing.
        for p in &mut vertices {
            *p = Vec3::new(
                f64::from(p.x as f32),
                f64::from(p.y as f32),
                f64::from(p.z as f32),
            );
        }
        let output = (vertices, faces);
        check_surface(&output)?;
        let (positions, triangles) = output;
        Ok(cad_mesh::Mesh {
            positions,
            triangles,
            ..Default::default()
        })
    }
}

// Work in unit cell coordinates. The residual is the sum of squared
// distances to tangent planes plus a small pull towards the centroid.
fn fit(s: [f64; 8]) -> Result<Vec3, &'static str> {
    let mut planes = [(Vec3::ZERO, 0.); 12];
    let mut count = 0;
    let mut center = Vec3::ZERO;
    for axis in [1, 2, 4] {
        for i in 0..8 {
            if i & axis != 0 {
                continue;
            }
            let a = *s.get(i).ok_or(BAD)?;
            let b = *s.get(i | axis).ok_or(BAD)?;
            if (a > 0.) == (b > 0.) {
                continue;
            }
            let t = a / (a - b);
            let xyz = [1, 2, 4].map(|bit| {
                if bit == axis {
                    t
                } else {
                    f64::from(i & bit != 0)
                }
            });
            let p = Vec3::from(xyz);
            let slope = |bit: usize| -> Result<f64, &'static str> {
                let diff = |j| -> Result<f64, &'static str> {
                    Ok(*s.get(j | bit).ok_or(BAD)? - *s.get(j & !bit).ok_or(BAD)?)
                };
                Ok((1. - t) * diff(i)? + t * diff(i | axis)?)
            };
            let n = Vec3::new(slope(1)?, slope(2)?, slope(4)?);
            let len = n.len();
            if !len.is_finite() || len <= 0. {
                return Err(BAD);
            }
            let n = n / len;
            *planes.get_mut(count).ok_or(BAD)? = (n, n.dot(p));
            center += p;
            count += 1;
        }
    }
    if count == 0 {
        return Err(BAD);
    }
    let center = center / count as f64;
    let mut q = center;
    // Unit normals bound the largest eigenvalue by the number of planes.
    // Project each step onto the open cell to keep adjacent vertices apart.
    for _ in 0..20 {
        let mut gradient = (q - center) * 0.01;
        for &(n, d) in planes.iter().take(count) {
            gradient += n * (n.dot(q) - d);
        }
        q -= gradient / (count as f64 + 0.01);
        q = Vec3::from([q.x, q.y, q.z].map(|v| v.clamp(0.001, 0.999)));
    }
    Ok(q)
}
