//! Uncapped level sets. Keep an open sheet distinct from solid voxel stock.
use super::{
    Grid, Layer, MEMORY, Mesh, Output, combine, contour, evaluator, filled, projected,
    voxel::Volume,
};
use std::f64::consts::TAU;

impl Volume {
    /// Sample a level set over the carrier and clip the piecewise-linear
    /// patches against the stock field without creating boundary caps.
    pub fn level_surface(
        &self,
        l: &Layer,
        spacing: Option<f64>,
        available: Option<u64>,
    ) -> Result<Output, &'static str> {
        l.validate()?;
        if !l.open_surface() || l.start != 0. || l.end != 100. || l.skin != 0. {
            return Err("Use a single full-length TPMS surface without skin");
        }
        let a = self.bounds.min;
        let b = self.bounds.max;
        let origin = [a.x, a.y, a.z];
        let span = [b.x - a.x, b.y - a.y, b.z - a.z];
        let step = spacing.unwrap_or(l.pitch / 32.).min(if l.sampling > 0. {
            l.sampling
        } else {
            f64::INFINITY
        });
        if !(1e-6..=1e6).contains(&step) || !span.iter().all(|&d| d > 0. && d / step < 100000.) {
            return Err("Invalid surface dimensions");
        }
        let n = span.map(|d| (d / step).ceil() as usize + 1);
        let count = n
            .into_iter()
            .try_fold(1usize, usize::checked_mul)
            .ok_or(MEMORY)?;
        let budget = usize::try_from(available.unwrap_or(512 << 20) / 2).unwrap_or(usize::MAX);
        let free = budget
            .checked_sub(count.checked_mul(8).ok_or(MEMORY)?)
            .ok_or(MEMORY)?;
        let grid = Grid {
            origin,
            n,
            first: 0,
            full_z: n[2],
            step,
            spacing: combine(span, n, |d, k| d / (k - 1) as f64),
        };
        let mut values = filled(count, 0.)?;
        let f = evaluator::<f32>(&l.pattern).ok_or("Unknown field")?;
        let axis = match l.axis.as_str() {
            "X" | "-X" => 0,
            "Y" | "-Y" => 1,
            _ => 2,
        };
        let (s, c) = crate::det::sin_cos(l.angle);
        for (i, v) in values.iter_mut().enumerate() {
            let [u, w, h] = projected(combine(grid.point(i), origin, |x, y| x - y), axis);
            let xyz = [u * c - w * s, u * s + w * c, h].map(|x| x / l.pitch);
            let p = l
                .design
                .variation
                .as_ref()
                .map_or(xyz, |var| var.phases(xyz, l.pitch, projected(span, axis)));
            let field = if let Some([sigma, level]) = l.design.studio.advanced.radial {
                radial(p.map(|x| x * TAU), sigma) - level
            } else if let Some(custom) = &l.design.studio.field {
                custom.value(p).0
            } else {
                let [x, y, z] = p.map(|q| (q * TAU) as f32);
                f64::from(f(x, y, z))
            };
            *v = field - l.level;
            if !v.is_finite() {
                return Err("Non-finite surface field");
            }
        }
        let mut mesh = Mesh {
            budget: free / 3,
            ..Mesh::default()
        };
        contour(&grid, &values, |_, _, t| t.clamp(0.001, 0.999), &mut mesh)?;
        let mut vertices = mesh.vertices;
        let mut faces = Vec::new();
        faces
            .try_reserve(mesh.faces.len() * 2)
            .map_err(|_| MEMORY)?;
        let mut cuts = std::collections::HashMap::new();
        for [a, b, c] in mesh.faces {
            let mut polygon = Vec::with_capacity(4);
            for (i, j) in [(a, b), (b, c), (c, a)] {
                let p = *vertices.get(i as usize).ok_or(MEMORY)?;
                let q = *vertices.get(j as usize).ok_or(MEMORY)?;
                let d = self.sample([p.x, p.y, p.z]);
                let e = self.sample([q.x, q.y, q.z]);
                if d >= 0. {
                    polygon.push(i);
                }
                if (d < 0.) != (e < 0.) && d != 0. && e != 0. {
                    let key = (i.min(j), i.max(j));
                    let id = if let Some(&id) = cuts.get(&key) {
                        id
                    } else {
                        let id = u32::try_from(vertices.len()).map_err(|_| MEMORY)?;
                        vertices.try_reserve(1).map_err(|_| MEMORY)?;
                        cuts.try_reserve(1).map_err(|_| MEMORY)?;
                        vertices.push(p + (q - p) * (d / (d - e)));
                        cuts.insert(key, id);
                        id
                    };
                    polygon.push(id);
                }
            }
            if let Some((&first, rest)) = polygon.split_first() {
                for pair in rest.windows(2) {
                    if let &[i, j] = pair {
                        faces.push([first, i, j]);
                    }
                }
            }
        }
        if faces.is_empty() {
            return Err("The selected level misses the carrier");
        }
        // Only publish referenced nodes, including on curved stock.
        let mut map = filled(vertices.len(), u32::MAX)?;
        let mut points = Vec::new();
        points.try_reserve(vertices.len()).map_err(|_| MEMORY)?;
        for i in faces.iter_mut().flatten() {
            let index = *i as usize;
            let id = map.get_mut(index).ok_or(MEMORY)?;
            if *id == u32::MAX {
                *id = points.len() as u32;
                points.push(*vertices.get(index).ok_or(MEMORY)?);
            }
            *i = *id;
        }
        Ok((points, faces))
    }
}

// Six equal Gaussian lobes around one subtractive central kernel.
pub(super) fn radial(p: [f64; 3], sigma: f64) -> f64 {
    let norm = p.iter().map(|x| x * x).sum::<f64>();
    let a = 0.225 * TAU;
    let kernel = |d: f64| crate::det::exp(-d.max(0.) / (2. * sigma * sigma));
    p.into_iter()
        .map(|x| kernel(norm + a * a - 2. * x * a) + kernel(norm + a * a + 2. * x * a))
        .sum::<f64>()
        - 0.65 * kernel(norm)
}
