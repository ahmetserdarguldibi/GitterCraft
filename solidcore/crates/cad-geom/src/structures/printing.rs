//! Horizontal layer inspection in the stock's local coordinates.
use super::{MEMORY, filled, voxel::Volume};

/// Measurements on XY samples at layer midpoints.
#[derive(Debug)]
pub struct Slices {
    /// Nominal quantization including a possible partial last layer.
    pub layers: usize,
    /// Number of slices with material.
    pub occupied: usize,
    /// Largest projected material area in mm².
    pub peak_mm2: f64,
    /// Volume in mm³ with last layer truncated at the model bounds.
    pub volume_mm3: f64,
    /// Sum of material areas above air in the preceding slice.
    pub unsupported_mm2: f64,
    /// First material projected area in mm².
    pub contact_mm2: f64,
    /// Number of unsupported material sites without neighbouring contact.
    pub isolated_samples: usize,
}

/// Inspect layer area and strict vertical support. This does not model a process.
pub fn inspect(grid: &Volume, layer: f64) -> Result<Slices, &'static str> {
    let (origin, [sx, sy, _], [nx, ny, _], _) = grid.grid();
    let (low, high) = (grid.bounds.min.z, grid.bounds.max.z);
    if !((0.001..=100.).contains(&layer) && high > low && high.is_finite() && low.is_finite()) {
        return Err("Use a layer height between 0.001 and 100 mm on a nonempty grid");
    }
    let layers = ((high - low) / layer).ceil() as usize;
    let plane = nx.checked_mul(ny).ok_or(MEMORY)?;
    if layers > 100000 || plane.checked_mul(layers).is_none_or(|n| n > 100_000_000) {
        return Err("Use a larger layer height or coarser grid");
    }
    let mut prior = filled(plane, false)?;
    let mut current = filled(plane, false)?;
    let mut result = Slices {
        layers,
        occupied: 0,
        peak_mm2: 0.,
        volume_mm3: 0.,
        unsupported_mm2: 0.,
        contact_mm2: 0.,
        isolated_samples: 0,
    };
    let area = sx * sy;
    for k in 0..layers {
        let bottom = low + layer * k as f64;
        let dz = layer.min(high - bottom);
        let z = bottom + 0.5 * dz;
        let mut count = 0;
        for (i, solid) in current.iter_mut().enumerate() {
            let (x, y) = (i % nx, i / nx);
            *solid = grid.sample([origin[0] + sx * x as f64, origin[1] + sy * y as f64, z]) > 0.;
            if !*solid {
                continue;
            }
            count += 1;
            if !prior.get(i).copied().unwrap_or(false) && result.occupied > 0 {
                result.unsupported_mm2 += area;
                let mut supported = false;
                for row in y.saturating_sub(1)..=(y + 1).min(ny - 1) {
                    for col in x.saturating_sub(1)..=(x + 1).min(nx - 1) {
                        supported |= prior.get(row * nx + col).copied().unwrap_or(false);
                    }
                }
                if !supported {
                    result.isolated_samples += 1;
                }
            }
        }
        if count > 0 {
            let size = area * f64::from(count);
            if result.occupied == 0 {
                result.contact_mm2 = size;
            }
            result.occupied += 1;
            result.peak_mm2 = result.peak_mm2.max(size);
            result.volume_mm3 += size * dz;
        }
        std::mem::swap(&mut prior, &mut current);
    }
    if result.occupied == 0 {
        return Err("No layer intersects material. Reduce layer height");
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    use cad_values::Vec3;
    #[test]
    fn voxel_print_truncates_top_layer() {
        let (grid, _) = super::super::voxel::Primitive::Block {
            low: Vec3::ZERO,
            size: Vec3::new(8., 8., 4.),
        }
        .evaluate(0.25, None)
        .unwrap();
        let report = inspect(&grid, 0.6).unwrap();
        assert_eq!(report.layers, 7);
        assert_eq!(report.occupied, 7);
        assert_eq!(report.isolated_samples, 0);
        assert!((report.volume_mm3 - 256.).abs() < 30.);
        assert!(inspect(&grid, 0.).is_err());
    }
}
