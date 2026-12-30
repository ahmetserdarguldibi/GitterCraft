//! Integrate the nominal carrier independently of the displayed yarn mesh.
use super::{Envelope, Layer, Vec3, carrier, layout};
use crate::structures::voxel::Volume;

/// Nominal carrier volume and sampled material, in mm and mm³.
#[derive(Clone, Debug)]
pub struct WeaveReport {
    /// Integral of the closed carrier.
    pub reference_mm3: f64,
    /// Occupied volume including material extending beyond the carrier.
    pub material_mm3: f64,
    /// World Z, nominal area and material area in mm². Zero reference means a gap.
    pub sections: Vec<[f64; 3]>,
}

impl WeaveReport {
    /// Material as a percentage of the nominal volume, without clipping.
    pub fn percent(&self) -> f64 {
        100. * self.material_mm3 / self.reference_mm3
    }

    /// A missing percentage separates disconnected intervals along Z.
    pub fn profile(&self) -> Vec<(f64, Option<f64>)> {
        self.sections
            .iter()
            .map(|&[z, a, m]| (z, (a > 0.).then(|| 100. * m / a)))
            .collect()
    }
}

// Integrate z dx dy over oriented parameter patches. At each horizontal
// cut, the projected area above the cut gives the signed cross section.
// Prefix sums handle the constant part below each patch.
struct Flux {
    volume: f64,
    z0: f64,
    dz: f64,
    prefix: Vec<f64>,
    partial: Vec<f64>,
}
impl Flux {
    fn add(&mut self, a: Vec3, b: Vec3, c: Vec3) {
        let area = 0.5 * ((b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y));
        if area == 0. {
            return;
        }
        self.volume += area * (a.z + b.z + c.z) / 3.;
        let mut heights = [a.z, b.z, c.z];
        heights.sort_by(f64::total_cmp);
        let [lo, mid, hi] = heights;
        let at = |z: f64| (((z - self.z0) / self.dz).ceil() as usize).min(self.partial.len());
        let (start, end) = (at(lo), at(hi));
        self.prefix[0] += area;
        self.prefix[start] -= area;
        for i in start..end {
            let z = self.z0 + i as f64 * self.dz;
            let fraction = if z <= lo {
                1.
            } else if z >= hi {
                0.
            } else if z < mid {
                1. - (z - lo).powi(2) / ((hi - lo) * (mid - lo))
            } else {
                (hi - z).powi(2) / ((hi - lo) * (hi - mid))
            };
            self.partial[i] += area * fraction;
        }
    }
    fn surface(&mut self, nu: usize, nv: usize, f: impl Fn(f64, f64) -> Vec3) {
        let row = |j: usize| {
            (0..=nu)
                .map(|i| f(i as f64 / nu as f64, j as f64 / nv as f64))
                .collect::<Vec<_>>()
        };
        let mut lower = row(0);
        for j in 1..=nv {
            let upper = row(j);
            for (a, b) in lower.windows(2).zip(upper.windows(2)) {
                self.add(a[0], a[1], b[1]);
                self.add(a[0], b[1], b[0]);
            }
            lower = upper;
        }
    }
}

/// Close poles, ends and sector boundaries virtually. Holes, plates and
/// strand edits affect only the sampled material, never this reference.
pub fn weave_report(l: &Layer, stock: &Volume, grid: &Volume) -> Result<WeaveReport, &'static str> {
    if l.family != "network" || l.design.imported.is_some() {
        return Err("Select a parametric Weave carrier");
    }
    let (origin, [dx, dy, dz], [nx, ny, nz], values) = grid.grid();
    let plane = nx.checked_mul(ny).ok_or("Invalid grid")?;
    if nx < 3 || ny < 3 || nz < 3 || plane.checked_mul(nz) != Some(values.len()) || !(dz > 0.) {
        return Err("Invalid grid");
    }
    let size = stock.bounds.size();
    let span = [size.x, size.y, size.z];
    let envelope = if l.design.profile == "Stock wrap" {
        Some(Envelope::scan(stock, span)?)
    } else {
        None
    };
    let local = layout::Local::new(&l.design, span);
    let mut base = l.clone();
    if local.is_some() {
        base.design.modifiers.clear();
    }
    base.design.clearance = 0.;
    base.design.density = 0.;
    let point = |s, t, r| {
        let p = carrier(&base, span, s, t, envelope.as_ref(), r);
        local.as_ref().map_or(p, |m| m.point(p)).p
    };
    let count = nz - 2;
    let mut flux = Flux {
        volume: 0.,
        z0: origin[2] + dz - stock.bounds.min.z,
        dz,
        prefix: vec![0.; count + 1],
        partial: vec![0.; count],
    };
    flux.surface(192, 128, |s, t| point(s, t, 1.));
    if l.design.profile != "Torus" {
        flux.surface(192, 16, |s, r| point(s, 0., r));
        flux.surface(192, 16, |s, r| point(s, 1., 1. - r));
        if l.design.wrap.is_some() || l.design.wrap_frame.is_some() {
            flux.surface(16, 128, |r, t| point(0., t, r));
            flux.surface(16, 128, |r, t| point(1., t, 1. - r));
        }
    }
    if !flux.volume.is_finite() || flux.volume <= 0. {
        return Err("Invalid Weave reference volume");
    }
    let mut area = 0.;
    let mut material = 0.;
    let mut sections = Vec::with_capacity(count);
    for (i, slab) in values.chunks_exact(plane).skip(1).take(count).enumerate() {
        area += flux.prefix[i];
        let nominal = area + flux.partial[i];
        let nominal = if nominal > size.x * size.y * 1e-10 {
            nominal
        } else {
            0.
        };
        let occupied = slab
            .chunks_exact(nx)
            .skip(1)
            .take(ny - 2)
            .map(|row| row[1..nx - 1].iter().filter(|v| **v > 0.).count())
            .sum::<usize>() as f64
            * dx
            * dy;
        material += occupied * dz;
        sections.push([origin[2] + (i + 1) as f64 * dz, nominal, occupied]);
    }
    Ok(WeaveReport {
        reference_mm3: flux.volume,
        material_mm3: material,
        sections,
    })
}
