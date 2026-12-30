//! User-factor worksheet, limited to external straight teeth at standard centers.
//! Does not derive all rating factors, allowable stresses or standard compliance.
use gear_core::{Gear, GearKind, Material, RatingInput};

#[derive(Debug, Clone, Copy)]
pub struct Stress {
    pub root: f64,
    pub flank: f64,
}

pub struct Reference {
    pub ft: f64,
    pub fnormal: f64,
    pub width: f64,
    pub module: f64,
    pub pinion_d: f64,
    pub ratio: f64,
    pub ze: f64,
}
fn positive(a: &[f64]) -> bool {
    a.iter().all(|v| v.is_finite() && *v > 0.)
}

impl Reference {
    pub fn new(a: &Gear, b: &Gear, material: Material, ft: f64, normal: f64) -> Option<Self> {
        if [a, b].iter().any(|g| g.kind != GearKind::Cylindrical || g.geometry.helix != 0. || g.geometry.is_undercut())
            || (a.geometry.profile_shift + b.geometry.profile_shift).abs() > 1e-9
            || a.geometry.module != b.geometry.module
            || a.geometry.pressure_angle != b.geometry.pressure_angle
        {
            return None;
        }
        let compliance = |g: &Gear| {
            let m = g.material_data(material);
            (1. - m.poisson * m.poisson) / m.elasticity
        };
        let ze = (std::f64::consts::PI * (compliance(a) + compliance(b))).sqrt().recip();
        let (x, y) = (a.pitch_radius(), b.pitch_radius());
        let width = a.face_width.min(b.face_width);
        let module = a.geometry.module;
        if !positive(&[x, y, width, module, ze, ft, normal]) {
            return None;
        }
        Some(Self { ft, fnormal: normal, width, module, pinion_d: 2. * x.min(y), ratio: x.max(y) / x.min(y), ze })
    }
    fn stresses(&self, root_multiplier: f64, flank_multiplier: f64) -> Option<Stress> {
        let root = self.ft / (self.width * self.module) * root_multiplier;
        let flank = self.ze * (self.ft / (self.width * self.pinion_d) * flank_multiplier).sqrt();
        positive(&[root, flank]).then_some(Stress { root, flank })
    }
    pub fn iso(&self, r: &RatingInput) -> Option<Stress> {
        let [y, kf, z, kh] = r.iso;
        if r.source.trim().is_empty() || !positive(&r.iso) {
            return None;
        }
        self.stresses(y * kf, z * z * kh * (self.ratio + 1.) / self.ratio)
    }
    pub fn agma_d04(&self, r: &RatingInput) -> Option<Stress> {
        let [k, kb, yj, zr, zi] = r.agma;
        if r.source.trim().is_empty() || !positive(&r.agma) {
            return None;
        }
        self.stresses(k * kb / yj, k * zr / zi)
    }
    pub fn wear_mm3(&self, r: &RatingInput) -> Option<f64> {
        if r.source.trim().is_empty() || !positive(&r.wear) {
            return None;
        }
        let [k, h, s] = r.wear;
        let volume = k * self.fnormal * s / h;
        positive(&[volume]).then_some(volume)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn pa25_conditional_width_d04() {
        // Gear Solutions 2018, Tables 2–4. See docs/AGMA_REFERENCES.md.
        // Only the flank is checked. Width assumed, YJ not published.
        let p = Reference {
            ft: 2. * 900_000. / 64.,
            fnormal: 28125. / 25_f64.to_radians().cos(),
            width: 50.,
            module: 2.,
            pinion_d: 64.,
            ratio: 116. / 64.,
            ze: 190.20,
        };
        let r = RatingInput { source: "PA25 conditional".into(), agma: [1., 1., 1., 1., 0.112], ..Default::default() };
        let h = p.agma_d04(&r).unwrap().flank;
        assert_eq!(p.ft, 28125.);
        assert!((h - 1684.89).abs() < 0.01);
        assert!((1550. * 1.126 / h - 1.036).abs() < 0.0005);
    }
    #[test]
    fn separate_factor_paths_and_wear() {
        let p = Reference { ft: 1000., fnormal: 1100., width: 10., module: 2., pinion_d: 50., ratio: 2., ze: 190. };
        let mut r = RatingInput {
            source: "synthetic".into(),
            iso: [3., 1.2, 2., 1.25],
            agma: [1.25, 1.2, 0.3, 1., 0.1],
            wear: [0.00001, 1000., 10000.],
            ..Default::default()
        };
        let iso = p.iso(&r).unwrap();
        assert!((iso.root - 180.).abs() < 1e-9);
        assert!((iso.flank - 735.8668357794092).abs() < 1e-7);
        let agma = p.agma_d04(&r).unwrap();
        assert!((agma.root - 250.).abs() < 1e-9);
        assert!((agma.flank - 950.).abs() < 1e-9);
        assert!((p.wear_mm3(&r).unwrap() - 0.11).abs() < 1e-9);
        r.agma[2] = 0.;
        assert!(p.agma_d04(&r).is_none() && p.iso(&r).is_some());
        r.source.clear();
        assert!(p.iso(&r).is_none() && p.wear_mm3(&r).is_none());
    }
}

/// Geometric surface factors for ordinary straight external pairs at reference
/// center distance, one or two pairs in contact. Evaluate each member separately.
pub struct Surface {
    pub epsilon: f64,
    pub zone: f64,
    pub overlap: f64,
    pub single: f64,
}
impl Surface {
    pub fn new(a: &gear_core::GearGeometry, b: &gear_core::GearGeometry) -> Option<Self> {
        if a.helix != 0.
            || b.helix != 0.
            || a.module != b.module
            || a.pressure_angle != b.pressure_angle
            || (a.profile_shift + b.profile_shift).abs() > 1e-9
        {
            return None;
        }
        let epsilon = gear_geometry::contact_ratio(a, b, a.pitch_radius() + b.pitch_radius())?;
        if !(1.0..2.0).contains(&epsilon) {
            return None;
        }
        let tangent = |g: &gear_core::GearGeometry| ((g.tip_radius() / g.base_radius()).powi(2) - 1.).sqrt();
        let first = tangent(a) - std::f64::consts::TAU / f64::from(a.teeth);
        let second = tangent(b) - (epsilon - 1.) * std::f64::consts::TAU / f64::from(b.teeth);
        if !positive(&[first, second]) {
            return None;
        }
        let angle = a.pressure_angle;
        Some(Self {
            epsilon,
            zone: (2. / (angle.sin() * angle.cos())).sqrt(),
            overlap: ((4. - epsilon) / 3.).sqrt(),
            single: (angle.tan() / (first * second).sqrt()).max(1.),
        })
    }
    pub fn product(&self) -> f64 {
        self.zone * self.overlap * self.single
    }
}

/// Nominal contact stress for external pairs and spur rings. No load or single-pair factors.
/// See docs/VALIDATION.md. Force convention follows strength::parallel (working radius for external, reference for internal).
pub struct Nominal {
    pub alpha_ratio: f64,
    pub face_ratio: f64,
    pub zone: f64,
    pub contact: f64,
    pub helix: f64,
    pub stress: f64,
    pub reference_force: f64,
}
pub fn nominal(a: &Gear, b: &Gear, material: Material, distance: f64, operating_force: f64) -> Option<Nominal> {
    if a.kind == GearKind::Ring && b.kind == GearKind::Cylindrical {
        return nominal(b, a, material, distance, operating_force);
    }
    let (ga, gb) = (&a.geometry, &b.geometry);
    if a.kind != GearKind::Cylindrical || ga.is_undercut() || !positive(&[distance, operating_force]) {
        return None;
    }
    let internal = b.kind == GearKind::Ring;
    let (alpha_ratio, working, reference_force, sign) = if internal {
        if ga.helix != 0. || gb.helix != 0. || ga.module != gb.module || ga.pressure_angle != gb.pressure_angle || ga.teeth >= gb.teeth {
            return None;
        }
        let angle = ((gb.base_radius() - ga.base_radius()) / distance).acos();
        let tip = gear_geometry::drives::ring_tip_radius(gb);
        let reach = (ga.tip_radius().powi(2) - ga.base_radius().powi(2)).sqrt();
        let entry = (tip.powi(2) - gb.base_radius().powi(2)).sqrt() - distance * angle.sin();
        if entry <= 0. || tip <= gb.base_radius() {
            return None;
        }
        ((reach - entry) / ga.base_pitch(), angle, operating_force, -1.)
    } else {
        if b.kind != GearKind::Cylindrical || gb.is_undercut() {
            return None;
        }
        (
            gear_geometry::contact_ratio(ga, gb, distance)?,
            ((ga.base_radius() + gb.base_radius()) / distance).acos(),
            operating_force * distance / (ga.pitch_radius() + gb.pitch_radius()),
            1.,
        )
    };
    let width = a.face_width.min(b.face_width);
    if !(1.0..2.0).contains(&alpha_ratio) || !positive(&[width, distance, operating_force]) {
        return None;
    }
    let beta = ga.helix.abs();
    let t = ga.transverse_angle();

    let base_helix = (beta.tan() * t.cos()).atan();
    let zone = (2. * base_helix.cos() / (t.cos().powi(2) * working.tan())).sqrt();
    let face_ratio = width * beta.sin() / (std::f64::consts::PI * ga.module);
    let share = face_ratio.min(1.);
    let contact = ((4. - alpha_ratio) / 3. * (1. - share) + share / alpha_ratio).sqrt();
    let helix = beta.cos().sqrt().recip();
    let compliance = |g: &Gear| {
        let m = g.material_data(material);
        (1. - m.poisson.powi(2)) / m.elasticity
    };
    let ze = (std::f64::consts::PI * (compliance(a) + compliance(b))).sqrt().recip();

    let stress = zone * ze * contact * helix * (reference_force / width * (0.5 / ga.pitch_radius() + sign * 0.5 / gb.pitch_radius())).sqrt();
    positive(&[stress, reference_force]).then_some(Nominal { alpha_ratio, face_ratio, zone, contact, helix, stress, reference_force })
}
