//! External spur gears, ideal involute flanks. Dimensions in mm, angles in radians.
use gear_core::{GearGeometry, GearKind, kind};
use std::f64::consts::{FRAC_PI_2, PI};

/// Circular thickness at the reference diameter. Thinning is per tooth, both flanks combined.
/// https://www.sdp-si.com/D815/D815-Technical-Section.pdf#page=90
pub fn tooth_thickness(g: &GearGeometry, thinning: f64) -> Option<f64> {
    if g.helix != 0. || !kind::is_valid(GearKind::Cylindrical, g) || thinning < 0. || g.root_radius() <= 0. {
        return None;
    }
    let s = g.module * (FRAC_PI_2 + 2. * g.profile_shift * g.pressure_angle.tan()) - thinning;
    let tip_angle = (g.base_radius() / g.tip_radius()).acos();
    let half_tip = s / (2. * g.pitch_radius()) + g.pressure_angle.tan() - g.pressure_angle - tip_angle.tan() + tip_angle;
    (s > 0. && s < PI * g.module && half_tip > 0.).then_some(s)
}

#[derive(Debug, Clone, Copy)]
pub struct Measurement {
    pub phi_rad: f64,
    pub contact_diameter_mm: f64,
    pub over_mm: f64,
}

/// KHK, Table 2 and odd tooth correction.
/// https://khkgears.us/media/qnyh1sso/gear-solutions_khk_how-to-calculate-the-nominal-values-of-over-pin-or-ball-measurement-of-teeth-for-various-types-of-gearing.pdf#page=1
pub fn over_pins(g: &GearGeometry, thinning: f64, pin_mm: f64) -> Option<Measurement> {
    let s = tooth_thickness(g, thinning)?;
    let z = f64::from(g.teeth);
    let db = 2. * g.base_radius();
    let inv = pin_mm / db + g.pressure_angle.tan() - g.pressure_angle + s / (2. * g.pitch_radius()) - PI / z;
    if pin_mm <= 0. || !inv.is_finite() || inv <= 0. {
        return None;
    }
    // Solve tan(phi) - phi = inv in the monotonic roll parameter.
    let (mut lo, mut hi) = (0., inv + FRAC_PI_2);
    for _ in 0..60 {
        let t = (lo + hi) * 0.5;
        if t - t.atan() < inv {
            lo = t;
        } else {
            hi = t;
        }
    }
    let t = (lo + hi) * 0.5;
    let roll = t - pin_mm / db;
    let contact = g.base_radius() * roll.hypot(1.);
    let center = g.base_radius() * t.hypot(1.);
    let chord = if g.teeth % 2 == 1 { (FRAC_PI_2 / z).cos() } else { 1. };
    let over_mm = 2. * center * chord + pin_mm;
    if roll <= 0.
        || contact <= g.root_radius()
        || contact >= g.tip_radius()
        || center - pin_mm / 2. <= g.root_radius()
        || over_mm <= 2. * g.tip_radius()
        || !over_mm.is_finite()
    {
        return None;
    }
    Some(Measurement { phi_rad: t.atan(), contact_diameter_mm: 2. * contact, over_mm })
}

/// Signed circumferential clearance at working pitch circles. The zero-clearance
/// shift sum gives the available arc, scaled by the operating/reference radius ratio.
pub fn backlash(a: &GearGeometry, b: &GearGeometry, distance: f64, thin_a: f64, thin_b: f64) -> Option<f64> {
    tooth_thickness(a, thin_a)?;
    tooth_thickness(b, thin_b)?;
    if a.module != b.module || a.pressure_angle != b.pressure_angle || distance <= 0. || gear_geometry::contact_ratio(a, b, distance)? <= 0. {
        return None;
    }
    let x = gear_geometry::shift_sum_for_center_distance(a, b, distance)?;
    let value = (thin_a + thin_b + 2. * a.module * a.pressure_angle.tan() * (x - a.profile_shift - b.profile_shift)) * distance
        / (a.pitch_radius() + b.pitch_radius());
    value.is_finite().then_some(value)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn spur(teeth: u32) -> GearGeometry {
        GearGeometry { teeth, module: 1., pressure_angle: 20f64.to_radians(), profile_shift: 0., helix: 0. }
    }
    #[test]
    fn khk_table_two_and_odd_chord() {
        let g = spur(20);
        let p = over_pins(&g, 0., 1.7).unwrap();
        assert!((p.phi_rad.to_degrees() - 24.135).abs() < 0.00005);
        assert!((p.over_mm - 22.2941).abs() < 0.00005);
        assert!((over_pins(&spur(21), 0., 1.7).unwrap().over_mm - 23.23593933855).abs() < 1e-8);
        assert!(over_pins(&g, 0.05, 1.7).unwrap().over_mm < p.over_mm);
    }
    #[test]
    fn reference_and_working_pitch() {
        let (a, b) = (spur(20), spur(40));
        assert_eq!(tooth_thickness(&a, 0.), Some(FRAC_PI_2));
        assert!((backlash(&a, &b, 30., 0.05, 0.05).unwrap() - 0.1).abs() < 1e-10);
        assert!(backlash(&a, &b, 30.1, 0., 0.).unwrap() > 0.);
        let shifted = GearGeometry { profile_shift: 0.1, ..a };
        assert!(backlash(&shifted, &b, 30., 0., 0.).unwrap() < 0.);
    }
    #[test]
    fn invalid_measurements() {
        let mut g = spur(20);
        for pin in [0., 0.1, 10., f64::NAN] {
            assert!(over_pins(&g, 0., pin).is_none());
        }
        assert!(tooth_thickness(&g, 2.).is_none());
        assert!(backlash(&g, &g, 100., 0., 0.).is_none());
        g.helix = 0.1;
        assert!(over_pins(&g, 0., 1.7).is_none());
    }
}
