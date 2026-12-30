//! Inverse candidate search for standard spur gears from an outside-diameter measurement.
//!
//! A single tooth count and tip diameter cannot uniquely identify pressure angle or
//! distinguish every `(module, profile_shift)` combination within measurement tolerance,
//! so all matching candidates are returned rather than collapsing ambiguity.

use gear_core::STANDARD_MODULES;
use gear_geometry::GearGeometry;

/// Minimum tooth count accepted for a standard spur gear measurement.
const MIN_TEETH: u32 = 6;

/// Common standard pressure angles in degrees.
pub const PRESSURE_ANGLES_DEG: [f64; 3] = [14.5, 20.0, 25.0];

/// Discrete profile shift coefficients searched for each standard module.
pub const PROFILE_SHIFTS: [f64; 5] = [-0.5, -0.25, 0.0, 0.25, 0.5];

/// A standard spur gear parameter set consistent with a measured outside diameter.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Candidate {
    pub module: f64,
    pub pressure_deg: f64,
    pub shift: f64,
    pub outside_mm: f64,
}

/// Finds all standard spur gear candidates matching `(teeth, outside_mm)` within `tolerance_mm`.
///
/// Rejects invalid inputs (fewer than 6 teeth, non-positive or non-finite `outside_mm`,
/// negative or non-finite `tolerance_mm`) by returning an empty list. Preserves ambiguity
/// across pressure angles and discrete profile shifts.
pub fn candidates(teeth: u32, outside_mm: f64, tolerance_mm: f64) -> Vec<Candidate> {
    if teeth < MIN_TEETH || !outside_mm.is_finite() || outside_mm <= 0.0 || !tolerance_mm.is_finite() || tolerance_mm < 0.0 {
        return Vec::new();
    }

    let mut found = Vec::new();
    for &module in &STANDARD_MODULES {
        for &shift in &PROFILE_SHIFTS {
            for &pressure_deg in &PRESSURE_ANGLES_DEG {
                let geom = GearGeometry { teeth, module, pressure_angle: pressure_deg.to_radians(), profile_shift: shift, helix: 0.0 };
                let tip_radius = geom.tip_radius();
                let predicted_outside = 2.0 * tip_radius;
                if geom.root_radius() <= 0.0 || tip_radius <= geom.base_radius() || !predicted_outside.is_finite() {
                    continue;
                }
                if (predicted_outside - outside_mm).abs() <= tolerance_mm {
                    found.push(Candidate { module, pressure_deg, shift, outside_mm: predicted_outside });
                }
            }
        }
    }

    found.sort_by(|a, b| {
        let err_a = (a.outside_mm - outside_mm).abs();
        let err_b = (b.outside_mm - outside_mm).abs();
        err_a
            .total_cmp(&err_b)
            .then_with(|| a.shift.abs().total_cmp(&b.shift.abs()))
            .then_with(|| (a.pressure_deg - 20.0).abs().total_cmp(&(b.pressure_deg - 20.0).abs()))
            .then_with(|| a.pressure_deg.total_cmp(&b.pressure_deg))
            .then_with(|| a.module.total_cmp(&b.module))
            .then_with(|| a.shift.total_cmp(&b.shift))
    });

    found
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_inputs() {
        assert!(candidates(0, 44.0, 0.1).is_empty());
        assert!(candidates(5, 44.0, 0.1).is_empty());
        assert!(candidates(20, 0.0, 0.1).is_empty());
        assert!(candidates(20, -44.0, 0.1).is_empty());
        assert!(candidates(20, f64::NAN, 0.1).is_empty());
        assert!(candidates(20, f64::INFINITY, 0.1).is_empty());
        assert!(candidates(20, f64::NEG_INFINITY, 0.1).is_empty());
        assert!(candidates(20, 44.0, -0.01).is_empty());
        assert!(candidates(20, 44.0, f64::NAN).is_empty());
        assert!(candidates(20, 44.0, f64::INFINITY).is_empty());
    }

    #[test]
    fn finds_standard_gear_and_preserves_pressure_angle_ambiguity() {
        let found = candidates(20, 44.0, 0.05);
        assert_eq!(found.len(), PRESSURE_ANGLES_DEG.len());
        assert_eq!(found[0].module, 2.0);
        assert_eq!(found[0].shift, 0.0);
        assert_eq!(found[0].pressure_deg, 20.0);
        assert!((found[0].outside_mm - 44.0).abs() < 1e-12);

        for &angle in &PRESSURE_ANGLES_DEG {
            assert!(
                found.iter().any(|c| c.module == 2.0 && c.shift == 0.0 && c.pressure_deg == angle && (c.outside_mm - 44.0).abs() < 1e-12),
                "missing candidate for pressure angle {angle}"
            );
        }
    }

    #[test]
    fn preserves_module_and_shift_ambiguity() {
        // For z = 9: m = 1.25, x = +0.5 gives 1.25 * (9 + 3) = 15.0 mm,
        // and m = 1.5, x = -0.5 gives 1.5 * (9 + 1) = 15.0 mm.
        let found = candidates(9, 15.0, 0.01);
        let has_1_25 = found.iter().filter(|c| c.module == 1.25 && c.shift == 0.5).count();
        let has_1_5 = found.iter().filter(|c| c.module == 1.5 && c.shift == -0.5).count();

        assert_eq!(has_1_25, PRESSURE_ANGLES_DEG.len());
        assert_eq!(has_1_5, PRESSURE_ANGLES_DEG.len());
    }

    #[test]
    fn respects_tolerance_and_sorts_closest_first() {
        assert!(candidates(20, 44.2, 0.05).is_empty());

        let found = candidates(20, 44.2, 1.0);
        assert!(!found.is_empty());
        assert!(found.iter().all(|c| (c.outside_mm - 44.2).abs() <= 1.0));

        // m = 2.0, x = 0.0 (44.0 mm, err 0.2) must rank before m = 2.0, x = 0.25 (45.0 mm, err 0.8).
        assert_eq!(found[0].module, 2.0);
        assert_eq!(found[0].shift, 0.0);
        assert!(found.iter().any(|c| c.module == 2.0 && c.shift == 0.25));

        for pair in found.windows(2) {
            let err_a = (pair[0].outside_mm - 44.2).abs();
            let err_b = (pair[1].outside_mm - 44.2).abs();
            assert!(err_a <= err_b + 1e-12);
        }
    }

    #[test]
    fn zero_tolerance_matches_exact_only() {
        let exact = candidates(20, 44.0, 0.0);
        assert_eq!(exact.len(), PRESSURE_ANGLES_DEG.len());
        assert!(exact.iter().all(|c| c.outside_mm == 44.0));
        assert!(candidates(20, 44.01, 0.0).is_empty());
    }
}

/// Intersect outside-diameter and pin-span tolerances. Standard addendum and
/// known circular thinning are required. Keep the independently checked midpoint.
#[derive(Debug)]
pub struct Fit {
    pub candidate: Candidate,
    pub interval: [f64; 2],
    pub span: f64,
}
pub fn with_pins(teeth: u32, outside: f64, tolerance: f64, pin: f64, span: f64, span_tol: f64, thinning: f64) -> Vec<Fit> {
    use std::f64::consts::FRAC_PI_2;
    let mut fits = Vec::new();
    if teeth < MIN_TEETH
        || ![outside, pin, span].into_iter().all(|x| x.is_finite() && x > 0.)
        || ![tolerance, span_tol, thinning].into_iter().all(|x| x.is_finite() && x >= 0.)
    {
        return fits;
    }
    let z = f64::from(teeth);
    let chord = if teeth % 2 == 1 { (FRAC_PI_2 / z).cos() } else { 1. };
    for &module in &STANDARD_MODULES {
        let x = (outside / module - z - 2.) / 2.;
        let dx = tolerance / (2. * module);
        if x + dx < -0.5 || x - dx > 0.5 {
            continue;
        }
        for pressure_deg in PRESSURE_ANGLES_DEG {
            let alpha = pressure_deg.to_radians();
            let db = z * module * alpha.cos();
            let shift = |s: f64| {
                let phi = (db * chord / (s - pin).max(db * chord)).min(1.).acos();
                (z * (phi.tan() - phi - pin / db - alpha.tan() + alpha) + FRAC_PI_2 + thinning / module) / (2. * alpha.tan())
            };
            let lo = (x - dx).max(-0.5).max(shift(span - span_tol));
            let hi = (x + dx).min(0.5).min(shift(span + span_tol));
            if lo > hi + 1e-12 {
                continue;
            }
            let mid = ((lo + hi) / 2.).clamp(-0.5, 0.5);
            let g = GearGeometry { teeth, module, pressure_angle: alpha, profile_shift: mid, helix: 0. };
            let Some(m) = crate::metrology::over_pins(&g, thinning, pin) else {
                continue;
            };
            let outside_mm = 2. * g.tip_radius();
            if (m.over_mm - span).abs() <= span_tol + 1e-9 && (outside_mm - outside).abs() <= tolerance + 1e-9 {
                fits.push(Fit {
                    candidate: Candidate { module, pressure_deg, shift: mid, outside_mm },
                    interval: [lo.min(mid), hi.max(mid)],
                    span: m.over_mm,
                });
            }
        }
    }
    fits
}
#[test]
fn inverse_pin_span_resolves_angle_and_continuous_shift() {
    for teeth in [20, 21] {
        let g = GearGeometry { teeth, module: 2., pressure_angle: 20f64.to_radians(), profile_shift: 0.13, helix: 0. };
        let outside = 2. * g.tip_radius();
        let span = crate::metrology::over_pins(&g, 0.02, 3.4).unwrap().over_mm;
        let fits = with_pins(teeth, outside, 0.01, 3.4, span, 0.001, 0.02);
        assert_eq!(fits.len(), 1);
        let f = &fits[0];
        assert_eq!(f.candidate.pressure_deg, 20.);
        assert!(f.interval[0] < 0.13 && f.interval[1] > 0.13);
        assert!((f.span - span).abs() < 0.001);
        assert!(with_pins(teeth, outside, 0.01, 3.4, span + 100., 0.001, 0.02).is_empty());
    }
}
