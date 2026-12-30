//! Multi-point log-log S-N interpolation and Palmgren-Miner cumulative damage
//! with separate flank accounting for forward and reverse rotation.

/// Evaluates allowable cycles `N(stress)` on a validated multi-point log-log S-N curve
/// without extrapolating outside the curve's stress span.
fn allowable_cycles(curve: &[(f64, f64)], stress: f64) -> Option<f64> {
    for segment in curve.windows(2) {
        let (n0, s0) = segment[0];
        let (n1, s1) = segment[1];
        if (s1..=s0).contains(&stress) {
            if stress == s0 {
                return Some(n0);
            }
            if stress == s1 {
                return Some(n1);
            }
            let t = (stress.ln() - s0.ln()) / (s1.ln() - s0.ln());
            let n = (n0.ln() + t * (n1.ln() - n0.ln())).exp();
            return (n.is_finite() && n > 0.0).then_some(n);
        }
    }
    None
}

fn valid_curve(curve: &[(f64, f64)]) -> bool {
    if curve.len() < 2 {
        return false;
    }
    if curve.iter().any(|&(n, s)| !n.is_finite() || n <= 0.0 || !s.is_finite() || s <= 0.0) {
        return false;
    }
    curve.windows(2).all(|w| w[1].0 > w[0].0 && w[1].1 < w[0].1)
}

/// Computes Palmgren-Miner cumulative damage `[forward, reverse]` for the two tooth flanks.
///
/// - `curve`: at least two `(cycles, stress_mpa)` points with strictly increasing positive
///   cycles and strictly decreasing positive stresses.
/// - `loads`: `(cycles, stress_mpa, reverse)` load bins; `reverse = false` accumulates on
///   flank `0` and `reverse = true` on flank `1`.
///
/// Zero-cycle or zero-stress bins are skipped after validating numeric inputs. Any invalid
/// number, malformed curve, or non-zero load stress outside the curve range returns `None`.
pub fn damage(curve: &[(f64, f64)], loads: &[(f64, f64, bool)]) -> Option<[f64; 2]> {
    if !valid_curve(curve) {
        return None;
    }

    let mut totals = [0.0_f64; 2];
    for &(cycles, stress, reverse) in loads {
        if !cycles.is_finite() || cycles < 0.0 || !stress.is_finite() || stress < 0.0 {
            return None;
        }
        if cycles == 0.0 || stress == 0.0 {
            continue;
        }
        let limit = allowable_cycles(curve, stress)?;
        let flank = usize::from(reverse);
        totals[flank] += cycles / limit;
        if !totals[flank].is_finite() {
            return None;
        }
    }

    Some(totals)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(actual: f64, expected: f64, tol: f64) {
        assert!((actual - expected).abs() <= tol, "actual={actual}, expected={expected}, diff={}", (actual - expected).abs());
    }

    #[test]
    fn multi_point_log_log_and_separate_flanks() {
        // Two segments with distinct log-log slopes.
        let curve = [(1e3, 500.0), (1e5, 250.0), (1e8, 125.0)];
        let mid_s1 = (500.0_f64 * 250.0).sqrt();
        let mid_s2 = (250.0_f64 * 125.0).sqrt();
        let mid_n1 = (1e3_f64 * 1e5).sqrt(); // 1e4
        let mid_n2 = (1e5_f64 * 1e8).sqrt(); // 10^6.5

        let loads = [(2_500.0, mid_s1, false), (mid_n2 * 0.1, mid_s2, false), (50_000.0, 250.0, true)];

        let [fwd, rev] = damage(&curve, &loads).unwrap();
        near(fwd, 2_500.0 / mid_n1 + 0.1, 1e-12);
        near(rev, 0.5, 1e-12);
    }

    #[test]
    fn skips_zero_loads_without_extrapolation_error() {
        let curve = [(1e3, 400.0), (1e6, 200.0)];
        let loads = [(1e9, 0.0, false), (0.0, 9999.0, true), (0.0, 1.0, false), (500.0, 400.0, true)];

        let [fwd, rev] = damage(&curve, &loads).unwrap();
        near(fwd, 0.0, 1e-15);
        near(rev, 0.5, 1e-12);
        assert_eq!(damage(&curve, &[]), Some([0.0, 0.0]));
    }

    #[test]
    fn rejects_extrapolation_outside_curve() {
        let curve = [(1e3, 400.0), (1e5, 200.0), (1e7, 100.0)];

        // Exact curve endpoints are accepted.
        let [fwd, rev] = damage(&curve, &[(100.0, 400.0, false), (1e6, 100.0, true)]).unwrap();
        near(fwd, 0.1, 1e-12);
        near(rev, 0.1, 1e-12);

        // Above maximum stress or below minimum stress is rejected.
        assert_eq!(damage(&curve, &[(10.0, 400.1, false)]), None);
        assert_eq!(damage(&curve, &[(10.0, 99.9, true)]), None);
    }

    #[test]
    fn rejects_invalid_curves_and_invalid_loads() {
        // Invalid curves.
        assert_eq!(damage(&[], &[]), None);
        assert_eq!(damage(&[(1e3, 400.0)], &[]), None);
        assert_eq!(damage(&[(1e3, 400.0), (1e3, 200.0)], &[]), None);
        assert_eq!(damage(&[(1e4, 400.0), (1e3, 200.0)], &[]), None);
        assert_eq!(damage(&[(1e3, 400.0), (1e5, 400.0)], &[]), None);
        assert_eq!(damage(&[(1e3, 200.0), (1e5, 400.0)], &[]), None);
        assert_eq!(damage(&[(0.0, 400.0), (1e5, 200.0)], &[]), None);
        assert_eq!(damage(&[(1e3, 400.0), (1e5, 0.0)], &[]), None);
        assert_eq!(damage(&[(1e3, f64::NAN), (1e5, 200.0)], &[]), None);
        assert_eq!(damage(&[(1e3, 400.0), (f64::INFINITY, 200.0)], &[]), None);

        // Invalid load numbers (including when paired with zero).
        let curve = [(1e3, 400.0), (1e6, 200.0)];
        assert_eq!(damage(&curve, &[(-1.0, 300.0, false)]), None);
        assert_eq!(damage(&curve, &[(10.0, -1.0, true)]), None);
        assert_eq!(damage(&curve, &[(0.0, -1.0, false)]), None);
        assert_eq!(damage(&curve, &[(f64::NAN, 300.0, false)]), None);
        assert_eq!(damage(&curve, &[(0.0, f64::NAN, false)]), None);
        assert_eq!(damage(&curve, &[(f64::INFINITY, 300.0, true)]), None);
        assert_eq!(damage(&curve, &[(10.0, f64::INFINITY, false)]), None);
    }
}
