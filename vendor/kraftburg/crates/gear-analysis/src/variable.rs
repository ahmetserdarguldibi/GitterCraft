//! Pitch curves of external, one-turn conjugate pairs. Output angle is a magnitude.
use std::f64::consts::TAU;
#[derive(Clone, Copy, Debug)]
pub struct Sample {
    pub input: f64,
    pub output: f64,
    pub ratio: f64,
    pub radii: [f64; 2],
}
pub fn pair(distance: f64, e: f64, lobes: u32, ellipse: bool) -> Option<Vec<Sample>> {
    if !distance.is_finite() || distance <= 0. || !(0.0..0.95).contains(&e) || !(1..=12).contains(&lobes) {
        return None;
    }
    let mut out = Vec::with_capacity(721);
    for i in 0..=720 {
        let input = TAU * i as f64 / 720.;
        let (ratio, output) = if ellipse {
            let k = (1. + e) / (1. - e);
            let half = input / 2.;
            ((1. - e * e) / (1. + e * e - 2. * e * input.cos()), 2. * (k * half.sin()).atan2(half.cos()))
        } else {
            let n = lobes as f64;
            (1. + e * (n * input).cos(), input + e * (n * input).sin() / n)
        };
        let r = distance / (1. + ratio);
        out.push(Sample { input, output, ratio, radii: [ratio * r, r] });
    }
    Some(out)
}
/// Fixed outer ring, rotating eccentric or wave generator, flexible sleeve or disc output.
pub fn reduced(rpm: f64, outer: u32, inner: u32) -> Option<f64> {
    if inner < 3 || outer <= inner {
        return None;
    }
    let n = -rpm * f64::from(outer - inner) / f64::from(inner);
    n.is_finite().then_some(n)
}
#[test]
fn variable_pair_closure_and_rolling() {
    for ellipse in [true, false] {
        let v = pair(75., 0.4, 3, ellipse).unwrap();
        assert!((v[720].output - TAU).abs() < 1e-12);
        for s in v.windows(3) {
            let q = s[1];
            let slope = (s[2].output - s[0].output) / (s[2].input - s[0].input);
            assert!((slope - q.ratio).abs() < 0.0002);
            assert!((q.radii[0] + q.radii[1] - 75.).abs() < 1e-12);
            assert!((q.radii[0] / q.radii[1] - q.ratio).abs() < 1e-12);
        }
    }
    assert_eq!(reduced(1500., 101, 100), Some(-15.));
    assert_eq!(reduced(1500., 102, 100), Some(-30.));
    assert_eq!(reduced(1., 20, 20), None);
}
