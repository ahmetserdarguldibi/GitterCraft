//! Worst-case fit arithmetic. Dimension deviations are entered in micrometres.
pub fn clearance(shaft: f64, bore: f64, shaft_um: [f64; 2], bore_um: [f64; 2]) -> Option<[f64; 2]> {
    let limits = |base: f64, d: [f64; 2]| {
        let a = d.map(|v| base + v / 1000.);
        (base.is_finite() && base > 0. && a[0] > 0. && a[1].is_finite() && a[0] <= a[1]).then_some(a)
    };
    let s = limits(shaft, shaft_um)?;
    let b = limits(bore, bore_um)?;
    Some([b[0] - s[1], b[1] - s[0]])
}

/// Required nominal diameter assuming uniform linear contraction, with an
/// additional measured diametral undersize after contraction.
pub fn compensated(target: f64, shrink_percent: f64, undersize: f64) -> Option<f64> {
    let d = (target + undersize) / (1. - shrink_percent / 100.);
    ((0.0..100.).contains(&shrink_percent) && target > 0. && d.is_finite() && d > 0.).then_some(d)
}

#[test]
fn worst_limits_and_shrinkage() {
    let [a, b] = clearance(20., 20., [-12., -2.], [0., 21.]).unwrap();
    assert!((a - 0.002).abs() < 1e-10 && (b - 0.033).abs() < 1e-10);
    assert!(clearance(20., 20., [2., 1.], [0., 1.]).is_none());
    assert!((compensated(19.7, 1., 0.1).unwrap() - 20.).abs() < 1e-9);
    assert!(compensated(20., 100., 0.).is_none());
}
