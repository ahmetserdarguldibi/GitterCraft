//! Ideal speeds only. The carrier output in the 3D model remains independent.
#[derive(Clone, Copy)]
pub struct Stage {
    pub sun: u32,
    pub ring: u32,
    pub input: usize,
    pub second: usize,
    pub second_rpm: f64,
}

/// Willis constraint for [sun, ring, carrier]. The remaining member is the output.
pub fn speeds(s: Stage, rpm: f64) -> Option<([f64; 3], usize)> {
    if s.sun < 1
        || s.ring <= s.sun
        || (s.ring - s.sun) % 2 != 0
        || s.input >= 3
        || s.second >= 3
        || s.input == s.second
        || !rpm.is_finite()
        || !s.second_rpm.is_finite()
    {
        return None;
    }
    let z = f64::from(s.sun);
    let r = f64::from(s.ring);
    let coeff = [z, r, -z - r];
    let out = 3 - s.input - s.second;
    let mut values = [0.; 3];
    values[s.input] = rpm;
    values[s.second] = s.second_rpm;
    values[out] = -(coeff[s.input] * rpm + coeff[s.second] * s.second_rpm) / coeff[out];
    values[out].is_finite().then_some((values, out))
}

#[test]
fn roles_and_differential() {
    let s = Stage { sun: 20, ring: 60, input: 0, second: 1, second_rpm: 0. };
    let (a, out) = speeds(s, 1200.).unwrap();
    assert_eq!(a[out], 300.);
    let (b, _) = speeds(Stage { input: 2, ..s }, 300.).unwrap();
    assert_eq!(b[0], 1200.);
    let (c, _) = speeds(Stage { second_rpm: -400., ..s }, 1200.).unwrap();
    assert_eq!(c[2], 0.);
    assert!(speeds(Stage { ring: 59, ..s }, 1200.).is_none());
    assert!(speeds(Stage { input: 1, ..s }, 1200.).is_none());
}
