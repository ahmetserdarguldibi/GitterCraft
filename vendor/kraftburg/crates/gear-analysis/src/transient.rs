//! A single, constant-acceleration segment, with resistance opposing motion.
use std::f64::consts::TAU;
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ramp {
    pub acceleration_rad_s2: f64,
    pub torque_nm: f64,
    pub peak_w: f64,
    pub work_j: f64,
    pub revolutions: f64,
}
pub fn ramp(inertia: f64, start_rpm: f64, end_rpm: f64, seconds: f64, resistance_nm: f64) -> Option<Ramp> {
    if ![inertia, start_rpm, end_rpm, seconds, resistance_nm].into_iter().all(f64::is_finite)
        || inertia <= 0.
        || seconds <= 0.
        || resistance_nm < 0.
        || (start_rpm == 0. && end_rpm == 0.)
        || (start_rpm != 0. && end_rpm != 0. && start_rpm.signum() != end_rpm.signum())
    {
        return None;
    }
    let [a, b] = [start_rpm, end_rpm].map(|v| v * (TAU / 60.));
    let peak = if a.abs() > b.abs() { a } else { b };
    let acceleration_rad_s2 = (b - a) / seconds;
    let torque_nm = inertia * acceleration_rad_s2 + resistance_nm.copysign(peak);
    let angle = (0.5 * a + 0.5 * b) * seconds;
    let revolutions = angle.abs() / TAU;
    let peak_w = peak * torque_nm;
    let work_j = angle * torque_nm;
    [acceleration_rad_s2, torque_nm, peak_w, work_j, revolutions].into_iter().all(f64::is_finite).then_some(Ramp {
        acceleration_rad_s2,
        torque_nm,
        peak_w,
        work_j,
        revolutions,
    })
}
#[cfg(test)]
mod tests {
    use super::*;
    fn near(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-10 * b.abs().max(1.));
    }
    #[test]
    fn shock_ramp_obeys_work_energy_theorem() {
        let r = ramp(2., 60., 180., 0.01, 4.).unwrap();
        near(r.work_j, 8. * TAU * TAU + 4. * TAU * 0.02);
        near(r.peak_w, 3. * TAU * r.torque_nm);
    }
    #[test]
    fn constant_speed_forward_and_reverse() {
        for s in [-1., 1.] {
            let r = ramp(1., s * 60., s * 60., 2., 3.).unwrap();
            near(r.revolutions, 2.);
            near(r.torque_nm, s * 3.);
            near(r.work_j, 6. * TAU);
        }
    }
    #[test]
    fn forward_and_reverse_startup_are_symmetric() {
        let a = ramp(2., 0., 120., 2., 1.).unwrap();
        let b = ramp(2., 0., -120., 2., 1.).unwrap();
        near(a.torque_nm, -b.torque_nm);
        near(a.peak_w, b.peak_w);
        near(a.revolutions, 2.);
        near(a.torque_nm, 2. * TAU + 1.);
    }
    #[test]
    fn forward_and_reverse_stop_and_free_coast() {
        for s in [-1., 1.] {
            let r = ramp(1., s * 60., 0., 1., 0.).unwrap();
            near(r.peak_w, -TAU * TAU);
            near(r.work_j, -TAU * TAU / 2.);
            near(ramp(1., s * 60., 0., 1., TAU).unwrap().work_j, 0.);
        }
    }
    #[test]
    fn rejects_direction_reversal_and_invalid_bounds() {
        for args in [
            [1., -10., 2., 1., 0.],
            [1., 0., 0., 1., 0.],
            [0., 10., 0., 1., 0.],
            [1., 10., 0., 0., 0.],
            [1., 10., 0., 1., -1.],
            [1., f64::NAN, 0., 1., 0.],
            [f64::MAX, 120., 0., 1., 1.],
        ] {
            let [j, a, b, t, r] = args;
            assert!(ramp(j, a, b, t, r).is_none());
        }
    }
}
