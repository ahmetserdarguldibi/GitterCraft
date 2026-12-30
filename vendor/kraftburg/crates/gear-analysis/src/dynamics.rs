//! Two free rotors coupled by a massless torsional spring.
//! All equivalent quantities refer to the selected motor shaft.
use gear_core::{GearKind, Mechanism, Mesh, Motion, Relation, relation};
use std::f64::consts::TAU;

/// Nonzero mode in Hz. The rigid-body mode has zero frequency.
pub fn natural_hz(motor: f64, load: f64, stiffness: f64) -> Option<f64> {
    if ![motor, load, stiffness].into_iter().all(|v| v.is_finite() && v > 0.) {
        return None;
    }
    let hz = (stiffness / motor + stiffness / load).sqrt() / TAU;
    (hz.is_finite() && hz > 0.).then_some(hz)
}

/// Tooth passages per second, using speed relative to the carrier on a planet set.
pub fn mesh_hz(m: &Mechanism, motion: &Motion, mesh: Mesh) -> Option<f64> {
    if motion.conflicts.contains(&mesh) || gear_core::mesh_issue(m, mesh).is_some() {
        return None;
    }
    let driver = m.gear(mesh.driver)?;
    let other = m.gear(mesh.driven)?;
    let rpm = motion.speed(driver.shaft)?;
    let output = motion.speed(other.shaft)?;
    let relative = match relation(driver.kind, other.kind)? {
        Relation::Planetary => rpm - output,
        Relation::Belt if driver.kind != GearKind::TimingPulley => return None,
        _ => rpm,
    };
    tooth_passage(relative, driver.geometry.teeth)
}

fn tooth_passage(relative_rpm: f64, teeth: u32) -> Option<f64> {
    let hz = relative_rpm.abs() * f64::from(teeth) / 60.;
    (hz > 0. && hz.is_finite()).then_some(hz)
}

/// Intersection of a constant natural mode and an excitation proportional to rpm.
pub fn crossing_rpm(mode_hz: f64, excitation_hz: f64, reference_rpm: f64) -> Option<f64> {
    if ![mode_hz, excitation_hz, reference_rpm].into_iter().all(|v| v > 0. && v.is_finite()) {
        return None;
    }
    let rpm = reference_rpm * (mode_hz / excitation_hz);
    (rpm.is_finite() && rpm > 0.).then_some(rpm)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn identical_rotors_oscillate_in_opposition() {
        // Each rotor of inertia 2 feels twice the spring torque of a fixed end.
        let f = natural_hz(2., 2., 100.).unwrap();
        assert!((f * TAU - 10.).abs() < 1e-12);
        assert_eq!(natural_hz(0., 2., 100.), None);
        assert_eq!(natural_hz(2., 2., f64::NAN), None);
    }
    #[test]
    fn steady_mesh_and_harmonic_crossings() {
        let hz = tooth_passage(-1500., 20).unwrap();
        assert_eq!(hz, 500.);
        assert_eq!(crossing_rpm(250., hz, 1500.), Some(750.));
        assert_eq!(crossing_rpm(250., 2. * hz, 1500.), Some(375.));
        assert_eq!(crossing_rpm(250., 0., 1500.), None);
    }
}

/// Equivalent motor-side values. Positive torque accelerates the first rotor.
#[derive(Clone, Copy, Debug)]
pub struct StepPoint {
    pub seconds: f64,
    pub motor_rpm: f64,
    pub load_rpm: f64,
    pub shaft_nm: f64,
}

/// Exact free-free response to a constant motor torque applied at t = 0.
/// Initially equal speeds, no shaft preload and no external resisting torque.
/// Damping is viscous across the spring, given as a ratio of critical damping.
/// Display time is bounded at ten undamped periods, 64 intervals per period.
pub fn torque_step(
    motor: f64,
    load: f64,
    stiffness: f64,
    initial_rpm: f64,
    torque_nm: f64,
    damping_ratio: f64,
    periods: u32,
) -> Option<Vec<StepPoint>> {
    let hz = natural_hz(motor, load, stiffness)?;
    if !(0.0..=1.).contains(&damping_ratio) || !(1..=10).contains(&periods) || !initial_rpm.is_finite() || !torque_nm.is_finite() {
        return None;
    }
    let total = motor + load;
    let rate = hz * TAU;
    let decay = rate * damping_ratio;
    let damped = rate * ((1. - damping_ratio) * (1. + damping_ratio)).sqrt();
    if !total.is_finite() || !rate.is_finite() {
        return None;
    }
    (0..=periods * 64)
        .map(|i| {
            let t = (f64::from(i) / 64.) / hz;
            let e = (-decay * t).exp();
            let (sin, cos) = (damped * t).sin_cos();
            let sinc = if damped == 0. { t } else { sin / damped };
            let mean_rpm = initial_rpm + torque_nm / total * t * (60. / TAU);
            let relative_rpm = torque_nm / motor * e * sinc * (60. / TAU);
            let motor_rpm = mean_rpm + (load / total) * relative_rpm;
            let load_rpm = mean_rpm - (motor / total) * relative_rpm;
            let shaft_nm = torque_nm * (load / total) * (1. - e * (cos - decay * sinc));
            [t, motor_rpm, load_rpm, shaft_nm].into_iter().all(f64::is_finite).then_some(StepPoint { seconds: t, motor_rpm, load_rpm, shaft_nm })
        })
        .collect()
}

#[cfg(test)]
mod step_tests {
    use super::*;
    #[test]
    fn half_period_doubles_equilibrium_torque() {
        let points = torque_step(2., 2., 100., 450., 10., 0., 1).unwrap();
        assert_eq!(points.len(), 65);
        assert_eq!(points[0].motor_rpm, 450.);
        assert_eq!(points[0].load_rpm, 450.);
        assert_eq!(points[0].shaft_nm, 0.);
        assert!((points[32].shaft_nm - 10.).abs() < 1e-10);
        assert!((points[32].motor_rpm - points[32].load_rpm).abs() < 1e-10);
        assert!(points[64].shaft_nm.abs() < 1e-10);
        assert!((points[64].motor_rpm - 465.).abs() < 1e-10);
    }
    #[test]
    fn angular_impulse_is_independent_of_internal_damping() {
        for damping in [0., 0.3, 0.99999999, 1.] {
            let points = torque_step(1., 3., 70., 0., -8., damping, 5).unwrap();
            for p in &points {
                let momentum = (p.motor_rpm + 3. * p.load_rpm) * TAU / 60.;
                assert!((momentum + 8. * p.seconds).abs() < 1e-9);
            }
            if damping == 1. {
                assert!((points.last().unwrap().shaft_nm + 6.).abs() < 1e-9);
            }
        }
        assert!(torque_step(1., 3., 70., 0., 8., 1.1, 1).is_none());
        assert!(torque_step(1., 3., 70., 0., 8., 0., 11).is_none());
    }
}
