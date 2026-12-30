//! Undamped two-inertia response referred to the motor shaft, initially at rest.
//! Prescribed angular transmission error is a moving spring reference.
use std::f64::consts::TAU;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Model {
    pub inertia: [f64; 2],
    pub stiffness: f64,
    pub backlash_rad: f64,
    pub error_rad: f64,
    pub frequency_hz: f64,
    pub load_nm: f64,
    pub seconds: f64,
    /// Signed rpm and torque (Nm). Endpoint torques are held outside the table.
    pub motor: [[f64; 2]; 3],
}

pub struct Response {
    pub steps: usize,
    pub peak_nm: f64,
    pub final_rpm: [f64; 2],
    pub max_balance_error_j: f64,
    pub energy_scale_j: f64,
    pub torque: Vec<[f64; 2]>,
    pub outside_curve: bool,
}

impl Model {
    fn drive(&self, rpm: f64) -> f64 {
        let [a, b, c] = self.motor;
        let ([x, y], [u, v]) = if rpm <= b[0] { (a, b) } else { (b, c) };
        y + (v - y) * ((rpm - x) / (u - x)).clamp(0., 1.)
    }
    fn deflection(&self, t: f64, angle: f64) -> f64 {
        let x = angle - self.error_rad * (TAU * self.frequency_hz * t).sin();
        x - x.clamp(-self.backlash_rad / 2., self.backlash_rad / 2.)
    }
    pub fn solve(&self) -> Result<Response, &'static str> {
        let [j, k] = self.inertia;
        if [j, k, self.stiffness, self.seconds].iter().any(|v| !v.is_finite() || *v <= 0.)
            || [self.backlash_rad, self.error_rad, self.frequency_hz].iter().any(|v| !v.is_finite() || *v < 0.)
            || !self.load_nm.is_finite()
            || self.motor.iter().flatten().any(|x| !x.is_finite())
            || self.motor.windows(2).any(|w| w[0][0] >= w[1][0])
        {
            return Err("Atalet, rijitlik ve süre pozitif, motor devirleri artan sırada olmalı.");
        }
        // Resolve both the torsional and excitation periods and the fastest drive slope.
        let slope = self.motor.windows(2).map(|w| ((w[1][1] - w[0][1]) / (w[1][0] - w[0][0])).abs() * 60. / TAU / j).fold(0., f64::max);
        let omega = if self.error_rad > 0. { TAU * self.frequency_hz } else { 0. };
        let rate = (self.stiffness * (1. / j + 1. / k)).sqrt().max(omega).max(slope);
        let steps = (self.seconds * rate * 32.).ceil().max(512.) as usize;
        if steps > 100_000 {
            return Err("Güvenli adım için 100 000 adım sınırı aşıldı. Süreyi kısaltın.");
        }
        let h = self.seconds / steps as f64;
        let mut out = Response {
            steps,
            peak_nm: 0.,
            final_rpm: [0.; 2],
            max_balance_error_j: 0.,
            energy_scale_j: 0.,
            torque: vec![[0., 0.]],
            outside_curve: false,
        };
        // Relative rotation, motor and load velocities, accumulated external work.
        let mut state = [0.; 4];
        let mut rhs = |t: f64, [angle, a, b, _]: [f64; 4]| {
            let rpm = a * 60. / TAU;
            out.outside_curve |= rpm < self.motor[0][0] || rpm > self.motor[2][0];
            let drive = self.drive(rpm);
            let moment = self.stiffness * self.deflection(t, angle);
            let power = drive * a - self.load_nm * b - moment * self.error_rad * omega * (omega * t).cos();
            [a - b, (drive - moment) / j, (moment - self.load_nm) / k, power]
        };
        for n in 0..steps {
            let t = n as f64 * h;
            let advance = |d: [f64; 4], dt: f64| std::array::from_fn(|i| state[i] + dt * d[i]);
            let a = rhs(t, state);
            let b = rhs(t + h / 2., advance(a, h / 2.));
            let c = rhs(t + h / 2., advance(b, h / 2.));
            let d = rhs(t + h, advance(c, h));
            state = advance(std::array::from_fn(|i| a[i] + 2. * b[i] + 2. * c[i] + d[i]), h / 6.);
            let [angle, u, v, work] = state;
            let x = self.deflection(t + h, angle);
            let moment = self.stiffness * x;
            let energy = (j * u * u + k * v * v + self.stiffness * x * x) / 2.;
            if !energy.is_finite() || !work.is_finite() || !moment.is_finite() {
                return Err("Sayısal sınır aşıldı.");
            }
            out.max_balance_error_j = out.max_balance_error_j.max((energy - work).abs());
            out.energy_scale_j = out.energy_scale_j.max(energy);
            out.peak_nm = out.peak_nm.max(moment.abs());
            if (n + 1) % steps.div_ceil(1500) == 0 || n + 1 == steps {
                out.torque.push([t + h, moment]);
            }
        }
        out.final_rpm = [state[1] * 60. / TAU, state[2] * 60. / TAU];
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const MODEL: Model = Model {
        inertia: [1., 1.],
        stiffness: 50.,
        backlash_rad: 0.,
        error_rad: 0.,
        frequency_hz: 0.,
        load_nm: 0.,
        seconds: std::f64::consts::PI / 10.,
        motor: [[-10., 2.], [0., 2.], [100., 2.]],
    };
    #[test]
    fn exact_step_peak_and_gap() {
        let r = MODEL.solve().unwrap();
        assert!((r.peak_nm - 2.).abs() < 1e-8);
        assert!(r.max_balance_error_j < 1e-9);
        let free = Model { backlash_rad: 1., ..MODEL }.solve().unwrap();
        assert_eq!(free.peak_nm, 0.);
        assert_eq!(free.final_rpm[1], 0.);
    }
    #[test]
    fn moving_reference_work_and_limits() {
        let m = Model { error_rad: 0.01, frequency_hz: 5., motor: [[-10., 3.], [0., 2.], [100., 0.]], ..MODEL };
        assert_eq!(m.drive(50.), 1.);
        let r = m.solve().unwrap();
        assert!(r.max_balance_error_j < 1e-6 * r.energy_scale_j);
        assert!(Model { seconds: 1e8, ..m }.solve().is_err());
        assert!(Model { motor: [[0.; 2]; 3], ..m }.solve().is_err());
    }
}
