//! External Geneva indexer. Angles are CCW in radians. Zero input angle
//! marks entry into the first slot. Positive input turns drive negative steps.
use std::f64::consts::{FRAC_PI_2, PI, TAU};

#[derive(Clone, Copy, Debug)]
pub struct Geneva {
    pub slots: u32,
    pub centers_mm: f64,
    pub crank_mm: f64,
    pub slot_entry_mm: f64,
    pub slot_bottom_mm: f64,
    pub slot_width_mm: f64,
    pub pin_mm: f64,
    pub engagement_rad: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct State {
    pub active: bool,
    pub crank_rad: f64,
    pub output_rad: f64,
    pub output_rpm: f64,
    pub acceleration: f64,
}

impl Geneva {
    /// Radial slot tangent at entry and exit. Clearance is per side.
    /// Slot limits specify the center path, not a cutter envelope.
    pub fn new(slots: u32, centers_mm: f64, pin_mm: f64, clearance: f64) -> Option<Self> {
        if !(3..=60).contains(&slots)
            || ![centers_mm, pin_mm, clearance].iter().all(|v| v.is_finite())
            || centers_mm <= 0.
            || pin_mm <= 0.
            || clearance < 0.
        {
            return None;
        }
        let half = PI / f64::from(slots);
        let crank_mm = centers_mm * half.sin();
        let slot_width_mm = pin_mm + 2. * clearance;
        let slot_bottom_mm = centers_mm - crank_mm;
        // Rounded slot ends must not overlap adjacent slots.
        if slot_width_mm >= 2. * slot_bottom_mm * half.sin() {
            return None;
        }
        Some(Self {
            slots,
            centers_mm,
            crank_mm,
            slot_entry_mm: centers_mm * half.cos(),
            slot_bottom_mm,
            slot_width_mm,
            pin_mm,
            engagement_rad: 2. * (FRAC_PI_2 - half),
        })
    }

    /// Continuous unwrapped output angle for any turn, with constant input
    /// speed. Acceleration is discontinuous at entry and exit. Report the
    /// active-side value at entry and the dwell-side value at exit.
    pub fn at(&self, input_rad: f64, rpm: f64) -> Option<State> {
        let turns = (input_rad / TAU).floor();
        let phase = input_rad.rem_euclid(TAU);
        let step = TAU / f64::from(self.slots);
        let crank_rad = phase - 0.5 * self.engagement_rad;
        let active = phase < self.engagement_rad;
        let (output_rad, ratio, curvature) = if active {
            let q = self.crank_mm / self.centers_mm;
            let (s, c) = crank_rad.sin_cos();
            let den = 1. + q * q - 2. * q * c;
            let angle = -(q * s).atan2(1. - q * c);
            (angle - (turns + 0.5) * step, q * (q - c) / den, q * (1. - q * q) * s / (den * den))
        } else {
            (-(turns + 1.) * step, 0., 0.)
        };
        let output_rpm = rpm * ratio;
        let acceleration = curvature * (rpm * TAU / 60.).powi(2);
        [output_rad, output_rpm, acceleration].iter().all(|v| v.is_finite()).then_some(State {
            active,
            crank_rad,
            output_rad,
            output_rpm,
            acceleration,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn near(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-8 * b.abs().max(1.), "{a} != {b}");
    }
    #[test]
    fn four_slot_index_and_dwell() {
        let g = Geneva::new(4, 100., 6., 0.05).unwrap();
        near(g.crank_mm, 50. * 2f64.sqrt());
        near(g.engagement_rad, FRAC_PI_2);
        near(g.at(0., 60.).unwrap().output_rad, 0.);
        let mid = g.at(PI / 4., 60.).unwrap();
        near(mid.output_rad, -PI / 4.);
        near(mid.output_rpm, -60. * (1. + 2f64.sqrt()));
        near(mid.acceleration, 0.);
        let end = g.at(FRAC_PI_2, 60.).unwrap();
        assert!(!end.active);
        near(end.output_rad, -FRAC_PI_2);
        near(g.at(PI, 60.).unwrap().output_rpm, 0.);
        near(g.at(4. * TAU, 60.).unwrap().output_rad, -TAU);
        near(g.at(-TAU, -60.).unwrap().output_rad, FRAC_PI_2);
    }
    #[test]
    fn derivatives_and_pin_slot_alignment() {
        for n in [3, 5, 12, 60] {
            let g = Geneva::new(n, 100., 3., 0.).unwrap();
            let t = 0.34 * g.engagement_rad;
            let dt = 1e-6;
            let a = g.at(t - dt, 60.).unwrap();
            let b = g.at(t, 60.).unwrap();
            let c = g.at(t + dt, 60.).unwrap();
            near((c.output_rad - a.output_rad) / (2. * dt), b.output_rpm / 60.);
            near((c.output_rpm - a.output_rpm) / (2. * dt) * TAU * TAU / 60., b.acceleration);
            let slot = PI + PI / f64::from(n) + b.output_rad;
            near((g.crank_mm * b.crank_rad.cos() - 100.) * slot.sin() - g.crank_mm * b.crank_rad.sin() * slot.cos(), 0.);
        }
    }
    #[test]
    fn invalid_indexer_rejected() {
        assert!(Geneva::new(2, 10., 1., 0.).is_none());
        assert!(Geneva::new(3, 10., 3., 0.).is_none());
        assert!(Geneva::new(6, 10., 1., -0.1).is_none());
        assert!(Geneva::new(4, f64::NAN, 1., 0.).is_none());
        assert!(Geneva::new(4, 50., 3., 0.).unwrap().at(f64::INFINITY, 10.).is_none());
    }
}
