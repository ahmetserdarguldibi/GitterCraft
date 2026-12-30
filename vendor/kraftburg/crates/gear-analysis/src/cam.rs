//! Radial, on-axis knife-edge follower. The cam turns CCW; the locus is
//! expressed in its rotating frame with the follower on +X at zero angle.
#[derive(Clone, Copy, Debug)]
pub struct Sample {
    pub angle_deg: f64,
    pub lift_mm: f64,
    pub x_mm: f64,
    pub y_mm: f64,
    pub pressure_deg: f64,
}

pub struct Profile {
    pub points: Vec<Sample>,
    /// Conservative segment-wise bound, independent of plotting resolution.
    pub pressure_bound_deg: f64,
}

/// Periodic C1 Hermite interpolant with monotonicity-preserving PCHIP tangents.
/// Input angles increase from 0, a matching 360° duplicate is optional.
pub fn synthesize(base: f64, knots: &[(f64, f64)]) -> Result<Profile, &'static str> {
    if !(base.is_finite() && base > 0.) {
        return Err("Temel yarıçap pozitif olmalı.");
    }
    if !(2..=1025).contains(&knots.len())
        || knots[0].0 != 0.
        || knots.iter().any(|&(a, h)| !a.is_finite() || !(0.0..=360.).contains(&a) || !h.is_finite() || h < 0. || !(base + h).is_finite())
        || knots.windows(2).any(|p| p[0].0 >= p[1].0)
    {
        return Err("Açılar 0° ile başlayıp artmalı. Kaldırmalar negatif olamaz.");
    }
    let mut n = knots.len();
    if knots[n - 1].0 == 360. {
        if knots[n - 1].1 != knots[0].1 {
            return Err("0° ve 360° kaldırmaları eşit olmalı.");
        }
        n -= 1;
    }
    if !(2..=1024).contains(&n) {
        return Err("Bir turda 2 ile 1024 farklı açı gerekli.");
    }
    let mut spans = Vec::with_capacity(n);
    for i in 0..n {
        let h = (if i + 1 == n { 360. } else { knots[i + 1].0 } - knots[i].0).to_radians();
        let slope = (knots[(i + 1) % n].1 - knots[i].1) / h;
        if h <= 0. || !slope.is_finite() {
            return Err("Örnek aralığı geçersiz.");
        }
        spans.push((h, slope));
    }
    let tangent = |i: usize| {
        let (a, da) = spans[(i + n - 1) % n];
        let (b, db) = spans[i];
        if da == 0. || db == 0. || da.signum() != db.signum() { 0. } else { (3. * (a + b)) / ((a + 2. * b) / da + (2. * a + b) / db) }
    };
    let mut points = Vec::new();
    let mut bound: f64 = 0.;
    for i in 0..n {
        let (angle, y) = knots[i];
        let next = knots[(i + 1) % n].1;
        let (h, slope) = spans[i];
        let c = tangent(i);
        let end = tangent((i + 1) % n);
        let a = 3. * (c + end - 2. * slope);
        let b = 2. * (3. * slope - 2. * c - end);
        if !a.is_finite() || !b.is_finite() {
            return Err("Kaldırma eğimi çok büyük.");
        }
        let speed = |t: f64| (a * t + b) * t + c;
        let mut peak = c.abs().max(end.abs());
        if a != 0. {
            let t = -b / (2. * a);
            if (0.0..1.).contains(&t) {
                peak = peak.max(speed(t).abs());
            }
        }
        bound = bound.max(peak.atan2(base + y.min(next)).to_degrees());
        let count = (h.to_degrees() * 2.).ceil().max(24.) as usize;
        for k in 0..count {
            let t = k as f64 / count as f64;
            let lift = y + h * t * (c + t * (b / 2. + a * t / 3.));
            let radius = base + lift;
            let angle_deg = angle + t * h.to_degrees();
            let (sin, cos) = angle_deg.to_radians().sin_cos();
            if !radius.is_finite() || radius <= 0. || !speed(t).is_finite() {
                return Err("Kam yarıçapı veya eğim geçersiz.");
            }
            points.push(Sample {
                angle_deg,
                lift_mm: lift,
                x_mm: radius * cos,
                y_mm: -radius * sin,
                pressure_deg: speed(t).abs().atan2(radius).to_degrees(),
            });
        }
    }
    points.push(Sample { angle_deg: 360., ..points[0] });
    Ok(Profile { points, pressure_bound_deg: bound })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn cam_closed_nonuniform_lift_preserves_dwell_and_pressure_bound() {
        let p = synthesize(20., &[(0., 0.), (20., 3.), (85., 5.), (100., 5.), (330., 0.), (360., 0.)]).unwrap();
        let end = p.points.last().unwrap();
        assert_eq!((end.x_mm, end.y_mm, end.pressure_deg), (20., 0., 0.));
        for q in p.points {
            assert!(q.pressure_deg <= p.pressure_bound_deg + 1e-9);
            assert!((q.x_mm.hypot(q.y_mm) - 20. - q.lift_mm).abs() < 1e-9);
            assert!(q.lift_mm >= -1e-9 && q.lift_mm <= 5. + 1e-9);
            if (85.0..=100.).contains(&q.angle_deg) {
                assert_eq!(q.lift_mm, 5.);
            }
        }
    }

    #[test]
    fn cam_half_turn_matches_cubic_midpoint() {
        let p = synthesize(20., &[(0., 0.), (180., 10.)]).unwrap();
        let q = p.points[180];
        assert!((q.y_mm + 25.).abs() < 1e-9);
        let expected = (15. / std::f64::consts::PI / 25.).atan().to_degrees();
        assert!((q.pressure_deg - expected).abs() < 1e-9);
    }

    #[test]
    fn cam_invalid_input_rejected() {
        for points in [&[(0., 0.), (0., 1.)], &[(0., 0.), (360., 1.)], &[(0., 0.), (90., -1.)], &[(0., 0.), (45., f64::NAN)]] {
            assert!(synthesize(20., points).is_err());
        }
        assert!(synthesize(0., &[(0., 0.), (180., 1.)]).is_err());
    }
}
