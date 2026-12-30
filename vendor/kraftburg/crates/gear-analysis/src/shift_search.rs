//! Fixed-center, fixed shift-sum search for external spur pairs.
//! Specific sliding = sliding / rolling velocity, evaluated at both endpoints.
//! R. Errichello, Power Transmission Engineering, March 2017, p. 36.
//! https://ik.imagekit.io/agmamedia/issues/0317/pt0317.pdf#page=36
use crate::metrology::{backlash, tooth_thickness};
use gear_core::GearGeometry;

#[derive(Clone, Copy, Debug)]
pub struct Choice {
    pub x: [f64; 2],
    pub tips: [f64; 2],
    pub ratio: f64,
    pub sliding: [f64; 2],
}
impl Choice {
    pub fn worst(self) -> f64 {
        self.sliding[0].max(self.sliding[1])
    }
}
#[derive(Clone, Copy, Debug)]
pub struct Search {
    pub current: Result<Choice, &'static str>,
    pub best: Option<Choice>,
}

fn tip(g: &GearGeometry, thin: f64) -> Option<f64> {
    let s = tooth_thickness(g, thin)?;
    let at = (g.base_radius() / g.tip_radius()).acos();
    let inv = |t: f64| t.tan() - t;
    let arc = 2. * g.tip_radius() * (s / (2. * g.pitch_radius()) + inv(g.pressure_angle) - inv(at));
    (arc > 0. && arc.is_finite()).then_some(arc)
}

fn evaluate(a: GearGeometry, b: GearGeometry, d: f64, thin: f64, min_tip: f64, min_ratio: f64) -> Result<Choice, &'static str> {
    if a.is_undercut() || b.is_undercut() {
        return Err("Alttan kesme");
    }
    let msg = "Geçersiz diş başı";
    let tips = [tip(&a, thin).ok_or(msg)?, tip(&b, thin).ok_or(msg)?];
    if tips.iter().any(|&x| x < min_tip) {
        return Err("Diş başı kalınlığı yetersiz");
    }
    if a.root_radius() + b.tip_radius() >= d || a.tip_radius() + b.root_radius() >= d {
        return Err("Diş başı ve dip çakışıyor");
    }
    let ratio = gear_geometry::contact_ratio(&a, &b, d).ok_or("Kavrama yok")?;
    if ratio < min_ratio {
        return Err("Kavrama oranı düşük");
    }
    // The two positive roll lengths sum to the distance between base tangency
    // points. The ratio of rolling speeds is monotone along this interval.
    let span = (d.powi(2) - (a.base_radius() + b.base_radius()).powi(2)).sqrt();
    let reach = |g: GearGeometry| (g.tip_radius().powi(2) - g.base_radius().powi(2)).sqrt();
    let start = span - reach(b);
    let end = reach(a);
    let pitch = span * a.base_radius() / (a.base_radius() + b.base_radius());
    if !(0. < start && start < pitch && pitch < end && end < span)
        || start.hypot(a.base_radius()) <= a.root_radius()
        || (span - end).hypot(b.base_radius()) <= b.root_radius()
    {
        return Err("Temas etkin evolvent dışında");
    }
    let mut sliding = [0_f64; 2];
    for t in [start, end] {
        // Normalize angular velocities by the common base-circle speed.
        let v = [t / a.base_radius(), (span - t) / b.base_radius()];
        for j in 0..2 {
            sliding[j] = sliding[j].max((v[0] - v[1]).abs() / v[j]);
        }
    }
    if !sliding.iter().all(|v| v.is_finite()) {
        return Err("Kayma hesaplanamadı");
    }
    Ok(Choice { x: [a.profile_shift, b.profile_shift], tips, ratio, sliding })
}

pub fn search(a: GearGeometry, b: GearGeometry, d: f64, thin: f64, min_tip: f64, min_ratio: f64) -> Result<Search, &'static str> {
    if a.helix != 0.
        || b.helix != 0.
        || ![d, thin, min_tip, min_ratio].iter().all(|v| v.is_finite())
        || thin < 0.
        || min_tip < 0.
        || min_ratio < 1.
        || d <= 0.
        || a.module != b.module
        || a.pressure_angle != b.pressure_angle
    {
        return Err("Düz dış çift ve geçerli sınırlar gerekli");
    }
    let sum = a.profile_shift + b.profile_shift;
    let mut lo = (-1_f64).max(sum - 1.);
    let mut hi = 1_f64.min(sum + 1.);
    if lo > hi || !sum.is_finite() {
        return Err("Kaydırma toplamı sınır dışında");
    }
    let current = evaluate(a, b, d, thin, min_tip, min_ratio);
    let mut best = None;
    let consider = |x: f64, best: &mut Option<Choice>| {
        let first = GearGeometry { profile_shift: x, ..a };
        let second = GearGeometry { profile_shift: sum - x, ..b };
        if let Ok(c) = evaluate(first, second, d, thin, min_tip, min_ratio)
            && best.is_none_or(|p| c.worst() < p.worst())
        {
            *best = Some(c);
        }
    };
    consider(a.profile_shift, &mut best);
    for count in [400, 40, 40] {
        let step = (hi - lo) / count as f64;
        for i in 0..=count {
            consider(lo + step * i as f64, &mut best);
        }
        let Some(c) = best else { break };
        lo = lo.max(c.x[0] - step);
        hi = hi.min(c.x[0] + step);
    }
    if let Some(c) = best {
        // The circular clearance is invariant under redistribution of the sum.
        let first = GearGeometry { profile_shift: c.x[0], ..a };
        let second = GearGeometry { profile_shift: c.x[1], ..b };
        if backlash(&first, &second, d, thin, thin).is_none_or(|j| j < -1e-9) {
            return Err("Çevresel girişim veya hatalı merkez aralığı");
        }
    }
    Ok(Search { current, best })
}

#[cfg(test)]
mod tests {
    use super::*;
    fn spur(teeth: u32) -> GearGeometry {
        GearGeometry { teeth, module: 2., pressure_angle: 20_f64.to_radians(), profile_shift: 0., helix: 0. }
    }
    #[test]
    fn symmetric_spurs_are_balanced() {
        let g = spur(30);
        let c = search(g, g, 60., 0.1, 0.4, 1.2).unwrap().best.unwrap();
        assert!(c.x[0].abs() < 1e-8);
        let u = (32_f64.powi(2) - g.base_radius().powi(2)).sqrt();
        let v = 60. * g.pressure_angle.sin() - u;
        assert!((c.worst() - (u - v) / v).abs() < 1e-10);
    }
    #[test]
    fn minimax_split_preserves_centers_and_reduces_sliding() {
        let (a, b) = (spur(20), spur(60));
        let s = search(a, b, 80., 0.1, 0.4, 1.2).unwrap();
        let best = s.best.unwrap();
        assert!(best.worst() < s.current.unwrap().worst());
        assert!(best.x[0] > 0. && (best.x[0] + best.x[1]).abs() < 1e-10);
        assert!(best.ratio >= 1.2 && best.tips.iter().all(|&t| t >= 0.4));
        let swapped = search(b, a, 80., 0.1, 0.4, 1.2).unwrap().best.unwrap();
        assert!((swapped.x[1] - best.x[0]).abs() < 1e-6);
    }
    #[test]
    fn reject_undercut_and_excessive_constraints() {
        let s = search(spur(14), spur(40), 54., 0.1, 0.2, 1.).unwrap();
        assert!(s.current.is_err());
        assert!(s.best.is_some());
        assert!(search(spur(20), spur(30), 50., 0.1, 100., 1.).unwrap().best.is_none());
        assert!(search(spur(20), spur(30), 50., 0.1, 0., f64::NAN).is_err());
    }
}
