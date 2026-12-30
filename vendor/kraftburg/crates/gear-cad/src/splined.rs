//! Nonstandard parallel-sided spline, a shaft and hub centered at z=0.
//! Each male tooth is the intersection of an annulus with a straight strip.
//! The hub cavity is the same construction with enlarged radii and strip width.
use crate::{
    Body, Part, Placement,
    body::{Contour, Segment, circle},
};
use std::f64::consts::{PI, TAU};

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Pair {
    pub teeth: u32,
    pub root_d: f64,
    pub tip_d: f64,
    pub width: f64,
    pub length: f64,
    pub hub_d: f64,
    pub hub_length: f64,
    /// Added to both shaft radii in the hub.
    pub radial: f64,
    /// Per flank, normal to the straight face.
    pub flank: f64,
}
impl Pair {
    pub fn check(&self) -> Result<(), &'static str> {
        if !(3..=96).contains(&self.teeth)
            || ![self.root_d, self.tip_d, self.width, self.length, self.hub_d, self.hub_length, self.radial, self.flank]
                .into_iter()
                .all(|x| (0.0001..=1e6).contains(&x))
        {
            return Err("Diş sayısı 3–96, ölçüler ve boşluklar 0,0001–1 000 000 mm aralığında olmalı.");
        }
        if self.hub_length > self.length {
            return Err("Göbek boyu yivli boyu geçemez.");
        }
        if self.hub_d <= self.tip_d + 2. * self.radial {
            return Err("Göbek duvarı için dış çapı artırın.");
        }
        for hub in [false, true] {
            let (root, _, half) = self.radii(hub);
            if half >= root * (PI / self.teeth as f64).sin() {
                return Err("Komşu dişler veya göbek kanalları kesişiyor.");
            }
        }
        // There must be a common interval in the tooth direction where
        // both straight faces exist, in addition to positive radial overlap.
        let (r, t, h) = self.radii(false);
        let (u, v, k) = self.radii(true);
        let x = |a: f64, b: f64| (a * a - b * b).sqrt();
        if u >= t || x(r, h).max(x(u, k)) >= x(t, h).min(x(v, k)) {
            return Err("Yanakların örtüşmesi için diş yüksekliğini artırın.");
        }
        Ok(())
    }
    fn radii(&self, hub: bool) -> (f64, f64, f64) {
        let delta = if hub { self.radial } else { 0. };
        (self.root_d / 2. + delta, self.tip_d / 2. + delta, self.width / 2. + if hub { self.flank } else { 0. })
    }
    fn profile(&self, z: f64, hub: bool) -> Contour {
        let (r, t, h) = self.radii(hub);
        let (a, b) = ((h / r).asin(), (h / t).asin());
        let pitch = TAU / self.teeth as f64;
        let mut c = Vec::with_capacity(4 * self.teeth as usize);
        for i in 0..self.teeth {
            let angle = i as f64 * pitch;
            let p = |radius: f64, offset: f64| {
                let (s, c) = (angle + offset).sin_cos();
                [radius * c, radius * s, z]
            };
            c.push(Segment::line(p(r, -a), p(t, -b)));
            c.push(Segment::arc([0., 0., z], t, angle - b, 2. * b));
            c.push(Segment::line(p(t, b), p(r, a)));
            c.push(Segment::arc([0., 0., z], r, angle + a, pitch - 2. * a));
        }
        c
    }
    pub fn parts(&self) -> Result<Vec<Part>, &'static str> {
        self.check()?;
        let pose = Placement { axes: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]], origin: [0.; 3] };
        let mut parts = Vec::new();
        for (hub, length, name) in [(false, self.length, "Yivli mil"), (true, self.hub_length, "Yivli göbek")] {
            let mut body = Body::default();
            let low = body.contour(&self.profile(-length / 2., hub));
            let high = body.contour(&self.profile(length / 2., hub));
            body.wall(&low, &high, !hub);
            if hub {
                let outer = |z| circle([0.; 2], self.hub_d / 2., z);
                let a = body.contour(&outer(-length / 2.));
                let b = body.contour(&outer(length / 2.));
                body.wall(&a, &b, true);
                body.cap(&a, &[&low], false);
                body.cap(&b, &[&high], true);
            } else {
                body.cap(&low, &[], false);
                body.cap(&high, &[], true);
            }
            let volume = body.volume();
            if !body.is_closed() || !volume.is_finite() || volume <= 0. {
                return Err("Yiv geometrisi kapalı bir katı oluşturmuyor.");
            }
            parts.push(Part { name: name.into(), body, places: vec![pose] });
        }
        Ok(parts)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    const P: Pair = Pair { teeth: 8, root_d: 20., tip_d: 24., width: 3., length: 42., hub_d: 36., hub_length: 30., radial: 0.08, flank: 0.03 };
    #[test]
    fn splined_pair_closure_and_volume() {
        let parts = P.parts().unwrap();
        let area = |hub| {
            let (r, t, h) = P.radii(hub);
            let strip = |a: f64| h * (a * a - h * h).sqrt() + a * a * (h / a).asin();
            PI * r * r + P.teeth as f64 * (strip(t) - strip(r))
        };
        assert!(area(true) > area(false));
        for (part, exact) in parts.iter().zip([area(false) * P.length, (PI * P.hub_d.powi(2) / 4. - area(true)) * P.hub_length]) {
            assert!(part.body.is_closed());
            assert!((part.body.volume() / exact - 1.).abs() < 0.001);
        }
        assert_eq!(crate::step::assembly("Spline", &parts).matches("MANIFOLD_SOLID_BREP(").count(), 2);
    }
    #[test]
    fn splined_pair_guards() {
        for p in [
            Pair { flank: 3., ..P },
            Pair { width: 9., ..P },
            Pair { radial: 2., ..P },
            Pair { hub_d: 24.1, ..P },
            Pair { length: f64::NAN, ..P },
            Pair { hub_length: 43., ..P },
            Pair { teeth: 0, ..P },
        ] {
            assert!(p.parts().is_err());
        }
    }
}
