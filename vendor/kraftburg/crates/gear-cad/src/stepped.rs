//! A separate three-land shaft. All dimensions in mm, left end at z=0.
use crate::{
    Body,
    body::{Contour, Segment, circle},
};
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shaft {
    /// Left journal, middle land, right journal.
    pub diameters: [f64; 3],
    pub lengths: [f64; 3],
    /// Width, radial depth. Open along the entire left journal.
    pub key: Option<[f64; 2]>,
    /// Width, radial depth, distance from groove edge to right end.
    pub groove: Option<[f64; 3]>,
}

fn journal(radius: f64, z: f64, key: Option<[f64; 2]>) -> Contour {
    let Some([w, depth]) = key else {
        return circle([0.; 2], radius, z);
    };
    let half = w / 2.;
    let angle = (half / radius).asin();
    let corner = (radius * radius - half * half).sqrt();
    let low = [radius - depth, -half, z];
    let high = [radius - depth, half, z];
    vec![
        Segment::arc([0., 0., z], radius, angle, PI - angle),
        Segment::arc([0., 0., z], radius, PI, PI - angle),
        Segment::line([corner, -half, z], low),
        Segment::line(low, high),
        Segment::line(high, [corner, half, z]),
    ]
}

impl Shaft {
    pub fn check(&self) -> Result<(), &'static str> {
        let valid = |x: &f64| x.is_finite() && (0.001..=1e6).contains(x);
        if !self.diameters.iter().chain(&self.lengths).all(valid) {
            return Err("Çap ve uzunluklar 0,001–1 000 000 mm arasında olmalı.");
        }
        let [left, mid, right] = self.diameters.map(|v| v / 2.);
        if mid <= left.max(right) {
            return Err("Omuzlar için orta çap iki uçtan da büyük olmalı.");
        }
        if let Some(key @ [w, d]) = self.key {
            if !key.iter().all(valid) || d >= left || (left - d).hypot(w / 2.) >= left {
                return Err("Kama kanalının tabanı milin içinde kalmalı ve eksene ulaşmamalı.");
            }
        }
        if let Some(groove @ [w, d, gap]) = self.groove {
            if !groove.iter().all(valid) || d >= right || w + gap >= self.lengths[2] {
                return Err("Segman kanalı sağ ucun içinde kalmalı ve eksene ulaşmamalı.");
            }
        }
        Ok(())
    }

    pub fn body(&self) -> Result<Body, &'static str> {
        self.check()?;
        let [a, b, c] = self.diameters.map(|v| v / 2.);
        let [l, m, r] = self.lengths;
        let mut lands = vec![(a, l, self.key), (b, m, None)];
        if let Some([w, d, gap]) = self.groove {
            lands.extend([(c, r - w - gap, None), (c - d, w, None), (c, gap, None)]);
        } else {
            lands.push((c, r, None));
        }
        let mut part = Body::default();
        let mut prev: Option<(f64, crate::body::Loop)> = None;
        let mut z = 0.;
        for (radius, length, key) in lands {
            let bottom = part.contour(&journal(radius, z, key));
            z += length;
            let top = part.contour(&journal(radius, z, key));
            part.wall(&bottom, &top, true);
            match prev {
                None => part.cap(&bottom, &[], false),
                Some((old, outline)) if old > radius => part.cap(&outline, &[&bottom], true),
                Some((_, outline)) => part.cap(&bottom, &[&outline], false),
            }
            prev = Some((radius, top));
        }
        let (_, end) = prev.ok_or("Mil kesiti bulunamadı.")?;
        part.cap(&end, &[], true);
        let v = part.volume();
        if !part.is_closed() || !v.is_finite() || v <= 0. {
            return Err("Mil kapalı bir katı oluşturmuyor.");
        }
        Ok(part)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn sample() -> Shaft {
        Shaft { diameters: [20., 30., 22.], lengths: [25., 60., 30.], key: None, groove: None }
    }
    #[test]
    fn stepped_volume_and_cuts() {
        let mut shaft = sample();
        let gross = shaft.body().unwrap().volume();
        let exact = PI * (100. * 25. + 225. * 60. + 121. * 30.);
        assert!((gross / exact - 1.).abs() < 0.0003);
        shaft.groove = Some([2., 1., 3.]);
        let grooved = shaft.body().unwrap().volume();
        assert!((gross - grooved - 42. * PI).abs() < 0.05);
        shaft.key = Some([6., 3.]);
        let b = shaft.body().unwrap();
        let notch = 3. * 91_f64.sqrt() + 100. * 0.3_f64.asin() - 6. * 7.;
        assert!((grooved - b.volume() - 25. * notch).abs() < 1.);
        assert!(b.is_closed());
        assert!(crate::step::part("Shaft", &b).contains("MANIFOLD_SOLID_BREP"));
    }
    #[test]
    fn stepped_invalid_features_are_rejected() {
        let s = sample();
        for key in [[18., 1.], [5., 10.], [f64::NAN, 2.]] {
            assert!(Shaft { key: Some(key), ..s }.body().is_err());
        }
        for groove in [[28., 1., 2.], [2., 11., 2.], [2., 1., 0.]] {
            assert!(Shaft { groove: Some(groove), ..s }.body().is_err());
        }
        assert!(Shaft { diameters: [20., 20., 19.], ..s }.body().is_err());
    }
}
