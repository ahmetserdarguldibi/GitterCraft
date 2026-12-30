//! Selected nominal dimensions and limits. See docs/gear-catalog.md for scope.
use crate::{DesignSpec, EditMode, GearGeometry, GearId, GearKind, Mechanism};
use serde::{Deserialize, Serialize};

pub const DIAMETERS: &[f64] = &[
    6., 7., 8., 9., 10., 11., 12., 14., 16., 19., 20., 22., 24., 25., 28., 30., 32., 35., 38., 40., 42., 45., 48., 50., 55., 60., 65., 70., 75., 80.,
];
pub const WIDTHS: &[f64] = &[10., 15., 20., 30.];
pub const MODULES: &[f64] = &[0.5, 0.6, 0.8, 1., 1.25, 1.5, 2., 2.5, 3., 4., 5., 6., 8., 10., 12., 16., 20., 25., 32., 40., 50.];
pub const DP: &[f64] = &[20., 24., 32., 40., 48., 64., 80., 96., 120.];
// KHK SS: Stock code, module, teeth, face width, nominal bore.
pub const STOCK: [(&str, f64, u32, f64, f64); 5] = [
    ("SS1-20", 1., 20, 10., 8.),
    ("SS1.5-20", 1.5, 20, 15., 8.),
    ("SS2-20", 2., 20, 20., 12.),
    ("SS2-30", 2., 30, 20., 12.),
    ("SS3-20", 3., 20, 30., 15.),
];

#[derive(Clone, Copy, Debug, PartialEq, Default, Serialize, Deserialize)]
pub enum Series {
    #[default]
    Custom,
    Iso,
    Din,
    Jis,
    Agma,
}
impl Series {
    pub fn label(self) -> &'static str {
        match self {
            Self::Custom => "Özel",
            Self::Iso => "ISO 54",
            Self::Din => "DIN 780",
            Self::Jis => "JIS B 1701-2",
            Self::Agma => "AGMA 1003-H07",
        }
    }
    pub fn matches(self, m: f64) -> bool {
        if self == Self::Agma { DP.iter().any(|p| (25.4 / p - m).abs() < 1e-7) } else { MODULES.contains(&m) }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Default, Serialize, Deserialize)]
pub enum Fit {
    #[default]
    None,
    G6,
    H6,
    K6,
    P6,
    Custom([f64; 4]),
}
impl Fit {
    pub fn label(self) -> &'static str {
        match self {
            Self::None => "Belirtilmedi",
            Self::G6 => "H7/g6",
            Self::H6 => "H7/h6",
            Self::K6 => "H7/k6",
            Self::P6 => "H7/p6",
            Self::Custom(_) => "Özel",
        }
    }
    /// Hole min/max, shaft min/max deviations in micrometres.
    pub fn limits(self, d: f64) -> Option<[f64; 4]> {
        if let Self::Custom(v) = self {
            return Some(v);
        }
        if !(1.0..=80.).contains(&d) {
            return None;
        }
        let i = [3., 6., 10., 18., 30., 50., 80.].iter().position(|&max| d <= max)?;
        let width = [6., 8., 9., 11., 13., 16., 19.][i];
        let low = match self {
            Self::G6 => -[2., 4., 5., 6., 7., 9., 10.][i] - width,
            Self::H6 => -width,
            Self::K6 => [0., 1., 1., 1., 2., 2., 2.][i],
            Self::P6 => [6., 12., 15., 18., 22., 26., 32.][i],
            _ => return None,
        };
        Some([0., [10., 12., 15., 18., 21., 25., 30.][i], low, low + width])
    }
}
/// DIN 6885-1: b, h, shaft depth, hub depth (mm). Lower end exclusive.
pub fn key(d: f64) -> Option<[f64; 4]> {
    if d <= 6. {
        return None;
    }
    [
        (8., [2., 2., 1.2, 1.]),
        (10., [3., 3., 1.8, 1.4]),
        (12., [4., 4., 2.5, 1.8]),
        (17., [5., 5., 3., 2.3]),
        (22., [6., 6., 3.5, 2.8]),
        (30., [8., 7., 4., 3.3]),
        (38., [10., 8., 5., 3.3]),
        (44., [12., 8., 5., 3.3]),
        (50., [14., 9., 5.5, 3.8]),
        (58., [16., 10., 6., 4.3]),
        (65., [18., 11., 7., 4.4]),
        (75., [20., 12., 7.5, 4.9]),
        (85., [22., 14., 9., 5.4]),
    ]
    .into_iter()
    .find(|(max, _)| d <= *max)
    .map(|v| v.1)
}
#[derive(Clone, Copy, Debug, PartialEq, Default, Serialize, Deserialize)]
pub struct Manufacturing {
    pub series: Series,
    pub fit: Fit,
    pub keyway: Option<[f64; 4]>,
    pub din_key: bool,
}
impl Manufacturing {
    pub fn valid(self) -> bool {
        let fits = match self.fit {
            Fit::Custom(v) => v.iter().all(|x| x.is_finite()) && v[0] <= v[1] && v[2] <= v[3],
            _ => true,
        };
        fits && self.keyway.is_none_or(|v| v.iter().all(|x| x.is_finite() && *x > 0.) && v[2] < v[1] && v[2] + v[3] >= v[1])
    }
    pub fn dimensions(self, d: f64) -> Option<[f64; 4]> {
        if self.din_key { key(d) } else { self.keyway }
    }
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Options {
    pub geo: GearGeometry,
    pub width: f64,
    pub bore: Option<f64>,
    pub shaft: Option<f64>,
    pub data: Manufacturing,
}
impl Options {
    pub fn read(m: &Mechanism, id: GearId) -> Option<Self> {
        let g = m.gear(id)?;
        let s = m.shaft(g.shaft)?;
        Some(Self {
            geo: g.geometry,
            width: g.face_width,
            bore: g.sizes.bore,
            shaft: if s.diameter_fixed && !s.axis_only { s.diameter } else { None },
            data: g.manufacturing.unwrap_or_default(),
        })
    }
    pub fn stock(&mut self, i: usize) {
        let (_, module, teeth, width, d) = STOCK[i];
        self.geo = GearGeometry { teeth, module, helix: 0., profile_shift: 0., pressure_angle: 20f64.to_radians() };
        self.width = width;
        self.bore = Some(d);
        self.data.series = Series::Jis;
    }
    pub fn apply(self, m: &Mechanism, spec: &DesignSpec, id: GearId, mode: EditMode) -> Result<Mechanism, String> {
        let mut next = m.clone();
        let g = m.gear(id).ok_or("Dişli bulunamadı.")?;
        let shaft = m.shaft(g.shaft).ok_or("Mil bulunamadı.")?;
        if g.kind != GearKind::Cylindrical || !self.data.valid() {
            return Err("Kama ölçülerini ve tolerans alt/üst sınırlarını kontrol edin.".into());
        }
        if self.shaft.is_some_and(|d| shaft.axis_only || !d.is_finite() || d <= 0.) {
            return Err("Mil çapı geçersiz.".into());
        }
        let s = next.shaft_mut(g.shaft).unwrap();
        if !s.axis_only && (s.diameter_fixed || self.shaft.is_some()) {
            s.diameter_fixed = self.shaft.is_some();
            s.diameter = self.shaft;
        }
        crate::edit::edit_element(&mut next, spec, id, g.kind, self.geo, self.width, mode).map_err(|e| e.to_string())?;
        let mut sizes = g.sizes;
        sizes.bore = self.bore;
        crate::set_body(&mut next, id, sizes).map_err(|e| e.to_string())?;
        next.gear_mut(id).unwrap().manufacturing = Some(self.data);
        Ok(next)
    }
    pub fn check(self, m: &Mechanism, id: GearId) -> Result<(), String> {
        let g = m.gear(id).ok_or("Dişli bulunamadı.")?;
        let d = 2. * m.body(g).bore;
        if m.gears.iter().any(|other| other.shaft == g.shaft && m.body_issue(other).is_some()) {
            return Err("Mil, delik veya göbek ölçüleri aynı mildeki parçalarla uyuşmuyor.".into());
        }
        let mounted = !m.shaft(g.shaft).unwrap().axis_only;
        if (self.data.fit != Fit::None || self.data.din_key || self.data.keyway.is_some())
            && mounted
            && (d - 2. * m.shaft_radius(g.shaft)).abs() > 1e-6
        {
            return Err("Geçme ve kama için mil ve delik anma çaplarını eşitleyin.".into());
        }
        if self.data.fit != Fit::None && self.data.fit.limits(d).is_none() {
            return Err("ISO 286 tablosu 1–80 mm aralığındadır.".into());
        }
        if let Some([hole, _, shaft, _]) = self.data.fit.limits(d)
            && (d + hole / 1000. <= 0. || d + shaft / 1000. <= 0.)
        {
            return Err("Tolerans sonrası çap pozitif olmalı.".into());
        }
        if self.data.din_key && key(d).is_none() {
            return Err("DIN 6885-1 tablosu 6 mm üzerinde, 85 mm dahil geçerlidir.".into());
        }
        if let Some([b, _, t, u]) = self.data.dimensions(d)
            && (t >= d / 2. || (d / 2. - t).hypot(b / 2.) >= d / 2. || (d / 2. + u).hypot(b / 2.) >= g.largest_bore())
        {
            return Err("Kama kanalı mile veya dişli gövdesine sığmıyor.".into());
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn catalog_boundaries() {
        assert_eq!(key(6.), None);
        assert_eq!(key(12.), Some([4., 4., 2.5, 1.8]));
        assert_eq!(key(12.001), Some([5., 5., 3., 2.3]));
        assert_eq!(key(30.), Some([8., 7., 4., 3.3]));
        assert_eq!(Fit::G6.limits(30.), Some([0., 21., -20., -7.]));
        assert_eq!(Fit::K6.limits(30.01), Some([0., 25., 2., 18.]));
        assert_eq!(Fit::P6.limits(80.), Some([0., 30., 32., 51.]));
        assert_eq!(Fit::H6.limits(81.), None);
        assert!(Series::Agma.matches(25.4 / 32.));
        assert!(!Manufacturing { fit: Fit::Custom([2., 1., 0., 1.]), ..Default::default() }.valid());
    }
}
