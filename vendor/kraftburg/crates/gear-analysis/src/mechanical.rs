//! Preliminary dimensional checks. Uses the existing two-support shaft model.
use crate::shafts::{ShaftLoad, preferred_diameter};
use gear_core::{GearKind, Mechanism};

#[derive(Debug)]
pub struct Bearing<'a> {
    pub name: &'a str,
    pub bore: f64,
    pub outer: f64,
    pub width: f64,
    pub capacity: f64,
    pub rpm_limit: f64,
}

fn positive(x: f64) -> bool {
    x.is_finite() && x > 0.0
}

/// User-provided ball bearing table. Report the first malformed line.
pub fn catalogue(text: &str) -> Result<Vec<Bearing<'_>>, usize> {
    let mut out = Vec::new();
    for (index, line) in text.lines().enumerate() {
        if line.trim().is_empty() {
            continue;
        }
        let mut fields = line.split(';').map(str::trim);
        let name = fields.next().ok_or(index + 1)?;
        let mut value = || fields.next().and_then(|v| v.replace(',', ".").parse::<f64>().ok()).filter(|v| positive(*v)).ok_or(index + 1);
        let b = Bearing { name, bore: value()?, outer: value()?, width: value()?, capacity: value()?, rpm_limit: value()? };
        if name.is_empty() || b.outer <= b.bore || fields.next().is_some() {
            return Err(index + 1);
        }
        out.push(b);
    }
    Ok(out)
}

pub struct Sizing {
    pub preferred_mm: f64,
    pub required_n: f64,
    pub selected: Option<(usize, f64)>,
}

/// Both offsets increase from A towards B. Radial preload is an equivalent
/// additional load per bearing, in N.
#[derive(Debug, Clone, Copy, Default)]
pub struct SupportSetup {
    pub offset_mm: [f64; 2],
    pub preload_n: [f64; 2],
    pub fixed_b: bool,
}

impl SupportSetup {
    /// Conservative reaction bounds from the original radial magnitudes.
    /// Translating the moment origin gives a linear combination of the two
    /// vectors. Only their norms are known, so use the triangle inequality.
    /// The fixed end does not redistribute the radial load.
    pub fn screen(self, load: &ShaftLoad) -> Option<ShaftLoad> {
        let [a, b] = self.offset_mm;
        let [ra, rb] = load.bearings;
        let l = load.span;
        let span = l + b - a;
        if !positive(l) || !positive(span) || self.preload_n.iter().chain(load.bearings.iter()).any(|n| !n.is_finite() || *n < 0.) {
            return None;
        }
        let bearings =
            [((l + b).abs() * ra + b.abs() * rb) / span + self.preload_n[0], (a.abs() * ra + (l - a).abs() * rb) / span + self.preload_n[1]];
        if !bearings.iter().all(|v| v.is_finite()) {
            return None;
        }
        let mut screened = *load;
        screened.bearings = bearings;
        screened.span = span;
        let max = ra.max(rb);
        if max > 0. {
            screened.bearing_rating *= bearings[0].max(bearings[1]) / max;
        }
        Some(screened)
    }
}

/// A matching pair, sized to the higher of the two calculated radial reactions.
/// C and P in N. Life in hours. Use only for radial ball bearing screening.
pub fn size(load: &ShaftLoad, diameter: f64, rpm: f64, hours: f64, rows: &[Bearing<'_>]) -> Option<Sizing> {
    let rpm = rpm.abs();
    if ![rpm, diameter, hours, load.required_diameter].into_iter().all(positive) || load.bearings.iter().any(|v| !v.is_finite() || *v < 0.) {
        return None;
    }
    let p = load.bearings[0].max(load.bearings[1]);
    let required_n = p * (60. * rpm * hours / 1e6).cbrt();
    if !positive(required_n) {
        return None;
    }
    let selected = rows
        .iter()
        .enumerate()
        .filter(|(_, b)| (diameter - b.bore).abs() < 1e-6 && rpm <= b.rpm_limit && b.capacity >= required_n)
        .min_by(|(_, a), (_, b)| a.outer.total_cmp(&b.outer).then(a.width.total_cmp(&b.width)))
        .map(|(i, b)| (i, 1e6 / (60. * rpm) * (b.capacity / p).powi(3)));
    Some(Sizing { preferred_mm: preferred_diameter(load.required_diameter), required_n, selected })
}

/// Overall dimensions in local axes, including two wall-thickness covers.
pub fn shell(m: &Mechanism, gap: f64, wall: f64) -> Option<[f64; 3]> {
    let [lo, hi] = shell_bounds(m, gap, wall)?;
    Some(std::array::from_fn(|k| hi[k] - lo[k]))
}

pub fn shell_bounds(m: &Mechanism, gap: f64, wall: f64) -> Option<[[f64; 3]; 2]> {
    if m.shafts.iter().any(|s| s.frame.is_some()) || !positive(wall) || !gap.is_finite() || gap < 0. || m.gears.is_empty() {
        return None;
    }
    let layers = m.layer_positions();
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for g in &m.gears {
        if !matches!(g.kind, GearKind::Cylindrical | GearKind::Herringbone) || m.body_issue(g).is_some() {
            return None;
        }
        let c = m.gear_position(g.id)?;
        let r = g.outer_radius().max(m.shaft_radius(g.shaft));
        let center = [c.x, c.y, *layers.get(&g.layer)?];
        let extent = [r, r, g.length() / 2.];
        for k in 0..3 {
            if !center[k].is_finite() || !positive(extent[k]) {
                return None;
            }
            lo[k] = lo[k].min(center[k] - extent[k]);
            hi[k] = hi[k].max(center[k] + extent[k]);
        }
    }
    let lo = lo.map(|v| v - wall - gap);
    let hi = hi.map(|v| v + wall + gap);
    (0..3).all(|k| positive(hi[k] - lo[k])).then_some([lo, hi])
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn translating_supports_and_preload_affect_ratings() {
        let original = ShaftLoad { span: 100., bearings: [60., 40.], required_diameter: 12., ..Default::default() };
        let setup = SupportSetup { offset_mm: [-10., 15.], preload_n: [10., 20.], fixed_b: true };
        let moved = setup.screen(&original).unwrap();
        assert_eq!(moved.span, 125.);
        assert_eq!(moved.bearings, [70., 60.]);
        assert_eq!(SupportSetup { fixed_b: false, ..setup }.screen(&original).unwrap(), moved);
        let rows = catalogue("test;15;32;8;1000;3000").unwrap();
        let life = |l: &ShaftLoad| size(l, 15., 1000., 5000., &rows).unwrap().selected.unwrap().1;
        assert!((life(&moved) / life(&original) - (60f64 / 70.).powi(3)).abs() < 1e-10);
    }
    #[test]
    fn collapsed_span_and_negative_preload_are_invalid() {
        let original = ShaftLoad { span: 100., bearings: [200., 100.], ..Default::default() };
        assert_eq!(SupportSetup::default().screen(&original), Some(original));
        assert!(SupportSetup { offset_mm: [55., -45.], ..Default::default() }.screen(&original).is_none());
        assert!(SupportSetup { preload_n: [0., -1.], ..Default::default() }.screen(&original).is_none());
    }
    #[test]
    fn matched_pair_uses_heavier_end_and_filters_speed() {
        let rows = catalogue("fast;20;47;14;2000;3000\nslow;20;40;12;9000;900\nsmall;20;42;13;1000;2000\nother;25;39;10;3000;3000").unwrap();
        let load = ShaftLoad { required_diameter: 18., bearings: [50., 100.], ..Default::default() };
        let s = size(&load, 20., -1000., 10000., &rows).unwrap();
        assert_eq!(s.preferred_mm, 20.);
        let (i, life) = s.selected.unwrap();
        assert_eq!(rows[i].name, "small");
        assert!((life - 1e9 / 60000.).abs() < 1e-6);
        assert!((s.required_n - 100. * 600f64.cbrt()).abs() < 1e-6);
        assert!(size(&load, 20., 0., 10000., &rows).is_none());
        assert!(size(&load, 20., 3100., 10000., &rows).unwrap().selected.is_none());
        assert_eq!(catalogue("\nA;20;21;3;NaN;5").unwrap_err(), 2);
    }
    #[test]
    fn shell_adds_clearance_on_both_sides() {
        use gear_core::{GearGeometry, Point, ShaftRole};
        let mut m = Mechanism::default();
        let id = m.add_shaft("A", ShaftRole::Input(0), Point::new(-10., 40.), false);
        let g = GearGeometry { teeth: 20, module: 2., pressure_angle: 20f64.to_radians(), helix: 0., profile_shift: 0. };
        m.add_gear(id, g, 12., 0);
        assert_eq!(shell(&m, 2., 3.), Some([54., 54., 22.]));
        assert_eq!(shell_bounds(&m, 2., 3.), Some([[-37., 13., -5.], [17., 67., 17.]]));
        assert_eq!(shell(&m, -1., 3.), None);
    }
}
