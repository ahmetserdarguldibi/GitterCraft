//! Standalone parallel double-helical pair. The tooth phase at both inner
//! face ends is identical, even when separated by a center groove.
use crate::{
    Body, Part, Placement,
    body::{Contour, Segment, circle, turned},
    shapes,
};
use gear_core::{GearGeometry, GearKind, kind};
use std::f64::consts::PI;
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Pair {
    pub gears: [GearGeometry; 2],
    pub bores: [f64; 2], // diameters
    pub width: f64,      // gross width, including groove
    pub gap: f64,
    pub depth: f64, // radial distance under tooth root
}
impl Pair {
    pub fn check(&self) -> Result<f64, &'static str> {
        let [a, b] = self.gears;
        if !(0.1..=1000.).contains(&self.width)
            || !self.gap.is_finite()
            || self.gap < 0.
            || self.width - self.gap < 0.02
            || (self.gap > 0. && (self.gap < 0.01 || !(0.01..=1000.).contains(&self.depth)))
        {
            return Err("Pozitif diş genişliği gerekli. Kanal varsa genişlik ve derinlik en az 0,01 mm olmalı.");
        }
        if a.helix == 0. || a.helix != -b.helix || a.module != b.module || a.pressure_angle != b.pressure_angle {
            return Err("Modül ve basınç açısı eşit, helis açıları ters işaretli ve eşit büyüklükte olmalı.");
        }
        for (g, d) in self.gears.iter().zip(self.bores) {
            if !kind::is_valid(GearKind::Herringbone, g) || g.profile_shift != 0. || g.teeth > 180 || g.is_undercut() {
                return Err("Kaydırmasız, en çok 180 dişli ve alttan kesmesiz geometri gerekli.");
            }
            if !(0.01..2. * self.core(g)).contains(&d) {
                return Err("Delik, kanal veya diş dibi çapından küçük olmalı.");
            }
            if self.twist(g).abs() > 4. {
                return Err("Burulma açısı önizleme sınırını aşıyor. Genişliği veya helis açısını azaltın.");
            }
        }
        let distance = a.pitch_radius() + b.pitch_radius();
        if !gear_geometry::contact_ratio(&a, &b, distance).is_some_and(|v| v >= 1.) {
            return Err("Alın kavrama oranı en az bir olmalı.");
        }
        Ok(distance)
    }
    fn core(&self, g: &GearGeometry) -> f64 {
        g.root_radius() - if self.gap > 0. { self.depth } else { 0. }
    }
    fn twist(&self, g: &GearGeometry) -> f64 {
        (self.width - self.gap) * 0.5 * g.helix.tan() / g.pitch_radius()
    }
    fn body(&self, g: &GearGeometry, bore: f64) -> Option<Body> {
        if self.gap == 0. {
            return shapes::element(&shapes::Shape {
                kind: GearKind::Herringbone,
                geometry: *g,
                width: self.width,
                bore,
                extra: 0.,
                rim: 0.,
                disc: None,
            });
        }
        let profile: Contour = g
            .outline_curves(12, shapes::BACKLASH * g.module)
            .into_iter()
            .map(|curve| Segment::spline(curve.into_iter().map(|p| [p.x, p.y, 0.]).collect()))
            .collect();
        if profile.is_empty() {
            return None;
        }
        let mut body = Body::default();
        let mut cores = vec![];
        let mut bores = vec![];
        let twist = self.twist(g);
        let steps = ((twist.abs() / 0.1).ceil() as usize).max(4);
        for side in [-1., 1.] {
            let inside = side * self.gap * 0.5;
            let end = side * self.width * 0.5;
            let core = body.contour(&circle([0.; 2], self.core(g), inside));
            let hole = body.contour(&circle([0.; 2], bore, end));
            let teeth = body.contour(&turned(&profile, 0., inside));
            let outer = body.contour(&turned(&profile, twist, end));
            let sections: Vec<_> = (1..steps)
                .map(|i| {
                    let k = if side < 0. { steps - i } else { i } as f64 / steps as f64;
                    turned(&profile, k * twist, inside + k * (end - inside)).into_iter().map(|s| s.points).collect()
                })
                .collect();
            let (low, high) = if side < 0. { (&outer, &teeth) } else { (&teeth, &outer) };
            body.wall_through(low, high, &sections, true);
            body.round_cap(&teeth, &core, side < 0., None);
            body.round_cap(&outer, &hole, side > 0., None);
            cores.push(core);
            bores.push(hole);
        }
        body.wall(&cores[0], &cores[1], true);
        body.wall(&bores[0], &bores[1], false);
        Some(body)
    }
    pub fn parts(&self) -> Result<Vec<Part>, &'static str> {
        let center = self.check()?;
        self.gears
            .iter()
            .enumerate()
            .map(|(i, g)| {
                let body = self.body(g, self.bores[i] * 0.5).filter(|b| b.is_closed() && b.volume() > 0.).ok_or("Kapalı ok dişli üretilemedi.")?;
                // A tooth on +X faces the center of a space on -X.
                let phase = if i == 0 { 0. } else { PI - PI / f64::from(g.teeth) };
                let (s, c) = phase.sin_cos();
                let pose = Placement { axes: [[c, s, 0.], [-s, c, 0.], [0., 0., 1.]], origin: [i as f64 * center, 0., 0.] };
                Ok(Part { name: format!("Double helix {}", i + 1), body, places: vec![pose] })
            })
            .collect()
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn sample() -> Pair {
        Pair {
            gears: [20, 35].map(|teeth| GearGeometry {
                teeth,
                module: 2.,
                pressure_angle: 20f64.to_radians(),
                profile_shift: 0.,
                helix: if teeth == 20 { 0.3 } else { -0.3 },
            }),
            bores: [12., 14.],
            width: 25.,
            gap: 4.,
            depth: 0.6,
        }
    }
    #[test]
    fn double_helix_closed_and_phase() {
        let pair = sample();
        let solid = Pair { gap: 0., ..pair }.parts().unwrap();
        let cut = pair.parts().unwrap();
        for i in 0..2 {
            assert!(solid[i].body.is_closed() && cut[i].body.is_closed());
            assert!(solid[i].body.volume() > cut[i].body.volume());
            let core = pair.core(&pair.gears[i]);
            for p in cut[i].body.triangles().flatten() {
                if (p[2].abs() - pair.gap / 2.).abs() < 1e-7 {
                    assert!(p[0].hypot(p[1]) >= core - 1e-7);
                }
            }
        }
        let [a, b] = pair.gears;
        let phase = cut[1].places[0].axes[0];
        let rotation = phase[1].atan2(phase[0]);
        for fraction in [0., 0.25, 1.] {
            let advance = fraction * pair.twist(&a) * a.teeth as f64;
            let mate = (rotation - PI + fraction * pair.twist(&b)) * b.teeth as f64;
            assert!((advance + mate + PI).abs() < 1e-10);
        }
        assert_eq!(crate::step::assembly("Pair", &cut).matches("MANIFOLD_SOLID_BREP(").count(), 2);
    }
    #[test]
    fn double_helix_guards() {
        let mut p = sample();
        assert!(Pair { gap: 25., ..p }.check().is_err());
        assert!(Pair { depth: 20., ..p }.check().is_err());
        p.gears[1].helix = p.gears[0].helix;
        assert!(p.check().is_err());
    }
}
