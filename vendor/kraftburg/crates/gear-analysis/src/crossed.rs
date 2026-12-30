//! Standard external screw gears (normal system, zero profile shift).
//! KHK Technical Data §4, Table 4.21
//! https://d2t1xqejof9utc.cloudfront.net/files/227482/gear_guide1.pdf?1634738312=#page=34
use gear_core::{GearGeometry, GearKind, kind};

#[derive(Debug, Clone, Copy)]
pub struct Pair {
    pub gears: [GearGeometry; 2],
    /// Signed tilt towards +Y from +Z, radians, with the second center on +X.
    pub tilt: f64,
    pub center_mm: f64,
    pub ratio: f64,
}

pub fn design(gears: [GearGeometry; 2]) -> Result<Pair, &'static str> {
    let [a, b] = gears;
    if gears.iter().any(|g| !kind::is_valid(GearKind::Cylindrical, g) || g.root_radius() <= 0. || g.helix == 0.) {
        return Err("Her iki dişli için geçerli, sıfırdan farklı helis açıları gerekir.");
    }
    if a.profile_shift != 0. || b.profile_shift != 0. {
        return Err("Yalnız kaydırmasız profiller destekleniyor.");
    }
    if a.module != b.module || a.pressure_angle != b.pressure_angle {
        return Err("Normal modül ve normal basınç açısı eşleşmeli.");
    }
    let tilt = a.helix + b.helix;
    if tilt.abs() < 1e-9 {
        return Err("Eksenler paralel. Helis açılarından birini değiştirin.");
    }
    Ok(Pair { gears, tilt, center_mm: a.pitch_radius() + b.pitch_radius(), ratio: f64::from(b.teeth) / f64::from(a.teeth) })
}

#[cfg(test)]
mod tests {
    use super::*;
    fn gear(teeth: u32, beta: f64) -> GearGeometry {
        GearGeometry { module: 2., pressure_angle: 20f64.to_radians(), teeth, helix: beta.to_radians(), profile_shift: 0. }
    }
    #[test]
    fn right_angle() {
        let p = design([gear(20, 45.), gear(40, 45.)]).unwrap();
        assert!((p.tilt.to_degrees() - 90.).abs() < 1e-10);
        assert!((p.center_mm - 60. * 2f64.sqrt()).abs() < 1e-10);
        assert_eq!(p.ratio, 2.);
    }
    #[test]
    fn opposite_hands_and_incompatibility() {
        let a = gear(20, -35.);
        let b = gear(30, 15.);
        assert!((design([a, b]).unwrap().tilt.to_degrees() + 20.).abs() < 1e-10);
        for bad in [
            gear(30, 35.),
            gear(30, f64::NAN),
            GearGeometry { module: 1., ..b },
            GearGeometry { pressure_angle: 0.4, ..b },
            GearGeometry { profile_shift: 0.1, ..b },
        ] {
            assert!(design([a, bad]).is_err());
        }
    }
}
