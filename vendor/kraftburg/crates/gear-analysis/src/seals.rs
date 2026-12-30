//! Nominal geometry checks. All dimensions in mm, limits supplied by the user.
use std::f64::consts::PI;

#[derive(Debug, Clone, Copy)]
pub struct Check {
    pub value: f64,
    pub within: bool,
}

fn dimensions(values: &[f64]) -> Result<(), &'static str> {
    if values.iter().all(|x| x.is_finite() && *x > 0.) { Ok(()) } else { Err("Ölçüler pozitif ve sonlu olmalı.") }
}

fn compare(value: f64, [low, high]: [f64; 2]) -> Result<Check, &'static str> {
    if !value.is_finite() || !low.is_finite() || !high.is_finite() || low > high {
        return Err("Ölçüleri ve alt–üst sınır sırasını kontrol edin.");
    }
    Ok(Check { value, within: (low..=high).contains(&value) })
}

/// Rectangular closed gland. Section area ratio ignores circumferential stretch.
pub fn ring(section: f64, width: f64, depth: f64, squeeze_pct: [f64; 2], max_fill_pct: f64) -> Result<[Check; 2], &'static str> {
    dimensions(&[section, width, depth, max_fill_pct])?;
    if max_fill_pct > 100. || squeeze_pct[0] < 0. || squeeze_pct[1] >= 100. {
        return Err("Doluluk sınırı en çok %100, sıkışma sınırları %0 ile %100 (hariç) arasında olmalı.");
    }
    Ok([compare(100. * (section - depth) / section, squeeze_pct)?, compare(25. * PI * (section / width) * (section / depth), [0., max_fill_pct])?])
}

/// Diametral interference at the free lip and housing, axial pocket clearance.
pub fn lip(
    [shaft, free, outer, bore, width, depth]: [f64; 6],
    lip_fit: [f64; 2],
    case_fit: [f64; 2],
    min_gap: f64,
) -> Result<[Check; 3], &'static str> {
    dimensions(&[shaft, free, outer, bore, width, depth])?;
    if free >= outer || shaft >= bore || min_gap < 0. {
        return Err("İç çaplar dış çaplardan küçük, asgari eksenel boşluk sıfır veya pozitif olmalı.");
    }
    Ok([compare(shaft - free, lip_fit)?, compare(outer - bore, case_fit)?, compare(depth - width, [min_gap, f64::MAX])?])
}

/// Concentric flat gasket on an annular land. Margins are radial.
pub fn gasket(
    [inner, outer, land_inner, land_outer, thickness, gap]: [f64; 6],
    compression_pct: [f64; 2],
    min_margin: f64,
) -> Result<[Check; 3], &'static str> {
    dimensions(&[inner, outer, land_inner, land_outer, thickness, gap])?;
    if inner >= outer || land_inner >= land_outer || min_margin < 0. || compression_pct[0] < 0. || compression_pct[1] >= 100. {
        return Err("Çap sırasını, kenar payını ve sıkışma sınırlarını kontrol edin.");
    }
    let limits = [min_margin, f64::MAX];
    Ok([
        compare(100. * (thickness - gap) / thickness, compression_pct)?,
        compare((inner - land_inner) / 2., limits)?,
        compare((land_outer - outer) / 2., limits)?,
    ])
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn section_area_and_squeeze() {
        let [s, f] = ring(5., 6., 4., [20., 25.], 80.).unwrap();
        assert!(s.within && !f.within);
        assert!((f.value - 81.8123087).abs() < 1e-6);
        assert!(ring(5., 0., 4., [20., 25.], 80.).is_err());
    }
    #[test]
    fn diametral_fits() {
        let [a, b, c] = lip([20., 19.5, 31., 30., 6., 5.], [0.5, 1.], [0., 0.5], 0.).unwrap();
        assert!(a.within && !b.within && !c.within);
    }
    #[test]
    fn radial_margins() {
        let dims = [20., 30., 18., 31., 2., 1.5];
        let [a, b, c] = gasket(dims, [20., 25.], 1.).unwrap();
        assert!(a.within && b.within && !c.within);
        assert!(gasket(dims, [25., 20.], 1.).is_err());
        assert!(gasket(dims, [20., 25.], f64::NAN).is_err());
    }
}
