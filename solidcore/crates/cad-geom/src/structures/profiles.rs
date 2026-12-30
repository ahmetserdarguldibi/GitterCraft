//! Stylized transverse contours for Weave. The original catalog is from
//! Ahmet Serdar Güldibi's Gitterburg, `core/weave_body_profiles.py`, used
//! with the author's permission. No scan or patient data.
//! Each row gives axial position in basis points and two transverse
//! percentages. Rounded station positions match the saved profile editor.

type Station = [u16; 3];

macro_rules! contours {
    ($($name:literal => $values:expr),+ $(,)?) => {
        /// Stable profile identifiers, grouped in display order.
        pub const NAMES: &[&str] = &[$($name),+];

        fn stations(name: &str) -> Option<&'static [Station]> {
            match name {
                $($name => Some(&$values),)+
                _ => None,
            }
        }
    };
}

contours! {
    // Arm
    "Whole arm" => [[0, 49, 35], [1667, 61, 50], [3333, 79, 68], [5000, 73, 68], [6667, 80, 76], [8333, 95, 98], [10000, 100, 94]],
    "Shoulder" => [[0, 59, 63], [2000, 75, 74], [4000, 94, 91], [6000, 100, 98], [8000, 84, 86], [10000, 52, 57]],
    "Upper arm" => [[0, 76, 70], [2000, 81, 78], [4000, 93, 96], [6000, 97, 100], [8000, 91, 94], [10000, 100, 96]],
    "Elbow" => [[0, 80, 76], [1667, 87, 81], [3333, 95, 90], [5000, 100, 97], [6667, 89, 84], [8333, 84, 88], [10000, 90, 96]],
    "Forearm" => [[0, 65, 44], [2000, 63, 48], [4000, 72, 60], [6000, 88, 79], [8000, 100, 90], [10000, 94, 83]],
    "Wrist" => [[0, 100, 58], [2500, 85, 54], [5000, 76, 49], [7500, 79, 57], [10000, 86, 67]],
    // Hand
    "Hand envelope" => [[0, 33, 15], [2000, 81, 20], [4000, 96, 24], [6000, 100, 32], [8000, 93, 38], [10000, 71, 40]],
    "Palm" => [[0, 96, 27], [2500, 100, 31], [5000, 95, 36], [7500, 89, 40], [10000, 72, 41]],
    "Knuckles" => [[0, 87, 23], [2500, 96, 27], [5000, 100, 35], [7500, 98, 31], [10000, 93, 30]],
    "Thumb" => [[0, 52, 47], [2000, 77, 66], [4000, 80, 77], [6000, 74, 72], [8000, 94, 88], [10000, 100, 95]],
    "Finger" => [[0, 45, 38], [1667, 79, 69], [3333, 82, 76], [5000, 76, 73], [6667, 93, 87], [8333, 85, 82], [10000, 100, 94]],
    "Finger joint" => [[0, 83, 79], [2500, 87, 82], [5000, 100, 96], [7500, 91, 88], [10000, 86, 82]],
    // Leg
    "Whole leg" => [[0, 38, 40], [1429, 44, 47], [2857, 62, 68], [4286, 54, 57], [5714, 59, 62], [7143, 68, 71], [8571, 85, 89], [10000, 100, 98]],
    "Hip" => [[0, 76, 80], [2500, 88, 95], [5000, 100, 98], [7500, 97, 89], [10000, 87, 74]],
    "Thigh" => [[0, 59, 63], [2500, 69, 72], [5000, 78, 85], [7500, 91, 94], [10000, 100, 99]],
    "Knee" => [[0, 76, 80], [1667, 80, 85], [3333, 91, 93], [5000, 94, 100], [6667, 89, 92], [8333, 93, 96], [10000, 100, 99]],
    "Lower leg" => [[0, 61, 57], [1667, 56, 59], [3333, 64, 72], [5000, 82, 91], [6667, 95, 100], [8333, 89, 94], [10000, 83, 84]],
    "Calf" => [[0, 60, 64], [2500, 75, 83], [5000, 92, 98], [7500, 96, 100], [10000, 88, 89]],
    "Ankle" => [[0, 89, 100], [2000, 98, 89], [4000, 100, 84], [6000, 81, 78], [8000, 78, 83], [10000, 86, 92]],
    // Foot
    "Whole foot" => [[0, 51, 58], [1667, 68, 84], [3333, 70, 76], [5000, 78, 60], [6667, 100, 43], [8333, 93, 32], [10000, 38, 21]],
    "Heel" => [[0, 51, 64], [2500, 72, 87], [5000, 81, 100], [7500, 78, 96], [10000, 73, 81]],
    "Midfoot" => [[0, 76, 84], [2500, 74, 79], [5000, 79, 68], [7500, 90, 59], [10000, 100, 50]],
    "Forefoot" => [[0, 82, 55], [2500, 91, 49], [5000, 100, 42], [7500, 99, 38], [10000, 89, 34]],
    "Big toe" => [[0, 57, 48], [2500, 87, 74], [5000, 94, 82], [7500, 88, 75], [10000, 100, 84]],
    "Toe" => [[0, 55, 48], [2500, 86, 78], [5000, 81, 76], [7500, 98, 91], [10000, 89, 85]],
    // Torso
    "Whole torso" => [[0, 79, 61], [1667, 87, 65], [3333, 73, 54], [5000, 76, 57], [6667, 90, 67], [8333, 100, 63], [10000, 44, 38]],
    "Pelvis" => [[0, 77, 60], [2500, 94, 71], [5000, 100, 75], [7500, 96, 69], [10000, 87, 61]],
    "Waist" => [[0, 100, 74], [2500, 91, 67], [5000, 86, 64], [7500, 89, 68], [10000, 97, 72]],
    "Abdomen" => [[0, 97, 74], [2500, 94, 78], [5000, 92, 81], [7500, 93, 76], [10000, 100, 73]],
    "Chest" => [[0, 82, 61], [2500, 89, 68], [5000, 97, 74], [7500, 100, 69], [10000, 92, 59]],
    "Upper back" => [[0, 77, 54], [2500, 85, 58], [5000, 94, 62], [7500, 100, 56], [10000, 70, 46]],
    "Shoulder girdle" => [[0, 83, 57], [2500, 97, 55], [5000, 100, 52], [7500, 72, 43], [10000, 38, 35]],
    // Head and neck
    "Neck" => [[0, 100, 89], [2500, 86, 78], [5000, 79, 76], [7500, 82, 81], [10000, 94, 96]],
    "Jaw" => [[0, 41, 48], [2500, 68, 77], [5000, 80, 96], [7500, 85, 100], [10000, 91, 97]],
    "Face" => [[0, 46, 57], [2500, 69, 84], [5000, 82, 100], [7500, 88, 95], [10000, 84, 91]],
    "Head" => [[0, 41, 49], [1667, 68, 81], [3333, 78, 97], [5000, 82, 100], [6667, 80, 94], [8333, 64, 75], [10000, 22, 26]],
    "Crown" => [[0, 82, 98], [2000, 83, 100], [4000, 78, 92], [6000, 63, 72], [8000, 37, 43], [10000, 12, 15]],
}

// Derivatives of a shape-preserving piecewise cubic Hermite interpolant.
// Opposite secant signs require a stationary tangent at a turning point.
fn interior(h: f64, k: f64, a: f64, b: f64) -> f64 {
    if a * b <= 0. {
        return 0.;
    }
    let left = h + 2. * k;
    let right = k + 2. * h;
    (left + right) / (left / a + right / b)
}

fn boundary(h: f64, k: f64, a: f64, b: f64) -> f64 {
    let slope = ((2. * h + k) * a - h * b) / (h + k);
    if slope * a <= 0. {
        0.
    } else if slope.abs() > 3. * a.abs() {
        3. * a
    } else {
        slope
    }
}

pub(super) fn interpolate(rows: &[Station], axis: usize, t: f64) -> Option<f64> {
    let read = |i: usize| {
        let row = rows.get(i)?;
        Some((
            f64::from(*row.first()?) / 10000.,
            f64::from(*row.get(axis)?),
        ))
    };
    let i = rows
        .partition_point(|[z, ..]| f64::from(*z) / 10000. < t)
        .saturating_sub(1);
    let (a, x) = read(i)?;
    let (b, y) = read(i + 1)?;
    if a == t {
        return Some(x / 100.);
    }
    if b == t {
        return Some(y / 100.);
    }
    let h = b - a;
    let slope = (y - x) / h;
    let left = i
        .checked_sub(1)
        .and_then(read)
        .map(|(p, v)| (a - p, (x - v) / (a - p)));
    let right = read(i + 2).map(|(p, v)| (p - b, (v - y) / (p - b)));
    let m = if let Some((k, s)) = left {
        interior(k, h, s, slope)
    } else {
        let (k, s) = right?;
        boundary(h, k, slope, s)
    };
    let n = if let Some((k, s)) = right {
        interior(h, k, slope, s)
    } else {
        let (k, s) = left?;
        boundary(h, k, slope, s)
    };
    let v = (t - a) / h;
    let span = y - x;
    Some(
        (x + v * (m * h + v * (3. * span - h * (2. * m + n) + v * (h * (m + n) - 2. * span))))
            / 100.,
    )
}

/// Return transverse radius multipliers for a normalized axial coordinate.
/// Unknown profiles and coordinates outside the closed unit interval fail.
pub fn radii(profile: &str, t: f64) -> Option<[f64; 2]> {
    if !(0.0..=1.0).contains(&t) {
        return None;
    }
    let rows = stations(profile)?;
    Some([interpolate(rows, 1, t)?, interpolate(rows, 2, t)?])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn contours_pass_through_stations_without_overshoot() {
        let names: std::collections::BTreeSet<_> = NAMES.iter().collect();
        assert_eq!(names.len(), NAMES.len());
        for &name in NAMES {
            let points = stations(name).unwrap();
            for segment in points.windows(2) {
                for k in 0..=32 {
                    let t = (f64::from(segment[0][0])
                        + f64::from(k) * f64::from(segment[1][0] - segment[0][0]) / 32.)
                        / 10000.;
                    let xy = radii(name, t).unwrap();
                    for (axis, scale) in xy.into_iter().enumerate() {
                        let a = f64::from(segment[0][axis + 1]) / 100.;
                        let b = f64::from(segment[1][axis + 1]) / 100.;
                        assert!((a.min(b)..=a.max(b)).contains(&scale));
                        if k == 0 {
                            assert_eq!(scale, a);
                        }
                        if k == 32 {
                            assert_eq!(scale, b);
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn contours_reject_invalid_stations() {
        for t in [f64::NAN, f64::INFINITY, -0.01, 1.01] {
            assert!(radii("Knee", t).is_none());
        }
        assert!(radii("unknown", 0.).is_none());
    }
}
