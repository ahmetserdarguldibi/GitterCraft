//! Gear pairs between two parallel shafts: which modules and tooth counts fill the distance
//! between their axes, and where the two gears stand so that their teeth meet.
//!
//! Spur pairs reach a distance their tooth counts miss by profile shift, helical pairs by their
//! helix angle. The gears are external, with ISO 53 proportions (addendum `m`, dedendum `1.25 m`,
//! 20 degrees), so the output turns against the input.
//!
//! Not upstream. Deviations: none. No recursion.

use std::f64::consts::PI;

use cad_values::Vec3;

use crate::det::DetMath;
use crate::vec_geom::Vec3Geom;

/// The outside of a shaft: its axis and the stretch its round face covers along it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShaftSpan {
    /// A point on the axis.
    pub point: Vec3,
    /// The unit axis.
    pub axis: Vec3,
    /// Half its diameter.
    pub radius: f64,
    /// Where the face starts and ends, along `axis` from `point`.
    pub ends: [f64; 2],
}

/// Why two shafts cannot carry a gear pair.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Apart {
    /// The axes are at an angle.
    NotParallel,
    /// One axis carries both.
    SameAxis,
    /// No plane square to the axes crosses both shafts.
    NotSideBySide,
}

/// Two parallel shafts seen side by side.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Facing {
    /// Between the axes.
    pub distance: f64,
    /// How long the stretch is that both shafts cover.
    pub overlap: f64,
    /// The first shaft's axis.
    pub axis: Vec3,
    /// From the first axis square to the second.
    pub toward: Vec3,
    /// The middle of the shared stretch, on the first axis.
    pub middle: Vec3,
}

/// Sine of the largest angle between axes that still count as parallel.
const PARALLEL: f64 = 1e-4;
const NEAR: f64 = 1e-6;

/// How the shafts `a` and `b` lie to each other.
pub fn facing(a: &ShaftSpan, b: &ShaftSpan) -> Result<Facing, Apart> {
    if a.axis.cross(b.axis).len() > PARALLEL {
        return Err(Apart::NotParallel);
    }
    let apart = b.point - a.point;
    let along = apart.dot(a.axis);
    let across = apart - a.axis * along;
    let distance = across.len();
    if !(distance > NEAR) {
        return Err(Apart::SameAxis);
    }
    let sense = if a.axis.dot(b.axis) < 0.0 { -1.0 } else { 1.0 };
    let (b0, b1) = (along + sense * b.ends[0], along + sense * b.ends[1]);
    let low = a.ends[0].min(a.ends[1]).max(b0.min(b1));
    let high = a.ends[0].max(a.ends[1]).min(b0.max(b1));
    if !(high - low > NEAR) {
        return Err(Apart::NotSideBySide);
    }
    Ok(Facing {
        distance,
        overlap: high - low,
        axis: a.axis,
        toward: across * (1.0 / distance),
        middle: a.point + a.axis * ((low + high) / 2.0),
    })
}

/// A gear pair that fills a distance exactly.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GearPair {
    /// The standard module, measured square to the teeth.
    pub normal_module: f64,
    /// The module in the plane of the gear: pitch diameter divided by tooth count.
    pub module: f64,
    /// Of the first and the second gear.
    pub teeth: [u32; 2],
    /// Of each gear, in modules.
    pub profile_shift: [f64; 2],
    /// In the plane of the gear, in degrees.
    pub pressure_angle: f64,
    /// Of the first gear, in degrees; the second has the opposite hand.
    pub helix_angle: f64,
}

impl GearPair {
    /// Turns of the first gear for one of the second.
    #[must_use]
    pub fn ratio(&self) -> f64 {
        f64::from(self.teeth[1]) / f64::from(self.teeth[0])
    }
}

/// What a gear pair must fit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wanted {
    /// Between the axes.
    pub distance: f64,
    /// Turns of the first shaft for one of the second.
    pub ratio: f64,
    /// The radii of the shafts, which are the gears' holes.
    pub bores: [f64; 2],
    /// Helical teeth instead of straight ones.
    pub helical: bool,
}

const MODULES: [f64; 19] = [
    0.5, 0.6, 0.8, 1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 16.0, 20.0, 25.0,
    32.0,
];
const PRESSURE: f64 = 20.0;
/// Fewest teeth cut without undercut and without profile shift.
const FREE_TEETH: f64 = 17.0;
const TEETH: std::ops::RangeInclusive<u32> = 12..=250;
const HELIX: std::ops::RangeInclusive<f64> = 8.0..=25.0;
/// How far the ratio may miss the one asked for.
pub const RATIO_ERROR: f64 = 0.03;

fn inv(angle: f64) -> f64 {
    angle.det_tan() - angle
}

/// The profile shifts, small gear first, that spread a spur pair of `teeth` over `distance`.
fn shifts(module: f64, teeth: [u32; 2], distance: f64) -> Option<[f64; 2]> {
    let [small, large] = teeth.map(f64::from);
    let sum = small + large;
    let pressure = PRESSURE.to_radians();
    let cos = module * sum / 2.0 * pressure.det_cos() / distance;
    if !(cos > 0.0 && cos < 1.0) {
        return None;
    }
    let total = (inv(cos.det_acos()) - inv(pressure)) * sum / (2.0 * pressure.det_tan());
    // The tips keep at least 0.1 m from the roots of the other gear.
    if total - (distance / module - sum / 2.0) > 0.15 {
        return None;
    }
    let least = |teeth: f64| (FREE_TEETH - teeth) / FREE_TEETH;
    let first = least(small).max(total).max(0.0);
    let second = total - first;
    (first <= 0.8 && second >= least(large).max(-0.6)).then_some([first, second])
}

/// Whether the hole leaves the gear a rim under its teeth.
fn holds(pair: &GearPair, i: usize, bore: f64) -> bool {
    let (Some(teeth), Some(shift)) = (pair.teeth.get(i), pair.profile_shift.get(i)) else {
        return false;
    };
    let pitch = pair.module * f64::from(*teeth) / 2.0;
    let root = pitch - pair.module * (1.25 - shift);
    let base = pitch * pair.pressure_angle.to_radians().det_cos();
    bore + 1.2 * pair.module <= root && bore < 0.89 * root.min(base)
}

/// The pairs that fit, the best of each module, best first.
#[must_use]
pub fn options(wanted: &Wanted, most: usize) -> Vec<GearPair> {
    let Wanted {
        distance,
        ratio,
        bores,
        helical,
    } = *wanted;
    if !(distance.is_finite() && ratio.is_finite() && distance > 0.0 && ratio > 0.0) {
        return Vec::new();
    }
    let mut found: Vec<(f64, GearPair)> = Vec::new();
    for normal in MODULES {
        let around = 2.0 * distance / normal;
        if around > 2.0 * f64::from(*TEETH.end()) + 4.0 {
            continue;
        }
        let mut best: Option<(f64, GearPair)> = None;
        // A helix makes a gear larger, so helical pairs have fewer teeth than fit straight.
        let least = if helical {
            around * 0.9 - 1.0
        } else {
            around - 3.0
        };
        for sum in (least.max(0.0) as u32)..=(around.ceil() as u32 + 1) {
            let first = (f64::from(sum) / (1.0 + ratio)).round() as u32;
            for z in first.saturating_sub(1)..=first + 1 {
                let teeth = [z, sum.saturating_sub(z)];
                if !teeth.iter().all(|t| TEETH.contains(t)) {
                    continue;
                }
                let pair = if helical {
                    let cos = normal * f64::from(sum) / (2.0 * distance);
                    if !(cos > 0.0 && cos < 1.0) {
                        continue;
                    }
                    let helix_angle = cos.det_acos().to_degrees();
                    if !HELIX.contains(&helix_angle)
                        || teeth.iter().any(|t| f64::from(*t) < FREE_TEETH)
                    {
                        continue;
                    }
                    GearPair {
                        normal_module: normal,
                        module: normal / cos,
                        teeth,
                        profile_shift: [0.0; 2],
                        pressure_angle: (PRESSURE.to_radians().det_tan() / cos)
                            .det_atan()
                            .to_degrees(),
                        helix_angle,
                    }
                } else {
                    let swapped = teeth[0] > teeth[1];
                    let ordered = if swapped { [teeth[1], teeth[0]] } else { teeth };
                    let Some([small, large]) = shifts(normal, ordered, distance) else {
                        continue;
                    };
                    GearPair {
                        normal_module: normal,
                        module: normal,
                        teeth,
                        profile_shift: if swapped {
                            [large, small]
                        } else {
                            [small, large]
                        },
                        pressure_angle: PRESSURE,
                        helix_angle: 0.0,
                    }
                };
                let error = (pair.ratio() / ratio - 1.0).abs();
                if error > RATIO_ERROR || !(holds(&pair, 0, bores[0]) && holds(&pair, 1, bores[1]))
                {
                    continue;
                }
                let small = f64::from(teeth[0].min(teeth[1]));
                let bend = if helical {
                    (pair.helix_angle - 15.0).abs() / 50.0
                } else {
                    pair.profile_shift.iter().map(|x| x.abs()).sum::<f64>() / 5.0
                };
                let cost = error * 20.0 + (small / 22.0).det_ln().abs() + bend;
                if best.is_none_or(|(least, _)| cost < least) {
                    best = Some((cost, pair));
                }
            }
        }
        found.extend(best);
    }
    found.sort_by(|a, b| a.0.total_cmp(&b.0));
    found.into_iter().take(most).map(|(_, pair)| pair).collect()
}

/// Where a gear stands: its lower face's centre and the direction of the middle of a tooth.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Seat {
    /// The centre of the lower face.
    pub origin: Vec3,
    /// The axis, up from there.
    pub axis: Vec3,
    /// Square to the axis, through the middle of a tooth.
    pub tooth: Vec3,
}

/// The seats of a pair `width` wide in the middle of the shared stretch. A tooth of the first
/// gear points at the second, which has a gap there.
#[must_use]
pub fn seats(facing: &Facing, teeth: [u32; 2], width: f64) -> [Seat; 2] {
    let Facing {
        distance,
        axis,
        toward,
        middle,
        ..
    } = *facing;
    let origin = middle - axis * (width / 2.0);
    let (sin, cos) = (PI / f64::from(teeth[1].max(1))).det_sin_cos();
    let back = toward * -1.0;
    [
        Seat {
            origin,
            axis,
            tooth: toward,
        },
        Seat {
            origin: origin + toward * distance,
            axis,
            tooth: back * cos + axis.cross(back) * sin,
        },
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn span(x: f64, axis: Vec3, ends: [f64; 2]) -> ShaftSpan {
        ShaftSpan {
            point: Vec3::new(x, 0.0, 0.0),
            axis,
            radius: 5.0,
            ends,
        }
    }

    #[test]
    fn parallel_shafts_share_a_stretch_whichever_way_they_point() {
        let a = span(0.0, Vec3::Z, [0.0, 40.0]);
        let f = facing(&a, &span(60.0, Vec3::Z * -1.0, [-50.0, -10.0])).unwrap();
        assert_eq!((f.distance, f.overlap, f.middle.z), (60.0, 30.0, 25.0));
        assert_eq!(
            facing(&a, &span(60.0, Vec3::X, [0.0, 40.0])),
            Err(Apart::NotParallel)
        );
        assert_eq!(
            facing(&a, &span(0.0, Vec3::Z, [0.0, 40.0])),
            Err(Apart::SameAxis)
        );
        assert_eq!(
            facing(&a, &span(60.0, Vec3::Z, [40.0, 80.0])),
            Err(Apart::NotSideBySide)
        );
    }

    /// The working distance of a pair, from its own teeth.
    fn reach(p: &GearPair) -> f64 {
        let sum = f64::from(p.teeth[0] + p.teeth[1]);
        let a = p.pressure_angle.to_radians();
        let target = inv(a) + 2.0 * a.tan() * (p.profile_shift[0] + p.profile_shift[1]) / sum;
        let (mut low, mut high) = (0.0, 1.0);
        for _ in 0..80 {
            let mid = (low + high) / 2.0;
            if inv(mid) < target {
                low = mid
            } else {
                high = mid
            }
        }
        p.module * sum / 2.0 * a.cos() / low.cos()
    }

    #[test]
    fn every_option_fills_the_distance_at_the_ratio() {
        for helical in [false, true] {
            for distance in [23.7, 60.0, 61.3, 155.55, 402.0] {
                for ratio in [0.4, 1.0, 2.0, 3.7] {
                    let found = options(
                        &Wanted {
                            distance,
                            ratio,
                            bores: [3.0, 3.0],
                            helical,
                        },
                        5,
                    );
                    assert!(!found.is_empty(), "{distance} {ratio} {helical}");
                    for p in &found {
                        assert!((reach(p) - distance).abs() < 1e-6, "{p:?}");
                        assert!((p.ratio() / ratio - 1.0).abs() <= RATIO_ERROR, "{p:?}");
                    }
                }
            }
        }
    }

    #[test]
    fn a_plain_distance_takes_a_plain_pair() {
        let found = options(
            &Wanted {
                distance: 60.0,
                ratio: 2.0,
                bores: [5.0, 5.0],
                helical: false,
            },
            5,
        );
        assert_eq!(
            (found[0].module, found[0].teeth, found[0].profile_shift),
            (2.0, [20, 40], [0.0, 0.0])
        );
    }

    #[test]
    fn thick_shafts_and_senseless_numbers_leave_nothing() {
        let wanted = Wanted {
            distance: 60.0,
            ratio: 2.0,
            bores: [19.0, 5.0],
            helical: false,
        };
        assert_eq!(options(&wanted, 5), []);
        for (distance, ratio) in [
            (f64::NAN, 1.0),
            (60.0, f64::INFINITY),
            (-1.0, 1.0),
            (1e300, 1.0),
            (60.0, 0.0),
            (60.0, 1e300),
        ] {
            assert_eq!(
                options(
                    &Wanted {
                        distance,
                        ratio,
                        ..wanted
                    },
                    5
                ),
                []
            );
        }
    }
}
