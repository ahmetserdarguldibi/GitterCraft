//! Branches that end in something other than spur, helical or herringbone gears.
//!
//! When the wanted kind of drive cannot reach the speed or the direction alone,
//! up to four spur gear stages help. They go before it, but belts and chains come
//! first: near the motor the speed is high and the pull is low.

use gear_analysis::strength::{Operation, Safety, analyze_pair, torque};
use gear_core::build::{PLANETS, is_belt, pair, pair_kinds};
use gear_core::kind::{RING_CLEARANCE, planets_fit, sizes, speed_ratio, teeth_limits};
use gear_core::{DesignSpec, Direction, Drive, Gear};

use super::{Pair, Train, trains};

/// Teeth on a rack; the user can change its length afterwards.
const RACK_TEETH: u32 = 30;
/// Tooth number pairs tried for each number of stages before the last one.
const SAMPLES: usize = 24;

/// The last stage of a branch, already strong enough.
#[derive(Clone, Debug)]
pub(super) struct Stage {
    pub driver: Gear,
    pub driven: Gear,
}

impl Stage {
    pub fn ratio(&self) -> f64 {
        speed_ratio(&self.driver, &self.driven).map_or(0.0, f64::abs)
    }

    pub fn size(&self) -> f64 {
        self.driver.outer_radius() + self.driven.outer_radius()
    }

    /// Distance used when the output may be anywhere.
    pub fn comfortable_distance(&self) -> f64 {
        gear_core::kind::comfortable_distance(&self.driver, &self.driven)
    }
}

pub(super) fn is_special(drive: Drive) -> bool {
    !matches!(drive, Drive::Auto | Drive::Spur | Drive::Helical | Drive::Herringbone)
}

/// What the user can change when nothing fits.
pub(super) fn advice(drive: Drive) -> &'static str {
    match drive {
        Drive::Planetary => "Planet dişlide giriş ve çıkış aynı eksendedir. Çıkışın yerini serbest bırakın ya da hızı değiştirin.",
        Drive::Internal => "İç dişlide miller birbirine yakındır. Çıkışın yerini serbest bırakın ya da hızı değiştirin.",
        Drive::Worm => "Sonsuz vida hızı en az 5 kat düşürür. Daha düşük bir hız girin ya da başka bir tür seçin.",
        Drive::Rack => "Kremayer için hızı artırın, motor gücünü azaltın ya da yerini serbest bırakın.",
        Drive::Bevel => "Konik dişli için hızı değiştirin ya da çıkışı motordan uzaklaştırın.",
        _ => "Kayış veya zincir için hızı değiştirin ya da çıkışı motordan uzaklaştırın.",
    }
}

/// Pairs of tooth numbers (diameters for smooth and V-belts), and the speed they
/// give for each unit of input speed. Racks have a ratio that depends on size.
pub(super) fn combinations(drive: Drive, target: f64) -> Vec<(Pair, f64)> {
    let mut found = vec![];
    let ratio = |a: u32, b: u32| f64::from(a) / f64::from(b);
    match drive {
        Drive::Internal => {
            for a in 18..=40 {
                for b in a + RING_CLEARANCE + 2..=120 {
                    found.push(((a, b), ratio(a, b)));
                }
            }
        }
        Drive::Planetary => {
            for sun in 18..=60 {
                for ring in sun + 36..=162 {
                    if planets_fit(sun, ring, PLANETS) {
                        found.push(((sun, ring), ratio(sun, sun + ring)));
                    }
                }
            }
        }
        Drive::Bevel => {
            for a in 18..=60 {
                for b in 18..=100 {
                    if (1.0 / 5.0..=3.0).contains(&ratio(a, b)) {
                        found.push(((a, b), ratio(a, b)));
                    }
                }
            }
        }
        Drive::Worm => {
            for starts in [1, 2, 3, 4, 6] {
                for wheel in 30..=100 {
                    found.push(((starts, wheel), ratio(starts, wheel)));
                }
            }
        }
        Drive::Rack => found.extend((18..=40).map(|z| ((z, RACK_TEETH), 0.0))),
        Drive::FlatBelt | Drive::VBelt => {
            // Preferred diameters for the smaller pulley; the other one is turned
            // to the size that gives the wanted speed.
            for small in [63, 71, 80, 90, 100, 112, 125, 140, 160, 180, 200, 224, 250] {
                for large in small..=400 {
                    if large <= 6 * small {
                        let pair = if target <= 1.0 { (small, large) } else { (large, small) };
                        found.push((pair, ratio(pair.0, pair.1)));
                    }
                }
            }
        }
        _ => {
            let (least, most) = if drive == Drive::Chain { (17, 114) } else { (18, 120) };
            for a in least..=most {
                for b in least..=most {
                    if a.min(b) <= 40 && (1.0 / 6.5..=4.0).contains(&ratio(a, b)) {
                        found.push(((a, b), ratio(a, b)));
                    }
                }
            }
        }
    }
    found
}

/// The stage survives at the motor (`first`) or right before the output. It carries
/// the full input power.
pub(super) fn is_strong(s: &DesignSpec, output: usize, stage: &Stage, first: bool) -> bool {
    let out = &s.outputs[output];
    let rpm = if first { s.inputs[out.input].rpm } else { out.rpm / stage.ratio() };
    let operation =
        Operation { torque: torque(s.inputs[out.input].assumed_power_w(), rpm), rpm, material: s.material, load: s.load, reversed: [false; 2] };
    let distance = stage.comfortable_distance();
    analyze_pair(&stage.driver, &stage.driven, distance, &operation).is_some_and(|(_, safety)| safety.iter().all(Safety::is_enough))
}

/// Smallest standard size that survives when the driver turns at the speed the
/// output needs. The driver carries the full input power.
fn size_stage(s: &DesignSpec, output: usize, drive: Drive, reverse: bool, first: bool, teeth: Pair) -> Option<Stage> {
    let (kind_a, _) = pair_kinds(drive, reverse);
    for size in sizes(kind_a) {
        let is_belt = is_belt(drive);
        if !is_belt && s.module.is_some_and(|m| m != size.module) {
            continue;
        }
        let [driver, driven] = pair(drive, reverse, &size, [teeth.0, teeth.1]);
        if teeth.0.min(teeth.1) < teeth_limits(driver.kind).0.min(teeth_limits(driven.kind).0) {
            return None;
        }
        let stage = Stage { driver, driven };
        let strong = is_strong(s, output, &stage, first);
        if strong || (s.module.is_some() && !is_belt) {
            return Some(stage);
        }
    }
    None
}

/// All branches for one output, best first.
pub(super) fn branches(s: &DesignSpec, pairs: &[Pair], output: usize) -> Vec<Train> {
    let out = &s.outputs[output];
    let drive = out.drive;
    let target = out.rpm / s.inputs[out.input].rpm;
    let all = combinations(drive, target);
    let mut result: Vec<Train> = vec![];
    for before in 0..=4_usize {
        // Every spur gear stage reverses the direction.
        let reversed = before % 2 == 1;
        let wanted = match (drive, out.direction) {
            (Drive::Rack, _) | (_, Direction::Any) => None,
            (_, Direction::SameAsInput) => Some(false),
            (_, Direction::OppositeToInput) => Some(true),
        };
        let reverse = wanted.is_some_and(|w| w != reversed);
        if reverse && !matches!(drive, Drive::Bevel | Drive::Worm) {
            continue;
        }
        let mut chosen: Vec<(Pair, f64)> = all.clone();
        if drive != Drive::Rack {
            if before == 0 {
                chosen.retain(|(_, r)| (r / target - 1.0).abs() <= s.ratio_tolerance);
                // Differences below a thousandth matter less than size.
                chosen.sort_by_key(|((a, b), r)| (((r / target - 1.0).abs() * 1000.0) as u32, a + b));
            } else {
                // Share the work evenly between the stages.
                let ideal = target.powf(1.0 / (before + 1) as f64);
                let away = |r: f64| (r / ideal).ln().abs();
                chosen.sort_by(|a, b| away(a.1).total_cmp(&away(b.1)).then((a.0.0 + a.0.1).cmp(&(b.0.0 + b.0.1))));
            }
            chosen.truncate(SAMPLES);
        }
        for (teeth, _) in chosen {
            let Some(stage) = size_stage(s, output, drive, reverse, is_belt(drive), teeth) else {
                continue;
            };
            let ratio = stage.ratio();
            if before == 0 {
                let error = ratio / target - 1.0;
                if error.abs() <= s.ratio_tolerance {
                    result.push(Train { error, special: Some(stage), ..Default::default() });
                }
                continue;
            }
            for mut train in trains(s, pairs, before, target / ratio).into_iter().take(2) {
                train.special = Some(stage.clone());
                train.special_first = is_belt(drive);
                result.push(train);
            }
        }
        if !result.is_empty() {
            break;
        }
    }
    result.sort_by_cached_key(|t| {
        let size = t.special.as_ref().map_or(0.0, Stage::size);
        ((t.error.abs() * 1000.0) as u32, size.to_bits(), t.error.abs().to_bits())
    });
    result
}
