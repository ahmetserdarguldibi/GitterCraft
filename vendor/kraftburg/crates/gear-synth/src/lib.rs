//! Automatic gear train design from inputs and outputs.

use gear_analysis::strength::{Operation, Safety, analyze_pair, torque};
use gear_analysis::{Analysis, settle, strengthen};
use gear_core::{DesignSpec, Direction, Drive, Gear, GearGeometry, GearKind, Mechanism, Motion, Point, STANDARD_MODULES, ShaftRole};
use gear_geometry::{center_distance, shift_sum_for_center_distance};

mod between;
pub mod bridge;
mod layout;
pub mod pareto;
mod special;

pub use between::{Lines, TwoShafts, gearbox};

use gear_core::build::{HELICAL_DEG, HERRINGBONE_DEG};
use special::Stage;

const PRESSURE_ANGLE_DEG: f64 = 20.;

#[derive(Clone, Debug)]
pub struct Candidate {
    pub mechanism: Mechanism,
    /// Signed relative speed error for each output, in spec order.
    pub ratio_errors: Vec<f64>,
}

impl Candidate {
    /// Gears to be made. A planet set holds its ring and every planet.
    pub fn gear_count(&self) -> usize {
        gear_count(&self.mechanism)
    }
}

fn gear_count(mechanism: &Mechanism) -> usize {
    let parts = |gear: &Gear| match gear.kind {
        GearKind::PlanetSet { planets } => 1 + planets as usize,
        _ => 1,
    };
    mechanism.gears.iter().map(parts).sum()
}

#[derive(Clone, Debug, PartialEq, thiserror::Error)]
pub enum SynthError {
    #[error("En az bir giriş ve bir çıkış ekleyin.")]
    Empty,
    #[error("{0}")]
    InvalidSpec(String),
    #[error("{output} için uygun dişli sistemi bulunamadı: {reason}")]
    NoSolution { output: String, reason: String },
}

/// Returns up to `max_candidates` valid designs, best first. Fewer are returned
/// when the alternatives would hardly differ.
///
/// Teeth are sized so that `gear_analysis` finds every gear safe, unless the user
/// forces a module. The search is bounded, so it may miss feasible layouts.
pub fn synthesize(spec: &DesignSpec, max_candidates: usize) -> Result<Vec<Candidate>, SynthError> {
    let gears = design(spec, max_candidates);
    let automatic = spec.outputs.iter().all(|o| o.drive == Drive::Auto);
    let far = spec.outputs.iter().any(|o| o.position.is_some());
    let failed = matches!(gears, Err(SynthError::NoSolution { .. }));
    if !automatic || !(far || failed) || max_candidates == 0 {
        return gears;
    }
    // A belt spans a long distance with two pulleys instead of a row of gears.
    let mut belts = spec.clone();
    for output in &mut belts.outputs {
        output.drive = Drive::TimingBelt;
    }
    let Ok(mut found) = design(&belts, 1) else {
        return gears;
    };
    let bulk = |c: &Candidate| c.mechanism.gears.iter().map(Gear::outer_radius).sum::<f64>();
    let gears = gears.unwrap_or_default();
    let belt_is_better =
        gears.first().is_none_or(|best| best.mechanism.gears.len() > 2 * spec.outputs.len() + 1 || bulk(best) > 2.0 * bulk(&found[0]));
    if belt_is_better {
        found.extend(gears);
    } else {
        found.splice(0..0, gears);
    }
    found.truncate(max_candidates);
    Ok(found)
}

fn design(spec: &DesignSpec, max_candidates: usize) -> Result<Vec<Candidate>, SynthError> {
    validate(spec)?;
    if max_candidates == 0 {
        return Ok(vec![]);
    }
    let automatic = search(spec);
    let mut designs = Vec::new();
    // Bigger teeth often bridge a fixed distance with far fewer gears.
    let spans_fixed_distance = spec.outputs.iter().any(|o| o.position.is_some());
    if spec.module.is_none() && spans_fixed_distance {
        for m in STANDARD_MODULES {
            let forced = DesignSpec { module: Some(m), ..spec.clone() };
            designs.extend(search(&forced).unwrap_or_default());
        }
    }
    match automatic {
        Ok(found) => designs.extend(found),
        Err(error) if designs.is_empty() => return Err(error),
        Err(_) => {}
    }
    // Shafts get their real diameters now. Together with the profile shift added
    // for pinned shafts this can still spoil a design, so the finished mechanism
    // has the last word. A module forced by the user is accepted as it is.
    let mut weak = Vec::new();
    designs.retain_mut(|d| {
        let clear = settle(&mut d.mechanism, spec, true);
        if spec.module.is_some() {
            return true;
        }
        let motion = Motion::solve(&d.mechanism, spec);
        let safe = Analysis::new(&d.mechanism, spec, &motion).is_safe();
        if clear && !safe {
            weak.push(d.clone());
        }
        clear && safe
    });
    // A design with fewer gears is worth stronger teeth before one with more is taken.
    let fewest = designs.iter().map(|d| gear_count(&d.mechanism)).min();
    if let Some(fewest) = fewest {
        weak.retain(|d| gear_count(&d.mechanism) < fewest);
        weak.sort_by_key(Design::rank);
        let stronger = weak.iter().find_map(|d| {
            let mut d = d.clone();
            strengthen(&mut d.mechanism, spec).ok()?;
            Some(d)
        });
        designs.extend(stronger);
    }
    if designs.is_empty() {
        // Usually a gear is strong enough but too small for its shaft.
        let too_weak = !weak.is_empty();
        designs.extend(weak.into_iter().filter_map(|mut d| {
            strengthen(&mut d.mechanism, spec).ok()?;
            Some(d)
        }));
        if designs.is_empty() {
            return Err(SynthError::NoSolution {
                output: spec.outputs[0].name.clone(),
                reason: if too_weak { TOO_HEAVY } else { UNREACHABLE }.into(),
            });
        }
    }
    designs.sort_by_key(Design::rank);

    let mut chosen: Vec<Design> = vec![];
    for design in designs {
        let differs = |other: &Design| {
            let size = design.size() / other.size();
            design.mechanism.gears.len() != other.mechanism.gears.len() || !(0.8..=1.25).contains(&size)
        };
        if chosen.iter().all(differs) {
            chosen.push(design);
            if chosen.len() == max_candidates {
                break;
            }
        }
    }
    Ok(chosen.into_iter().map(|d| Candidate { mechanism: d.mechanism, ratio_errors: d.paths.iter().map(|t| t.error).collect() }).collect())
}

const UNREACHABLE: &str = "Hedef hızı veya sabit konumları değiştirin ya da izin verilen hız farkını artırın.";

const TOO_HEAVY: &str = "Dişliler bu gücü taşıyamıyor. Daha güçlü bir malzeme seçin ya da motor gücünü azaltın.";

/// Beam width: partial designs kept after each output.
const BEAM: usize = 6;

/// Deterministic beam search over up to four compound stages and 16 gears per output.
fn search(spec: &DesignSpec) -> Result<Vec<Design>, SynthError> {
    let width = BEAM;
    let pairs = pairs(spec);
    let mut beam = vec![Design::default()];
    for out in &spec.outputs {
        let target = out.rpm / spec.inputs[out.input].rpm;
        let mut next = vec![];
        if special::is_special(out.drive) {
            let plans = special::branches(spec, &pairs, beam[0].paths.len());
            for prev in &beam {
                next.extend(plans.iter().filter_map(|plan| prev.extend_special(spec, plan)).take(width));
            }
            next.sort_by_key(Design::rank);
            next.truncate(width);
            if next.is_empty() {
                return Err(SynthError::NoSolution { output: out.name.clone(), reason: special::advice(out.drive).into() });
            }
            beam = next;
            continue;
        }
        let (kind, helix) = match out.drive {
            Drive::Helical => (GearKind::Cylindrical, HELICAL_DEG.to_radians()),
            Drive::Herringbone => (GearKind::Herringbone, HERRINGBONE_DEG.to_radians()),
            _ => (GearKind::Cylindrical, 0.0),
        };
        let mut cache: [Option<Vec<Train>>; 4] = Default::default();
        // A compound stage costs two gears. Each extra idler costs one.
        for count in 2..=16 {
            for stages in (1..=4.min(count / 2)).rev() {
                let extra = count - 2 * stages;
                let even = (stages + extra) % 2 == 0;
                if matches!((out.direction, even), (Direction::SameAsInput, false) | (Direction::OppositeToInput, true)) {
                    continue;
                }
                if extra > 1 && out.position.is_none() {
                    continue;
                }
                let plans = cache[stages - 1].get_or_insert_with(|| {
                    let mut found = trains(spec, &pairs, stages, target);
                    for train in &mut found {
                        (train.kind, train.helix) = (kind, helix);
                    }
                    found
                });
                for prev in &beam {
                    next.extend(plans.iter().filter_map(|plan| prev.extend(spec, plan, extra)).take(width));
                }
            }
            next.sort_by_key(Design::rank);
            next.truncate(width);
            if next.len() == width && next.last().is_some_and(|d| d.mechanism.gears.len() <= beam[0].mechanism.gears.len() + count) {
                break;
            }
        }
        if next.is_empty() {
            let mut plans = cache.iter().flatten().flatten().peekable();
            let index = beam[0].paths.len();
            let too_heavy = plans.peek().is_some() && plans.all(|t| module(spec, index, t).is_none());
            return Err(SynthError::NoSolution { output: out.name.clone(), reason: if too_heavy { TOO_HEAVY.into() } else { UNREACHABLE.into() } });
        }
        beam = next;
    }
    Ok(beam)
}

#[derive(Clone, Default)]
struct Design {
    paths: Vec<Train>,
    module: f64,
    mechanism: Mechanism,
}

impl Design {
    fn extend(&self, s: &DesignSpec, plan: &Train, extra: usize) -> Option<Self> {
        let i = self.paths.len();
        let out = &s.outputs[i];
        let mut train = plan.clone();
        train.idlers = extra;
        let (a, b) = *plan.pairs.last()?;
        // Both neighbours of an idler must respect the ratio bound.
        let min = s.min_teeth.max(18).max((f64::from(a.max(b)) / s.max_stage_ratio).ceil() as u32);
        let max = s.max_teeth.min((f64::from(a.min(b)) * s.max_stage_ratio).floor() as u32);
        if extra > 0 && min > max {
            return None;
        }
        train.size = min;
        let fixed = s.inputs[out.input].position.zip(out.position);
        let mut sizes = vec![min];
        if extra > 0
            && let Some((start, end)) = fixed
        {
            let span = plan.pairs.iter().map(|&(u, v)| (f64::from(u) + f64::from(v)) / 2.).sum::<f64>();
            if let Some(m) = module(s, i, &train) {
                let d = start.distance(end) * train.helix.cos() / self.module.max(m);
                let needed = ((d - span) / extra as f64).ceil() as u32;
                if needed > max {
                    return None;
                }
                sizes.push(needed.max(min));
            }
            sizes.extend([min + (max - min) / 2, max]);
            sizes.sort_unstable();
            sizes.dedup();
        }
        if extra > 0 && fixed.is_none() && out.position.is_some() {
            sizes.push(max);
        }
        for idler in sizes {
            train.size = idler;
            let Some(m) = module(s, i, &train) else {
                continue;
            };
            let module = self.module.max(m);
            let mut paths = self.paths.clone();
            paths.push(train.clone());
            if let Some(mechanism) = layout::build(s, &paths, module) {
                return Some(Self { paths, module, mechanism });
            }
        }
        None
    }

    /// Adds a branch whose stages are already complete.
    fn extend_special(&self, s: &DesignSpec, plan: &Train) -> Option<Self> {
        let module = self.module.max(module(s, self.paths.len(), plan)?);
        let mut paths = self.paths.clone();
        paths.push(plan.clone());
        layout::build(s, &paths, module).map(|mechanism| Self { paths, module, mechanism })
    }

    fn rank(&self) -> (usize, u64, u64) {
        let error = self.paths.iter().map(|p| p.error.abs()).sum::<f64>();
        (gear_count(&self.mechanism), error.to_bits(), self.size().to_bits())
    }

    fn size(&self) -> f64 {
        self.mechanism.gears.iter().map(Gear::outer_radius).sum()
    }
}

fn validate(s: &DesignSpec) -> Result<(), SynthError> {
    if s.inputs.is_empty() || s.outputs.is_empty() {
        return Err(SynthError::Empty);
    }
    let positive = |v: f64| v.is_finite() && v > 0.;
    let invalid = |msg: &str| Err(SynthError::InvalidSpec(msg.into()));
    if s.inputs.iter().any(|i| !positive(i.rpm) || i.power_w.is_some_and(|p| !positive(p))) || s.outputs.iter().any(|o| !positive(o.rpm)) {
        return invalid("Hız ve güç için sıfırdan büyük bir sayı girin.");
    }
    if s.outputs.iter().any(|o| o.input >= s.inputs.len()) {
        return invalid("Her çıkış için listeden bir giriş seçin.");
    }
    if s.min_teeth == 0 || s.min_teeth > s.max_teeth {
        return invalid("En az diş sayısını 1 ile en çok diş sayısı arasında seçin.");
    }
    if !s.ratio_tolerance.is_finite()
        || s.ratio_tolerance < 0.
        || !s.max_stage_ratio.is_finite()
        || s.max_stage_ratio < 1.
        || s.module.is_some_and(|m| !positive(m))
    {
        return invalid("Hız farkını sıfır veya daha büyük, kademe oranını en az 1 ve diş boyutunu sıfırdan büyük seçin.");
    }
    if !s.material.data().is_valid() {
        return invalid("Malzeme değerlerini sıfırdan büyük girin; Poisson oranı 0,5'ten küçük olmalı.");
    }
    let mut pins = vec![];
    for p in s.inputs.iter().filter_map(|i| i.position).chain(s.outputs.iter().filter_map(|o| o.position)) {
        if !p.x.is_finite() || !p.y.is_finite() || pins.contains(&p) {
            return invalid("Her sabit mil için farklı ve geçerli bir konum girin.");
        }
        pins.push(p);
    }
    Ok(())
}

type Pair = (u32, u32);
#[derive(Clone, Default)]
struct Train {
    /// Spur, helical or herringbone stages.
    pairs: Vec<Pair>,
    kind: GearKind,
    helix: f64,
    /// One stage of another kind, after the ordinary ones or before them.
    special: Option<Stage>,
    special_first: bool,
    error: f64,
    idlers: usize,
    size: u32,
}

/// A gear of the ordinary stages. `left` mirrors the helix, as every second gear
/// of a train needs.
fn tooth_gear(train: &Train, teeth: u32, module: f64, left: bool) -> Gear {
    let geometry = GearGeometry {
        teeth,
        module,
        pressure_angle: PRESSURE_ANGLE_DEG.to_radians(),
        profile_shift: 0.0,
        helix: if left { -train.helix } else { train.helix },
    };
    Gear::loose(train.kind, geometry, 10. * module)
}

fn ratio((a, b): Pair) -> f64 {
    f64::from(a) / f64::from(b)
}

fn pairs(s: &DesignSpec) -> Vec<Pair> {
    let mut pairs = vec![];
    let lo = s.min_teeth.max(18);
    // Bound the grid even for very large user-supplied ranges.
    let stride = ((s.max_teeth.saturating_sub(lo)) / 256 + 1) as usize;
    let mut teeth: Vec<_> = (lo..=s.max_teeth).step_by(stride).collect();
    if lo <= s.max_teeth && teeth.last() != Some(&s.max_teeth) {
        teeth.push(s.max_teeth);
    }
    for &a in &teeth {
        for &b in &teeth {
            if ratio((a.max(b), a.min(b))) <= s.max_stage_ratio {
                pairs.push((a, b));
            }
        }
    }
    pairs.sort_by(|&a, &b| ratio(a).total_cmp(&ratio(b)));
    pairs
}

// Search near balanced stage ratios, then solve for the final pair by binary search.
fn trains(s: &DesignSpec, pairs: &[Pair], n: usize, target: f64) -> Vec<Train> {
    let Some(&last) = pairs.last() else {
        return vec![];
    };
    let limit = ratio(last).powi(n as i32);
    if target * (1. + s.ratio_tolerance) < 1. / limit - 1e-14 || target * (1. - s.ratio_tolerance) > limit + 1e-14 {
        return vec![];
    }
    let mut partial = vec![(1., Vec::new())];
    for remaining in (2..=n).rev() {
        let mut next = vec![];
        for (speed, path) in partial {
            let ideal = (target / speed).powf(1. / remaining as f64);
            let mid = pairs.partition_point(|&p| ratio(p) < ideal);
            let span = match n {
                2 => pairs.len().min(8192),
                3 => 32,
                _ => 8,
            };
            for &p in &pairs[mid.saturating_sub(span)..(mid + span).min(pairs.len())] {
                let mut branch = path.clone();
                branch.push(p);
                next.push((speed * ratio(p), branch));
            }
        }
        partial = next;
    }
    let mut result = vec![];
    for (speed, path) in partial {
        let mid = pairs.partition_point(|&p| ratio(p) * speed < target);
        let range = if n == 1 { 0..pairs.len() } else { mid.saturating_sub(2)..(mid + 2).min(pairs.len()) };
        for &p in &pairs[range] {
            let mut error = speed * ratio(p) / target - 1.;
            if error.abs() < 1e-14 {
                error = 0.;
            }
            if error.abs() <= s.ratio_tolerance {
                let mut train = path.clone();
                train.push(p);
                result.push(Train { pairs: train, error, ..Default::default() });
            }
        }
    }
    result.sort_by_cached_key(|t| (t.error.abs().to_bits(), t.pairs.iter().map(|&(a, b)| u64::from(a) + u64::from(b)).sum::<u64>()));
    if n > 1 {
        result.truncate(256);
    }
    result
}

/// Smallest standard module that keeps every gear of the branch safe. Each
/// branch is sized for the full input power, as in `gear_analysis`.
fn module(s: &DesignSpec, i: usize, t: &Train) -> Option<f64> {
    if s.module.is_some() {
        return s.module;
    }
    STANDARD_MODULES.into_iter().find(|&m| is_strong(s, i, t, m))
}

fn is_strong(s: &DesignSpec, i: usize, t: &Train, module: f64) -> bool {
    let input = &s.inputs[s.outputs[i].input];
    let mut rpm = input.rpm;
    if t.special_first
        && let Some(stage) = &t.special
    {
        rpm *= stage.ratio();
    }
    let mut runs_safely = |a: u32, b: u32, a_idles: bool, b_idles: bool| {
        let (a, b) = (tooth_gear(t, a, module, false), tooth_gear(t, b, module, true));
        let operation =
            Operation { torque: torque(input.assumed_power_w(), rpm), rpm, material: s.material, load: s.load, reversed: [a_idles, b_idles] };
        let result = analyze_pair(&a, &b, a.pitch_radius() + b.pitch_radius(), &operation);
        rpm *= f64::from(a.geometry.teeth) / f64::from(b.geometry.teeth);
        result.is_some_and(|(_, safety)| safety.iter().all(Safety::is_enough))
    };
    t.pairs.iter().enumerate().all(|(k, &(a, b))| {
        if t.idlers == 0 || k + 1 < t.pairs.len() {
            return runs_safely(a, b, false, false);
        }
        // Idlers sit between the gears of the last stage.
        runs_safely(a, t.size, false, true) && (1..t.idlers).all(|_| runs_safely(t.size, t.size, true, true)) && runs_safely(t.size, b, true, false)
    })
}

#[cfg(test)]
mod tests;
