//! Bounded design-of-experiments search for parallel-axis tooth trains.
//! The envelope covers tip cylinders only, never a whole gearbox.
use crate::{SynthError, synthesize};
use gear_analysis::Analysis;
use gear_core::{DesignSpec, GearKind, Mechanism, Motion, STANDARD_MODULES, check};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Limits {
    /// Zero disables a limit.
    pub max_mm: [f64; 3],
    pub density_kg_m3: f64,
    pub cost_per_kg: f64,
    pub max_kg: f64,
    /// Fractions, not percentages. Zero disables the estimate.
    pub stage_efficiency: f64,
    pub min_efficiency: f64,
    /// Minimize distinct normal module / normal pressure angle combinations.
    pub minimize_tool_families: bool,
    /// Inclusive nominal 1× exclusion band. [0, 0] disables screening.
    pub exclude_mesh_hz: [f64; 2],
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Estimate {
    pub tool_families: Option<usize>,
    pub life_hours: Option<f64>,
    pub blank_kg: Option<f64>,
    pub stock_cost: Option<f64>,
    pub efficiency: Option<f64>,
}

fn tool_families(m: &Mechanism) -> usize {
    m.gears.iter().map(|g| (g.geometry.module.to_bits(), g.geometry.pressure_angle.to_bits())).collect::<std::collections::BTreeSet<_>>().len()
}

fn mesh_excluded(m: &Mechanism, motion: &Motion, [low, high]: [f64; 2]) -> Option<bool> {
    if high == 0. {
        return Some(false);
    }
    if m.meshes.is_empty() {
        return None;
    }
    for &pair in &m.meshes {
        let hz = gear_analysis::dynamics::mesh_hz(m, motion, pair)?;
        if (low..=high).contains(&hz) {
            return Some(true);
        }
    }
    Some(false)
}

/// Approximate stock before cutting the teeth. Use the inner tip circle
/// for rings, whose blank has a central opening instead of a shaft bore.
fn blank_mm3(m: &Mechanism) -> f64 {
    m.gears
        .iter()
        .map(|g| {
            let hole = if matches!(g.kind, GearKind::Ring) { gear_geometry::drives::ring_tip_radius(&g.geometry) } else { m.body(g).bore };
            std::f64::consts::PI * (g.outer_radius().powi(2) - hole.powi(2)) * g.face_width
        })
        .sum()
}

fn estimate(m: &mut Mechanism, spec: &DesignSpec, motion: &Motion, limits: Limits) -> Option<Estimate> {
    let blank_kg = (limits.density_kg_m3 > 0.).then(|| blank_mm3(m) * 1e-9 * limits.density_kg_m3);
    let stock_cost = blank_kg.filter(|_| limits.cost_per_kg > 0.).map(|v| v * limits.cost_per_kg);
    let efficiency = if limits.stage_efficiency > 0. {
        for s in &mut m.shafts {
            if motion.feed(s.id).is_some() {
                s.stage_efficiency = limits.stage_efficiency;
            }
        }
        let flows = gear_analysis::power::solve(m, spec, motion).ok()?;
        let delivered: f64 = flows.values().map(|flow| flow.delivered_w).sum();
        let losses: f64 = flows.values().map(|flow| flow.loss_w).sum();
        Some(delivered / (delivered + losses))
    } else {
        None
    };
    if [blank_kg, stock_cost, efficiency].into_iter().flatten().any(|v| !v.is_finite() || v <= 0.) {
        return None;
    }
    Some(Estimate { tool_families: limits.minimize_tool_families.then(|| tool_families(m)), life_hours: None, blank_kg, stock_cost, efficiency })
}

#[derive(Clone, Debug)]
pub struct Alternative {
    pub estimate: Estimate,
    pub mechanism: Mechanism,
    pub size_mm: [f64; 3],
    pub max_error: f64,
    pub margin: f64,
}

impl Alternative {
    pub fn volume_mm3(&self) -> f64 {
        self.size_mm.iter().product()
    }

    fn dominates(&self, other: &Self) -> bool {
        let a = self.mechanism.gears.len();
        let b = other.mechanism.gears.len();
        let cost = self.estimate.stock_cost;
        let other_cost = other.estimate.stock_cost;
        let mass = self.estimate.blank_kg.unwrap_or_default();
        let other_mass = other.estimate.blank_kg.unwrap_or_default();
        let eta = self.estimate.efficiency.unwrap_or_default();
        let other_eta = other.estimate.efficiency.unwrap_or_default();
        a <= b
            && self.estimate.tool_families <= other.estimate.tool_families
            && self.estimate.life_hours >= other.estimate.life_hours
            && cost <= other_cost
            && mass <= other_mass
            && eta >= other_eta
            && self.max_error <= other.max_error
            && self.volume_mm3() <= other.volume_mm3()
            && self.margin >= other.margin
            && (a < b
                || self.estimate.tool_families < other.estimate.tool_families
                || self.estimate.life_hours > other.estimate.life_hours
                || cost < other_cost
                || mass < other_mass
                || eta > other_eta
                || self.max_error < other.max_error
                || self.volume_mm3() < other.volume_mm3()
                || self.margin > other.margin)
    }
}

#[derive(Default, Debug)]
pub struct Report {
    pub excluded_frequency: usize,
    pub missing_frequency: usize,
    pub short_life: usize,
    pub life_errors: std::collections::BTreeMap<&'static str, usize>,
    pub front: Vec<Alternative>,
    pub screened: usize,
    pub oversize: [usize; 3],
    pub unsupported: usize,
    pub rejected: usize,
    pub overweight: usize,
    pub inefficient: usize,
}

fn envelope(m: &Mechanism) -> Option<[f64; 3]> {
    let z = m.layer_positions();
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for g in &m.gears {
        if !matches!(g.kind, GearKind::Cylindrical | GearKind::Herringbone | GearKind::Ring) {
            return None;
        }
        let p = m.gear_position(g.id)?;
        let center = [p.x, p.y, *z.get(&g.layer)?];
        let half = [g.outer_radius(), g.outer_radius(), g.face_width / 2.0];
        for i in 0..3 {
            lo[i] = lo[i].min(center[i] - half[i]);
            hi[i] = hi[i].max(center[i] + half[i]);
        }
    }
    let size: [f64; 3] = std::array::from_fn(|i| hi[i] - lo[i]);
    size.iter().all(|v| v.is_finite() && *v > 0.).then_some(size)
}

impl Report {
    fn consider(&mut self, a: Alternative, limits: Limits) {
        let mut fits = true;
        if limits.max_kg > 0. && a.estimate.blank_kg.is_none_or(|v| v > limits.max_kg) {
            self.overweight += 1;
            fits = false;
        }
        if limits.min_efficiency > 0. && a.estimate.efficiency.is_none_or(|v| v + 1e-12 < limits.min_efficiency) {
            self.inefficient += 1;
            fits = false;
        }
        for (i, &limit) in limits.max_mm.iter().enumerate() {
            if limit > 0. && a.size_mm[i] > limit {
                self.oversize[i] += 1;
                fits = false;
            }
        }
        if !fits || self.front.iter().any(|b| b.dominates(&a) || b.mechanism == a.mechanism) {
            return;
        }
        self.front.retain(|b| !a.dominates(b));
        self.front.push(a);
    }
}

/// Respect a fixed module. Otherwise try automatic sizing and the standard series.
/// All candidates are rechecked against the original speed and strength constraints.
pub fn search(spec: &DesignSpec, limits: Limits) -> Result<Report, SynthError> {
    search_with_life(spec, limits, None)
}

#[derive(Clone, Debug, PartialEq)]
pub struct LifeInput {
    pub grade: gear_core::Grade,
    pub duty: Vec<gear_core::DutyStep>,
    pub min_hours: f64,
}

fn weakest_life(m: &Mechanism, spec: &DesignSpec) -> Result<f64, &'static str> {
    let results = m.duty.iter().map(|s| gear_analysis::power::evaluate_step(m, spec, s)).collect::<Result<Vec<_>, _>>()?;
    m.gears.iter().try_fold(f64::INFINITY, |hours, g| {
        let damage = gear_analysis::fatigue::estimate(m, g, &results)?;
        Ok(hours.min(damage.hours))
    })
}

pub fn search_with_life(spec: &DesignSpec, limits: Limits, life: Option<&LifeInput>) -> Result<Report, SynthError> {
    crate::validate(spec)?;
    let [low, high] = limits.exclude_mesh_hz;
    if !low.is_finite() || !high.is_finite() || low < 0. || high < low {
        return Err(SynthError::InvalidSpec("Kavrama frekansı sınırları negatif olamaz. Üst sınır alt sınırdan küçük olamaz.".into()));
    }
    if let Some(l) = life {
        if !l.min_hours.is_finite() || l.min_hours <= 0. || l.duty.is_empty() || l.duty.iter().any(|s| !s.valid()) {
            return Err(SynthError::InvalidSpec("Pozitif hedef ömür ve geçerli yük adımları gerekli.".into()));
        }
        if l.grade.source.trim().is_empty() || !l.grade.data.is_valid() || !l.grade.fatigue.as_ref().is_some_and(|f| f.valid()) {
            return Err(SynthError::InvalidSpec("Kaynağı belirtilmiş geçerli malzeme ve S-N eğrileri gerekli.".into()));
        }
    }
    if [limits.density_kg_m3, limits.cost_per_kg, limits.max_kg, limits.stage_efficiency, limits.min_efficiency]
        .into_iter()
        .any(|v| !v.is_finite() || v < 0.)
        || limits.stage_efficiency > 1.
        || limits.min_efficiency > 1.
    {
        return Err(SynthError::InvalidSpec("Kütle ve fiyat negatif olamaz. Verimler %0–100 arasında olmalı.".into()));
    }
    if limits.density_kg_m3 == 0. && (limits.cost_per_kg > 0. || limits.max_kg > 0.) {
        return Err(SynthError::InvalidSpec("Kütle sınırı ve maliyet için malzeme yoğunluğu girin.".into()));
    }
    if limits.stage_efficiency == 0. && limits.min_efficiency > 0. {
        return Err(SynthError::InvalidSpec("Toplam verim sınırı için kademe verimi girin.".into()));
    }
    if limits.max_mm.iter().any(|v| !v.is_finite() || *v < 0.) {
        return Err(SynthError::InvalidSpec("Boyut sınırları negatif olamaz.".into()));
    }
    let mut report = Report::default();
    let mut failure = None;
    let modules = std::iter::once(spec.module).chain(STANDARD_MODULES.into_iter().filter(|_| spec.module.is_none()).map(Some));
    for module in modules {
        let trial = DesignSpec { module, ..spec.clone() };
        let candidates = match synthesize(&trial, 6) {
            Ok(c) => c,
            Err(e) => {
                failure.get_or_insert(e);
                continue;
            }
        };
        for c in candidates {
            report.screened += 1;
            let mut m = c.mechanism;
            let Some(size_mm) = envelope(&m) else {
                report.unsupported += 1;
                continue;
            };
            if let Some(l) = life {
                m.duty.clone_from(&l.duty);
                for gear in &mut m.gears {
                    gear.grade = Some(Box::new(l.grade.clone()));
                }
            }
            let motion = Motion::solve(&m, spec);
            let analysis = Analysis::new(&m, spec, &motion);
            let max_error = c.ratio_errors.iter().map(|e| e.abs()).fold(0_f64, f64::max);
            let margin = analysis.weakest().map_or(0., |(_, s)| s.margin());
            if !check(&m, spec, &motion).is_empty()
                || !analysis.is_safe()
                || analysis.gears.len() != m.gears.len()
                || !margin.is_finite()
                || margin < 1.
                || c.ratio_errors.len() != spec.outputs.len()
                || c.ratio_errors.iter().any(|v| !v.is_finite())
                || max_error > spec.ratio_tolerance + 1e-10
            {
                report.rejected += 1;
                continue;
            }
            match mesh_excluded(&m, &motion, limits.exclude_mesh_hz) {
                Some(true) => {
                    report.excluded_frequency += 1;
                    continue;
                }
                None => {
                    report.missing_frequency += 1;
                    continue;
                }
                Some(false) => {}
            }
            let Some(mut estimate) = estimate(&mut m, spec, &motion, limits) else {
                report.rejected += 1;
                continue;
            };
            if let Some(l) = life {
                match weakest_life(&m, spec) {
                    Ok(h) if h >= l.min_hours => estimate.life_hours = Some(h),
                    Ok(_) => {
                        report.short_life += 1;
                        continue;
                    }
                    Err(reason) => {
                        *report.life_errors.entry(reason).or_default() += 1;
                        continue;
                    }
                }
            }
            report.consider(Alternative { estimate, mechanism: m, size_mm, max_error, margin }, limits);
        }
    }
    if report.screened == 0
        && let Some(e) = failure
    {
        return Err(e);
    }
    report.front.sort_by(|a, b| a.volume_mm3().total_cmp(&b.volume_mm3()));
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn pareto_preserves_tradeoffs() {
        let a = Alternative {
            mechanism: Mechanism::default(),
            size_mm: [1.; 3],
            max_error: 0.,
            margin: 1.,
            estimate: Estimate { tool_families: None, blank_kg: Some(1.), stock_cost: Some(2.), efficiency: Some(0.8), life_hours: None },
        };
        let mut b = a.clone();
        b.estimate.stock_cost = Some(3.);
        assert!(a.dominates(&b));
        b.estimate.efficiency = Some(0.9);
        assert!(!a.dominates(&b) && !b.dominates(&a));
        b.estimate.stock_cost = Some(2.);
        assert!(b.dominates(&a));
        b.estimate.blank_kg = Some(2.);
        assert!(!a.dominates(&b) && !b.dominates(&a));
    }

    #[test]
    fn pareto_tool_objective_and_mesh_exclusion() {
        let spec = DesignSpec { module: Some(2.), ..Default::default() };
        let ordinary = search(&spec, Limits::default()).unwrap();
        assert!(ordinary.front[0].estimate.tool_families.is_none());
        let limits = Limits { minimize_tool_families: true, ..Default::default() };
        let result = search(&spec, limits).unwrap();
        let a = &result.front[0];
        assert_eq!(a.estimate.tool_families, Some(1));
        let mut b = a.clone();
        b.mechanism.gears[0].geometry.pressure_angle += 0.01;
        b.estimate.tool_families = Some(tool_families(&b.mechanism));
        assert_eq!(b.estimate.tool_families, Some(2));
        assert!(a.dominates(&b));
        b.margin += 1.;
        assert!(!a.dominates(&b) && !b.dominates(a));
        let m = &a.mechanism;
        let motion = Motion::solve(m, &spec);
        let hz = gear_analysis::dynamics::mesh_hz(m, &motion, m.meshes[0]).unwrap();
        assert_eq!(mesh_excluded(m, &motion, [hz, hz]), Some(true));
        assert_eq!(mesh_excluded(m, &Motion::default(), [hz, hz]), None);
        let r = search(&spec, Limits { exclude_mesh_hz: [0., 1e9], ..limits }).unwrap();
        assert!(r.front.is_empty() && r.excluded_frequency > 0 && r.missing_frequency == 0);
        for band in [[1., 0.], [-1., 2.], [0., f64::NAN]] {
            assert!(search(&spec, Limits { exclude_mesh_hz: band, ..limits }).is_err());
        }
    }

    #[test]
    fn life_filter_requires_data_and_rejects_short_lives() {
        let spec = DesignSpec { module: Some(2.), ..Default::default() };
        let mut l = LifeInput {
            min_hours: 1e-12,
            grade: gear_core::Grade {
                name: "test".into(),
                source: "synthetic test".into(),
                conditions: String::new(),
                hardness: String::new(),
                treatment: String::new(),
                data: spec.material.data(),
                fatigue: Some(gear_core::FatigueData { cycles: vec![1e4, 1e10], bending_mpa: vec![1e6, 1e-6], contact_mpa: vec![1e6, 1e-6] }),
            },
            duty: vec![],
        };
        let run = |life: &LifeInput| search_with_life(&spec, Limits::default(), Some(life));
        assert!(run(&l).is_err());
        l.duty.push(gear_core::DutyStep { name: "test".into(), seconds: 3600., repeats: 1, speed_factor: 1., torque_factor: 1., reverse: false });
        let report = run(&l).unwrap();
        assert!(report.front[0].estimate.life_hours.unwrap() > 0.);
        l.min_hours = 1e20;
        let r = run(&l).unwrap();
        assert!(r.short_life > 0 && r.front.is_empty());
        l.grade.fatigue.as_mut().unwrap().contact_mpa = vec![1e9, 1e8];
        assert!(!run(&l).unwrap().life_errors.is_empty());
    }
    #[test]
    fn nondominated_only_and_dimension_filter_before_ranking() {
        let mut r = Report::default();
        let limits = Limits { max_mm: [60., 0., 30.], ..Default::default() };
        for (x, margin) in [(55., 1.5), (50., 1.5), (60., 2.), (61., 10.)] {
            let mut mechanism = Mechanism::default();
            mechanism.add_shaft(format!("{x}"), gear_core::ShaftRole::Input(0), gear_core::Point::default(), false);
            r.consider(Alternative { mechanism, estimate: Estimate::default(), size_mm: [x, 100., 30.], max_error: 0., margin }, limits);
        }
        assert_eq!(r.oversize, [1, 0, 0]);
        assert_eq!(r.front.iter().map(|a| a.size_mm[0]).collect::<Vec<_>>(), [50., 60.]);
    }

    #[test]
    fn fixed_module_respects_original_spec_and_size_limits() {
        let spec = DesignSpec { module: Some(2.), ..Default::default() };
        let r = search(&spec, Limits::default()).unwrap();
        assert!(!r.front.is_empty());
        for a in r.front {
            assert!(a.mechanism.gears.iter().all(|g| g.geometry.module == 2.));
            assert!(a.size_mm.iter().all(|&v| v > 0.));
        }
        let tight = search(&spec, Limits { max_mm: [1., 0., 0.], ..Default::default() }).unwrap();
        assert!(tight.front.is_empty());
        assert!(tight.oversize[0] > 0);
        assert!(search(&spec, Limits { max_mm: [0., f64::NAN, 0.], ..Default::default() }).is_err());
    }

    #[test]
    fn blank_estimate_and_stage_losses_screen_before_pareto() {
        let spec = DesignSpec { module: Some(2.), ..Default::default() };
        let limits = Limits { density_kg_m3: 7800., cost_per_kg: 3., stage_efficiency: 0.9, ..Default::default() };
        let r = search(&spec, limits).unwrap();
        let a = &r.front[0];
        let kg = a.estimate.blank_kg.unwrap();
        let expected = a
            .mechanism
            .gears
            .iter()
            .map(|g| {
                let diameter = 2. * g.outer_radius();
                let bore = 2. * a.mechanism.shaft_radius(g.shaft);
                std::f64::consts::FRAC_PI_4 * (diameter * diameter - bore * bore) * g.face_width * 7800. / 1e9
            })
            .sum::<f64>();
        assert!((kg - expected).abs() < 1e-10);
        assert_eq!(a.estimate.stock_cost, Some(kg * 3.));
        let expected_eta = 0.9_f64.powi(a.mechanism.meshes.len() as i32);
        assert!((a.estimate.efficiency.unwrap() - expected_eta).abs() < 1e-10);
        let tight = search(&spec, Limits { max_kg: 1e-9, min_efficiency: 0.99, ..limits }).unwrap();
        assert!(tight.front.is_empty() && tight.overweight > 0 && tight.inefficient > 0);
        assert!(search(&spec, Limits { density_kg_m3: 0., ..limits }).is_err());
        assert!(search(&spec, Limits { min_efficiency: 0.5, ..Default::default() }).is_err());
    }
}
