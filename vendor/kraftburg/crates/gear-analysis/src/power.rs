//! Steady state, independent of the full-power sizing envelope.
use crate::strength::torque;
use gear_core::{DesignSpec, GearKind, Mechanism, Motion, ShaftId, ShaftRole};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Default, Debug)]
pub struct Flow {
    pub received_w: f64,
    pub loss_w: f64,
    pub delivered_w: f64,
    pub torque_nmm: Option<f64>,
    pub rack_force_n: Option<f64>,
    pub is_load: bool,
}

pub type Balance = BTreeMap<ShaftId, Flow>;

#[derive(Debug, Default)]
pub struct MotorBalance {
    pub input_w: f64,
    pub output_w: f64,
    pub loss_w: f64,
}

impl MotorBalance {
    pub fn residual_w(&self) -> f64 {
        self.input_w - (self.output_w + self.loss_w)
    }
}

/// Sum only local takeoffs and stage losses. Power passing through shared
/// stages is never counted as delivered. Keys are DesignSpec input indices.
pub fn by_motor(spec: &DesignSpec, motion: &Motion, flows: &Balance) -> Option<BTreeMap<usize, MotorBalance>> {
    let mut result = BTreeMap::new();
    for (&id, flow) in flows {
        let source = motion.source(id)?;
        let motor = result.entry(source).or_insert_with(MotorBalance::default);
        motor.input_w = spec.inputs.get(source)?.assumed_power_w();
        motor.output_w += flow.delivered_w;
        motor.loss_w += flow.loss_w;
    }
    Some(result)
}

/// Sum each load's upstream demand, then scale all loads on a motor equally.
/// A shared stage carries the sum of its downstream demands.
pub fn solve(m: &Mechanism, spec: &DesignSpec, motion: &Motion) -> Result<Balance, &'static str> {
    let mut parents = BTreeMap::new();
    let mut upstream = BTreeSet::new();
    let mut flows = Balance::new();
    let mut inputs = BTreeSet::new();
    let invalid = "Güç akışı için motorları, bağlantıları ve hızları kontrol edin.";
    let bad_load = "Her motor için en az bir pozitif yük ve geçerli kademe verimi gerekli.";
    if !motion.conflicts.is_empty() || m.shafts.is_empty() {
        return Err(invalid);
    }
    for s in m.shafts.iter().filter(|s| s.standalone.is_none()) {
        if !motion.speed(s.id).is_some_and(|v| v.is_finite() && v != 0.0) || flows.insert(s.id, Flow::default()).is_some() {
            return Err(invalid);
        }
        if !(s.stage_efficiency > 0.0 && s.stage_efficiency <= 1.0 && s.output_weight.is_finite() && s.output_weight >= 0.0) {
            return Err(bad_load);
        }
        if let Some((from, _)) = motion.feed(s.id) {
            let gear = m.gear(from).ok_or(invalid)?;
            if matches!(gear.kind, GearKind::WormWheel | GearKind::Rack) {
                return Err("Çarktan sonsuz vidaya veya kremayerden pinyona güç aktarımı desteklenmiyor.");
            }
            parents.insert(s.id, gear.shaft);
            upstream.insert(gear.shaft);
        } else if let ShaftRole::Input(i) = s.role {
            if !inputs.insert(i) {
                return Err(invalid);
            }
        } else {
            return Err(invalid);
        }
    }
    if flows.is_empty() || parents.len() != m.meshes.len() {
        return Err("Kapalı çevrim, geçersiz kavrama veya birleşen güç yolları çözülemiyor.");
    }
    for s in m.shafts.iter().filter(|s| s.standalone.is_none()) {
        if matches!(s.role, ShaftRole::Input(_)) || (upstream.contains(&s.id) && !matches!(s.role, ShaftRole::Output(_))) {
            continue;
        }
        let mut demand = s.output_weight;
        let load = flows.get_mut(&s.id).ok_or(invalid)?;
        load.is_load = true;
        load.delivered_w = demand;
        let mut id = s.id;
        loop {
            let flow = flows.get_mut(&id).ok_or(invalid)?;
            flow.received_w += demand;
            let Some(&parent) = parents.get(&id) else {
                break;
            };
            let before = demand / m.shaft(id).ok_or(invalid)?.stage_efficiency;
            flow.loss_w += before - demand;
            demand = before;
            id = parent;
        }
    }
    let mut scales = BTreeMap::new();
    for s in m.shafts.iter().filter(|s| s.standalone.is_none()) {
        if let ShaftRole::Input(i) = s.role {
            let power = spec.inputs.get(i).ok_or(invalid)?.assumed_power_w();
            let scale = power / flows[&s.id].received_w;
            if !scale.is_finite() || scale <= 0.0 {
                return Err(bad_load);
            }
            scales.insert(i, scale);
        }
    }
    for (&id, f) in &mut flows {
        let scale = *scales.get(&motion.source(id).ok_or(invalid)?).ok_or(invalid)?;
        f.received_w *= scale;
        f.delivered_w *= scale;
        f.loss_w *= scale;
        let speed = motion.speed(id).ok_or(invalid)?;
        let effort = if m.gears.iter().any(|g| g.shaft == id && g.kind == GearKind::Rack) {
            *f.rack_force_n.insert(1000.0 * f.received_w / speed.abs())
        } else {
            *f.torque_nmm.insert(torque(f.received_w, speed))
        };
        if !effort.is_finite() || !f.loss_w.is_finite() {
            return Err(bad_load);
        }
    }
    for motor in by_motor(spec, motion, &flows).ok_or(invalid)?.values() {
        let residual = motor.residual_w();
        if !residual.is_finite() || residual.abs() > motor.input_w * 1e-9 {
            return Err("Motor gücü, çıkışlar ve kayıplarla dengelenemedi.");
        }
    }
    Ok(flows)
}

pub struct DutyResult {
    pub seconds: f64,
    pub loss_wh: f64,
    pub revolutions: BTreeMap<ShaftId, f64>,
    pub analysis: crate::Analysis,
}

/// All motors scale together. Reversal changes rotation, not power direction.
pub fn evaluate_step(m: &Mechanism, spec: &DesignSpec, step: &gear_core::DutyStep) -> Result<DutyResult, &'static str> {
    let invalid = "Yük adımının süre, tork ve hız değerlerini kontrol edin.";
    if !step.valid() {
        return Err(invalid);
    }
    let mut scaled = spec.clone();
    for input in &mut scaled.inputs {
        input.rpm *= step.speed_factor;
        input.clockwise ^= step.reverse;
        input.power_w = Some(input.assumed_power_w() * step.speed_factor * step.torque_factor);
    }
    let motion = Motion::solve(m, &scaled);
    let flows = solve(m, &scaled, &motion)?;
    let analysis = crate::Analysis::operating(m, &scaled, &motion)?;
    let seconds = step.seconds * f64::from(step.repeats);
    let loss_wh = flows.values().map(|f| f.loss_w).sum::<f64>() * seconds / 3600.;
    let mut revolutions = BTreeMap::new();
    for &id in analysis.torques.keys() {
        let rev = motion.speed(id).ok_or(invalid)?.abs() * seconds / 60.;
        if !rev.is_finite() {
            return Err(invalid);
        }
        revolutions.insert(id, rev);
    }
    if !seconds.is_finite() || !loss_wh.is_finite() {
        return Err(invalid);
    }
    Ok(DutyResult { seconds, loss_wh, revolutions, analysis })
}
