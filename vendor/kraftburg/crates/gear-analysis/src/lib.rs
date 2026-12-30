//! Torque, tooth forces and safety of a mechanism.
//!
//! Conservative sizing checks every branch separately. See power for simultaneous loads,
//! including stage losses and user-defined output shares.

use std::collections::BTreeMap;

use gear_core::{
    DesignSpec, EditError, EditMode, GearId, GearKind, Mechanism, Mesh, Motion, Problem, STANDARD_MODULES, ShaftId, adapt_all, check,
    edit::edit_element,
    kind::{sizes, teeth_limits},
    mesh_issue,
};

pub mod acoustics;
pub mod beam;
pub mod cam;
pub mod crossed;
pub mod dynamics;
pub mod fatigue;
pub mod generation;
pub mod indexer;
pub mod inverse;
pub mod mechanical;
pub mod metrology;
pub mod power;
pub mod rotors;
pub mod seals;
pub mod shafts;
pub mod shift_search;
pub mod strength;
pub mod variable;

pub use shafts::{ShaftLoad, settle};
pub use strength::{Forces, REQUIRED_BENDING, REQUIRED_CONTACT, Safety};
use strength::{Operation, analyze_pair, torque};

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Analysis {
    /// Largest torque each driven shaft may carry, in N·mm.
    pub torques: BTreeMap<ShaftId, f64>,
    /// Forces in every mesh that transmits motion.
    pub meshes: Vec<(Mesh, Forces)>,
    /// Safety of every loaded gear in its worst mesh.
    pub gears: BTreeMap<GearId, Safety>,
    /// Every shaft between an input and an output.
    pub shafts: BTreeMap<ShaftId, ShaftLoad>,
}

impl Analysis {
    pub fn new(mechanism: &Mechanism, spec: &DesignSpec, motion: &Motion) -> Self {
        Self::calculate(mechanism, spec, motion, None)
    }

    /// Simultaneous steady loads. Stage losses are charged after tooth contact.
    pub fn operating(mechanism: &Mechanism, spec: &DesignSpec, motion: &Motion) -> Result<Self, &'static str> {
        let flows = power::solve(mechanism, spec, motion)?;
        // Use the actual powered end for reversible transmission types.
        let mut oriented = std::borrow::Cow::Borrowed(mechanism);
        for (index, mesh) in mechanism.meshes.iter().enumerate() {
            let b = mechanism.gear(mesh.driven).ok_or("Eksik dişli")?;
            if motion.feed(b.shaft) == Some((mesh.driver, mesh.driven)) {
                continue;
            }
            let a = mechanism.gear(mesh.driver).ok_or("Eksik dişli")?;
            // Internal and bevel geometry is defined pinion first even when
            // the other gear supplies power. The shaft model uses a separate
            // transverse frame for a bevel wheel, valid for one isolated mesh.
            if motion.feed(a.shaft) == Some((b.id, a.id)) {
                match gear_core::relation(a.kind, b.kind) {
                    Some(gear_core::Relation::Internal | gear_core::Relation::Planetary) => continue,
                    Some(gear_core::Relation::Bevel) => {
                        if !gear_core::kind::bevel_fits(a, b)
                            || ![a, b].iter().all(|g| gear_core::kind::is_valid(g.kind, &g.geometry) && g.face_width.is_finite() && g.face_width > 0.)
                            || !gear_core::kind::cones(a, b).angles.iter().all(|&v| v.is_finite() && v > 0.)
                        {
                            return Err("Ters konik aktarım için diş ve koni ölçüleri geçersiz.");
                        }
                        if mechanism.gears.iter().any(|g| g.shaft == b.shaft && g.id != b.id)
                            || mechanism.meshes.iter().any(|m| m != mesh && (m.driver == b.id || m.driven == b.id))
                        {
                            return Err("Ters konik aktarımda çark milinde yalnız tek konik çift destekleniyor.");
                        }
                        continue;
                    }
                    _ => {}
                }
            }
            if motion.feed(a.shaft) != Some((mesh.driven, mesh.driver)) || gear_core::relation(b.kind, a.kind).is_none() {
                return Err("Bu türde ters güç akışının kuvvet hesabı desteklenmiyor.");
            }
            oriented.to_mut().meshes[index] = Mesh { driver: mesh.driven, driven: mesh.driver };
        }
        let result = Self::calculate(&oriented, spec, motion, Some(&flows));
        if result.meshes.len() != mechanism.meshes.len() || result.torques.keys().any(|id| !result.shafts.contains_key(id)) {
            return Err("Bazı kavrama veya mil yükleri hesaplanamadı.");
        }
        Ok(result)
    }

    fn calculate(mechanism: &Mechanism, spec: &DesignSpec, motion: &Motion, flows: Option<&power::Balance>) -> Self {
        let mut analysis = Self::default();
        for shaft in &mechanism.shafts {
            // A rack moves in a straight line and has no torque.
            let is_rack = mechanism.gears.iter().any(|g| g.shaft == shaft.id && g.kind == GearKind::Rack);
            if let (Some(speed), Some(source)) = (motion.speed(shaft.id), motion.source(shaft.id))
                && !is_rack
            {
                let power = flows.map_or_else(|| spec.inputs[source].assumed_power_w(), |f| f[&shaft.id].received_w);
                analysis.torques.insert(shaft.id, torque(power, speed));
            }
        }
        // An idler tooth is pushed on one flank and pushes with the other.
        // A carrier, ring or bevel wheel can drive even though geometry is pinion first.
        let power_path = |m: &Mesh| {
            if mechanism.gear(m.driven).is_some_and(|g| matches!(g.kind, GearKind::Ring | GearKind::BevelWheel { .. } | GearKind::PlanetSet { .. }))
                && mechanism.gear(m.driver).is_some_and(|a| motion.feed(a.shaft) == Some((m.driven, m.driver)))
            {
                Mesh { driver: m.driven, driven: m.driver }
            } else {
                *m
            }
        };
        let paths: Vec<_> = mechanism.meshes.iter().map(power_path).collect();
        let is_idler = |id: GearId| paths.iter().any(|m| m.driver == id) && paths.iter().any(|m| m.driven == id);
        for (&mesh, &path) in mechanism.meshes.iter().zip(&paths) {
            if mesh_issue(mechanism, mesh).is_some() || motion.conflicts.contains(&mesh) {
                continue;
            }
            let (Some(a), Some(b)) = (mechanism.gear(mesh.driver), mechanism.gear(mesh.driven)) else {
                continue;
            };
            let (Some(pa), Some(pb)) = (mechanism.gear_position(a.id), mechanism.gear_position(b.id)) else {
                continue;
            };
            let (Some(&torque), Some(speed)) = (analysis.torques.get(&a.shaft), motion.speed(a.shaft)) else {
                continue;
            };
            let torque = flows.map_or(torque, |f| {
                // Use the watts entering this branch before its losses. At
                // pinion speed this gives the ideal torque on the pinion,
                // and thus the common tangential force at either pitch circle.
                let receiver = if path.driven == a.id { a.shaft } else { b.shaft };
                let branch = &f[&receiver];
                strength::torque(branch.received_w + branch.loss_w, speed)
            });
            let operation = Operation { torque, rpm: speed, material: spec.material, load: spec.load, reversed: [is_idler(a.id), is_idler(b.id)] };
            let Some((mut forces, safety)) = analyze_pair(a, b, pa.distance(pb), &operation) else {
                continue;
            };
            // Radial and axial components in the result belong to the
            // reported driver; the scalar normal and pitch velocity are common.
            if flows.is_some() && path.driven == a.id && matches!(b.kind, GearKind::BevelWheel { .. }) {
                let transverse = forces.radial.hypot(forces.axial);
                let (sin, cos) = gear_core::kind::cones(a, b).angles[1].sin_cos();
                forces.radial = transverse * cos;
                forces.axial = transverse * sin;
            }
            analysis.meshes.push((if flows.is_some() { path } else { mesh }, forces));
            for (id, safety) in [(a.id, safety[0]), (b.id, safety[1])] {
                analysis
                    .gears
                    .entry(id)
                    .and_modify(|worst| {
                        if safety.margin() < worst.margin() {
                            *worst = safety;
                        }
                    })
                    .or_insert(safety);
            }
        }
        analysis.shafts = shafts::shaft_loads(mechanism, spec, motion, &analysis, flows.is_some());
        analysis
    }

    /// The gear closest to failure.
    pub fn weakest(&self) -> Option<(GearId, Safety)> {
        self.gears.iter().min_by(|a, b| a.1.margin().total_cmp(&b.1.margin())).map(|(id, safety)| (*id, *safety))
    }

    pub fn is_safe(&self) -> bool {
        self.gears.values().all(Safety::is_enough) && self.shafts.values().all(ShaftLoad::is_enough)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StrengthenError {
    /// The gears do not run yet, so there is nothing to strengthen.
    NotRunning,
    /// Even the largest standard module is too weak.
    TooWeak,
    /// A shaft diameter fixed by the user is too small.
    ThinShaft,
    /// Stronger gears would no longer give the wanted speed.
    SpeedLost,
    Edit(EditError),
}

/// Enlarges the teeth of weak gears, step by step, until every gear is safe.
/// On error nothing changes.
pub fn strengthen(mechanism: &mut Mechanism, spec: &DesignSpec) -> Result<(), StrengthenError> {
    let is_off = |m: &Mechanism| check(m, spec, &Motion::solve(m, spec)).iter().any(|p| matches!(p, Problem::OutputSpeed { .. }));
    let was_off = is_off(mechanism);
    let mut stronger = mechanism.clone();
    // Each step raises the module of at least one gear.
    for _ in 0..=stronger.gears.len() * STANDARD_MODULES.len().max(16) {
        let clear = settle(&mut stronger, spec, true);
        let motion = Motion::solve(&stronger, spec);
        let analysis = Analysis::new(&stronger, spec, &motion);
        if analysis.gears.len() < stronger.gears.len() {
            return Err(StrengthenError::NotRunning);
        }
        let weak_gear = analysis.weakest().filter(|(_, safety)| !safety.is_enough()).map(|(id, _)| id);
        // A thick shaft needs a bigger gear around it.
        let tight_gear = || {
            let (shaft, _) = analysis.shafts.iter().find(|(_, load)| !load.fits_gears)?;
            let on_shaft = stronger.gears.iter().filter(|g| g.shaft == *shaft);
            on_shaft
                .min_by(|a, b| {
                    let root = |g: &gear_core::Gear| g.body_radius();
                    root(a).total_cmp(&root(b))
                })
                .map(|g| g.id)
        };
        let Some(id) = weak_gear.or_else(tight_gear) else {
            if !analysis.is_safe() {
                return Err(StrengthenError::ThinShaft);
            }
            if !clear {
                return Err(StrengthenError::Edit(EditError::NoFit));
            }
            if !was_off && is_off(&stronger) {
                return Err(StrengthenError::SpeedLost);
            }
            *mechanism = stronger;
            return Ok(());
        };
        let Some(gear) = stronger.gear(id) else { break };
        // Kind, module and width of the current size, to be compared in order.
        let key = |kind, module: f64, width: f64| {
            let section = match kind {
                GearKind::VPulley(section) => section as usize,
                _ => 0,
            };
            let width = if gear.is_belt_or_chain() { width } else { 0.0 };
            let whole = |v: f64| (v * 1e6).round() as i64;
            (section, whole(module), whole(width))
        };
        let current = key(gear.kind, gear.geometry.module, gear.face_width);
        let next = sizes(gear.kind).into_iter().find(|s| key(s.kind, s.module, s.face_width) > current).ok_or(StrengthenError::TooWeak)?;
        let mut geometry = gear.geometry;
        geometry.module = next.module;
        // A thicker belt needs a pulley that does not bend it too sharply.
        geometry.teeth = geometry.teeth.max(teeth_limits(next.kind).0);
        let face_width = if gear.is_belt_or_chain() { next.face_width } else { gear.face_width.max(next.face_width) };
        let kind = next.kind;
        // Diameters are calculated again for the new teeth.
        for shaft in stronger.shafts.iter_mut().filter(|s| !s.diameter_fixed) {
            shaft.diameter = None;
        }
        edit_element(&mut stronger, spec, id, kind, geometry, face_width, EditMode::AdaptOthers).map_err(StrengthenError::Edit)?;
        // The enlarged gear kept its teeth, which may be what spoils a speed.
        if is_off(&stronger) {
            adapt_all(&mut stronger, spec).map_err(StrengthenError::Edit)?;
        }
    }
    Err(StrengthenError::TooWeak)
}
pub mod fit;
pub mod planetary;
pub mod rating;
pub mod spectrum;
pub mod transient;
