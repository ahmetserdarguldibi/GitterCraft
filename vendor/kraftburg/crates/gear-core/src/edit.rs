//! Manual gear changes in the two modes users can choose from.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use gear_geometry::{GearGeometry, shift_sum_for_center_distance};

use crate::{
    DesignSpec, GearId, GearKind, Mechanism, Mesh, Relation, ShaftId, ShaftRole,
    check::DISTANCE_TOLERANCE,
    kind::{RING_CLEARANCE, bevel_fits, is_valid, planets_fit, relation, teeth_limits},
    layout::{Layout, anchor_inputs, release},
};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum EditMode {
    /// Other gears and shafts are rearranged to keep the outputs right.
    #[default]
    AdaptOthers,
    /// Nothing else changes; mismatches are reported until the user fixes them.
    HoldOthers,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct EditReport {
    /// Other gears that were changed.
    pub gears: Vec<GearId>,
    pub shafts: Vec<ShaftId>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum EditError {
    #[error("dişli bulunamadı")]
    UnknownGear,
    #[error("dişli ölçüleri geçersiz")]
    InvalidGear,
    #[error("kilitli bir dişli bu değişikliğe uymuyor; kilidini açın ya da diğerlerini sabit tutun")]
    LockedConflict,
    #[error("diğer dişliler bu değişikliğe uydurulamadı; sabit milleri serbest bırakın ya da diğerlerini sabit tutun")]
    NoFit,
    #[error("{0}")]
    Body(#[from] crate::BodyIssue),
}

/// Fewest teeth a user may enter; fewer is not a usable involute gear.
pub const MIN_TEETH: u32 = 6;
pub const MAX_TEETH: u32 = 400;
/// Largest profile shift automatic adjustment uses on one gear.
pub(crate) const MAX_SHIFT: f64 = 0.5;

/// Replaces the geometry of one gear. On error nothing changes.
pub fn edit_gear(
    mechanism: &mut Mechanism,
    spec: &DesignSpec,
    id: GearId,
    geometry: GearGeometry,
    face_width: f64,
    mode: EditMode,
) -> Result<EditReport, EditError> {
    let kind = mechanism.gear(id).ok_or(EditError::UnknownGear)?.kind;
    edit_element(mechanism, spec, id, kind, geometry, face_width, mode)
}

/// Like [`edit_gear`], but may also change the belt section or handedness.
pub fn edit_element(
    mechanism: &mut Mechanism,
    spec: &DesignSpec,
    id: GearId,
    kind: GearKind,
    geometry: GearGeometry,
    face_width: f64,
    mode: EditMode,
) -> Result<EditReport, EditError> {
    if !is_valid(kind, &geometry) || !face_width.is_finite() || face_width <= 0.0 {
        return Err(EditError::InvalidGear);
    }
    let mut edited = mechanism.clone();
    let gear = edited.gear_mut(id).ok_or(EditError::UnknownGear)?;
    let changed = gear.geometry != geometry || gear.kind != kind || (gear.is_belt_or_chain() && gear.face_width != face_width);
    gear.kind = kind;
    gear.geometry = geometry;
    gear.face_width = face_width;
    if mode == EditMode::AdaptOthers && changed {
        adapt(&mut edited, spec, Some(id))?;
    }
    let report = difference(mechanism, &edited, Some(id));
    *mechanism = edited;
    Ok(report)
}

/// Repairs the whole mechanism after edits made with the others held.
/// Locked gears stay as they are.
pub fn adapt_all(mechanism: &mut Mechanism, spec: &DesignSpec) -> Result<EditReport, EditError> {
    let mut edited = mechanism.clone();
    adapt(&mut edited, spec, None)?;
    let report = difference(mechanism, &edited, None);
    *mechanism = edited;
    Ok(report)
}

fn difference(before: &Mechanism, after: &Mechanism, except: Option<GearId>) -> EditReport {
    EditReport {
        gears: before.gears.iter().zip(&after.gears).filter(|(a, b)| a != b && Some(a.id) != except).map(|(a, _)| a.id).collect(),
        shafts: before.shafts.iter().zip(&after.shafts).filter(|(a, b)| a.position.distance(b.position) > 1e-6).map(|(a, _)| a.id).collect(),
    }
}

fn adapt(mechanism: &mut Mechanism, spec: &DesignSpec, edited: Option<GearId>) -> Result<(), EditError> {
    let fixed: BTreeSet<GearId> = mechanism.gears.iter().filter(|g| g.locked).map(|g| g.id).chain(edited).collect();
    match_mates(mechanism, &fixed, edited)?;

    let anchors = anchor_inputs(mechanism);
    let best = Search::new(mechanism, spec, &fixed).run();
    let (error, mut best) = best.ok_or(EditError::NoFit)?;
    if error > DISTANCE_TOLERANCE / 2.0 {
        return Err(EditError::NoFit);
    }
    release(&mut best, &anchors);
    *mechanism = best;
    Ok(())
}

/// Gears in contact must share module, pressure angle and layer. Values spread
/// from the edited gear, then from locked gears, then from the first gear.
fn match_mates(mechanism: &mut Mechanism, fixed: &BTreeSet<GearId>, edited: Option<GearId>) -> Result<(), EditError> {
    let sources: Vec<GearId> = edited.into_iter().chain(fixed.iter().copied()).chain(mechanism.gears.iter().map(|g| g.id)).collect();
    let mut seen = BTreeSet::new();
    for source in sources {
        if !seen.insert(source) {
            continue;
        }
        spread(mechanism, fixed, &mut seen, source)?;
    }
    Ok(())
}

/// Fits the mates of `source`, their mates and so on to it.
pub(crate) fn spread(mechanism: &mut Mechanism, fixed: &BTreeSet<GearId>, seen: &mut BTreeSet<GearId>, source: GearId) -> Result<(), EditError> {
    let mut queue = VecDeque::from([source]);
    while let Some(id) = queue.pop_front() {
        let from = mechanism.gear(id).ok_or(EditError::UnknownGear)?.clone();
        for mesh in mechanism.meshes.clone() {
            let other = match (mesh.driver == id, mesh.driven == id) {
                (true, _) => mesh.driven,
                (_, true) => mesh.driver,
                _ => continue,
            };
            let first_visit = seen.insert(other);
            let gear = mechanism.gear_mut(other).ok_or(EditError::UnknownGear)?;
            let kind = matching_kind(from.kind, gear.kind);
            let helix = -from.geometry.helix;
            // Both pulleys carry the same belt.
            let same_width = !from.is_belt_or_chain() || gear.face_width == from.face_width;
            let matches = gear.geometry.module == from.geometry.module
                && gear.kind == kind
                && gear.geometry.helix == helix
                && same_width
                && gear.geometry.pressure_angle == from.geometry.pressure_angle
                && gear.layer == from.layer;
            if !matches {
                if fixed.contains(&other) {
                    return Err(EditError::LockedConflict);
                }
                // Wider teeth must not be lost when only the angle changed.
                if gear.geometry.module != from.geometry.module || !same_width {
                    gear.face_width = from.face_width;
                }
                gear.geometry.module = from.geometry.module;
                gear.geometry.pressure_angle = from.geometry.pressure_angle;
                gear.geometry.helix = helix;
                gear.kind = kind;
                gear.layer = from.layer;
            }
            if first_visit {
                queue.push_back(other);
            }
        }
    }
    Ok(())
}

/// Belt section and side of a bevel pinion belong to the pair, not to one part.
pub(crate) fn matching_kind(from: GearKind, own: GearKind) -> GearKind {
    match (from, own) {
        (GearKind::VPulley(section), GearKind::VPulley(_)) => GearKind::VPulley(section),
        (GearKind::BevelPinion { above }, GearKind::BevelWheel { .. }) => GearKind::BevelWheel { above },
        (GearKind::BevelWheel { above }, GearKind::BevelPinion { .. }) => GearKind::BevelPinion { above },
        _ => own,
    }
}

/// One mesh on the way from an input to an output.
struct Step {
    driver: usize,
    driven: usize,
    /// The way follows the direction of the mesh.
    forward: bool,
    relation: Relation,
}

/// Looks for tooth counts of the free gears that restore the output speeds
/// with the smallest change.
struct Search<'a> {
    base: &'a Mechanism,
    layout: Layout,
    /// Indices of gears that may change.
    free: Vec<usize>,
    fixed: Vec<bool>,
    /// For each output: `ln(target / input)` and the meshes that lead to it.
    outputs: Vec<(f64, Vec<Step>)>,
    /// Pairs whose tooth numbers must allow assembly.
    assemblies: Vec<[usize; 2]>,
    tolerance: f64,
    min_teeth: u32,
    /// Preferred limit; twice as many teeth are used only to save the speeds.
    max_teeth: u32,
    /// Natural logarithms of all tooth counts, for the hot loop.
    ln: Vec<f64>,
}

/// Pairs that keep the speeds are tried first in the costly layout step.
const LAYOUT_TRIALS: usize = 300;

impl<'a> Search<'a> {
    fn new(base: &'a Mechanism, spec: &DesignSpec, fixed: &BTreeSet<GearId>) -> Self {
        let fixed: Vec<bool> = base.gears.iter().map(|g| fixed.contains(&g.id)).collect();
        Self {
            layout: Layout::new(base),
            free: (0..base.gears.len()).filter(|&i| !fixed[i]).collect(),
            fixed,
            outputs: output_paths(base, spec),
            assemblies: assemblies(base),
            tolerance: spec.ratio_tolerance.max(1e-6),
            min_teeth: spec.min_teeth.max(MIN_TEETH),
            max_teeth: spec.max_teeth.min(MAX_TEETH),
            ln: (0..=2 * MAX_TEETH).map(|z| f64::from(z).ln()).collect(),
            base,
        }
    }

    fn range(&self, gear: usize) -> std::ops::RangeInclusive<u32> {
        let current = self.base.gears[gear].geometry.teeth;
        let kind = self.base.gears[gear].kind;
        let (least, most) = teeth_limits(kind);
        let (low, high) = match kind {
            GearKind::Cylindrical | GearKind::Herringbone => (self.min_teeth, (2 * self.max_teeth).min(most)),
            // Other starts make a different worm; a rack only has a length.
            GearKind::Worm { .. } | GearKind::Rack => (current, current),
            GearKind::Ring | GearKind::PlanetSet { .. } => (least, 200),
            _ => (least.max(17), most),
        };
        low.min(current)..=high.max(current)
    }

    fn ln_speed(&self, step: &Step, teeth: &[u32]) -> f64 {
        let (a, b) = (teeth[step.driver] as usize, teeth[step.driven] as usize);
        let ln = match step.relation {
            Relation::Planetary => self.ln[a] - self.ln[a + b],
            Relation::Rack => {
                let gear = &self.base.gears[step.driver];
                let per_tooth = gear.geometry.transverse_module() * std::f64::consts::PI / 60.0;
                self.ln[a] + per_tooth.ln()
            }
            _ => self.ln[a] - self.ln[b],
        };
        if step.forward { ln } else { -ln }
    }

    /// Speed error and amount of change; positions are not considered.
    fn cost(&self, teeth: &[u32]) -> f64 {
        let speed: f64 = self
            .outputs
            .iter()
            .map(|(target, steps)| {
                let actual: f64 = steps.iter().map(|s| self.ln_speed(s, teeth)).sum();
                let error = (actual - target).abs();
                1000.0 * (error - self.tolerance).max(0.0) + 10.0 * error
            })
            .sum();
        let change: f64 = self
            .base
            .gears
            .iter()
            .zip(teeth)
            .filter(|(gear, z)| gear.geometry.teeth != **z)
            .map(|(gear, &z)| {
                let before = gear.geometry.teeth;
                let oversize = if z > self.max_teeth.max(before) { 1.0 } else { 0.0 };
                0.05 + (self.ln[z as usize] - self.ln[before as usize]).abs() + oversize
            })
            .sum();
        let unbuildable = self
            .assemblies
            .iter()
            .filter(|[a, b]| match self.base.gears[*b].kind {
                GearKind::PlanetSet { planets } => !planets_fit(teeth[*a], teeth[*b], planets),
                GearKind::BevelWheel { .. } => {
                    let mut pair = [*a, *b].map(|i| self.base.gears[i].clone());
                    pair[0].geometry.teeth = teeth[*a];
                    pair[1].geometry.teeth = teeth[*b];
                    !bevel_fits(&pair[0], &pair[1])
                }
                _ => teeth[*b] < teeth[*a] + RING_CLEARANCE,
            })
            .count();
        speed + change + 100.0 * unbuildable as f64
    }

    fn run(&self) -> Option<(f64, Mechanism)> {
        let mut teeth: Vec<u32> = self.base.gears.iter().map(|g| g.geometry.teeth).collect();
        let mut best: Option<(f64, f64, Mechanism)> = None;
        // Each round changes up to two gears, so long trains can settle.
        for _ in 0..4 {
            let mut improved = None;
            for (cost, candidate) in self.neighbours(&teeth) {
                if best.as_ref().is_some_and(|b| cost >= b.0) {
                    break; // Sorted: nothing later can win.
                }
                let (error, mechanism) = self.place(&candidate, 200);
                let total = cost + 1000.0 * (error - DISTANCE_TOLERANCE / 4.0).max(0.0);
                if best.as_ref().is_none_or(|b| total < b.0) {
                    best = Some((total, error, mechanism));
                    improved = Some(candidate);
                }
            }
            match improved {
                Some(candidate) if candidate != teeth => teeth = candidate,
                _ => break,
            }
        }
        // Finish the winner with many more layout steps.
        best.map(|_| self.place(&teeth, 5000))
    }

    fn neighbours(&self, teeth: &[u32]) -> Vec<(f64, Vec<u32>)> {
        let mut found = vec![(self.cost(teeth), teeth.to_vec())];
        let mut trial = teeth.to_vec();
        let mut limit = f64::INFINITY;
        let mut keep = |trial: &[u32], found: &mut Vec<(f64, Vec<u32>)>| {
            let cost = self.cost(trial);
            if cost < limit {
                found.push((cost, trial.to_vec()));
                if found.len() > 4 * LAYOUT_TRIALS {
                    found.sort_by(|a, b| a.0.total_cmp(&b.0));
                    found.truncate(LAYOUT_TRIALS);
                    limit = found[LAYOUT_TRIALS - 1].0;
                }
            }
        };
        for (n, &i) in self.free.iter().enumerate() {
            for zi in self.range(i) {
                trial[i] = zi;
                keep(&trial, &mut found);
                for &j in &self.free[n + 1..] {
                    for zj in self.range(j).filter(|&z| z != teeth[j]) {
                        trial[j] = zj;
                        keep(&trial, &mut found);
                    }
                    trial[j] = teeth[j];
                }
            }
            trial[i] = teeth[i];
        }
        found.sort_by(|a, b| a.0.total_cmp(&b.0));
        found.truncate(LAYOUT_TRIALS);
        found
    }

    fn place(&self, teeth: &[u32], iterations: usize) -> (f64, Mechanism) {
        let mut mechanism = self.base.clone();
        for (gear, &z) in mechanism.gears.iter_mut().zip(teeth) {
            gear.geometry.teeth = z;
        }
        // Between two pinned shafts only the profile shift can close the gap.
        for ([a, b], distance) in self.layout.pinned_meshes(&mechanism) {
            if relation(mechanism.gears[a].kind, mechanism.gears[b].kind) != Some(Relation::External) {
                continue;
            }
            let (ga, gb) = (mechanism.gears[a].geometry, mechanism.gears[b].geometry);
            let Some(sum) = shift_sum_for_center_distance(&ga, &gb, distance) else {
                continue;
            };
            let (xa, xb) = match (self.fixed[a], self.fixed[b]) {
                (true, true) => continue,
                (true, false) => (ga.profile_shift, sum - ga.profile_shift),
                (false, true) => (sum - gb.profile_shift, gb.profile_shift),
                (false, false) => (sum / 2.0, sum / 2.0),
            };
            let allowed = |x: f64, fixed: bool| fixed || x.abs() <= MAX_SHIFT;
            if allowed(xa, self.fixed[a]) && allowed(xb, self.fixed[b]) {
                mechanism.gears[a].geometry.profile_shift = xa;
                mechanism.gears[b].geometry.profile_shift = xb;
            }
        }
        let error = self.layout.solve(&mut mechanism, iterations);
        (error, mechanism)
    }
}

fn assemblies(mechanism: &Mechanism) -> Vec<[usize; 2]> {
    let index = |id| mechanism.gears.iter().position(|g| g.id == id);
    mechanism
        .meshes
        .iter()
        .filter(|m| match mechanism.mesh_relation(**m) {
            Some(Relation::Internal | Relation::Planetary) => true,
            // Any tooth numbers fit while the shafts are square.
            Some(Relation::Bevel) => mechanism.gear(m.driven).is_some_and(|g| g.tilt != 0.0),
            _ => false,
        })
        .filter_map(|m| Some([index(m.driver)?, index(m.driven)?]))
        .collect()
}

/// The way from the input to each output, with the logarithm of the wanted speed
/// ratio.
fn output_paths(mechanism: &Mechanism, spec: &DesignSpec) -> Vec<(f64, Vec<Step>)> {
    let index = |id| mechanism.gears.iter().position(|g| g.id == id);
    let mut result = Vec::new();
    for (output_index, output) in spec.outputs.iter().enumerate() {
        let find = |role| mechanism.shafts.iter().find(|s| s.role == role);
        let (Some(input), Some(start), Some(goal)) =
            (spec.inputs.get(output.input), find(ShaftRole::Input(output.input)), find(ShaftRole::Output(output_index)))
        else {
            continue;
        };
        // Breadth-first search, remembering the mesh that reached each shaft.
        let mut reached: BTreeMap<ShaftId, Option<(ShaftId, Mesh, bool)>> = BTreeMap::from([(start.id, None)]);
        let mut queue = VecDeque::from([start.id]);
        while let Some(shaft) = queue.pop_front() {
            for &mesh in &mechanism.meshes {
                let Some((a, b)) = mechanism.pair(mesh) else {
                    continue;
                };
                for (from, to, forward) in [(a.shaft, b.shaft, true), (b.shaft, a.shaft, false)] {
                    if from == shaft && !reached.contains_key(&to) {
                        reached.insert(to, Some((shaft, mesh, forward)));
                        queue.push_back(to);
                    }
                }
            }
        }
        if !reached.contains_key(&goal.id) {
            continue;
        }
        let mut steps = Vec::new();
        let mut shaft = goal.id;
        while let Some(Some((from, mesh, forward))) = reached.get(&shaft) {
            if let (Some(driver), Some(driven), Some(relation)) = (index(mesh.driver), index(mesh.driven), mechanism.mesh_relation(*mesh)) {
                steps.push(Step { driver, driven, forward: *forward, relation });
            }
            shaft = *from;
        }
        result.push(((output.rpm / input.rpm).ln(), steps));
    }
    result
}
