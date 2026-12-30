//! Seat a synthesized gear train on two finite, immutable world-space cylinders.
use super::{Candidate, Lines, SynthError, between::gearbox_for};
use gear_analysis::Analysis;
use gear_core::{
    DesignSpec, Direction, Drive, Gear, GearKind, Mechanism, Motion, MountedShaft, Point, Severity, ShaftId, ShaftRole, StandaloneShaft, check,
    space::{Turn, V3, cross, dot, unit},
};
const EPS: f64 = 1e-6;

fn sub(a: V3, b: V3) -> V3 {
    std::array::from_fn(|i| a[i] - b[i])
}
fn norm(v: V3) -> f64 {
    dot(v, v).sqrt()
}
fn reject(s: &str) -> SynthError {
    SynthError::InvalidSpec(s.into())
}

pub fn cylinder(m: &Mechanism, id: ShaftId) -> Option<MountedShaft> {
    let s = m.shaft(id)?;
    let p = if let Some(p) = s.standalone {
        MountedShaft { center: [s.position.x, s.position.y, p.z], axis: p.axis, length: p.length }
    } else {
        s.mounted?
    };
    Some(MountedShaft { center: m.shaft_turn(id).apply(p.center), axis: unit(m.shaft_turn(id).apply(p.axis))?, length: p.length })
}

fn local(turn: Turn, p: MountedShaft) -> MountedShaft {
    MountedShaft { center: turn.undo(p.center), axis: turn.undo(p.axis), ..p }
}

pub fn lines(m: &Mechanism, ids: [ShaftId; 2]) -> Option<Lines> {
    if ids[0] == ids[1] || ids.iter().any(|&id| m.shaft(id).and_then(|s| s.standalone).is_none()) {
        return None;
    }
    let a = cylinder(m, ids[0])?;
    let b = cylinder(m, ids[1])?;
    let delta = sub(b.center, a.center);
    let gap = unit(cross(a.axis, b.axis)).map_or_else(|| norm(cross(delta, a.axis)), |normal| dot(delta, normal));
    Some(Lines { motor: a.axis, output: b.axis, distance: gap.abs(), other_side: gap < 0. })
}

/// Where the gear lies along the line of `p`, from its center.
fn gear_span(m: &Mechanism, g: &Gear, z: f64, p: &MountedShaft) -> [f64; 2] {
    if let Some(w) = m.lying_wheel(g.id) {
        let center = [w.center.x, w.center.y, z + w.rise[0]];
        let t = dot(sub(center, p.center), p.axis);
        return [t - g.length() / 2., t + g.length() / 2.];
    }
    let [l, h] =
        if matches!(g.kind, GearKind::PlanetSet { .. }) { [z + 0.525 * g.face_width, z + 0.75 * g.face_width] } else { m.upright_extent(g, z) };
    let ends = [l, h].map(|z| (z - p.center[2]) * p.axis[2]);
    [ends[0].min(ends[1]), ends[0].max(ends[1])]
}

/// Axial travel permitted by each finite shaft, measured from the layer datum.
/// With a `margin` the shafts are only points with a direction: they get the length
/// from the point to that much past their gears, and keep the calculated diameter.
fn seat(
    original: &Mechanism,
    ids: [ShaftId; 2],
    lines: Lines,
    mut candidate: Candidate,
    spec: &DesignSpec,
    margin: Option<f64>,
) -> Option<Candidate> {
    let m = &mut candidate.mechanism;
    let [input, output] = [ShaftRole::Input(0), ShaftRole::Output(0)].map(|role| m.shafts.iter().position(|s| s.role == role));
    let (input, output) = (input?, output?);
    let a = cylinder(original, ids[0])?;
    let b = cylinder(original, ids[1])?;
    let delta = sub(b.center, a.center);
    let parallel = lines.place().is_parallel();
    if parallel && lines.distance > EPS {
        let x = unit(cross(delta, a.axis))?;
        m.turn = Turn::from_axes([x, cross(a.axis, x), a.axis]);
    }
    let mut seats = [local(m.turn, a), local(m.turn, b)];
    let shift = Point::new(seats[0].center[0] - m.shafts[input].position.x, seats[0].center[1] - m.shafts[input].position.y);
    for s in &mut m.shafts {
        s.position.x += shift.x;
        s.position.y += shift.y;
    }
    let layers = m.layer_positions();
    let (mut low, mut high) = (f64::NEG_INFINITY, f64::INFINITY);
    let mut fixed = None;
    let mut heights = [f64::INFINITY, f64::NEG_INFINITY];
    for (index, p) in [(input, seats[0]), (output, seats[1])] {
        let s = &m.shafts[index];
        let mut seen = false;
        for g in m.gears.iter().filter(|g| g.shaft == s.id) {
            seen = true;
            let z = layers[&g.layer];
            if let Some(w) = m.lying_wheel(g.id) {
                let axis = w.direction();
                if norm(cross(p.axis, axis)) > EPS {
                    return None;
                }
                let diff = [w.center.x - p.center[0], w.center.y - p.center[1], z + w.rise[0] - p.center[2]];
                let t = (axis[0] * diff[0] + axis[1] * diff[1]) / (axis[0].powi(2) + axis[1].powi(2));
                let dz = t * axis[2] - diff[2];
                if (t * axis[0] - diff[0]).hypot(t * axis[1] - diff[1]) > EPS || (margin.is_none() && t.abs() + g.length() / 2. > p.length / 2. + EPS)
                {
                    return None;
                }
                fixed = Some(dz);
            } else {
                if p.axis[0].hypot(p.axis[1]) > EPS || (s.position.x - p.center[0]).hypot(s.position.y - p.center[1]) > EPS {
                    return None;
                }
                let [l, h] = if matches!(g.kind, GearKind::PlanetSet { .. }) {
                    [z + 0.525 * g.face_width, z + 0.75 * g.face_width]
                } else {
                    m.upright_extent(g, z)
                };
                heights = [heights[0].min(l), heights[1].max(h)];
                if margin.is_some() {
                    continue;
                }
                low = low.max(p.center[2] - p.length / 2. - l);
                high = high.min(p.center[2] + p.length / 2. - h);
            }
        }
        if !seen {
            return None;
        }
    }
    let dz = fixed.unwrap_or(if margin.is_some() {
        // Halfway between the points.
        (seats[0].center[2] + seats[1].center[2] - heights[0] - heights[1]) / 2.
    } else {
        (low + high) / 2.
    });
    if !dz.is_finite() || dz < low - EPS || dz > high + EPS {
        return None;
    }
    m.layer_shift = dz;
    if let Some(margin) = margin {
        let layers = m.layer_positions();
        for (index, p) in [input, output].into_iter().zip(&mut seats) {
            let id = m.shafts[index].id;
            let (mut from, mut to) = (0_f64, 0_f64);
            for g in m.gears.iter().filter(|g| g.shaft == id) {
                let [l, h] = gear_span(m, g, layers[&g.layer], p);
                (from, to) = (from.min(l - margin), to.max(h + margin));
            }
            p.center = std::array::from_fn(|i| p.center[i] + p.axis[i] * (from + to) / 2.);
            p.length = to - from;
        }
    }
    let mut next = original.shafts.iter().map(|s| s.id.0).max()?.checked_add(1)?;
    let mut remap = std::collections::BTreeMap::new();
    for (i, s) in m.shafts.iter_mut().enumerate() {
        let old = s.id;
        if i == input || i == output {
            let j = usize::from(i == output);
            let source = original.shaft(ids[j])?;
            s.id = source.id;
            s.name = source.name.clone();
            if margin.is_none() {
                s.diameter = source.diameter;
            }
            s.diameter?;
            s.diameter_fixed = margin.is_none();
            s.pinned = true;
            s.mounted = Some(seats[j]);
        } else {
            s.id = ShaftId(next);
            next = next.checked_add(1)?;
        }
        remap.insert(old, s.id);
    }
    for g in &mut m.gears {
        g.shaft = remap[&g.shaft];
    }
    for s in original.shafts.iter().filter(|s| !ids.contains(&s.id)) {
        let mut keep = s.clone();
        let p = local(m.turn, cylinder(original, s.id)?);
        keep.position = Point::new(p.center[0], p.center[1]);
        let loose = keep.standalone.as_mut()?;
        loose.axis = p.axis;
        loose.z = p.center[2];
        m.shafts.push(keep);
    }
    m.duty.clone_from(&original.duty);
    if !m.mounts_fit() {
        return None;
    }
    let motion = Motion::solve(m, spec);
    if check(m, spec, &motion).iter().any(|p| p.severity() == Severity::Error) {
        return None;
    }
    let analysis = Analysis::new(m, spec, &motion);
    if analysis.meshes.len() != m.meshes.len() || !analysis.is_safe() {
        return None;
    }
    Some(candidate)
}

pub fn fill(original: &Mechanism, ids: [ShaftId; 2], spec: &DesignSpec, limit: usize) -> Result<(DesignSpec, Vec<Candidate>), SynthError> {
    let lines = lines(original, ids).ok_or_else(|| reject("İki farklı bağımsız mil seçin."))?;
    if limit == 0 {
        return Err(reject("En az bir seçenek istenmeli."));
    }
    if !original.gears.is_empty() {
        return Err(reject("Mevcut dişli grubu korunuyor. Bu işlem bağımsız millerden oluşan bir tasarım gerektirir."));
    }
    // Points with a direction have no size yet.
    let free = ids.iter().all(|&id| original.shaft(id).is_some_and(|s| s.diameter.is_none()));
    let a = cylinder(original, ids[0]).unwrap();
    let b = cylinder(original, ids[1]).unwrap();
    let delta = sub(b.center, a.center);
    if free && norm(delta) < 1. {
        return Err(reject("Giriş ve çıkış aynı yerde. Birini taşıyın."));
    }
    let radius = original.shaft_radius(ids[0]) + original.shaft_radius(ids[1]);
    if lines.distance < radius - EPS {
        let cosine = dot(a.axis, b.axis);
        let along = dot(delta, a.axis);
        let intersects = if lines.place().is_parallel() {
            along.abs() < (a.length + b.length) / 2. - EPS
        } else {
            // The common normal falls inside both finite cylinders.
            let u = (cosine * along - dot(delta, b.axis)) / (1. - cosine * cosine);
            u.abs() < b.length / 2. - EPS && (along + cosine * u).abs() < a.length / 2. - EPS
        };
        if intersects {
            return Err(reject("Seçilen mil gövdeleri kesişiyor. Konumlar ve boylar değiştirilmedi."));
        }
    }
    let extras: &[Drive] = if lines.place().is_parallel() && lines.distance > EPS { &[Drive::Helical, Drive::Herringbone] } else { &[] };
    let drive = spec.outputs.first().ok_or(SynthError::Empty)?.drive;
    let (mut spec, found) = gearbox_for(spec, &lines, extras, limit.max(12), drive)?;
    spec.inputs[0].name = original.shaft(ids[0]).unwrap().name.clone();
    spec.outputs[0].name = original.shaft(ids[1]).unwrap().name.clone();
    let mut accepted = Vec::new();
    for c in found {
        let margins: &[_] = if free { &[Some(2.), Some(0.)] } else { &[None] };
        let seated = margins.iter().find_map(|&margin| seat(original, ids, lines, c.clone(), &spec, margin));
        if let Some(c) = seated {
            if accepted.iter().any(|other: &Candidate| other.mechanism.gears == c.mechanism.gears && other.mechanism.shafts == c.mechanism.shafts) {
                continue;
            }
            accepted.push(c);
            if accepted.len() >= limit {
                break;
            }
        }
    }
    let Some(first) = accepted.first() else {
        if free {
            return Err(reject(
                "Bu iki nokta arasına sığan ve yükü taşıyan bir aktarım bulunamadı. Noktaları uzaklaştırın ya da hızı, gücü veya yönü değiştirin.",
            ));
        }
        return Err(reject(
            "Taranan seçenekler sabit mil boyuna, çapına veya konumuna uymadı ya da dayanım yetersiz. Devir veya güç hedefini değiştirin.",
        ));
    };
    if lines.place().is_parallel() {
        spec.inputs[0].position = Some(first.mechanism.shaft(ids[0]).unwrap().position);
        spec.outputs[0].position = Some(first.mechanism.shaft(ids[1]).unwrap().position);
    }
    Ok((spec, accepted))
}

/// Add a second independent input/output in its own local frame. The
/// original layer heights are invariant, even if the new pair has a wider face.
pub fn fill_into(
    original: &Mechanism,
    existing: &DesignSpec,
    ids: [ShaftId; 2],
    request: &DesignSpec,
    limit: usize,
) -> Result<(DesignSpec, Vec<Candidate>), SynthError> {
    if original.gears.is_empty() {
        return fill(original, ids, request, limit);
    }
    let mut blank = original.clone();
    blank.shafts.retain(|s| s.standalone.is_some());
    blank.gears.clear();
    blank.meshes.clear();
    blank.layer_shift = 0.;
    let mut spec = request.clone();
    spec.material = existing.material;
    spec.load = existing.load;
    spec.ratio_tolerance = existing.ratio_tolerance;
    let (part, mut choices) = fill(&blank, ids, &spec, limit.max(12))?;
    let mut combined = existing.clone();
    let input = combined.inputs.len();
    let output = combined.outputs.len();
    let motor = part.inputs[0].clone();
    let mut target = part.outputs[0].clone();
    target.input = input;
    combined.inputs.push(motor);
    combined.outputs.push(target);
    let old_layers = original.layer_positions();
    choices.retain_mut(|choice| {
        let add = &choice.mechanism;
        let mut m = original.clone();
        let frame = gear_core::TrainFrame { anchor: ids[0], turn: add.turn };
        let mut layer = *old_layers.keys().next_back().unwrap();
        let mut layers = std::collections::BTreeMap::new();
        for (key, z) in add.layer_positions() {
            let Some(next) = layer.checked_add(1) else {
                return false;
            };
            layer = next;
            layers.insert(key, (layer, z));
        }
        let mut last = m.shafts.iter().map(|s| s.id.0).max().unwrap_or(0);
        let mut map = std::collections::BTreeMap::new();
        for s in add.shafts.iter().filter(|s| s.standalone.is_none()) {
            let mut copy = s.clone();
            copy.frame = Some(frame);
            if copy.mounted.is_some() {
                copy.role = if s.id == ids[0] { ShaftRole::Input(input) } else { ShaftRole::Output(output) };
                *m.shaft_mut(s.id).unwrap() = copy;
                map.insert(s.id, s.id);
            } else {
                let Some(id) = last.checked_add(1) else {
                    return false;
                };
                last = id;
                copy.id = ShaftId(id);
                map.insert(s.id, copy.id);
                m.shafts.push(copy);
            }
        }
        let Some(offset) = m.gears.iter().map(|g| g.id.0).max().unwrap_or(0).checked_add(1) else {
            return false;
        };
        for g in &add.gears {
            let mut gear = g.clone();
            gear.shaft = map[&gear.shaft];
            let (layer, z) = layers[&g.layer];
            gear.layer = layer;
            gear.axial_center = Some(z);
            let Some(id) = gear.id.0.checked_add(offset).filter(|&id| id < u32::MAX) else {
                return false;
            };
            gear.id.0 = id;
            gear.name = format!("G{}", gear.id.0 + 1);
            m.gears.push(gear);
        }
        for mesh in &add.meshes {
            let mut mesh = *mesh;
            mesh.driver.0 += offset;
            mesh.driven.0 += offset;
            m.meshes.push(mesh);
        }
        let positions = m.layer_positions();
        if old_layers.iter().any(|(k, z)| (positions[k] - z).abs() > EPS) {
            return false;
        }
        if !m.mounts_fit() {
            return false;
        }
        let motion = Motion::solve(&m, &combined);
        if check(&m, &combined, &motion).iter().any(|p| p.severity() == Severity::Error) {
            return false;
        }
        let analysis = Analysis::new(&m, &combined, &motion);
        if analysis.meshes.len() != m.meshes.len() || !analysis.is_safe() {
            return false;
        }
        choice.mechanism = m;
        true
    });
    choices.truncate(limit);
    if choices.is_empty() {
        return Err(reject("Mevcut yerleşimi koruyan uygun bir seçenek bulunamadı."));
    }
    Ok((combined, choices))
}

/// A place where motion enters or leaves, with the line it turns about.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct End {
    /// In world space, in mm.
    pub at: V3,
    /// Unit vector.
    pub axis: V3,
    /// Seen from the tip of the axis; `None` when it does not matter.
    pub clockwise: Option<bool>,
}

/// How fast and which way a shaft turns about `axis`: rpm, positive counter-clockwise
/// seen from the tip of the axis.
pub fn turning(m: &Mechanism, motion: &Motion, id: ShaftId, axis: V3) -> Option<f64> {
    // Speeds are given about the free end of a lying shaft and about Z otherwise.
    let own = m.gears.iter().filter(|g| g.shaft == id).find_map(|g| m.lying_wheel(g.id)).map_or([0., 0., 1.], |w| w.direction());
    Some(motion.speed(id)? * dot(m.shaft_turn(id).apply(own), axis).signum())
}

/// What [`connect`] found: the request it answers, the designs, and the shafts
/// that carry the first and the second end.
pub type Connection = (DesignSpec, Vec<Candidate>, [ShaftId; 2]);

/// Adds a transmission from the first end to the second one. Everything that is
/// already there stays; shafts and gears between the ends are chosen here, as few
/// gears as possible.
pub fn connect(original: &Mechanism, existing: &DesignSpec, ends: [End; 2], request: &DesignSpec, limit: usize) -> Result<Connection, SynthError> {
    let delta = sub(ends[1].at, ends[0].at);
    let on_one_line = norm(cross(ends[0].axis, ends[1].axis)) < 1e-4 && norm(cross(delta, ends[0].axis)) < 0.01;
    // On one line the output may lie on either side of the input. The arrangement
    // is designed one way round, so it is also tried upside down.
    let flips: &[bool] = if on_one_line { &[false, true] } else { &[false] };
    let directions: &[Direction] = match ends[1].clockwise {
        None => &[Direction::Any],
        Some(_) => &[Direction::SameAsInput, Direction::OppositeToInput],
    };
    // Some of the designs found turn the wrong way and are dropped again.
    let search = if ends[1].clockwise.is_some() { limit.max(60) } else { limit };
    let mut trouble = None;
    let original_count = super::gear_count(original);
    let mut best: Option<(usize, Connection)> = None;
    'search: for &flip in flips {
        let mut m = original.clone();
        if m.gears.is_empty() && m.shafts.is_empty() {
            m.turn = Turn::default();
            m.layer_shift = 0.;
        }
        let ids = [("Giriş", 0), ("Çıkış", 1)].map(|(word, i)| {
            let name = std::iter::once(word.to_owned())
                .chain((2..).map(|n| format!("{word} {n}")))
                .find(|name| m.shafts.iter().all(|s| s.name != *name))
                .unwrap_or_default();
            let at = m.turn.undo(ends[i].at);
            let axis = m.turn.undo(ends[i].axis);
            let id = m.add_shaft(name, ShaftRole::Intermediate, Point::new(at[0], at[1]), true);
            if let Some(s) = m.shaft_mut(id) {
                s.standalone = Some(StandaloneShaft { axis: if flip { axis.map(|v| -v) } else { axis }, length: 1., z: at[2] });
            }
            id
        });
        for &direction in directions {
            let mut request = request.clone();
            let (Some(motor), Some(target)) = (request.inputs.first_mut(), request.outputs.first_mut()) else {
                return Err(SynthError::Empty);
            };
            motor.clockwise = ends[0].clockwise.unwrap_or(true) != flip;
            target.direction = direction;
            match fill_into(&m, existing, ids, &request, search) {
                Ok((spec, mut found)) => {
                    found.retain(|c| {
                        let motion = Motion::solve(&c.mechanism, &spec);
                        ends[1]
                            .clockwise
                            .is_none_or(|clockwise| turning(&c.mechanism, &motion, ids[1], ends[1].axis).is_some_and(|rpm| (rpm < 0.) == clockwise))
                    });
                    found.truncate(limit);
                    // `fill_into` puts the fewest gears first.
                    let Some(first) = found.first() else {
                        continue;
                    };
                    let count = first.gear_count();
                    if best.as_ref().is_none_or(|(least, _)| count < *least) {
                        best = Some((count, (spec, found, ids)));
                    }
                    // No transmission has fewer than two gears.
                    if count == original_count + 2 {
                        break 'search;
                    }
                }
                Err(e) => trouble = trouble.or(Some(e)),
            }
        }
    }
    if let Some((_, connection)) = best {
        return Ok(connection);
    }
    Err(trouble.unwrap_or_else(|| reject("Çıkış bu yönde döndürülemedi. Dönüş yönünü \"Fark etmez\" yapın.")))
}
