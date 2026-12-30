use super::*;
use gear_core::Relation;
use gear_core::check::{can_be_assembled, collisions};
use gear_core::kind::{reach, relation};
use std::f64::consts::TAU;

/// Driver, driven and layer.
type Link = (Gear, Gear, i32);

// Separate stages axially, keeping all trains of a given input together.
// Idlers stay in the final stage's layer and use one gear for both meshes.
pub(super) fn build(s: &DesignSpec, paths: &[Train], m: f64) -> Option<Mechanism> {
    let mut model = Mechanism::default();
    let mut layer = 0;
    for (i, input) in s.inputs.iter().enumerate() {
        let mut p = input.position.unwrap_or(Point::new(0., i as f64 * 50. * m));
        if input.position.is_none() {
            let taken = |p| {
                s.inputs
                    .iter()
                    .filter_map(|v| v.position)
                    .chain(s.outputs.iter().filter_map(|v| v.position))
                    .chain(model.shafts.iter().map(|v| v.position))
                    .any(|q| q == p)
            };
            if taken(p) {
                p = (1..=s.inputs.len() + s.outputs.len() + 1).map(|k| Point::new(k as f64 * 30. * m, p.y)).find(|&q| !taken(q))?;
            }
        }
        model.add_shaft(&input.name, ShaftRole::Input(i), p, input.position.is_some());
    }
    for i in 0..s.inputs.len() {
        for j in order(s, paths, i)? {
            let t = &paths[j];
            let out = &s.outputs[j];
            let source = &model.shafts[i];
            let (start, id) = (source.position, source.id);
            let gear = |teeth, left| tooth_gear(t, teeth, m, left);
            if let Some(goal) = out.position
                && t.pairs.len() == 1
                && t.idlers > 0
            {
                let (a, b) = t.pairs[0];
                if start.distance(goal) <= gear(a, false).outer_radius() + gear(b, true).outer_radius() {
                    return None;
                }
            }
            let mut links: Vec<Link> = vec![];
            for (k, &(a, b)) in t.pairs.iter().enumerate() {
                let mut prev = gear(a, false);
                let mut left = false;
                if k + 1 == t.pairs.len() {
                    for _ in 0..t.idlers {
                        left = !left;
                        links.push((prev, gear(t.size, left), layer));
                        prev = gear(t.size, left);
                    }
                }
                links.push((prev, gear(b, !left), layer));
                layer += 1;
            }
            let mut special_at = links.len();
            if let Some(stage) = &t.special {
                let link = (stage.driver.clone(), stage.driven.clone(), layer);
                layer += 1;
                if t.special_first {
                    special_at = 0;
                }
                links.insert(special_at, link);
            }
            if let Some(end) = out.position
                && links.len() == 1
                && t.special.is_none()
            {
                let (a, b, _) = &mut links[0];
                let (a, b) = (&mut a.geometry, &mut b.geometry);
                let sum = shift_sum_for_center_distance(a, b, start.distance(end))?;
                if sum.abs() > 0.8 {
                    return None;
                }
                let min = |g: &GearGeometry| (-0.4f64).max(1. - 0.5 * f64::from(g.teeth) * g.pressure_angle.sin().powi(2));
                a.profile_shift = (sum / 2.).max(min(a)).min(sum - min(b)).min(0.4);
                b.profile_shift = sum - a.profile_shift;
                if a.is_undercut() || b.is_undercut() || b.profile_shift > 0.4 {
                    return None;
                }
            }
            let mut lengths: Vec<_> = links
                .iter()
                .map(|(a, b, _)| match relation(a.kind, b.kind)? {
                    Relation::External => center_distance(&a.geometry, &b.geometry),
                    _ => reach(a, b).map(|r| r.distance),
                })
                .collect::<Option<_>>()?;
            if let (Some(stage), Some(length)) = (&t.special, lengths.get_mut(special_at)) {
                let flexible = !reach(&stage.driver, &stage.driven)?.exact;
                *length = match out.position {
                    // Belts and lying shafts simply become longer.
                    Some(end) if flexible => {
                        let distance = start.distance(end);
                        if links.len() == 1 && distance < *length {
                            return None;
                        }
                        distance.max(*length)
                    }
                    Some(_) => *length,
                    None => stage.comfortable_distance(),
                };
            }
            let mut found = None;
            for attempt in 0..16 {
                let heading = TAU * (j as f64 * 0.381966 + attempt as f64 / 16.);
                let Some(points) = route(start, out.position, &lengths, heading, attempt) else {
                    break;
                };
                let mut trial = model.clone();
                let mut shaft = id;
                let mut previous = None;
                for (k, ((a, b, l), p)) in links.iter().zip(points).enumerate() {
                    let driver = previous.unwrap_or_else(|| trial.add_element(shaft, a.kind, a.geometry, a.face_width, *l));
                    shaft = if k + 1 == links.len() {
                        trial.add_shaft(&out.name, ShaftRole::Output(j), p, out.position.is_some())
                    } else {
                        trial.add_shaft(format!("Ara mil {}", trial.shafts.len() + 1), ShaftRole::Intermediate, p, false)
                    };
                    let driven = trial.add_element(shaft, b.kind, b.geometry, b.face_width, *l);
                    trial.add_mesh(driver, driven);
                    // Only idlers mesh twice.
                    previous = (t.special.is_none() && k + 1 >= t.pairs.len()).then_some(driven);
                }
                let reserved = s.outputs.iter().enumerate().any(|(k, o)| {
                    k != j && o.position.is_some() && trial.shafts[model.shafts.len()..].iter().any(|v| Some(v.position) == o.position)
                });
                if !reserved && clear(&trial, m) {
                    found = Some(trial);
                    break;
                }
                if out.position.is_some() && links.len() <= 2 && attempt >= 1 {
                    break;
                }
            }
            model = found?;
        }
    }
    Some(model)
}

// Intersect the next link's circle with the annulus reachable by the remaining links.
fn route(mut p: Point, end: Option<Point>, lengths: &[f64], heading: f64, attempt: usize) -> Option<Vec<Point>> {
    let mut points = vec![];
    for (k, &r) in lengths.iter().enumerate() {
        let rest = &lengths[k + 1..];
        let q = if let Some(goal) = end {
            let d = p.distance(goal);
            if rest.is_empty() {
                goal
            } else {
                let total = rest.iter().sum::<f64>();
                let longest = rest.iter().copied().fold(0., f64::max);
                let low = (d - r).abs().max(2. * longest - total);
                let high = (d + r).min(total);
                if d == 0. || low > high + 1e-10 * r {
                    return None;
                }
                let remaining = high - (high - low) * (attempt / 2) as f64 / 7.;
                let cos = (d * d + r * r - remaining * remaining) / (2. * d * r);
                let side = if (attempt >> k) & 1 == 0 { 1. } else { -1. };
                p.polar(r, p.angle_to(goal) + side * cos.clamp(-1., 1.).acos())
            }
        } else {
            p.polar(r, heading)
        };
        if !q.x.is_finite() || !q.y.is_finite() || (p.distance(q) - r).abs() > 1e-6 * r.min(1.) {
            return None;
        }
        points.push(q);
        p = q;
    }
    Some(points)
}

fn clear(model: &Mechanism, m: f64) -> bool {
    for (i, s) in model.shafts.iter().enumerate() {
        let coincides = |other: &gear_core::Shaft| {
            other.position.distance(s.position) < 1e-6 * m
                && !model.meshes.iter().any(|mesh| {
                    model.mesh_relation(*mesh) == Some(Relation::Planetary)
                        && model.pair(*mesh).is_some_and(|(a, b)| a.shaft == other.id && b.shaft == s.id)
                })
        };
        if model.shafts[..i].iter().any(coincides) {
            return false;
        }
    }
    collisions(model).is_empty() && can_be_assembled(model)
}

/// Outputs of input `i` in the order of their layers. The output shaft of a ring
/// or planet drive has the motor shaft in its way unless the drive sits at one
/// end of it, so there is room for two.
fn order(s: &DesignSpec, paths: &[Train], i: usize) -> Option<Vec<usize>> {
    let (mut blocked, mut free): (Vec<_>, Vec<_>) = (0..paths.len()).filter(|&j| s.outputs[j].input == i).partition(|&j| {
        let last = paths[j].special.as_ref();
        paths[j].pairs.is_empty()
            && last.is_some_and(|stage| matches!(relation(stage.driver.kind, stage.driven.kind), Some(Relation::Internal | Relation::Planetary)))
    });
    if blocked.len() > 2 {
        return None;
    }
    if let Some(first) = blocked.pop() {
        free.insert(0, first);
    }
    free.extend(blocked);
    Some(free)
}
