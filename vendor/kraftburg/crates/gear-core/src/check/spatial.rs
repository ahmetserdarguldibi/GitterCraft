use super::{GearId, Mechanism, Problem, ShaftId};
use crate::space::{V3, cross, dot, unit};

struct Cylinder {
    shaft: ShaftId,
    gear: Option<GearId>,
    center: V3,
    axis: V3,
    half: f64,
    radius: f64,
}

impl Cylinder {
    fn extent(&self, n: V3) -> f64 {
        let radial = cross(self.axis, n);
        self.half * dot(self.axis, n).abs() + self.radius * dot(radial, radial).sqrt()
    }

    // Conservative separation test on axes, common normal and radial directions.
    fn overlaps(&self, other: &Self) -> bool {
        let d = std::array::from_fn(|i| other.center[i] - self.center[i]);
        let (a, b) = (self.axis, other.axis);
        [a, b, d, cross(a, b), cross(a, cross(d, a)), cross(b, cross(d, b))]
            .into_iter()
            .filter_map(unit)
            .all(|n| dot(d, n).abs() < self.extent(n) + other.extent(n) - 1e-6)
    }
}

pub(super) fn check(m: &Mechanism, out: &mut Vec<Problem>) {
    if m.shafts.iter().all(|s| s.frame.is_none()) {
        return;
    }
    let layers = m.layer_positions();
    let mut bodies = Vec::new();
    for s in &m.shafts {
        let turn = m.shaft_turn(s.id);
        let mut add = |gear, center, axis, length, radius| {
            bodies.push(Cylinder { shaft: s.id, gear, center: turn.apply(center), axis: turn.apply(axis), half: length / 2., radius })
        };
        let mut low = f64::INFINITY;
        let mut high = f64::NEG_INFINITY;
        let up = [0., 0., 1.];
        let at = |z| [s.position.x, s.position.y, z];
        for g in m.gears.iter().filter(|g| g.shaft == s.id) {
            let z = layers[&g.layer];
            if let Some(w) = m.lying_wheel(g.id) {
                add(Some(g.id), [w.center.x, w.center.y, z + w.rise[0]], w.direction(), g.length(), g.outer_radius());
            } else {
                let [l, h] = m.upright_extent(g, z);
                low = low.min(l);
                high = high.max(h);
                add(Some(g.id), at((l + h) / 2.), up, h - l, g.outer_radius());
            }
        }
        if s.axis_only {
            continue;
        }
        let r = m.shaft_radius(s.id);
        if let Some(p) = s.mounted {
            add(None, p.center, p.axis, p.length, r);
        } else if let Some(p) = s.standalone {
            add(None, at(p.z), p.axis, p.length, r);
        } else if high > low {
            add(None, at((low + high) / 2.), up, high - low + 2. * (0.6 * r + 2.), r);
        }
    }
    for (i, a) in bodies.iter().enumerate() {
        for b in &bodies[..i] {
            // Within one frame the layers keep gears apart, unless both have a height of their own.
            let fixed_apart = || {
                let fixed = |id: Option<GearId>| {
                    let gear = m.gear(id?)?;
                    gear.axial_center.map(|_| gear.layer)
                };
                a.shaft != b.shaft && matches!((fixed(a.gear), fixed(b.gear)), (Some(x), Some(y)) if x != y)
            };
            if (m.frame(a.shaft) == m.frame(b.shaft) && !fixed_apart()) || !a.overlaps(b) {
                continue;
            }
            match (a.gear, b.gear) {
                (Some(x), Some(y)) => out.push(Problem::GearCollision(x, y)),
                (Some(x), None) => out.push(Problem::ShaftCollision(x, b.shaft)),
                (None, Some(y)) => out.push(Problem::ShaftCollision(y, a.shaft)),
                (None, None) => out.push(Problem::ShaftsOverlap(a.shaft, b.shaft)),
            }
        }
    }
}
