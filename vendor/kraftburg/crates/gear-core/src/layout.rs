//! Moves free shafts until meshing gears touch and all others stay clear.

use gear_geometry::Point;

use crate::{
    GearKind, Mechanism,
    check::{DISTANCE_TOLERANCE, are_meshed, shaft_crosses},
    kind::{Reach, fitting_distance, reach},
};

/// Extra room left between parts that must not touch, in modules.
const CLEARANCE: f64 = 0.5;

/// Constraint structure of a mechanism. It depends only on which gears exist
/// and where they are mounted, so it can be reused while teeth change.
pub(crate) struct Layout {
    /// (gear a, gear b, shaft a, shaft b) that must touch.
    touching: Vec<[usize; 4]>,
    /// The same for gears that must stay apart.
    apart: Vec<[usize; 4]>,
    /// (gear, gear's shaft, crossing shaft).
    crossing: Vec<[usize; 3]>,
}

struct Limit {
    a: usize,
    b: usize,
    distance: f64,
    /// Exact distance when true, minimum distance otherwise.
    exact: bool,
    clearance: f64,
    module: f64,
}

impl Layout {
    pub(crate) fn new(mechanism: &Mechanism) -> Self {
        let shaft_index = |id| mechanism.shafts.iter().position(|s| s.id == id);
        let gear_index = |id| mechanism.gears.iter().position(|g| g.id == id);
        let mut layout = Self { touching: Vec::new(), apart: Vec::new(), crossing: Vec::new() };
        for mesh in &mechanism.meshes {
            if let (Some(a), Some(b)) = (gear_index(mesh.driver), gear_index(mesh.driven))
                && let (Some(sa), Some(sb)) = (shaft_index(mechanism.gears[a].shaft), shaft_index(mechanism.gears[b].shaft))
            {
                layout.touching.push([a, b, sa, sb]);
            }
        }
        for (i, a) in mechanism.gears.iter().enumerate() {
            let Some(sa) = shaft_index(a.shaft) else {
                continue;
            };
            for (j, b) in mechanism.gears.iter().enumerate().skip(i + 1) {
                if a.layer == b.layer
                    && a.is_upright()
                    && b.is_upright()
                    && a.shaft != b.shaft
                    && !are_meshed(mechanism, a.id, b.id)
                    && let Some(sb) = shaft_index(b.shaft)
                {
                    layout.apart.push([i, j, sa, sb]);
                }
            }
            for (k, shaft) in mechanism.shafts.iter().enumerate() {
                if shaft_crosses(mechanism, shaft, a) {
                    layout.crossing.push([i, sa, k]);
                }
            }
        }
        layout
    }

    fn limits(&self, mechanism: &Mechanism) -> Vec<Limit> {
        let gear = |i: usize| &mechanism.gears[i];
        let touching = self.touching.iter().map(|&[a, b, sa, sb]| {
            let (ga, gb) = (gear(a), gear(b));
            let mut needed = reach(ga, gb).unwrap_or(Reach { distance: ga.pitch_radius() + gb.pitch_radius(), exact: true });
            let (from, to) = (&mechanism.shafts[sa], &mechanism.shafts[sb]);
            let closes_with_whole_teeth = matches!(ga.kind, GearKind::TimingPulley | GearKind::Sprocket);
            // Between two pinned shafts a tensioner takes up the rest.
            if !needed.exact && closes_with_whole_teeth && !(from.pinned && to.pinned) {
                let current = from.position.distance(to.position);
                needed = Reach { distance: fitting_distance(ga, gb, current), exact: true };
            }
            Limit { a: sa, b: sb, distance: needed.distance, exact: needed.exact, clearance: 0.0, module: ga.geometry.module }
        });
        let apart = self.apart.iter().map(|&[a, b, sa, sb]| {
            let module = gear(a).geometry.module.max(gear(b).geometry.module);
            Limit { a: sa, b: sb, distance: gear(a).outer_radius() + gear(b).outer_radius(), exact: false, clearance: CLEARANCE * module, module }
        });
        let crossing = self.crossing.iter().map(|&[index, sa, sb]| {
            let module = gear(index).geometry.module;
            Limit {
                a: sa,
                b: sb,
                distance: gear(index).outer_radius() + mechanism.shaft_radius(mechanism.shafts[sb].id),
                exact: false,
                clearance: CLEARANCE * module,
                module,
            }
        });
        apart.chain(crossing).chain(touching).collect()
    }

    /// Moves unpinned shafts and returns the worst remaining error in modules.
    pub(crate) fn solve(&self, mechanism: &mut Mechanism, iterations: usize) -> f64 {
        let limits = self.limits(mechanism);
        for _ in 0..iterations {
            let mut largest_move = 0.0_f64;
            for limit in &limits {
                let (a, b) = (&mechanism.shafts[limit.a], &mechanism.shafts[limit.b]);
                let (free_a, free_b) = (!a.pinned, !b.pinned);
                if !free_a && !free_b {
                    continue;
                }
                let distance = a.position.distance(b.position);
                let error = distance - (limit.distance + limit.clearance);
                if !limit.exact && error >= 0.0 {
                    continue;
                }
                // Coincident shafts have no direction; spread them deterministically.
                let angle = if distance > 1e-9 { a.position.angle_to(b.position) } else { limit.b as f64 };
                let share = if free_a && free_b { error / 2.0 } else { error };
                if free_a {
                    let position = &mut mechanism.shafts[limit.a].position;
                    *position = position.polar(share, angle);
                }
                if free_b {
                    let position = &mut mechanism.shafts[limit.b].position;
                    *position = position.polar(-share, angle);
                }
                largest_move = largest_move.max(share.abs() / limit.module);
            }
            if largest_move < 1e-9 {
                break;
            }
        }
        limits
            .iter()
            .map(|limit| {
                let distance = mechanism.shafts[limit.a].position.distance(mechanism.shafts[limit.b].position);
                let error = (distance - limit.distance) / limit.module;
                if limit.exact { error.abs() } else { (-error).max(0.0) }
            })
            .fold(0.0, f64::max)
    }

    /// Meshing gear pairs whose shafts are both pinned: `[gear a, gear b]`
    /// with the distance they must bridge.
    pub(crate) fn pinned_meshes(&self, mechanism: &Mechanism) -> Vec<([usize; 2], f64)> {
        self.touching
            .iter()
            .filter(|t| mechanism.shafts[t[2]].pinned && mechanism.shafts[t[3]].pinned)
            .map(|t| {
                let distance = mechanism.shafts[t[2]].position.distance(mechanism.shafts[t[3]].position);
                ([t[0], t[1]], distance)
            })
            .collect()
    }
}

/// Keeps all gears and only moves free shafts. Returns `false`, leaving the
/// mechanism untouched, when no arrangement was found.
pub fn relayout(mechanism: &mut Mechanism) -> bool {
    let mut moved = mechanism.clone();
    // Input shafts anchor the drawing when the user pinned nothing.
    let anchors = anchor_inputs(&mut moved);
    let fits = Layout::new(&moved).solve(&mut moved, 5000) < DISTANCE_TOLERANCE / 2.0;
    release(&mut moved, &anchors);
    if fits {
        *mechanism = moved;
    }
    fits
}

/// Pins the first unpinned shaft of a mechanism without pins, so solving does
/// not drift. Returns the shafts to release afterwards.
pub(crate) fn anchor_inputs(mechanism: &mut Mechanism) -> Vec<usize> {
    if mechanism.shafts.is_empty() || mechanism.shafts.iter().any(|s| s.pinned) {
        return Vec::new();
    }
    mechanism.shafts[0].pinned = true;
    vec![0]
}

pub(crate) fn release(mechanism: &mut Mechanism, anchors: &[usize]) {
    for &i in anchors {
        mechanism.shafts[i].pinned = false;
    }
}

/// Moves one shaft; the others follow so that gears keep meshing.
pub fn move_shaft(mechanism: &mut Mechanism, index: usize, position: Point) -> bool {
    let mut moved = mechanism.clone();
    moved.shafts[index].position = position;
    moved.shafts[index].pinned = true;
    let fits = relayout(&mut moved);
    if fits {
        *mechanism = moved;
    }
    fits
}
