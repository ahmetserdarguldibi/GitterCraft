//! Placement for drive types that require Kraftburg's own CAD generator.
use gear_cad::{
    Part, Placement,
    shapes::{self, Shape},
    step,
};
use gear_core::{GearKind as K, Motion, Point, Project, kind::cones, kinematics::planet_poses, space::cross};
use std::f64::consts::{FRAC_PI_2, PI};

pub fn special(p: &Project) -> bool {
    p.mechanism.gears.iter().any(|g| {
        !matches!(g.kind, K::Cylindrical | K::Ring | K::Herringbone)
            || g.sizes.hub.is_some()
            || g.sizes.web.is_some()
            || g.sizes.holes.is_some()
            || (g.kind == K::Ring && g.geometry.profile_shift != 0.)
    })
}
pub fn generate(p: &Project) -> Result<String, String> {
    let m = &p.mechanism;
    let motion = Motion::solve(m, &p.spec);
    let layers = m.layer_positions();
    let mut parts = Vec::new();
    let about = |axis: [f64; 3], zero: [f64; 3], angle: f64, origin: [f64; 3]| {
        let side = cross(axis, zero);
        let (s, c) = angle.sin_cos();
        let x = std::array::from_fn(|i| zero[i] * c + side[i] * s);
        let y = std::array::from_fn(|i| side[i] * c - zero[i] * s);
        Placement { axes: [x, y, axis].map(|v| m.turn.apply(v)), origin: m.turn.apply(origin) }
    };
    for g in &m.gears {
        let at = m.gear_position(g.id).ok_or("Missing gear centre")?;
        let z = *layers.get(&g.layer).ok_or("Missing gear layer")?;
        let angle = motion.gear_angle(m, g.id, 0.);
        let upright = |a: Point, t| about([0., 0., 1.], [1., 0., 0.], t, [a.x, a.y, z]);
        let driver = || m.meshes.iter().find(|e| e.driven == g.id).and_then(|e| m.gear(e.driver)).ok_or("Missing pinion");
        let body = m.body(g);
        let mut shape = Shape { kind: g.kind, geometry: g.geometry, width: g.face_width, bore: body.bore, extra: 0., rim: g.rim(), disc: body.disc };
        let place = match g.kind {
            K::BevelPinion { above } => {
                let wheel = m.meshes.iter().find(|e| e.driver == g.id).and_then(|e| m.gear(e.driven)).ok_or("Missing bevel wheel")?;
                let pair = cones(g, wheel);
                shape.extra = pair.angles[0];
                let side = if above { 1. } else { -1. };
                about([0., 0., -side], [1., 0., 0.], -side * angle, [at.x, at.y, z + side * pair.height(0)])
            }
            K::BevelWheel { above } => {
                let w = m.lying_wheel(g.id).ok_or("Missing wheel axis")?;
                shape.extra = cones(driver()?, g).angles[1];
                let (s, c) = w.tilt.sin_cos();
                let zero = [-s * w.axis.cos(), -s * w.axis.sin(), c].map(|v| if above { v } else { -v });
                about(w.direction().map(|v| -v), zero, -angle, [w.center.x, w.center.y, z + w.rise[0]])
            }
            K::Worm { .. } => {
                shape.extra = g.pitch_radius();
                upright(at, angle)
            }
            K::WormWheel => {
                let w = m.lying_wheel(g.id).ok_or("Missing worm axis")?;
                let worm = driver()?;
                let lead = gear_analysis::strength::lead_angle(worm);
                shape.extra = if matches!(worm.kind, K::Worm { left_hand: true, .. }) { -lead } else { lead };
                about([w.axis.cos(), w.axis.sin(), 0.], [w.axis.sin(), -w.axis.cos(), 0.], angle, [w.center.x, w.center.y, z])
            }
            K::Rack => {
                let a = driver()?;
                let line = m.gear_position(a.id).ok_or("Missing rack pinion")?.angle_to(at);
                let pitch = PI * g.geometry.module;
                let phase = a.pitch_radius() * (motion.gear_angle(m, a.id, 0.) - line) + f64::from(g.geometry.teeth % 2) * pitch / 2.;
                let stroke = f64::from((g.geometry.teeth / 2).max(1)) * pitch;
                let shift = (phase.rem_euclid(pitch) + stroke / 2.).rem_euclid(stroke) - stroke / 2.;
                upright(at.polar(shift, line + FRAC_PI_2), line + FRAC_PI_2)
            }
            K::PlanetSet { planets: 2..=12 } => {
                let sun = driver()?;
                if g.geometry.teeth <= sun.geometry.teeth + 1 {
                    return Err("Planetary tooth counts do not fit".into());
                }
                let places = planet_poses(sun, g, motion.gear_angle(m, sun.id, 0.), angle);
                let orbit = (sun.pitch_radius() + g.pitch_radius()) / 2.;
                let carrier = Shape { extra: orbit, ..shape };
                let mut planet = Shape { kind: K::Cylindrical, bore: shapes::pin_radius(&carrier), ..shape };
                planet.geometry.teeth = (g.geometry.teeth - sun.geometry.teeth) / 2;
                parts.push(Part {
                    name: "Planet".into(),
                    body: shapes::element(&planet).ok_or("Invalid planet")?,
                    places: places.planets.into_iter().map(|(dir, own)| upright(at.polar(orbit, dir), own)).collect(),
                });
                parts.push(Part {
                    name: "Carrier".into(),
                    body: shapes::carrier(&carrier).ok_or("Invalid carrier")?,
                    places: vec![upright(at, angle)],
                });
                upright(at, places.ring)
            }
            K::Ring => {
                shape.extra = 1.;
                upright(at, angle)
            }
            K::Cylindrical | K::Herringbone => upright(at, angle),
            _ => return Err("Unsupported Kraftburg drive".into()),
        };
        parts.push(Part { name: g.name.clone(), body: shapes::element(&shape).ok_or("Invalid gear body")?, places: vec![place] });
    }
    if parts.is_empty() || parts.iter().any(|part| !part.body.is_closed()) {
        return Err("Kraftburg returned an open shell".into());
    }
    Ok(step::assembly("Kraftburg", &parts))
}

#[cfg(test)]
mod tests {
    use super::*;
    use gear_core::{Drive, Material};
    #[test]
    fn generated_drives_are_closed() {
        for drive in [Drive::Bevel, Drive::Worm, Drive::Planetary, Drive::Rack] {
            let rpm = match drive {
                Drive::Worm => 75.,
                Drive::Planetary => 375.,
                Drive::Rack => 1500.,
                _ => 750.,
            };
            let candidates = crate::design(1500., rpm, 100., Material::Steel, drive, None, Some(2.)).unwrap();
            let p = crate::read(&candidates[0].to_json().unwrap()).unwrap();
            assert!(special(&p));
            assert!(generate(&p).unwrap().contains("ISO-10303-21"));
        }
    }
}

/// A shaft spans all of its wheels. The two end extensions are one radius each.
pub struct Axle {
    pub diameter: f64,
    pub base: [f64; 3],
    pub axis: [f64; 3],
    pub length: f64,
}
pub fn axle(p: &Project, id: gear_core::ShaftId, with_case: bool) -> Option<Axle> {
    let m = &p.mechanism;
    let s = m.shaft(id)?;
    if s.axis_only {
        return None;
    }
    let layers = m.layer_positions();
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    let r = m.shaft_radius(id);
    for g in m.gears.iter().filter(|g| g.shaft == id) {
        let mid = layers.get(&g.layer)?;
        if g.kind == K::Ring || m.body(g).bore + 1e-7 < r {
            return None;
        }
        lo = lo.min(mid - g.face_width / 2.);
        hi = hi.max(mid + g.face_width / 2.);
    }
    if !lo.is_finite() || r <= 0. {
        return None;
    }
    if with_case {
        let [bottom, top] = case_bounds(p)?;
        lo = bottom[2];
        hi = top[2];
    }
    Some(Axle {
        diameter: 2. * r,
        base: m.turn.apply([s.position.x, s.position.y, lo - r]),
        axis: m.turn.apply([0., 0., 1.]),
        length: hi - lo + 2. * r,
    })
}

pub const GAP: f64 = 2.;
pub const WALL: f64 = 3.;
pub fn case_bounds(p: &Project) -> Option<[[f64; 3]; 2]> {
    gear_analysis::mechanical::shell_bounds(&p.mechanism, GAP, WALL)
}
pub fn housing(p: &Project) -> Result<String, String> {
    let [lo, hi] = case_bounds(p).ok_or("Housing requires parallel external cylindrical gears")?;
    let m = &p.mechanism;
    let holes = m.shafts.iter().filter(|s| !s.axis_only).map(|s| [s.position.x, s.position.y, m.shaft_radius(s.id) + 0.2]).collect::<Vec<_>>();
    let parts = gear_cad::housing::parts(lo, hi, WALL, &holes, m.turn)?;
    if parts.iter().any(|part| !part.body.is_closed()) {
        return Err("Open housing body".into());
    }
    Ok(step::assembly("Kraftburg housing", &parts))
}
#[test]
fn reducer_with_case() {
    let variants = crate::design(1500., 750., 120., gear_core::Material::Steel, gear_core::Drive::Spur, None, Some(2.)).unwrap();
    let p = &variants[0];
    assert!(housing(p).unwrap().contains("ISO-10303-21"));
}
