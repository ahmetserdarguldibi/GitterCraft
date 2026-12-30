//! Directions of the shafts in space.
//!
//! Shafts that turn each other through parallel gears, belts or chains always stay
//! parallel. They share the drawing plane, and the whole plane can be turned with
//! [`Turn`]. Only the shaft of a bevel or worm wheel has a direction of its own.
//! World X points right, Y up and Z towards the viewer.

use std::f64::consts::{FRAC_PI_2, PI};

use gear_geometry::Point;
use serde::{Deserialize, Serialize};

use crate::{
    GearKind, Mechanism, ShaftId,
    kind::{bevel_fits, comfortable_distance},
};

pub type V3 = [f64; 3];

pub const AXES: [V3; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// Directions closer than this count as equal, in radians.
const SAME: f64 = 1e-6;

pub fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

/// `None` for a vector without a direction.
pub fn unit(v: V3) -> Option<V3> {
    let length = dot(v, v).sqrt();
    (length > 1e-9 && length.is_finite()).then(|| v.map(|x| x / length))
}

/// Angle between two unit vectors, 0 to pi.
pub fn angle_between(a: V3, b: V3) -> f64 {
    let c = cross(a, b);
    dot(c, c).sqrt().atan2(dot(a, b))
}

/// A rotation, stored as a unit quaternion `[w, x, y, z]`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(transparent)]
pub struct Turn([f64; 4]);

impl Default for Turn {
    fn default() -> Self {
        Self([1.0, 0.0, 0.0, 0.0])
    }
}

impl Turn {
    pub fn is_none(&self) -> bool {
        *self == Self::default()
    }

    pub fn is_valid(&self) -> bool {
        (self.0.iter().map(|v| v * v).sum::<f64>() - 1.0).abs() < 1e-6
    }

    fn normalized(q: [f64; 4]) -> Self {
        let length = q.iter().map(|v| v * v).sum::<f64>().sqrt();
        let q = q.map(|v| v / length);
        // Rounding must not leave a drawing that is almost level.
        if q[1..].iter().all(|v| v.abs() < 1e-9) { Self::default() } else { Self(q) }
    }

    /// The rotation that takes X, Y and Z to these perpendicular unit vectors.
    pub fn from_axes(axes: [V3; 3]) -> Self {
        let m = |row: usize, column: usize| axes[column][row];
        // Four times the products of each component with the others; the row of the
        // largest component is the exact one.
        let rows = [
            [1.0 + m(0, 0) + m(1, 1) + m(2, 2), m(2, 1) - m(1, 2), m(0, 2) - m(2, 0), m(1, 0) - m(0, 1)],
            [m(2, 1) - m(1, 2), 1.0 + m(0, 0) - m(1, 1) - m(2, 2), m(0, 1) + m(1, 0), m(0, 2) + m(2, 0)],
            [m(0, 2) - m(2, 0), m(0, 1) + m(1, 0), 1.0 - m(0, 0) + m(1, 1) - m(2, 2), m(1, 2) + m(2, 1)],
            [m(1, 0) - m(0, 1), m(0, 2) + m(2, 0), m(1, 2) + m(2, 1), 1.0 - m(0, 0) - m(1, 1) + m(2, 2)],
        ];
        let best = (0..4).max_by(|&a, &b| rows[a][a].total_cmp(&rows[b][b])).unwrap_or(0);
        Self::normalized(rows[best])
    }

    pub fn apply(&self, v: V3) -> V3 {
        let [w, x, y, z] = self.0;
        let q = [x, y, z];
        let t = cross(q, v).map(|c| 2.0 * c);
        let u = cross(q, t);
        std::array::from_fn(|i| v[i] + w * t[i] + u[i])
    }

    pub fn undo(&self, v: V3) -> V3 {
        let [w, x, y, z] = self.0;
        Self([w, -x, -y, -z]).apply(v)
    }

    /// This rotation followed by the shortest one that takes `from` to `to`.
    fn then_between(&self, from: V3, to: V3) -> Self {
        let axis = cross(from, to);
        let [bw, bx, by, bz] = if dot(from, to) < -1.0 + 1e-12 {
            // Half a turn about anything perpendicular.
            let [x, y, z] = perpendicular(from);
            [0.0, x, y, z]
        } else {
            [1.0 + dot(from, to), axis[0], axis[1], axis[2]]
        };
        let [aw, ax, ay, az] = self.0;
        Self::normalized([
            bw * aw - bx * ax - by * ay - bz * az,
            bw * ax + bx * aw + by * az - bz * ay,
            bw * ay - bx * az + by * aw + bz * ax,
            bw * az + bx * ay - by * ax + bz * aw,
        ])
    }
}

/// Some unit vector perpendicular to `v`.
pub fn perpendicular(v: V3) -> V3 {
    let least = (0..3).min_by(|&a, &b| v[a].abs().total_cmp(&v[b].abs())).unwrap_or(0);
    unit(cross(v, AXES[least])).unwrap_or(AXES[0])
}

/// What the direction of a shaft should become. Angles are in radians, 0 to pi.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Aim {
    Direction(V3),
    /// Angle to a fixed direction.
    ToAxis(V3, f64),
    /// Angle to another shaft, which keeps its direction.
    ToShaft(ShaftId, f64),
}

#[derive(Clone, Copy, Debug, PartialEq, thiserror::Error)]
pub enum AimError {
    #[error("Bağımsız aktarımın mil yönleri sabittir.")]
    FixedFrame,
    #[error("bu parçanın dönen bir mili yok")]
    NoShaft,
    #[error(
        "bu iki mil paralel dişli, kayış ya da zincirle bağlı olduğu için hep paralel kalır; aralarına açı vermek için konik dişli ya da sonsuz vida kullanın"
    )]
    Parallel,
    #[error("sonsuz vida çarkının mili vidanın miline hep dik kalır; bu yön o kurala uymuyor")]
    WormIsSquare,
    #[error("bu konik dişliler bu açıda birbirini kavrayamaz; aralarındaki açı {least:.0}° ile {most:.0}° arasında olmalı")]
    Bevel { least: f64, most: f64 },
}

impl Mechanism {
    /// The wheel whose shaft lies in the drawing plane or is tilted out of it.
    fn wheel_on(&self, shaft: ShaftId) -> Option<&crate::Gear> {
        self.gears.iter().find(|g| g.shaft == shaft && self.lying_wheel(g.id).is_some())
    }

    /// Unit vector along the shaft, towards the free end of a bevel or worm wheel
    /// shaft. `None` for a rack, which has no shaft.
    pub fn shaft_direction(&self, shaft: ShaftId) -> Option<V3> {
        self.shaft(shaft)?;
        if self.gears.iter().any(|g| g.shaft == shaft && g.kind == GearKind::Rack) {
            return None;
        }
        if let Some(p) = self.shaft(shaft)?.mounted {
            return Some(self.shaft_turn(shaft).apply(p.axis));
        }
        if let Some(p) = self.shaft(shaft)?.standalone {
            return Some(self.shaft_turn(shaft).apply(p.axis));
        }
        let own = self.wheel_on(shaft).and_then(|g| self.lying_wheel(g.id)).map_or(AXES[2], |wheel| wheel.direction());
        Some(self.shaft_turn(shaft).apply(own))
    }

    /// Angle between two shafts, 0 to pi. Between a bevel wheel and the shafts
    /// parallel to its pinion it is measured at the apex, as is usual.
    pub fn shaft_angle(&self, a: ShaftId, b: ShaftId) -> Option<f64> {
        Some(angle_between(self.direction_beside(a, b)?, self.direction_beside(b, a)?))
    }

    /// Direction of `shaft` for its angle to `other`. A shaft perpendicular to the
    /// drawing plane has two ends; the one with the bevel pinion counts.
    fn direction_beside(&self, shaft: ShaftId, other: ShaftId) -> Option<V3> {
        let direction = self.shaft_direction(shaft)?;
        let pinion_below = self.wheel_on(other).is_some_and(|g| g.kind == GearKind::BevelWheel { above: false });
        Some(if pinion_below && self.wheel_on(shaft).is_none() { direction.map(|v| -v) } else { direction })
    }
}

/// Turns a shaft in space. Shafts parallel to it, with everything on them, turn
/// along; a bevel or worm wheel swings around its driver alone. On error nothing
/// changes.
pub fn aim_shaft(mechanism: &mut Mechanism, shaft: ShaftId, aim: Aim) -> Result<(), AimError> {
    if mechanism.frame(shaft).is_some() {
        return Err(AimError::FixedFrame);
    }
    let current = mechanism.shaft_direction(shaft).ok_or(AimError::NoShaft)?;
    if mechanism.shaft(shaft).is_some_and(|s| s.standalone.is_some()) {
        let target = match aim {
            Aim::Direction(v) => v,
            Aim::ToAxis(axis, angle) => around(unit(axis).ok_or(AimError::NoShaft)?, angle, current, 0.0),
            Aim::ToShaft(id, angle) => around(mechanism.shaft_direction(id).ok_or(AimError::NoShaft)?, angle, current, 0.0),
        };
        let axis = mechanism.turn.undo(unit(target).ok_or(AimError::NoShaft)?);
        mechanism.shaft_mut(shaft).unwrap().standalone.as_mut().unwrap().axis = axis;
        return Ok(());
    }
    let mut turned = mechanism.clone();
    let swings = mechanism.wheel_on(shaft).is_some();
    match aim {
        Aim::Direction(to) => {
            let to = unit(to).ok_or(AimError::NoShaft)?;
            if swings {
                swing(&mut turned, shaft, to)?;
            } else {
                turned.turn = turned.turn.then_between(current, to);
            }
        }
        Aim::ToAxis(axis, angle) => {
            let axis = unit(axis).ok_or(AimError::NoShaft)?;
            if swings {
                swing_to_angle(&mut turned, shaft, axis, angle)?;
            } else {
                let to = around(axis, angle, current, 0.0);
                turned.turn = turned.turn.then_between(current, to);
            }
        }
        Aim::ToShaft(other, angle) => {
            let beside = |a, b| mechanism.direction_beside(a, b).ok_or(AimError::NoShaft);
            let (fixed, current) = (beside(other, shaft)?, beside(shaft, other)?);
            if swings {
                swing_to_angle(&mut turned, shaft, fixed, angle)?;
            } else if mechanism.wheel_on(other).is_some() {
                let to = around(fixed, angle, current, 0.0);
                turned.turn = turned.turn.then_between(current, to);
                // The other shaft stays where it was while everything else turns.
                swing(&mut turned, other, fixed)?;
            } else if angle.abs() > SAME {
                return Err(AimError::Parallel);
            }
        }
    }
    *mechanism = turned;
    Ok(())
}

/// Direction at `angle` from `axis`, `aside` radians around it from `current`.
fn around(axis: V3, angle: f64, current: V3, aside: f64) -> V3 {
    let along = dot(axis, current);
    let across = unit(std::array::from_fn(|i| current[i] - along * axis[i])).unwrap_or_else(|| perpendicular(axis));
    let third = cross(axis, across);
    let (sin, cos) = angle.sin_cos();
    let (s, c) = aside.sin_cos();
    std::array::from_fn(|i| cos * axis[i] + sin * (c * across[i] + s * third[i]))
}

/// Points the shaft of a bevel or worm wheel in a world direction.
fn swing(mechanism: &mut Mechanism, shaft: ShaftId, to: V3) -> Result<(), AimError> {
    let id = mechanism.wheel_on(shaft).ok_or(AimError::NoShaft)?.id;
    let wheel = mechanism.lying_wheel(id).ok_or(AimError::NoShaft)?;
    let (Some(driver), Some(driven), Some(from)) =
        (mechanism.gear(wheel.driver).cloned(), mechanism.gear(id).cloned(), mechanism.gear_position(wheel.driver))
    else {
        return Err(AimError::NoShaft);
    };
    let [x, y, z] = mechanism.turn.undo(to);
    let tilt = z.clamp(-1.0, 1.0).asin();
    let heading = if x.hypot(y) > 1e-9 { y.atan2(x) } else { wheel.axis };
    let position = if driven.kind == GearKind::WormWheel {
        if tilt.abs() > SAME {
            return Err(AimError::WormIsSquare);
        }
        let side = heading + FRAC_PI_2;
        let center = from.polar(driver.pitch_radius() + driven.pitch_radius(), side);
        center.polar(wheel.length(), heading)
    } else {
        let tilt = if tilt.abs() < SAME { 0.0 } else { tilt };
        let mut tilted = driven;
        tilted.tilt = tilt;
        if !bevel_fits(&driver, &tilted) {
            let (least, most) = bevel_range(&driver, &tilted);
            return Err(AimError::Bevel { least, most });
        }
        let now = from.distance(mechanism.gear_position(id).unwrap_or_default());
        let length = now.max(comfortable_distance(&driver, &tilted));
        if let Some(gear) = mechanism.gear_mut(id) {
            gear.tilt = tilt;
        }
        from.polar(length, heading)
    };
    place(mechanism, shaft, position);
    Ok(())
}

fn place(mechanism: &mut Mechanism, shaft: ShaftId, position: Point) {
    if let Some(shaft) = mechanism.shaft_mut(shaft) {
        shaft.position = position;
    }
}

/// Smallest and largest angle between the shafts, in whole degrees, that the
/// teeth of a bevel pair allow.
fn bevel_range(driver: &crate::Gear, driven: &crate::Gear) -> (f64, f64) {
    let mut trial = driven.clone();
    let mut fitting = (-89..=89).map(f64::from).filter(|tilt| {
        trial.tilt = tilt.to_radians();
        bevel_fits(driver, &trial)
    });
    let first = fitting.next().unwrap_or(0.0);
    let last = fitting.last().unwrap_or(first);
    let above = driver.kind == (GearKind::BevelPinion { above: true });
    let angle = |tilt: f64| if above { 90.0 - tilt } else { 90.0 + tilt };
    let (a, b) = (angle(first), angle(last));
    (a.min(b), a.max(b))
}

/// Brings a wheel shaft to an angle to a fixed direction with the smallest swing
/// that its teeth allow.
fn swing_to_angle(mechanism: &mut Mechanism, shaft: ShaftId, axis: V3, angle: f64) -> Result<(), AimError> {
    let current = mechanism.shaft_direction(shaft).ok_or(AimError::NoShaft)?;
    let wheel = mechanism.wheel_on(shaft).ok_or(AimError::NoShaft)?;
    if wheel.kind == GearKind::WormWheel {
        // Only the direction within the drawing plane is free.
        let [x, y, z] = mechanism.turn.undo(axis);
        let flat = x.hypot(y);
        let wanted = angle.cos();
        if flat < 1e-9 {
            return if (angle - FRAC_PI_2).abs() < SAME && z != 0.0 { Ok(()) } else { Err(AimError::WormIsSquare) };
        }
        if wanted.abs() > flat + 1e-9 {
            return Err(AimError::WormIsSquare);
        }
        let away = (wanted / flat).clamp(-1.0, 1.0).acos();
        let middle = y.atan2(x);
        let nearest = [middle + away, middle - away]
            .map(|a| mechanism.turn.apply([a.cos(), a.sin(), 0.0]))
            .into_iter()
            .min_by(|a, b| angle_between(*a, current).total_cmp(&angle_between(*b, current)))
            .unwrap_or(current);
        return swing(mechanism, shaft, nearest);
    }
    let first = swing(mechanism, shaft, around(axis, angle, current, 0.0));
    if first.is_ok() {
        return first;
    }
    for step in 1..=180 {
        for side in [1.0, -1.0] {
            let aside = side * PI * f64::from(step) / 180.0;
            if swing(mechanism, shaft, around(axis, angle, current, aside)).is_ok() {
                return Ok(());
            }
        }
    }
    first
}

impl Mechanism {
    /// Mounted shafts keep their physical cylinder, including the axial position.
    /// Reject placements where the geometry's axis or axial seat leaves that cylinder.
    pub fn mounts_fit(&self) -> bool {
        if self.shafts.iter().any(|s| s.frame.is_some_and(|f| !f.turn.is_valid() || self.frame(f.anchor) != Some(f) || s.standalone.is_some()))
            || self.meshes.iter().any(|mesh| self.pair(*mesh).is_some_and(|(a, b)| self.frame(a.shaft) != self.frame(b.shaft)))
        {
            return false;
        }
        if self.shafts.iter().all(|s| s.mounted.is_none()) {
            return true;
        }
        const EPS: f64 = 1e-6;
        let layers = self.layer_positions();
        let norm = |x: V3| dot(x, x).sqrt();
        self.gears.iter().all(|g| {
            let Some(s) = self.shaft(g.shaft) else {
                return false;
            };
            let Some(p) = s.mounted else { return true };
            let z = layers[&g.layer];
            if let Some(w) = self.lying_wheel(g.id) {
                let center = [w.center.x, w.center.y, z + w.rise[0]];
                let delta = std::array::from_fn(|i| center[i] - p.center[i]);
                return norm(cross(w.direction(), p.axis)) <= EPS
                    && norm(cross(delta, p.axis)) <= EPS
                    && norm(delta) + g.length() / 2. <= p.length / 2. + EPS;
            }
            let [l, h] = if matches!(g.kind, GearKind::PlanetSet { .. }) {
                [z + 0.525 * g.face_width, z + 0.75 * g.face_width]
            } else {
                self.upright_extent(g, z)
            };
            p.axis[0].hypot(p.axis[1]) <= EPS
                && (s.position.x - p.center[0]).hypot(s.position.y - p.center[1]) <= EPS
                && l >= p.center[2] - p.length / 2. - EPS
                && h <= p.center[2] + p.length / 2. + EPS
        })
    }
}
