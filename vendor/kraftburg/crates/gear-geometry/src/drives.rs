//! Geometry of internal gears, belts and chains.

use std::f64::consts::{PI, TAU};

use crate::{ADDENDUM, DEDENDUM, GearGeometry, Point, contact_points_on};

/// Radius of the inward pointing tooth tips of an internal gear.
pub fn ring_tip_radius(ring: &GearGeometry) -> f64 {
    ring.pitch_radius() - ring.module * (ADDENDUM - ring.profile_shift)
}

/// Radius at the bottom of the tooth spaces of an internal gear.
pub fn ring_root_radius(ring: &GearGeometry) -> f64 {
    ring.pitch_radius() + ring.module * (DEDENDUM + ring.profile_shift)
}

/// Tooth spaces of an internal gear as one closed outline: the ring is what lies
/// outside of it. Space zero faces +X.
pub fn ring_outline(ring: &GearGeometry, points_per_flank: usize, backlash: f64) -> Vec<Point> {
    crate::flatten(ring_outline_curves(ring, points_per_flank, backlash))
}

/// The same outline as smooth pieces; each ends where the next one starts.
pub fn ring_outline_curves(ring: &GearGeometry, points_per_flank: usize, backlash: f64) -> Vec<Vec<Point>> {
    // The spaces have the shape of external teeth with other tip and root circles.
    let radii = [ring_tip_radius(ring), ring.tip_radius(), ring_root_radius(ring)];
    ring.tooth_curves(points_per_flank, -backlash, radii)
}

/// Centre distance of a pinion inside a ring without profile shift.
pub fn internal_center_distance(pinion: &GearGeometry, ring: &GearGeometry) -> f64 {
    ring.pitch_radius() - pinion.pitch_radius()
}

/// Start and end of contact along the line of action, from the pitch point.
fn internal_contact(pinion: &GearGeometry, ring: &GearGeometry) -> Option<(f64, f64, f64)> {
    let alpha = pinion.transverse_angle();
    let along = |tip: f64, base: f64| (tip * tip - base * base).max(0.0).sqrt();
    let end = along(pinion.tip_radius(), pinion.base_radius()) - pinion.pitch_radius() * alpha.sin();
    let start = along(ring_tip_radius(ring), ring.base_radius()) - ring.pitch_radius() * alpha.sin();
    (start < end).then_some((alpha, start, end))
}

pub fn internal_contact_ratio(pinion: &GearGeometry, ring: &GearGeometry) -> Option<f64> {
    let (_, start, end) = internal_contact(pinion, ring)?;
    Some((end - start) / pinion.base_pitch())
}

/// Line of action and current contact points of a driving pinion in a ring.
pub fn internal_contact_points(
    pinion: &GearGeometry,
    pos_pinion: Point,
    angle: f64,
    ring: &GearGeometry,
    pos_ring: Point,
    driver_ccw: bool,
) -> Option<([Point; 2], Vec<Point>)> {
    let contact = internal_contact(pinion, ring)?;
    // The teeth meet on the side facing away from the ring centre.
    let axis = pos_ring.angle_to(pos_pinion);
    Some(contact_points_on(pinion, pos_pinion, angle, axis, contact, driver_ccw))
}

/// Direction from a pulley centre to the point where the strand on the left side
/// (seen from pulley 1 towards pulley 2) leaves it, relative to the centre line.
/// It is the same for both pulleys.
pub fn strand_angle(r1: f64, r2: f64, distance: f64) -> f64 {
    ((r1 - r2) / distance).clamp(-1.0, 1.0).acos()
}

/// Length of one straight strand.
pub fn strand_length(r1: f64, r2: f64, distance: f64) -> f64 {
    (distance * distance - (r1 - r2).powi(2)).max(0.0).sqrt()
}

/// Length of an open belt or chain in pitches. `z` are teeth, `r` pitch radii.
pub fn loop_pitches(z: [f64; 2], r: [f64; 2], distance: f64, pitch: f64) -> f64 {
    let angle = strand_angle(r[0], r[1], distance);
    2.0 * strand_length(r[0], r[1], distance) / pitch + z[0] * (TAU - 2.0 * angle) / TAU + z[1] * 2.0 * angle / TAU
}

/// Centre distance at which the loop has exactly `count` pitches.
pub fn distance_for_pitches(z: [f64; 2], r: [f64; 2], pitch: f64, count: f64) -> Option<f64> {
    let mut low = (r[0] - r[1]).abs().max(1e-9);
    let mut high = count * pitch;
    if loop_pitches(z, r, low, pitch) > count {
        return None;
    }
    for _ in 0..80 {
        let middle = (low + high) / 2.0;
        if loop_pitches(z, r, middle, pitch) < count {
            low = middle;
        } else {
            high = middle;
        }
    }
    Some((low + high) / 2.0)
}

/// Wrap angle on the smaller pulley.
pub fn smallest_wrap(r1: f64, r2: f64, distance: f64) -> f64 {
    PI - 2.0 * ((r1 - r2).abs() / distance).clamp(0.0, 1.0).asin()
}

/// Point of a belt or chain, `at` pitches after it leaves pulley 1 on the left
/// strand, and the direction from there to the outside of the loop.
pub fn loop_point(z: [f64; 2], r: [f64; 2], centers: [Point; 2], pitch: f64, at: f64) -> (Point, f64) {
    let distance = centers[0].distance(centers[1]);
    let line = centers[0].angle_to(centers[1]);
    let angle = strand_angle(r[0], r[1], distance);
    let straight = strand_length(r[0], r[1], distance) / pitch;
    let total = loop_pitches(z, r, distance, pitch);
    let around = z[1] * 2.0 * angle / TAU;
    let at = at.rem_euclid(total);
    let on_strand = |side: f64, from: usize, share: f64| {
        let ends = [from, 1 - from].map(|i| centers[i].polar(r[i], side));
        let point = Point::new(ends[0].x + (ends[1].x - ends[0].x) * share, ends[0].y + (ends[1].y - ends[0].y) * share);
        (point, side)
    };
    if at < straight {
        on_strand(line + angle, 0, at / straight)
    } else if at < straight + around {
        let side = line + angle - (at - straight) * TAU / z[1];
        (centers[1].polar(r[1], side), side)
    } else if at < 2.0 * straight + around {
        on_strand(line - angle, 1, (at - straight - around) / straight)
    } else {
        let side = line - angle - (at - 2.0 * straight - around) * TAU / z[0];
        (centers[0].polar(r[0], side), side)
    }
}
