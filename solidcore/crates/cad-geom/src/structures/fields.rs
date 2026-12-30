//! Sketch-driven fields. No intermediate boundary representation.
use super::{Output, Point, Volume, build};
use crate::{
    Aabb3, det,
    path::{PathSpan, rotate_about},
    plane_geom::PlaneGeom,
    profile::{Region2Geom, Seg2Geom},
    vec_geom::Vec3Geom,
};
use cad_values::{Plane, Region2, Vec2, Vec3};
use std::f64::consts::TAU;
/// Far enough past each corner to cover a through cut.
pub fn reach(plane: &Plane, body: &Volume) -> f64 {
    let b = body.bounds;
    let mut d: f64 = 0.;
    for x in [b.min.x, b.max.x] {
        for y in [b.min.y, b.max.y] {
            for z in [b.min.z, b.max.z] {
                d = d.max(plane.height(Vec3::new(x, y, z)).abs());
            }
        }
    }
    d
}

/// Draft the signed profile by the slope on each side of its sketch.
pub fn draft(
    plane: &Plane,
    regions: &[Region2],
    interval: [f64; 2],
    angles: [f64; 2],
    offset: f64,
    step: f64,
    ram: Option<u64>,
) -> Product {
    let [a, b] = interval;
    if angles.iter().any(|v| !v.is_finite() || v.abs() >= TAU / 4.) {
        return Err("Invalid grid taper angle");
    }
    let [left, right] = angles.map(det::tan);
    let radius = (left * a.abs()).max(right * b.abs()).max(0.);
    let mut bounds = Aabb3::EMPTY;
    corners(plane, regions, |p| {
        for h in interval {
            include(&mut bounds, p + plane.normal() * (offset + h), radius);
        }
    });
    let field = |p: Point| {
        let p = Vec3::from(p);
        let h = plane.height(p) - offset;
        let slope = if h * a > 0. { left } else { right };
        (section(regions, plane.to_local(p)) + slope * h.abs())
            .min(h - a.min(b))
            .min(a.max(b) - h)
    };
    build(bounds, &[], step, ram, Some(&field), |_, _| None)
}

/// Evaluate the oriented block in its local frame.
pub fn block(
    low: Vec3,
    size: Vec3,
    pivot: Vec3,
    turn: &crate::affine::Matrix,
    inverse: &crate::affine::Matrix,
    step: f64,
    ram: Option<u64>,
) -> Product {
    let mapped = |m: &crate::affine::Matrix, p: Vec3| {
        let d = p - pivot;
        pivot + Vec3::from(crate::affine::apply_point(m, [d.x, d.y, d.z]))
    };
    let b = Aabb3 {
        min: low,
        max: low + size,
    }
    .image_bounds(|p| mapped(turn, p));
    let field = |p: Point| {
        let d = mapped(inverse, Vec3::from(p)) - low;
        d.x.min(size.x - d.x)
            .min(d.y.min(size.y - d.y))
            .min(d.z.min(size.z - d.z))
    };
    build(b, &[], step, ram, Some(&field), |_, _| None)
}

type Product = Result<(Volume, Output), &'static str>;

fn distance(r: &Region2, q: Vec2) -> f64 {
    let d = r
        .loops()
        .flat_map(|l| &l.segs)
        .map(|s| s.distance_to(q))
        .fold(f64::INFINITY, f64::min);
    if r.contains(q) { d } else { -d }
}
fn section(regions: &[Region2], q: Vec2) -> f64 {
    regions
        .iter()
        .map(|r| distance(r, q))
        .fold(f64::NEG_INFINITY, f64::max)
}
fn corners(plane: &Plane, regions: &[Region2], mut visit: impl FnMut(Vec3)) {
    for seg in regions.iter().flat_map(|r| &r.outer.segs) {
        let b = seg.bounds();
        for x in [b.min.x, b.max.x] {
            for y in [b.min.y, b.max.y] {
                visit(plane.to_world(Vec2::new(x, y)));
            }
        }
    }
}
fn include(b: &mut Aabb3, p: Vec3, r: f64) {
    let pad = Vec3::new(r, r, r);
    b.add(p - pad);
    b.add(p + pad);
}

/// Turn a planar profile about an in-plane axis, with signed angular caps.
pub fn revolve(
    plane: &Plane,
    regions: &[Region2],
    origin: Vec3,
    axis: Vec3,
    angles: [f64; 2],
    step: f64,
    ram: Option<u64>,
) -> Product {
    let axis = axis.normalized().ok_or("Invalid revolution axis")?;
    let radial = plane
        .normal()
        .cross(axis)
        .normalized()
        .ok_or("Axis must lie in sketch")?;
    let [start, sweep] = angles;
    let mut b = Aabb3::EMPTY;
    corners(plane, regions, |p| {
        let c = origin + axis * (p - origin).dot(axis);
        let r = (p - c).len();
        let width = |v: f64| r * (1. - v * v).max(0.).sqrt();
        let pad = Vec3::new(width(axis.x), width(axis.y), width(axis.z));
        b.add(c - pad);
        b.add(c + pad);
    });
    let field = |p: Point| {
        let delta = Vec3::from(p) - origin;
        let c = origin + axis * delta.dot(axis);
        let arm = Vec3::from(p) - c;
        let r = arm.len();
        let side = |u: Vec3| {
            let inside = section(regions, plane.to_local(c + u * r));
            if sweep.abs() >= TAU - 1e-9 {
                return inside;
            }
            let angle = det::atan2(arm.dot(axis.cross(u)), arm.dot(u));
            let offset = (angle - start - sweep * 0.5 + TAU * 0.5).rem_euclid(TAU) - TAU * 0.5;
            let gap = sweep.abs() * 0.5 - offset.abs();
            inside.min(r * det::sin(gap.clamp(-TAU * 0.25, TAU * 0.25)))
        };
        side(radial).max(side(-radial))
    };
    build(b, &[], step, ram, Some(&field), |_, _| None)
}

/// Interpolate signed sections in their moving centroid frames.
pub fn loft(sections: &[(Plane, Region2)], step: f64, ram: Option<u64>) -> Product {
    let mut b = Aabb3::EMPTY;
    let mut spans = Vec::new();
    for (plane, r) in sections {
        corners(plane, std::slice::from_ref(r), |p| b.add(p));
    }
    for pair in sections.windows(2) {
        let [(a, ra), (z, rz)] = pair else { continue };
        let ca = a.to_world(ra.centroid());
        let cz = z.to_world(rz.centroid());
        let direction = cz - ca;
        let da = a.normal().dot(direction);
        let dz = z.normal().dot(direction);
        if da.abs() < 1e-9 || dz.abs() < 1e-9 {
            return Err("Loft sections must be separated");
        }
        spans.push((a, ra, z, rz, direction, da, dz));
    }
    if spans.is_empty() {
        return Err("Loft needs two sections");
    }
    let field = |p: Point| {
        let p = Vec3::from(p);
        spans
            .iter()
            .map(|&(a, ra, z, rz, d, da, dz)| {
                let u = a.height(p) * da.signum();
                let v = -z.height(p) * dz.signum();
                let t = (u / da.abs()).clamp(0., 1.);
                let w = (v / dz.abs()).clamp(0., 1.);
                let mix = if t + w > 0. { t / (t + w) } else { 0. };
                let left = distance(ra, a.to_local(p - d * mix));
                let right = distance(rz, z.to_local(p + d * (1. - mix)));
                u.min(v).min(left * (1. - mix) + right * mix)
            })
            .fold(f64::NEG_INFINITY, f64::max)
    };
    build(b, &[], step, ram, Some(&field), |_, _| None)
}

/// Sweep a section with parallel-transported frames. Twist is in radians.
/// The first and last planes bound the path and internal joins use bisectors.
pub fn sweep(
    plane: &Plane,
    regions: &[Region2],
    path: &[PathSpan],
    twist: f64,
    scale: f64,
    step: f64,
    ram: Option<u64>,
) -> Product {
    let start = path.first().ok_or("Empty voxel path")?.start();
    let mut points = vec![start];
    for span in path {
        let added = span.points_after_start(step * 0.15);
        points
            .try_reserve(added.len())
            .map_err(|_| super::super::MEMORY)?;
        points.extend(added);
    }
    let mut segments = Vec::new();
    let mut length = 0.;
    let mut radius: f64 = 0.;
    corners(plane, regions, |p| radius = radius.max((p - start).len()));
    let mut b = Aabb3::EMPTY;
    let mut x = plane.x;
    let mut y = plane.y;
    let mut prev = plane.normal();
    let base = plane.to_local(start);
    for pair in points.windows(2) {
        let &[a, end] = pair else { continue };
        let Some(dir) = (end - a).normalized() else {
            continue;
        };
        if segments.is_empty() && prev.dot(dir) < 0. {
            prev = -prev;
        }
        let axis = prev.cross(dir);
        if let Some(n) = axis.normalized() {
            let alpha = det::atan2(axis.len(), prev.dot(dir));
            x = rotate_about(x, Vec3::ZERO, n, alpha);
            y = rotate_about(y, Vec3::ZERO, n, alpha);
        }
        let len = (end - a).len();
        let pad = radius * scale.max(1.);
        include(&mut b, a, pad);
        include(&mut b, end, pad);
        segments.push((a, dir, len, x, y, length));
        length += len;
        prev = dir;
    }
    if length <= 0. || scale <= 0. {
        return Err("Invalid sweep path or end scale");
    }
    let field = |p: Point| {
        let p = Vec3::from(p);
        let mut best = f64::INFINITY;
        let mut result = f64::NEG_INFINITY;
        for (i, &(a, d, len, x, y, along)) in segments.iter().enumerate() {
            let t = (p - a).dot(d);
            let local = t.clamp(0., len);
            let arm = p - a - d * local;
            if arm.len2() >= best {
                continue;
            }
            best = arm.len2();
            let fraction = (along + local) / length;
            let factor = 1. + (scale - 1.) * fraction;
            let delta = rotate_about(arm, Vec3::ZERO, d, -twist * fraction);
            let uv = base + Vec2::new(delta.dot(x), delta.dot(y)) * (1. / factor);
            result = section(regions, uv) * factor;
            if i == 0 {
                result = result.min(t);
            }
            if i + 1 == segments.len() {
                result = result.min(len - t);
            }
        }
        result
    };
    build(b, &[], step, ram, Some(&field), |_, _| None)
}
