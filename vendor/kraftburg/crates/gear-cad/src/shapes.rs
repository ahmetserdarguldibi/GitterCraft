//! Solid models of the parts, in the same local frames as the 3D view: the axis
//! is z and the middle of the part is at z = 0, unless stated otherwise.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use gear_core::{
    Gear, GearGeometry, GearKind, Point,
    body::Disc,
    kind::{CHAINS, Chain},
};
use gear_geometry::drives::{loop_point, ring_outline_curves, ring_root_radius, strand_angle};

use crate::body::{Contour, Loop, Segment, circle, turned};
use crate::{Body, V3};

/// Everything that decides the shape of a gear, pulley or carrier.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shape {
    pub kind: GearKind,
    pub geometry: GearGeometry,
    pub width: f64,
    pub bore: f64,
    /// Depends on the kind: cone angle of a bevel gear, helix of a worm wheel,
    /// pitch radius of a worm, side of the disc of a ring, orbit of a carrier.
    pub extra: f64,
    /// Material behind the teeth of a ring or rack.
    pub rim: f64,
    /// Web, hub and holes of a disc.
    pub disc: Option<Disc>,
}

/// Backlash of the teeth for each mm of module, shared with the 3D view.
pub const BACKLASH: f64 = 0.05;

/// Points on each flank; the splines through them follow the involute to about a
/// thousandth of a millimetre.
const FLANK_POINTS: usize = 12;

fn curves(curves: Vec<Vec<Point>>) -> Option<Contour> {
    let contour: Contour = curves.into_iter().map(|c| Segment::spline(c.into_iter().map(|p| [p.x, p.y, 0.0]).collect())).collect();
    (!contour.is_empty()).then_some(contour)
}

fn teeth(g: &GearGeometry) -> Option<Contour> {
    curves(g.outline_curves(FLANK_POINTS, BACKLASH * g.module))
}

fn at(contour: &Contour, z: f64) -> Contour {
    turned(contour, 0.0, z)
}

/// Turned part from `(radius, z)` points; the outside runs up, the inside down.
/// The shape gives the bore and the web; without it the part is solid.
fn turned_part(outside: &[(f64, f64)], shape: Option<&Shape>) -> Body {
    let mut body = Body::default();
    let loops: Vec<Loop> = outside.iter().map(|&(r, z)| body.contour(&circle([0.0; 2], r, z))).collect();
    for (k, pair) in outside.windows(2).enumerate() {
        let (low, high) = (&loops[k], &loops[k + 1]);
        if (pair[0].1 - pair[1].1).abs() > 1e-9 {
            body.wall(low, high, true);
        } else if pair[0].0 > pair[1].0 {
            body.round_cap(low, high, true, None);
        } else {
            body.round_cap(high, low, false, None);
        }
    }
    let (first, last) = (outside[0], outside[outside.len() - 1]);
    let (bottom, top) = (&loops[0], &loops[loops.len() - 1]);
    match shape {
        Some(s) => close_with_disc(&mut body, bottom, top, s, [first.1, last.1]),
        None => {
            body.cap(bottom, &[], false);
            body.cap(top, &[], true);
        }
    }
    body
}

/// Level faces from both outer ends to a straight bore.
fn close_with_bore(body: &mut Body, bottom: &Loop, top: &Loop, r: f64, z: [f64; 2]) {
    let low = body.contour(&circle([0.0; 2], r, z[0]));
    let high = body.contour(&circle([0.0; 2], r, z[1]));
    body.round_cap(bottom, &low, false, None);
    body.wall(&low, &high, false);
    body.round_cap(top, &high, true, None);
}

/// Like [`close_with_bore`], with the web, the hub and the holes of the shape.
fn close_with_disc(body: &mut Body, bottom: &Loop, top: &Loop, s: &Shape, z: [f64; 2]) {
    let Some(disc) = &s.disc else {
        close_with_bore(body, bottom, top, s.bore, z);
        return;
    };
    // One face after the other from the teeth to the bore, below and above.
    let mut hole_ends = Vec::new();
    let mut bore_ends = Vec::new();
    for (outline, face, up) in [(bottom, z[0], false), (top, z[1], true)] {
        let side = if up { 1.0 } else { -1.0 };
        // `inner` lies nearer to the middle of the gear than `outer`.
        let wall = |body: &mut Body, inner: &Loop, outer: &Loop, outside| {
            let (low, high) = if up { (inner, outer) } else { (outer, inner) };
            body.wall(low, high, outside);
        };
        let round = |body: &mut Body, r: f64, z: f64| body.contour(&circle([0.0; 2], r, z));
        let mut edge = outline.clone();
        let mut level = face;
        if let Some(recess) = disc.recess {
            level = side * recess.half;
            let rim = round(body, recess.radius, face);
            let floor = round(body, recess.radius, level);
            body.round_cap(&edge, &rim, up, None);
            wall(body, &floor, &rim, false);
            edge = floor;
        }
        let foot = round(body, disc.hub.map_or(s.bore, |h| h.radius), level);
        match disc.holes {
            Some(holes) => {
                if disc.recess.is_none() {
                    // Keeps the many points of the teeth out of the face with holes.
                    let r = (holes.orbit + holes.radius + holes.outer) / 2.0;
                    let next = round(body, r, level);
                    body.round_cap(&edge, &next, up, None);
                    edge = next;
                }
                let rims: Vec<Loop> = (0..holes.count)
                    .map(|k| {
                        let angle = TAU * f64::from(k) / f64::from(holes.count);
                        let p = Point::default().polar(holes.orbit, angle);
                        body.contour(&circle([p.x, p.y], holes.radius, level))
                    })
                    .collect();
                let inner: Vec<&Loop> = std::iter::once(&foot).chain(&rims).collect();
                body.cap(&edge, &inner, up);
                hole_ends.push(rims);
            }
            None => body.round_cap(&edge, &foot, up, None),
        }
        bore_ends.push(match disc.hub {
            Some(hub) => {
                let end = round(body, hub.radius, side * hub.half);
                let bore = round(body, s.bore, side * hub.half);
                wall(body, &foot, &end, true);
                body.round_cap(&end, &bore, up, None);
                bore
            }
            None => foot,
        });
    }
    body.wall(&bore_ends[0], &bore_ends[1], false);
    if let [low, high] = hole_ends.as_slice() {
        for (a, b) in low.iter().zip(high) {
            body.wall(a, b, false);
        }
    }
}

/// Wall from one height to another while the contour turns by `twist` in all.
fn twisted_wall(body: &mut Body, contour: &Contour, low: &Loop, high: &Loop, from: [f64; 2], to: [f64; 2], step: f64) {
    let [start, z0] = from;
    let twist = to[0] - start;
    let steps = (twist.abs() / step).ceil() as usize;
    if steps == 0 {
        body.wall(low, high, true);
        return;
    }
    let steps = steps.max(4);
    let between: Vec<Vec<Vec<V3>>> = (1..steps)
        .map(|k| {
            let share = k as f64 / steps as f64;
            turned(contour, start + twist * share, z0 + (to[1] - z0) * share).into_iter().map(|s| s.points).collect()
        })
        .collect();
    body.wall_through(low, high, &between, true);
}

fn cylindrical(s: &Shape) -> Option<Body> {
    let g = &s.geometry;
    let slope = if s.kind == GearKind::WormWheel { s.extra.tan() } else { g.helix.tan() } / g.pitch_radius();
    let half = s.width / 2.0;
    let contour = teeth(g)?;
    let mirrored = s.kind == GearKind::Herringbone;
    let start = if mirrored { slope * half } else { -slope * half };
    let mut stations = vec![[start, -half]];
    if mirrored && slope != 0.0 {
        stations.push([0.0, 0.0]);
    }
    stations.push([slope * half, half]);
    let mut body = Body::default();
    let loops: Vec<Loop> = stations.iter().map(|[angle, z]| body.contour(&turned(&contour, *angle, *z))).collect();
    for (k, pair) in stations.windows(2).enumerate() {
        twisted_wall(&mut body, &contour, &loops[k], &loops[k + 1], pair[0], pair[1], 0.1);
    }
    close_with_disc(&mut body, &loops[0], &loops[loops.len() - 1], s, [-half, half]);
    Some(body)
}

/// Large end at z = 0, apex on the positive side.
fn bevel(s: &Shape) -> Option<Body> {
    let g = &s.geometry;
    let r = g.pitch_radius();
    let (sin, cos) = s.extra.sin_cos();
    let length = r / sin;
    let share = 1.0 - s.width / length;
    let contour = teeth(g)?;
    let end = |k: f64| -> Contour {
        contour
            .iter()
            .map(|segment| {
                let points = segment.points.iter().map(|p| {
                    let radius = p[0].hypot(p[1]);
                    let height = radius - r;
                    let scale = k * (r + height * cos) / radius;
                    let z = (1.0 - k) * length * cos + k * height * sin;
                    [p[0] * scale, p[1] * scale, z]
                });
                Segment::spline(points.collect())
            })
            .collect()
    };
    // Both ends of the teeth lie on cones across the pitch cone; the faces go on
    // inside the root circle and then become level.
    let slope = cos / sin;
    let root = |k: f64| k * (r - (r - g.root_radius()) * cos);
    let inner = |k: f64| root(k) - 0.4 * k * g.module;
    let z = |k: f64| (1.0 - k) * length * cos + (inner(k) - k * r) / slope;
    if share <= 0.1 || inner(share) <= 1.05 * s.bore || z(share) <= z(1.0) {
        return None;
    }
    let mut body = Body::default();
    let large = body.contour(&end(1.0));
    let small = body.contour(&end(share));
    body.wall(&large, &small, true);
    let back = body.contour(&circle([0.0; 2], inner(1.0), z(1.0)));
    let front = body.contour(&circle([0.0; 2], inner(share), z(share)));
    body.round_cap(&large, &back, false, Some(([r, 0.0], slope)));
    let middle = [share * r, (1.0 - share) * length * cos];
    body.round_cap(&small, &front, true, Some((middle, slope)));
    close_with_bore(&mut body, &back, &front, s.bore, [z(1.0), z(share)]);
    Some(body)
}

/// Contour from `(share of a tooth, radius)` curves of one tooth, which cover
/// the shares from 0 to 1.
fn repeated(teeth: u32, tooth: &[Vec<(f64, f64)>]) -> Contour {
    (0..teeth)
        .flat_map(|k| {
            tooth.iter().map(move |curve| {
                let points = curve.iter().map(|&(share, r)| {
                    let (s, c) = (TAU * (f64::from(k) + share) / f64::from(teeth)).sin_cos();
                    [r * c, r * s, 0.0]
                });
                Segment::spline(points.collect())
            })
        })
        .collect()
}

/// `count + 1` evenly spaced values.
fn steps(from: f64, to: f64, count: usize) -> impl Iterator<Item = f64> {
    (0..=count).map(move |i| from + (to - from) * i as f64 / count as f64)
}

fn worm(s: &Shape) -> Option<Body> {
    let g = &s.geometry;
    let (m, r) = (g.module, s.extra);
    let slope = g.pressure_angle.tan();
    // Half thickness of the thread, in pitches, at a height over the pitch circle.
    let share = |height: f64| 0.24 - height * slope / (PI * m);
    let (tip, root) = (share(m), share(-1.2 * m));
    if tip <= 0.0 || root >= 0.5 {
        return None;
    }
    let (high, low) = (r + m, r - 1.2 * m);
    // A thread with one start goes all the way round, so it needs more points.
    let fine = 6.max(24 / g.teeth as usize);
    let flat = |from: f64, to: f64, r: f64| steps(from, to, fine).map(|t| (t, r)).collect();
    let flank = |from: f64, to: f64, a: f64, b: f64| steps(from, to, fine).zip(steps(a, b, fine)).collect::<Vec<(f64, f64)>>();
    let contour = repeated(
        g.teeth,
        &[flat(-tip, tip, high), flank(tip, root, high, low), flat(root, 1.0 - root, low), flank(1.0 - root, 1.0 - tip, low, high)],
    );
    let sign = match s.kind {
        GearKind::Worm { left_hand: true, .. } => -1.0,
        _ => 1.0,
    };
    let half = s.width / 2.0;
    let turn = sign * TAU * half / (PI * m * f64::from(g.teeth));
    let mut body = Body::default();
    let bottom = body.contour(&turned(&contour, -turn, -half));
    let top = body.contour(&turned(&contour, turn, half));
    twisted_wall(&mut body, &contour, &bottom, &top, [-turn, -half], [turn, half], TAU / 64.0);
    close_with_bore(&mut body, &bottom, &top, s.bore, [-half, half]);
    Some(body)
}

/// Internal gear; with a kind of `Ring` a disc joins it to its shaft.
fn ring(s: &Shape) -> Option<Body> {
    let g = &s.geometry;
    let contour = curves(ring_outline_curves(g, FLANK_POINTS, BACKLASH * g.module))?;
    let outer = ring_root_radius(g) + s.rim;
    let half = s.width / 2.0;
    let mut body = Body::default();
    if s.kind != GearKind::Ring {
        let low = body.contour(&circle([0.0; 2], outer, -half));
        let high = body.contour(&circle([0.0; 2], outer, half));
        let bottom = body.contour(&at(&contour, -half));
        let top = body.contour(&at(&contour, half));
        body.wall(&low, &high, true);
        body.round_cap(&high, &top, true, None);
        body.wall(&bottom, &top, false);
        body.round_cap(&low, &bottom, false, None);
        return Some(body);
    }
    // The teeth reach past the pinion to the disc.
    let above = s.extra > 0.0;
    let sign = if above { 1.0 } else { -1.0 };
    let [open, floor, back] = [-half, 1.2 * half, 1.7 * half].map(|z| z * sign);
    let rim_open = body.contour(&circle([0.0; 2], outer, open));
    let rim_back = body.contour(&circle([0.0; 2], outer, back));
    let teeth_open = body.contour(&at(&contour, open));
    let teeth_floor = body.contour(&at(&contour, floor));
    let bore_floor = body.contour(&circle([0.0; 2], s.bore, floor));
    let bore_back = body.contour(&circle([0.0; 2], s.bore, back));
    let mut wall = |a: &Loop, b: &Loop, outside| {
        if above {
            body.wall(a, b, outside);
        } else {
            body.wall(b, a, outside);
        }
    };
    wall(&rim_open, &rim_back, true);
    wall(&teeth_open, &teeth_floor, false);
    wall(&bore_floor, &bore_back, false);
    body.round_cap(&rim_open, &teeth_open, !above, None);
    body.round_cap(&teeth_floor, &bore_floor, !above, None);
    body.round_cap(&rim_back, &bore_back, above, None);
    Some(body)
}

/// Carrier with one pin for each planet.
pub fn carrier(s: &Shape) -> Option<Body> {
    let GearKind::PlanetSet { planets } = s.kind else {
        return None;
    };
    let orbit = s.extra;
    let half = s.width / 2.0;
    let z = [1.05 * half, 1.55 * half];
    let pin = pin_radius(s);
    let (reach, arm) = (orbit + 1.6 * pin, 1.5 * pin);
    let step = TAU / f64::from(planets);
    let hub = (1.6 * s.bore).min((s.bore + orbit) / 2.0).max(1.1 * arm / (step / 2.0).sin());
    if hub >= 0.95 * orbit || hub <= 1.05 * s.bore {
        return None;
    }
    let plate = |z: f64| -> Contour {
        let (narrow, wide) = ((arm / reach).asin(), (arm / hub).asin());
        let center = [0.0, 0.0, z];
        (0..planets)
            .flat_map(|k| {
                let middle = step * f64::from(k);
                let tip = Segment::arc(center, reach, middle - narrow, 2.0 * narrow);
                let valley = Segment::arc(center, hub, middle + wide, step - 2.0 * wide);
                let next = Point::default().polar(reach, middle + step - narrow);
                let down = Segment::line(tip.points[tip.points.len() - 1], valley.points[0]);
                let up = Segment::line(valley.points[valley.points.len() - 1], [next.x, next.y, z]);
                [tip, down, valley, up]
            })
            .collect()
    };
    let mut body = Body::default();
    let bottom = body.contour(&plate(z[0]));
    let top = body.contour(&plate(z[1]));
    let bore = z.map(|z| body.contour(&circle([0.0; 2], s.bore, z)));
    body.wall(&bottom, &top, true);
    body.wall(&bore[0], &bore[1], false);
    body.cap(&top, &[&bore[1]], true);
    let mut feet = Vec::new();
    for k in 0..planets {
        let p = Point::default().polar(orbit, step * f64::from(k));
        let foot = body.contour(&circle([p.x, p.y], pin, z[0]));
        let end = body.contour(&circle([p.x, p.y], pin, -half));
        body.wall(&end, &foot, true);
        body.cap(&end, &[], false);
        feet.push(foot);
    }
    let holes: Vec<&Loop> = std::iter::once(&bore[0]).chain(&feet).collect();
    body.cap(&bottom, &holes, false);
    Some(body)
}

/// Radius of the pins of a carrier, which is the bore of its planets.
pub fn pin_radius(carrier: &Shape) -> f64 {
    0.25 * (carrier.geometry.pitch_radius() - carrier.extra)
}

/// Straight part with a constant contour.
fn prism(outer: &Contour, hole: Option<&Contour>, z: [f64; 2]) -> Body {
    let mut body = Body::default();
    let [low, high] = z.map(|z| body.contour(&at(outer, z)));
    body.wall(&low, &high, true);
    match hole {
        Some(hole) => {
            let [a, b] = z.map(|z| body.contour(&at(hole, z)));
            body.wall(&a, &b, false);
            body.cap(&low, &[&a], false);
            body.cap(&high, &[&b], true);
        }
        None => {
            body.cap(&low, &[], false);
            body.cap(&high, &[], true);
        }
    }
    body
}

/// Rack with teeth towards +y and its pitch line at y = 0.
fn rack(s: &Shape) -> Option<Body> {
    let g = &s.geometry;
    let m = g.module;
    let (pitch, slope) = (PI * m, g.pressure_angle.tan());
    let start = -f64::from(g.teeth) / 2.0;
    let mut corners = vec![[start * pitch, -1.25 * m]];
    for i in 0..g.teeth {
        let center = (start + f64::from(i) + 0.5) * pitch;
        let (foot, tip) = (0.24 * pitch + 1.25 * m * slope, 0.24 * pitch - m * slope);
        for (x, y) in [(-foot, -1.25), (-tip, 1.0), (tip, 1.0), (foot, -1.25)] {
            corners.push([center + x, y * m]);
        }
    }
    corners.push([-start * pitch, -1.25 * m]);
    let bottom = -1.25 * m - s.rim;
    corners.push([-start * pitch, bottom]);
    corners.push([start * pitch, bottom]);
    // Counter-clockwise, seen from +z.
    corners.reverse();
    let count = corners.len();
    let contour = (0..count)
        .map(|i| {
            let [a, b] = [corners[i], corners[(i + 1) % count]];
            Segment::line([a[0], a[1], 0.0], [b[0], b[1], 0.0])
        })
        .collect();
    let half = s.width / 2.0;
    Some(prism(&contour, None, [-half, half]))
}

fn pulley(s: &Shape) -> Option<Body> {
    let r = s.geometry.pitch_radius();
    let half = s.width / 2.0;
    let GearKind::VPulley(section) = s.kind else {
        let profile = [(r - 0.5, -half), (r, 0.0), (r - 0.5, half)];
        return Some(turned_part(&profile, Some(s)));
    };
    let h = section.height();
    let step = section.groove_spacing();
    let (rim, end) = (r + 0.2 * h, half + 0.15 * h);
    let mut profile = vec![(rim, -end)];
    for i in 0..(s.width / step).round().max(1.0) as i32 {
        let center = -half + step * (f64::from(i) + 0.5);
        for (dr, dz) in [(0.0, -0.6), (-1.05, -0.26), (-1.05, 0.26), (0.0, 0.6)] {
            profile.push((rim + dr * h, center + dz * h));
        }
    }
    profile.push((rim, end));
    Some(turned_part(&profile, Some(s)))
}

/// Half width and depth of the round tooth of a timing belt, in pitches.
const BELT_TOOTH: f64 = 0.3;

fn timing_pulley(s: &Shape) -> Option<Body> {
    let g = &s.geometry;
    let (r, pitch) = (g.pitch_radius(), PI * g.module);
    let edge = BELT_TOOTH / 0.95;
    let rim = r - 0.13 * pitch;
    let groove = steps(-FRAC_PI_2, FRAC_PI_2, 16).map(|t| (0.5 + edge * t.sin(), rim - pitch * BELT_TOOTH * t.cos())).collect();
    // The land with tooth zero is cut in two halves by the start of the contour.
    let land = steps(0.5 + edge, 1.5 - edge, 4).map(|t| (t, rim)).collect();
    let contour = repeated(g.teeth, &[groove, land]);
    let half = 0.55 * s.width;
    let back = -half - 0.2 * pitch;
    let flange = r + 0.3 * pitch;
    let mut body = Body::default();
    let outer = [back, -half].map(|z| body.contour(&circle([0.0; 2], flange, z)));
    let teeth = [-half, half].map(|z| body.contour(&at(&contour, z)));
    body.wall(&outer[0], &outer[1], true);
    body.round_cap(&outer[1], &teeth[0], true, None);
    body.wall(&teeth[0], &teeth[1], true);
    close_with_disc(&mut body, &outer[0], &teeth[1], s, [back, half]);
    Some(body)
}

fn chain_of(pitch: f64) -> Chain {
    CHAINS.into_iter().min_by(|a, b| (a.pitch - pitch).abs().total_cmp(&(b.pitch - pitch).abs())).unwrap_or(CHAINS[0])
}

fn sprocket(s: &Shape) -> Option<Body> {
    let g = &s.geometry;
    let pitch = PI * g.module;
    let r = Gear::loose(s.kind, *g, s.width).pitch_radius();
    let seat = 0.515 * chain_of(pitch).roller_diameter;
    let edge = 0.85 * seat;
    let foot = r - (seat * seat - edge * edge).sqrt();
    let tip = r + 0.3 * pitch;
    let share = |away: f64| away / pitch;
    let limit = (edge / seat).asin();
    let bed = steps(-limit, limit, 12).map(|t| (0.5 + share(seat * t.sin()), r - seat * t.cos())).collect();
    let flank = |sign: f64| -> Vec<(f64, f64)> {
        steps(0.0, 1.0, 8)
            .map(|t| {
                let away = edge + (0.46 * pitch - edge) * t * t;
                (0.5 + sign * share(away), foot + (tip - foot) * t)
            })
            .collect()
    };
    let top = steps(0.96, 1.04, 4).map(|t| (t, tip)).collect();
    let mut last = flank(-1.0);
    last.reverse();
    let last = last.into_iter().map(|(t, r)| (t + 1.0, r)).collect();
    let contour = repeated(g.teeth, &[bed, flank(1.0), top, last]);
    let half = s.width / 2.0;
    let mut body = Body::default();
    let [low, high] = [-half, half].map(|z| body.contour(&at(&contour, z)));
    body.wall(&low, &high, true);
    close_with_disc(&mut body, &low, &high, s, [-half, half]);
    Some(body)
}

/// Solid model of a gear, pulley or sprocket; `None` when the sizes do not give a
/// real part.
pub fn element(s: &Shape) -> Option<Body> {
    match s.kind {
        GearKind::Cylindrical | GearKind::Herringbone | GearKind::WormWheel => cylindrical(s),
        GearKind::Ring | GearKind::PlanetSet { .. } => ring(s),
        GearKind::BevelPinion { .. } | GearKind::BevelWheel { .. } => bevel(s),
        GearKind::Worm { .. } => worm(s),
        GearKind::Rack => rack(s),
        GearKind::FlatPulley | GearKind::VPulley(_) => pulley(s),
        GearKind::TimingPulley => timing_pulley(s),
        GearKind::Sprocket => sprocket(s),
    }
}

/// Plain round shaft between two heights.
pub fn shaft(radius: f64, from: f64, to: f64) -> Body {
    turned_part(&[(radius, from), (radius, to)], None)
}

/// The path of a belt or chain.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Run {
    pub teeth: [f64; 2],
    pub radii: [f64; 2],
    pub centers: [Point; 2],
    pub pitch: f64,
    /// In pitches.
    pub length: f64,
}

impl Run {
    pub fn point(&self, at: f64) -> (Point, f64) {
        loop_point(self.teeth, self.radii, self.centers, self.pitch, at)
    }

    /// Closed line at a distance outside the pitch line.
    fn track(&self, offset: f64, z: f64) -> Contour {
        let [a, b] = self.centers;
        let line = a.angle_to(b);
        let angle = strand_angle(self.radii[0], self.radii[1], a.distance(b));
        let arc = |i: usize, from: f64, sweep: f64| {
            let c = self.centers[i];
            Segment::arc([c.x, c.y, z], self.radii[i] + offset, from, sweep)
        };
        let first = arc(0, line + angle, TAU - 2.0 * angle);
        let second = arc(1, line - angle, 2.0 * angle);
        let end = |s: &Segment| s.points[s.points.len() - 1];
        let there = Segment::line(end(&first), second.points[0]);
        let back = Segment::line(end(&second), first.points[0]);
        vec![first, there, second, back]
    }
}

/// One belt around both pulleys with its middle at z = 0. `width` counts for flat
/// and timing belts, `phase` is the place of a belt tooth in pitches.
pub fn belt(kind: GearKind, run: &Run, width: f64, phase: f64) -> Option<Body> {
    let half = width / 2.0;
    Some(match kind {
        GearKind::FlatPulley => {
            let z = [-0.9 * half, 0.9 * half];
            prism(&run.track(3.0, 0.0), Some(&run.track(0.05, 0.0)), z)
        }
        GearKind::VPulley(section) => {
            let h = section.height();
            let mut body = Body::default();
            let mut track = |offset: f64, z: f64| body.contour(&run.track(offset * h, z * h));
            let (top_low, top_high) = (track(0.3, -0.58), track(0.3, 0.58));
            let (low, high) = (track(-0.7, -0.25), track(-0.7, 0.25));
            body.wall(&top_low, &top_high, true);
            body.wall(&top_low, &low, false);
            body.wall(&low, &high, false);
            body.wall(&high, &top_high, false);
            body
        }
        GearKind::TimingPulley => {
            let p = run.pitch;
            // A belt between fixed shafts may not have a whole number of teeth.
            let count = run.length.round().max(1.0) as usize;
            let step = run.length / count as f64;
            let place = |at: f64, height: f64| -> V3 {
                let (q, side) = run.point(at);
                let q = q.polar(-p * height, side);
                [q.x, q.y, 0.0]
            };
            // Backwards, because the belt runs clockwise.
            let inner = (0..count)
                .rev()
                .flat_map(|k| {
                    let middle = phase + k as f64 * step;
                    let tooth = steps(FRAC_PI_2, -FRAC_PI_2, 12)
                        .map(|t| {
                            let height = 0.12 + 0.96 * BELT_TOOTH * t.cos();
                            place(middle + BELT_TOOTH * t.sin(), height)
                        })
                        .collect();
                    let land = steps(middle - BELT_TOOTH, middle - step + BELT_TOOTH, 4).map(|t| place(t, 0.12)).collect();
                    [Segment::spline(tooth), Segment::spline(land)]
                })
                .collect();
            prism(&run.track(0.25 * p, 0.0), Some(&inner), [-half, half])
        }
        _ => return None,
    })
}

/// One link from the roller at the origin to the next one on +x, with plates and
/// pins (outer) or plates and rollers (inner) as one solid.
pub fn link(pitch: f64, outer: bool) -> Body {
    let chain = chain_of(pitch);
    let plate = 0.12 * chain.pitch;
    let half = chain.inner_width / 2.0 + if outer { 1.1 * plate } else { 0.0 };
    let r = 0.42 * chain.pitch;
    let pin = 0.17 * chain.pitch;
    let outline = |z: f64| -> Contour {
        let right = Segment::arc([chain.pitch, 0.0, z], r, -FRAC_PI_2, PI);
        let left = Segment::arc([0.0, 0.0, z], r, FRAC_PI_2, PI);
        let end = |s: &Segment| s.points[s.points.len() - 1];
        let top = Segment::line(end(&right), left.points[0]);
        let bottom = Segment::line(end(&left), right.points[0]);
        vec![right, top, left, bottom]
    };
    let mut body = Body::default();
    let levels = [-half - plate, -half, half, half + plate];
    let plates = levels.map(|z| body.contour(&outline(z)));
    body.wall(&plates[0], &plates[1], true);
    body.wall(&plates[2], &plates[3], true);
    let mut circles = |r: f64, z: f64| [0.0, chain.pitch].map(|x| body.contour(&circle([x, 0.0], r, z)));
    let bar = if outer { pin } else { chain.roller_diameter / 2.0 };
    let (low, high) = (circles(bar, -half), circles(bar, half));
    let holes = (!outer).then(|| {
        let hole = 1.03 * pin;
        [circles(hole, levels[0]), circles(hole, levels[3])]
    });
    for i in 0..2 {
        body.wall(&low[i], &high[i], true);
    }
    body.cap(&plates[1], &[&low[0], &low[1]], true);
    body.cap(&plates[2], &[&high[0], &high[1]], false);
    match holes {
        Some([a, b]) => {
            for i in 0..2 {
                body.wall(&a[i], &b[i], false);
            }
            body.cap(&plates[0], &[&a[0], &a[1]], false);
            body.cap(&plates[3], &[&b[0], &b[1]], true);
        }
        None => {
            body.cap(&plates[0], &[], false);
            body.cap(&plates[3], &[], true);
        }
    }
    body
}
