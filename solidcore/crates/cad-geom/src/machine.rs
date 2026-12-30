//! Nominal machine element sections in millimetres. Internal proportions are
//! design assumptions unless the caller supplies catalogue rolling elements.
use crate::det;
use std::f64::consts::TAU;

/// Coordinates in the local section plane.
pub type Point = (f64, f64);

/// Compression stock, tensile layer and top rubber on a free V-belt.
pub fn belt_layers(outside: f64, datum: f64, width: f64, depth: f64) -> [[Point; 4]; 3] {
    let r = outside / TAU;
    let line = datum / TAU;
    let edge = |radius: f64| (r - radius) * det::tan(20_f64.to_radians());
    let (lo, hi) = (line - depth * 0.08, line + depth * 0.08);
    let band = |a, b| {
        [
            (a, edge(a)),
            (b, edge(b)),
            (b, width - edge(b)),
            (a, width - edge(a)),
        ]
    };
    [band(r - depth, lo), band(lo, hi), band(hi, r)]
}
/// Rectangular section between radii a and b starting at z.
pub fn ring(a: f64, b: f64, z: f64, h: f64) -> [Point; 4] {
    [(a, z), (b, z), (b, z + h), (a, z + h)]
}

/// Equally spaced centres on a pitch circle, starting on positive X.
pub fn circle(radius: f64, n: usize) -> impl Iterator<Item = Point> {
    (0..n).map(move |i| {
        let (s, c) = det::sin_cos(TAU * i as f64 / n as f64);
        (radius * c, radius * s)
    })
}

/// Rolling element layout in a bearing.
pub struct Rolling {
    /// Pitch circle radius.
    pub pitch: f64,
    /// Ball or roller radius.
    pub radius: f64,
    /// Axial positions of the rows.
    pub rows: Vec<f64>,
    /// Elements per row.
    pub count: usize,
    /// Axial half-length for rollers.
    pub half_length: f64,
}

/// Lay out one or two rows inside the specified bearing envelope.
pub fn rolling(
    bore: f64,
    outer: f64,
    width: f64,
    double: bool,
    thrust: bool,
    balls: Option<(usize, f64)>,
) -> Rolling {
    let pitch = (outer + bore) * 0.25;
    let room = (outer - bore) * 0.5;
    let rows = if double {
        vec![0.26 * width, 0.74 * width]
    } else {
        vec![width * 0.5]
    };
    let row = width / rows.len() as f64;
    let nominal = if thrust {
        (0.52 * width).min(room * 0.65)
    } else {
        (room * 0.55).min(row * 0.69)
    };
    let (count, d) = balls.unwrap_or_else(|| {
        (
            ((TAU * pitch / (1.32 * nominal)) as usize).clamp(4, 32),
            nominal,
        )
    });
    Rolling {
        pitch,
        radius: d * 0.5,
        rows,
        count,
        half_length: 0.32 * row,
    }
}

/// Circular race with the same osculation at each row. Coordinates are
/// interchanged for thrust washers, placing the groove in the axial face.
pub struct Track {
    /// Start of the land.
    pub start: Point,
    /// Start, point on arc and end of each race groove.
    pub grooves: Vec<[Point; 3]>,
    /// End of the land.
    pub end: Point,
    /// Corners on the mounting face.
    pub back: [Point; 2],
}

/// Cross-section of the race relative to the shaft axis.
pub fn track(
    layout: &Rolling,
    bore: f64,
    outer: f64,
    width: f64,
    thrust: bool,
    high: bool,
    angular: bool,
) -> Track {
    let (a, b) = (bore * 0.5, outer * 0.5);
    let (low, high_end, wall, centre) = if thrust {
        (a, b, if high { width } else { 0. }, width * 0.5)
    } else {
        (0., width, if high { b } else { a }, layout.pitch)
    };
    let at = |r, z| if thrust { (z, r) } else { (r, z) };
    let sign = if high { 1. } else { -1. };
    let r = layout.radius;
    let seat = centre + sign * r;
    let arc = 1.05 * r;
    let land = |relieved: bool| centre + sign * r * if relieved { 0.95 } else { 0.74 };
    let left = land(angular && high);
    let right = land(angular && !high);
    let offset = |v: f64| det::sqrt(arc * arc - det::powi(v - seat + sign * arc, 2));
    let grooves = layout
        .rows
        .iter()
        .map(|&z| {
            let x = if thrust { layout.pitch } else { z };
            [
                at(left, x - offset(left)),
                at(seat, x),
                at(right, x + offset(right)),
            ]
        })
        .collect();
    Track {
        start: at(left, low),
        grooves,
        end: at(right, high_end),
        back: [at(wall, high_end), at(wall, low)],
    }
}

/// Rectangular wire section, turns and total rise for the given free length.
pub fn spring(hole: f64, rod: f64, length: f64) -> ([Point; 4], f64, f64) {
    let gap = (hole - rod) * 0.5;
    let t = (gap * 0.62).min(length * 0.18);
    let turns = ((length - t) / (t * 1.65)).round().clamp(2., 80.);
    (
        ring(rod * 0.5 + gap * 0.1, hole * 0.5 - gap * 0.1, -t, t),
        turns,
        length - t,
    )
}

/// Plier hole centres at the ends of a 340 degree retaining ring.
pub fn clip_eyes(free: f64, radial: f64, internal: bool, hole: f64) -> [Point; 2] {
    let r = free * 0.5 + if internal { -1. } else { 1. } * (radial * 0.60).max(hole * 0.85);
    [0., -20.0_f64.to_radians()].map(|angle| {
        let (s, c) = det::sin_cos(angle);
        (r * c, r * s)
    })
}
