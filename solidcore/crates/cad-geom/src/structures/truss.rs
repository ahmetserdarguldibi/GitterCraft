//! Periodic centre lines and physical junctions of the Gitterburg strut catalogue.
//! Coordinates arrive in local periods, after the layer's orientation and translation.

use super::{Layer, Point, combine, grid, radial};
use std::f64::consts::{FRAC_1_SQRT_2, TAU};
use std::sync::LazyLock;

struct Segment {
    midpoint: [f64; 3],
    delta: [f64; 3],
    length_sq: f64,
}

// Gitterburg's research graphs select neighbours in the periodic metric,
// but use the original endpoints of each segment for the projection.
fn skeleton(diamond: bool) -> Vec<Segment> {
    let mut nodes = Vec::new();
    for x in 0i32..=4 {
        for y in 0i32..=4 {
            for z in 0i32..=4 {
                let p = [x, y, z];
                let keep = if diamond {
                    x < 4
                        && y < 4
                        && z < 4
                        && x % 2 == y % 2
                        && y % 2 == z % 2
                        && (x + y + z) % 4 == 3 * (x % 2)
                } else {
                    let mut offset = p.map(|v| (v - 2).abs());
                    offset.sort_unstable();
                    offset == [0, 1, 2]
                };
                if keep {
                    nodes.push(p);
                }
            }
        }
    }
    let mut edges = Vec::new();
    for (i, &a) in nodes.iter().enumerate() {
        for &b in nodes.iter().skip(i + 1) {
            let diff = combine(a.map(f64::from), b.map(f64::from), |a, b| b - a);
            let gap = diff.map(|d| d.abs().min(4. - d.abs()));
            if gap.iter().map(|d| d * d).sum::<f64>() == if diamond { 3. } else { 2. } {
                let delta = diff.map(|d| d / 4.);
                edges.push(Segment {
                    midpoint: combine(a.map(f64::from), delta, |v, d| v / 4. + d / 2.),
                    delta,
                    length_sq: delta.iter().map(|d| d * d).sum(),
                });
            }
        }
    }
    edges
}

static DIAMOND: LazyLock<Vec<Segment>> = LazyLock::new(|| skeleton(true));
static KELVIN: LazyLock<Vec<Segment>> = LazyLock::new(|| skeleton(false));
pub(super) fn segments(name: &str) -> Option<impl Iterator<Item = (Point, Point)> + 'static> {
    let edges = match name {
        "Diamond Truss" => &*DIAMOND,
        "Kelvin Cell" => &*KELVIN,
        _ => return None,
    };
    Some(edges.iter().map(|s| (s.midpoint, s.delta)))
}

fn periodic_skeleton(edges: &[Segment], point: Point) -> f64 {
    let p = point.map(|v| v.rem_euclid(1.));
    let mut nearest = f64::INFINITY;
    for edge in edges {
        let [x, y, z] = combine(p, edge.midpoint, |p, m| (p - m) - (p - m).round_ties_even());
        let [a, b, c] = edge.delta;
        let t = ((a * x + b * y + c * z) / edge.length_sq).clamp(-0.5, 0.5);
        let (u, v, w) = (x - t * a, y - t * b, z - t * c);
        nearest = nearest.min(u * u + v * v + w * w);
    }
    nearest.sqrt()
}

// Reflect into the octant nearest a cube corner. Of the three face centres,
// the one perpendicular to the smallest coordinate gives the nearest edge.
// Project from that face centre towards the common quarter-cell vertex.
fn rhombic(x: f64, y: f64, z: f64) -> f64 {
    let mut a = grid(x);
    let mut b = grid(y);
    let mut c = grid(z);
    if b < a {
        std::mem::swap(&mut b, &mut a);
    }
    if c < a {
        std::mem::swap(&mut c, &mut a);
    }
    let t = ((a + (0.5 - b) + (0.5 - c)) / 3.).clamp(0., 0.25);
    radial(a - t, radial(b - 0.5 + t, c - 0.5 + t))
}

// A repeated face cross connects four corner pillars to one middle pillar.
// The projection falls on one arm of the cross after the reflections.
fn kagome(x: f64, y: f64, z: f64) -> f64 {
    let a = grid(x);
    let b = grid(y);
    radial((a - b) * FRAC_1_SQRT_2, grid(z))
        .min(radial(a, b))
        .min(radial(0.5 - a, 0.5 - b))
}

// Reflect the query into the nearest octant. The closest face diagonal
// joins the two largest coordinates. Keep the original axes for Z posts.
pub(super) fn distance(name: &str, [x, y, z]: Point) -> Option<f64> {
    let (body, face, cube, post) = match name {
        "BCC" => (true, false, false, false),
        "FCC" | "Tetrahedral Truss" => (false, true, false, false),
        "Cubic" => (false, false, true, false),
        "Octet Truss" => (true, true, false, false),
        "BCC-Z" => (true, false, false, true),
        "FCC-Z" => (false, true, false, true),
        "Pyramidal Lattice" => (true, false, true, false),
        "X-Braced Cubic" => (true, true, true, false),
        "Diamond Truss" => return Some(periodic_skeleton(&DIAMOND, [x, y, z])),
        "Kelvin Cell" => return Some(periodic_skeleton(&KELVIN, [x, y, z])),
        "Rhombic Dodecahedron" => return Some(rhombic(x, y, z)),
        "Kagome-type Lattice" => return Some(kagome(x, y, z)),
        _ => return None,
    };
    let [u, v, w] = [x, y, z].map(grid);
    let [mut a, mut b, mut c] = [u, v, w];
    if a > b {
        std::mem::swap(&mut a, &mut b);
    }
    if b > c {
        std::mem::swap(&mut b, &mut c);
    }
    if a > b {
        std::mem::swap(&mut a, &mut b);
    }
    let mut d2 = f64::INFINITY;
    if body {
        d2 = ((a - b) * (a - b) + (b - c) * (b - c) + (a - c) * (a - c)) / 3.;
    }
    if face {
        d2 = d2.min(a * a + 0.5 * (b - c) * (b - c));
    }
    if cube {
        d2 = d2.min(a * a + b * b);
    }
    if post {
        d2 = d2.min(u * u + v * v);
    }
    Some(d2.sqrt())
}

/// Convert density to diameter with the Gitterburg beam preview's 64³
/// endpoint-excluded cell and discrete quantile. Full masked volumes can
/// have a different threshold because the boundary cuts individual cells.
pub fn diameter_for_density(name: &str, pitch: f64, percent: f64) -> Option<f64> {
    const SIDE: usize = 64;
    const COUNT: usize = SIDE * SIDE * SIDE;
    if !(0.001..=1e6).contains(&pitch) || !(0.0..100.).contains(&percent) || percent == 0. {
        return None;
    }
    distance(name, [0.; 3])?;
    let mut samples = Vec::new();
    samples.try_reserve_exact(COUNT).ok()?;
    for i in 0..COUNT {
        let coord = |n: usize| (n % SIDE) as f64 / SIDE as f64;
        let p = [coord(i), coord(i / SIDE), coord(i / SIDE / SIDE)];
        samples.push((TAU * distance(name, p)?) as f32);
    }
    let index = ((percent / 100. * COUNT as f64).ceil() as usize)
        .saturating_sub(1)
        .min(COUNT - 1);
    let (_, value, _) = samples.select_nth_unstable_by(index, f32::total_cmp);
    let diameter = 2. * f64::from(*value) * pitch / TAU;
    (0.0001..pitch).contains(&diameter).then_some(diameter)
}

// Gitterburg's junction catalogue includes interior beam intersections.
// Solve the closest pair on two infinite lines in midpoint coordinates,
// then keep only intersections inside both finite beams.
fn graph_nodes(edges: &[Segment]) -> Vec<Point> {
    let dot = |[a, b, c]: Point, [x, y, z]: Point| a * x + b * y + c * z;
    let mut points = Vec::new();
    let mut insert = |p: Point| {
        let wrapped = p.map(|q| ((q * 1e9).round_ties_even() / 1e9).rem_euclid(1.));
        if !points.contains(&wrapped) {
            points.push(wrapped);
        }
    };
    for (i, e) in edges.iter().enumerate() {
        let along = |t: f64| combine(e.midpoint, e.delta, |m, d| m + t * d);
        insert(along(-0.5));
        insert(along(0.5));
        for f in edges.iter().skip(i + 1) {
            let ab = dot(e.delta, f.delta);
            let determinant = e.length_sq * f.length_sq - ab * ab;
            if determinant <= 0. {
                continue;
            }
            let diff = combine(f.midpoint, e.midpoint, |b, a| b - a);
            let ad = dot(e.delta, diff);
            let bd = dot(f.delta, diff);
            let t = (ad * f.length_sq - bd * ab) / determinant;
            let u = (ad * ab - bd * e.length_sq) / determinant;
            if t.abs() > 0.5 || u.abs() > 0.5 {
                continue;
            }
            let a = along(t);
            let b = combine(f.midpoint, f.delta, |m, d| m + u * d);
            let residual = combine(a, b, |a, b| a - b);
            if dot(residual, residual) < 1e-18 {
                insert(a);
            }
        }
    }
    points
}

fn nodes(name: &str) -> Option<&'static [Point]> {
    const CORNER: Point = [0.; 3];
    const CENTRE: Point = [0.5; 3];
    const X: Point = [0., 0.5, 0.5];
    const Y: Point = [0.5, 0., 0.5];
    const Z: Point = [0.5, 0.5, 0.];
    static DIAMOND_NODES: LazyLock<Vec<Point>> = LazyLock::new(|| graph_nodes(&DIAMOND));
    static KELVIN_NODES: LazyLock<Vec<Point>> = LazyLock::new(|| graph_nodes(&KELVIN));
    Some(match name {
        "BCC" | "BCC-Z" | "Pyramidal Lattice" => &[CORNER, CENTRE],
        "FCC" | "FCC-Z" | "Tetrahedral Truss" => &[CORNER, X, Y, Z],
        "Cubic" => &[CORNER],
        "Kagome-type Lattice" => &[CORNER, Z],
        "Octet Truss" | "X-Braced Cubic" => &[CORNER, CENTRE, X, Y, Z],
        "Rhombic Dodecahedron" => &[
            X,
            Y,
            Z,
            [0.25, 0.25, 0.25],
            [0.25, 0.25, 0.75],
            [0.25, 0.75, 0.25],
            [0.25, 0.75, 0.75],
            [0.75, 0.25, 0.25],
            [0.75, 0.25, 0.75],
            [0.75, 0.75, 0.25],
            [0.75, 0.75, 0.75],
        ],
        "Diamond Truss" => &DIAMOND_NODES,
        "Kelvin Cell" => &KELVIN_NODES,
        _ => return None,
    })
}

fn enabled(layer: &Layer) -> bool {
    layer.family == "truss" && layer.wire_width > 0. && layer.section != "None"
}

pub(super) fn validate(layer: &Layer) -> Result<(), &'static str> {
    if layer.family != "truss" {
        return Ok(());
    }
    let section = layer.section.as_str();
    if !(0.0..=1e6).contains(&layer.wire_width)
        || !(matches!(section, "None" | "Sphere" | "Rounded Cube" | "Octahedron")
            || layer.wire_width == 0. && matches!(section, "Round" | "Ellipse" | "Rectangle"))
    {
        return Err("Choose a junction shape and a finite size in millimetres");
    }
    if enabled(layer) && layer.pattern != "Beam graph" && nodes(&layer.pattern).is_none() {
        return Err("This truss has no defined junction graph");
    }
    Ok(())
}

fn custom_nodes(controls: &[u16]) -> Vec<Point> {
    // Empty sketches have the same three orthogonal beams as graph_distance.
    if controls.is_empty() {
        return vec![[0.5; 3], [0., 0.5, 0.5], [0.5, 0., 0.5], [0.5, 0.5, 0.]];
    }
    let edges: Vec<_> = controls
        .as_chunks::<6>()
        .0
        .iter()
        .filter_map(|&[ax, ay, az, bx, by, bz]| {
            let a = [ax, ay, az].map(f64::from);
            let b = [bx, by, bz].map(f64::from);
            let delta = combine(a, b, |a, b| (b - a) / 100.);
            let length_sq = delta.into_iter().map(|d| d * d).sum();
            (length_sq > 0.).then_some(Segment {
                // Segments lying on opposite periodic faces can intersect.
                // Move only a whole face-bound segment onto its lower image.
                midpoint: combine(a, b, |a, b| {
                    if a == 100. && b == 100. {
                        0.
                    } else {
                        (a + b) / 200.
                    }
                }),
                delta,
                length_sq,
            })
        })
        .collect();
    graph_nodes(&edges)
}

fn with_nodes(name: &str, controls: &[u16], measure: impl FnOnce(&[Point]) -> f64) -> Option<f64> {
    if name != "Beam graph" {
        return nodes(name).map(measure);
    }
    // Computing all segment intersections is quadratic. Cache one sketch per
    // sampling worker, keyed by the actual input so an edited graph takes effect.
    thread_local! {
        static SKETCH: std::cell::RefCell<Option<(Vec<u16>, Vec<Point>)>> = const { std::cell::RefCell::new(None) };
    }
    SKETCH
        .try_with(|cache| {
            let mut cache = cache.try_borrow_mut().ok()?;
            if cache.as_ref().is_none_or(|(key, _)| key != controls) {
                *cache = Some((controls.to_vec(), custom_nodes(controls)));
            }
            cache.as_ref().map(|(_, centres)| measure(centres))
        })
        .ok()
        .flatten()
}

// Inverse of Variation::phases, including its constant-pitch continuation
// outside the workpiece. The closest phase can differ from the closest node.
fn physical(q: f64, a: f64, b: f64, h: f64) -> f64 {
    let delta = b - a;
    if q <= 0. || delta == 0. || h <= 0. {
        return a * q;
    }
    let end = h / delta * crate::det::ln_1p(delta / a);
    if q >= end {
        h + (q - end) * b
    } else {
        a * h / delta * crate::det::exp_m1(q * delta / h)
    }
}

fn junction(layer: &Layer, centres: &[Point], position: Point, span: Point, ratio: f64) -> f64 {
    let variation = layer.design.variation.as_ref();
    let periods = variation
        .and_then(|v| v.periods)
        .unwrap_or([layer.pitch; 3]);
    let end = variation.and_then(|v| v.final_periods);
    let size = layer.wire_width;
    let radius = 0.5 * size;
    let mut best = f64::INFINITY;
    for &centre in centres {
        let [x, y, z] = if let Some(last) = end {
            let mut delta = [0.; 3];
            for ((d, (q, c)), ((a, b), h)) in delta
                .iter_mut()
                .zip(position.into_iter().zip(centre))
                .zip(periods.into_iter().zip(last).zip(span))
            {
                let mm = |q| physical(q, a, b, h);
                let lower = (q * ratio - c).floor() + c;
                let at = mm(q);
                *d = (at - mm(lower / ratio))
                    .abs()
                    .min((mm((lower + 1.) / ratio) - at).abs());
            }
            delta
        } else {
            let delta = combine(position, centre, |p, c| grid(p * ratio - c));
            combine(delta, periods, |d, h| d * h / ratio)
        };
        // Measure in millimetres even in a non-cubic unit cell.
        let outside = match layer.section.as_str() {
            "Rounded Cube" => {
                let rounding = 0.15 * size;
                let [a, b, c] = [x, y, z].map(|d| d - radius + rounding);
                let [u, v, w] = [a, b, c].map(|m| m.max(0.));
                (u * u + v * v + w * w).sqrt() + a.max(b).max(c).min(0.) - rounding
            }
            "Octahedron" => (x + y + z - radius) / 3_f64.sqrt(),
            _ => (x * x + y * y + z * z).sqrt() - radius,
        };
        best = best.min(outside);
    }
    -best
}

pub(super) fn union_at(layer: &Layer, position: Point, core: f64, span: Point, t: f64) -> f64 {
    if !enabled(layer) {
        return core;
    }
    let measure = |name: &str, ratio| {
        with_nodes(name, &layer.design.cage, |centres| {
            junction(layer, centres, position, span, ratio)
        })
    };
    let Some(first) = measure(&layer.pattern, 1.) else {
        return core;
    };
    if layer.blend.is_empty() {
        return core.max(first);
    }
    let mix = layer.design.variation.as_ref();
    let ratio = mix.map_or(1., super::variation::Variation::ratio);
    // A non-strut secondary phase has no junctions to reinforce.
    let other = measure(&layer.blend, ratio).unwrap_or(-0.5 * layer.wire_width);
    let field = mix.map_or_else(
        || first * (1. - t) + other * t,
        |v| layer.pitch * v.fusion(first / layer.pitch, other * ratio / layer.pitch, t),
    );
    core.max(field)
}

#[cfg(test)]
mod tests {
    use super::super::tests::layer;
    use super::*;
    #[test]
    fn beam_intersections_and_midpoints() {
        let midpoints = [
            ("Octet Truss", [0.25, 0.25, 0.25]),
            ("Octet Truss", [0., 0.25, 0.25]),
            ("Pyramidal Lattice", [0.5, 0., 0.]),
            ("X-Braced Cubic", [0.5, 0.5, 0.]),
            ("Rhombic Dodecahedron", [0.125, 0.375, 0.375]),
            ("Kagome-type Lattice", [0.5, 0.5, 0.33]),
        ];
        for (name, [x, y, z]) in midpoints {
            assert!(distance(name, [x, y, z]).unwrap() < 1e-12, "{name}");
            assert!(
                distance(name, [x - 1., y, z + 1.]).unwrap() < 1e-12,
                "{name}"
            );
        }
        assert!((rhombic(0., 0., 0.) - 3_f64.sqrt() / 4.).abs() < 1e-12);
        assert_eq!(kagome(0.25, 0., 0.5), 0.25);
    }
    #[test]
    fn all_periodic_graphs_match_reference_masks_and_intersections() {
        // Independent projections on explicit finite Gitterburg beams. Include
        // midpoints, half-cell ties and off-grid queries in adjacent cells.
        for (name, count, occupied, mean) in [
            ("BCC", 2, 1014, 0.18823424494688357),
            ("FCC", 4, 1155, 0.17513906074436278),
            ("Octet Truss", 5, 1932, 0.1299002811357337),
            ("Cubic", 1, 412, 0.2862346484173922),
            ("BCC-Z", 2, 1115, 0.17918768027001164),
            ("FCC-Z", 4, 1245, 0.17009056790784327),
            ("Diamond Truss", 14, 1153, 0.1765331577338084),
            ("Kelvin Cell", 120, 2578, 0.11965385654214161),
            ("Rhombic Dodecahedron", 11, 1366, 0.1665384286957435),
            ("Tetrahedral Truss", 4, 1155, 0.17513906074436278),
            ("X-Braced Cubic", 5, 2200, 0.11491789100884942),
            ("Pyramidal Lattice", 2, 1312, 0.16086410057706),
            ("Kagome-type Lattice", 2, 677, 0.22333961610501052),
        ] {
            let nodes = nodes(name).unwrap();
            assert_eq!(nodes.len(), count, "{name}");
            for &p in nodes {
                assert!(distance(name, p).unwrap() < 1e-9, "{name} {p:?}");
            }
            let mut total = 0.;
            let mut solid = 0;
            for i in 0..4352 {
                let p = if i < 4096 {
                    [i / 256, i / 16 % 16, i % 16].map(|n| f64::from(n) / 16.)
                } else {
                    let j = i - 4096;
                    [
                        f64::from(j * 41 % 103 - 59) / 49.,
                        f64::from(j * 23 % 127 - 100) / 75.,
                        f64::from(j * 43 % 61 - 75) / 25.,
                    ]
                };
                let d = distance(name, p).unwrap();
                total += d;
                solid += i32::from(d <= 0.117);
            }
            assert_eq!(solid, occupied, "{name}");
            assert!((total / 4352. - mean).abs() < 1e-12, "{name}");
        }
    }

    #[test]
    fn junction_shapes_are_periodic_positive_inside_and_stock_clipped() {
        let mut l = layer("truss", "Cubic");
        l.wire_width = 2.;
        l.thickness = 0.2;
        for (shape, expected) in [
            ("Sphere", 1. - (0.8_f64 * 0.8 + 0.6 * 0.6).sqrt()),
            ("Rounded Cube", 0.2),
            ("Octahedron", -0.4 / 3_f64.sqrt()),
        ] {
            l.section = shape.into();
            l.validate().unwrap();
            for x in [-0.2, 0.2, 0.8, 1.2] {
                let d = l.core(x, 0.15, 0., 0., 5.);
                assert!((d - expected).abs() < 1e-12, "{shape} {d}");
            }
            assert_eq!(l.core(0., 0., 0., 0., 0.06), 0.06);
        }
        l.section = "Rounded Cube".into();
        let d = l.core(0.225, 0.225, 0.225, 0., 5.);
        assert!((d - (0.3 - 0.2 * 3_f64.sqrt())).abs() < 1e-12);
        l.section = "None".into();
        assert!((l.core(0.2, 0.15, 0., 0., 5.) + 0.5).abs() < 1e-12);
    }

    #[test]
    fn reinforcement_axes_and_junction_sizes_use_the_local_frame() {
        for name in ["BCC-Z", "FCC-Z"] {
            assert_eq!(distance(name, [0., 0., 0.25]), Some(0.));
            assert!(distance(name, [0.25, 0., 0.]).unwrap() > 0.1);
        }
        let mut l = layer("truss", "BCC");
        l.wire_width = 1.;
        l.section = "Sphere".into();
        let mut pitch = layer("tune", "Anisotropic pitch");
        pitch.pitch = 2.;
        pitch.wire_width = 4.;
        pitch.thickness = 8.;
        l.design
            .variation
            .get_or_insert_default()
            .adjust("Anisotropic pitch", &pitch)
            .unwrap();
        for p in [[0.75, 0.5, 0.5], [0.5, 0.625, 0.5], [0.5, 0.5, 0.5625]] {
            assert_eq!(union_at(&l, p, -1., [4.; 3], 0.), 0.);
        }
    }

    #[test]
    fn graded_beam_nodes_keep_physical_size_and_follow_sketch_edits() {
        let mut l = layer("truss", "Beam graph");
        l.wire_width = 1.;
        l.section = "Sphere".into();
        l.design.cage = vec![0, 10, 50, 100, 90, 50, 0, 90, 50, 100, 10, 50];
        l.validate().unwrap();
        let v = l.design.variation.get_or_insert_default();
        v.periods = Some([2., 4., 6.]);
        v.final_periods = Some([5., 2., 3.]);
        let span = [12.; 3];
        let center = [
            physical(0.5, 2., 5., 12.),
            physical(0.5, 4., 2., 12.),
            physical(0.5, 6., 3., 12.),
        ];
        let [x, y, z] = center;
        let q = v.phases([x + 0.5, y, z], 1., span);
        assert!(union_at(&l, q, -1., span, 0.).abs() < 1e-12);
        assert_eq!(union_at(&l, [0.5; 3], -1., span, 0.), 0.5);
        assert_eq!(union_at(&l, [1., 0.1, 0.5], -1., span, 0.), 0.5);
        l.design.cage.truncate(6);
        assert!(union_at(&l, [0.5; 3], -1., span, 0.) < 0.);
        for (a, b) in [(2., 5.), (5., 2.)] {
            for phase in [-1., 0., 0.5, 2., 12.] {
                let x = physical(phase, a, b, 12.);
                let v = l.design.variation.as_mut().unwrap();
                v.periods = Some([a; 3]);
                v.final_periods = Some([b; 3]);
                assert!((v.phases([x; 3], 1., span)[0] - phase).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn opposite_face_beams_intersect_under_periodic_repetition() {
        let mut l = layer("truss", "Cubic");
        l.blend = "Beam graph".into();
        l.section = "Sphere".into();
        l.wire_width = 1.;
        l.design.cage = vec![0, 0, 50, 0, 100, 50, 100, 50, 0, 100, 50, 100];
        l.validate().unwrap();
        assert_eq!(custom_nodes(&l.design.cage).len(), 3);
        let p = [0., 0.5, 0.5];
        assert!(union_at(&l, p, -2., [8.; 3], 0.) < 0.);
        assert_eq!(union_at(&l, p, -2., [8.; 3], 1.), 0.5);
        let mut blend = layer("tune", "Fixed blend");
        blend.level = 100.;
        l.design
            .variation
            .get_or_insert_default()
            .adjust("Fixed blend", &blend)
            .unwrap();
        assert_eq!(union_at(&l, p, -2., [8.; 3], 0.), 0.5);
        // Moving the second beam off the seam removes the true intersection.
        l.design.cage = vec![0, 0, 50, 0, 100, 50, 90, 50, 0, 90, 50, 100];
        assert_eq!(custom_nodes(&l.design.cage).len(), 2);
        assert!(union_at(&l, p, -2., [8.; 3], 0.) < 0.);
    }

    #[test]
    fn junction_validation_is_opt_in_and_rejects_invalid_dimensions() {
        let mut l = layer("truss", "Chiral auxetic");
        l.validate().unwrap();
        l.wire_width = 1.;
        l.section = "Sphere".into();
        assert!(l.validate().is_err());
        l.pattern = "BCC-Z".into();
        l.validate().unwrap();
        l.blend = "FCC".into();
        l.validate().unwrap();
        assert_eq!(union_at(&l, [0.5; 3], -1., [4.; 3], 0.), 0.5);
        assert!(union_at(&l, [0.5; 3], -1., [4.; 3], 1.) < 0.);
        assert_eq!(union_at(&l, [0., 0.5, 0.5], -1., [4.; 3], 1.), 0.5);
        l.blend.clear();
        for invalid in [-1., f64::NAN, f64::INFINITY] {
            l.wire_width = invalid;
            assert!(l.validate().is_err());
        }
    }

    #[test]
    fn beam_preview_density_uses_discrete_cell_quantile() {
        for (name, expected) in [
            ("BCC", 1.1365151705505616),
            ("FCC", 1.0307764048816679),
            ("Cubic", 1.741048459690211),
            ("BCC-Z", 1.0752906449774104),
            ("X-Braced Cubic", 0.7071067933651776),
        ] {
            let d = diameter_for_density(name, 4., 32.73).unwrap();
            assert!((d - expected).abs() < 1e-12, "{name} {d}");
        }
        assert!(diameter_for_density("Gyroid", 4., 50.).is_none());
        assert!(diameter_for_density("BCC", 4., f64::NAN).is_none());
    }

    #[test]
    fn all_trusses_produce_voxel_material_and_a_surface() {
        use super::super::voxel::generate_domain;
        use cad_values::Vec3;
        let size = Vec3::new(4., 4., 4.);
        let mut generated = 0;
        for name in super::super::patterns("truss") {
            if nodes(name).is_none() && name != "Beam graph" {
                continue;
            }
            let mut l = layer("truss", name);
            l.thickness = 0.48;
            l.wire_width = 0.8;
            l.section = "Sphere".into();
            let (_, v, (_, triangles)) = generate_domain(size, &l, Some(0.25), Some(256 << 20))
                .unwrap_or_else(|e| panic!("{name}: {e}"));
            assert!(!triangles.is_empty(), "{name}");
            assert!(v.grid().3.iter().all(|d| d.is_finite()), "{name}");
            assert!(v.grid().3.iter().any(|&d| d > 0.), "{name}");
            assert!(v.sample([1., 1., -0.25]) < 0., "{name}");
            generated += 1;
        }
        assert_eq!(generated, 14);
    }

    #[test]
    fn density_calibration_precedes_junction_union() {
        use super::super::voxel::generate_domain;
        use cad_values::Vec3;
        let mut l = layer("truss", "Cubic");
        l.design.studio.density = 14.;
        l.section = "Sphere".into();
        let generate = |l: &Layer| {
            generate_domain(Vec3::new(8., 8., 8.), l, Some(0.25), Some(256 << 20))
                .unwrap()
                .1
        };
        let beams = generate(&l);
        l.wire_width = 2.4;
        let reinforced = generate(&l);
        let junction = [4.75, 4.75, 4.];
        assert!(beams.sample(junction) < 0.);
        assert!(reinforced.sample(junction) > 0.);
        let beam = [6., 4., 4.];
        assert!((beams.sample(beam) - reinforced.sample(beam)).abs() < 1e-6);
        assert!(reinforced.material_fraction().unwrap() > beams.material_fraction().unwrap());
    }
}
