//! Triangles for flat faces with holes.

type P = [f64; 2];

fn turn(a: P, b: P, c: P) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

/// Ear clipping. `outer` runs counter-clockwise, `holes` clockwise. Returns
/// counter-clockwise triangles as indices into all points in the given order.
pub fn polygon(outer: &[P], holes: &[Vec<P>]) -> Vec<[usize; 3]> {
    let mut points = outer.to_vec();
    let mut ring: Vec<usize> = (0..outer.len()).collect();
    let mut open: Vec<Vec<usize>> = Vec::new();
    for hole in holes {
        let start = points.len();
        points.extend(hole);
        open.push((start..points.len()).collect());
    }
    // Holes are joined to the outside from right to left.
    let right = |h: &Vec<usize>| h.iter().map(|&i| points[i][0]).fold(f64::NEG_INFINITY, f64::max);
    open.sort_by(|a, b| right(b).total_cmp(&right(a)));
    for hole in open {
        join(&points, &mut ring, &hole);
    }
    clip(&points, ring)
}

/// Connects a hole by a double edge to a corner that its rightmost point sees.
fn join(points: &[P], ring: &mut Vec<usize>, hole: &[usize]) {
    let Some(first) = (0..hole.len()).max_by(|&a, &b| points[hole[a]][0].total_cmp(&points[hole[b]][0])) else {
        return;
    };
    let from = points[hole[first]];
    let mut order: Vec<usize> = (0..ring.len()).collect();
    let distance = |p: P| (p[0] - from[0]).powi(2) + (p[1] - from[1]).powi(2);
    order.sort_by(|&a, &b| distance(points[ring[a]]).total_cmp(&distance(points[ring[b]])));
    let sees = |k: usize| {
        let n = ring.len();
        let to = points[ring[k]];
        let (before, after) = (points[ring[(k + n - 1) % n]], points[ring[(k + 1) % n]]);
        // The bridge must start inside the corner.
        let inside = if turn(before, to, after) > 0.0 {
            turn(before, to, from) > 0.0 && turn(to, after, from) > 0.0
        } else {
            turn(before, to, from) > 0.0 || turn(to, after, from) > 0.0
        };
        let crosses = |a: P, b: P| {
            // Edges that only share an end with the bridge do not count.
            ![a, b].iter().any(|p| *p == to || *p == from) && turn(from, to, a) * turn(from, to, b) <= 0.0 && turn(a, b, from) * turn(a, b, to) <= 0.0
        };
        // It must also not run through the hole itself.
        let m = hole.len();
        inside
            && !(0..n).any(|i| crosses(points[ring[i]], points[ring[(i + 1) % n]]))
            && !(0..m).any(|i| crosses(points[hole[i]], points[hole[(i + 1) % m]]))
    };
    let Some(k) = order.into_iter().find(|&k| sees(k)) else {
        return;
    };
    let mut bridge: Vec<usize> = (0..=hole.len()).map(|i| hole[(first + i) % hole.len()]).collect();
    bridge.push(ring[k]);
    ring.splice(k + 1..k + 1, bridge);
}

/// Rounding may put points that belong on a line slightly beside it, so clean
/// ears come first and nearly flat ones only when no clean one is left.
const TOLERANCES: [f64; 4] = [0.0, 1e-12, 1e-9, 1e-6];

fn clip(points: &[P], mut ring: Vec<usize>) -> Vec<[usize; 3]> {
    let mut triangles = Vec::new();
    let (mut at, mut tried, mut level) = (0, 0, 0);
    while ring.len() > 3 {
        let n = ring.len();
        let i = at % n;
        let [a, b, c] = [ring[(i + n - 1) % n], ring[i], ring[(i + 1) % n]];
        let (pa, pb, pc) = (points[a], points[b], points[c]);
        let slack = TOLERANCES[level];
        let area = turn(pa, pb, pc);
        let convex = if level == 0 { area > 1e-12 } else { area > -slack };
        let is_ear = convex
            && ring.iter().all(|&k| {
                let p = points[k];
                p == pa || p == pb || p == pc || turn(pa, pb, p) < slack || turn(pb, pc, p) < slack || turn(pc, pa, p) < slack
            });
        if is_ear {
            triangles.push([a, b, c]);
            ring.remove(i);
            (tried, level) = (0, 0);
        } else {
            tried += 1;
            if tried > n {
                (tried, level) = (0, level + 1);
                if level == TOLERANCES.len() {
                    return triangles;
                }
            }
        }
        // After an ear, skipping its neighbour gives rounder triangles.
        at = i + 1;
    }
    if let [a, b, c] = ring[..] {
        triangles.push([a, b, c]);
    }
    triangles
}

/// Joins two circles around the origin given as points sorted by angle, both
/// counter-clockwise. Indices of `inner` follow those of `outer`.
pub fn between_circles(outer: &[P], inner: &[P]) -> Vec<[usize; 3]> {
    let unwrap = |points: &[P]| -> Vec<f64> {
        let mut angles = vec![points[0][1].atan2(points[0][0])];
        for p in &points[1..] {
            let last = angles[angles.len() - 1];
            let step = (p[1].atan2(p[0]) - last).rem_euclid(std::f64::consts::TAU);
            // Rounding may turn a zero step into a full turn.
            angles.push(last + if step > 6.0 { 0.0 } else { step });
        }
        angles
    };
    let (a, mut b) = (unwrap(outer), unwrap(inner));
    // Start both circles at the closest directions.
    let n = b.len();
    let off = |j: usize| {
        let d = (b[j] - a[0]).rem_euclid(std::f64::consts::TAU);
        d.min(std::f64::consts::TAU - d)
    };
    let first = (0..n).min_by(|&i, &j| off(i).total_cmp(&off(j))).unwrap_or(0);
    let turns = ((a[0] - b[first]) / std::f64::consts::TAU).round();
    b = (0..=n)
        .map(|j| {
            let k = first + j;
            b[k % n] + std::f64::consts::TAU * (turns + (k / n) as f64)
        })
        .collect();
    let m = outer.len();
    let angle_a = |i: usize| a[i % m] + std::f64::consts::TAU * (i / m) as f64;
    let mut triangles = Vec::new();
    let (mut i, mut j) = (0, 0);
    while i < m || j < n {
        let inner_at = |j: usize| m + (first + j) % n;
        if j == n || (i < m && angle_a(i + 1) <= b[j + 1]) {
            triangles.push([i % m, (i + 1) % m, inner_at(j)]);
            i += 1;
        } else {
            triangles.push([i % m, inner_at(j + 1), inner_at(j)]);
            j += 1;
        }
    }
    triangles
}

#[cfg(test)]
mod tests {
    use super::*;

    fn circle(x: f64, y: f64, r: f64, n: usize, forward: bool) -> Vec<P> {
        (0..n)
            .map(|i| {
                let t = std::f64::consts::TAU * i as f64 / n as f64;
                let (s, c) = if forward { t } else { -t }.sin_cos();
                [x + r * c, y + r * s]
            })
            .collect()
    }

    fn area(points: &[P]) -> f64 {
        (0..points.len())
            .map(|i| {
                let (a, b) = (points[i], points[(i + 1) % points.len()]);
                (a[0] * b[1] - a[1] * b[0]) / 2.0
            })
            .sum()
    }

    /// The nearest corner of the outline is hidden behind the hole.
    #[test]
    fn bridges_do_not_cut_their_hole() {
        let outer = [[-1.0, -3.0], [30.0, -3.0], [30.0, 3.0], [-1.0, 3.0]];
        let holes = vec![circle(1.0, 0.0, 1.5, 90, false)];
        let all: Vec<P> = outer.iter().chain(&holes[0]).copied().collect();
        let triangles = polygon(&outer, &holes);
        assert_eq!(triangles.len(), all.len());
        for t in triangles {
            assert!(area(&t.map(|i| all[i])) > -1e-9);
        }
    }

    #[test]
    fn covers_a_disc_with_several_holes() {
        let outer = circle(0.0, 0.0, 10.0, 180, true);
        for count in 1..=5 {
            let mut holes = vec![circle(0.0, 0.0, 2.0, 180, false)];
            for k in 0..count {
                let t = std::f64::consts::TAU * k as f64 / count as f64;
                holes.push(circle(6.0 * t.cos(), 6.0 * t.sin(), 1.5, 180, false));
            }
            let all: Vec<P> = outer.iter().chain(holes.iter().flatten()).copied().collect();
            let triangles = polygon(&outer, &holes);
            assert_eq!(triangles.len(), all.len() + 2 * holes.len() - 2, "{count}");
            let covered: f64 = triangles.iter().map(|t| area(&t.map(|i| all[i]))).sum();
            let expected = area(&outer) + holes.iter().map(|h| area(h)).sum::<f64>();
            assert!((covered - expected).abs() < 1e-9, "{count}");
        }
    }
}
