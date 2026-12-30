//! Distance to the edges of the jittered Voronoi foam, the centrelines of its struts.
use super::{Point, noise};

/// Sites that can bound an edge near the query. More never matter at strut scale.
const NEAR: usize = 10;

fn dot(a: Point, b: Point) -> f64 {
    let ([a, b, c], [u, v, w]) = (a, b);
    a * u + b * v + c * w
}
fn cross(a: Point, b: Point) -> Point {
    let ([a, b, c], [u, v, w]) = (a, b);
    [b * w - c * v, c * u - a * w, a * v - b * u]
}
fn sum(a: Point, s: f64, b: Point, t: f64) -> Point {
    super::combine(a, b, |x, y| s * x + t * y)
}

/// Euclidean distance from `q` to the nearest edge where three cells meet, in cell units.
/// The gap between the first and third site distances is not a distance: its level sets
/// have knife edges along each strut, which a sample grid turns into saw teeth.
pub(super) fn edge_distance(q: Point) -> f64 {
    // The nearest sites in ascending distance, as offsets from the query.
    let mut near = [(f64::INFINITY, [0.; 3]); NEAR];
    let base = q.map(f64::floor);
    for n in 0..27 {
        let k = super::combine(base, [n / 9, n / 3 % 3, n % 3], |b, i| b + f64::from(i - 1));
        let [u, v, w] = k;
        let shift = [noise(u, v, w), noise(v, w, u + 7.), noise(w, u, v + 13.)];
        let s = super::combine(sum(k, 1., q, -1.), shift, |d, j| d + 0.25 + 0.5 * j);
        let mut item = (dot(s, s), s);
        for slot in &mut near {
            if item.0 < slot.0 {
                std::mem::swap(slot, &mut item);
            }
        }
    }
    let first = near.first().map_or(0., |s| s.0.sqrt());
    let mut best = f64::INFINITY;
    for (c, &(dc, sc)) in near.iter().enumerate().skip(2) {
        // Every site of an edge within `best` is at most twice that beyond the nearest one.
        if dc.sqrt() - first >= 2. * best {
            break;
        }
        for (b, &(db, sb)) in near.iter().enumerate().take(c).skip(1) {
            for (a, &(da, sa)) in near.iter().enumerate().take(b) {
                // The edge lies on both bisector planes n·p = m of a with b and c.
                let (nb, nc) = (sum(sb, 1., sa, -1.), sum(sc, 1., sa, -1.));
                let (mb, mc) = ((db - da) * 0.5, (dc - da) * 0.5);
                let along = cross(nb, nc);
                let size = dot(along, along);
                if size < 1e-12 {
                    continue;
                }
                let foot = sum(cross(nc, along), mb / size, cross(along, nb), mc / size);
                let gap = dot(foot, foot);
                if gap >= best * best {
                    continue;
                }
                // Keep the part of the line that no other site is closer to.
                let (mut low, mut high) = (f64::NEG_INFINITY, f64::INFINITY);
                for (k, &(dk, sk)) in near.iter().enumerate() {
                    if k == a || k == b || k == c || !dk.is_finite() {
                        continue;
                    }
                    let n = sum(sk, 1., sa, -1.);
                    let slope = dot(n, along);
                    let room = (dk - da) * 0.5 - dot(n, foot);
                    if slope.abs() < 1e-12 {
                        if room < 0. {
                            low = f64::INFINITY;
                        }
                    } else if slope > 0. {
                        high = high.min(room / slope);
                    } else {
                        low = low.max(room / slope);
                    }
                }
                if low <= high {
                    let t = 0_f64.max(low).min(high);
                    best = best.min((gap + t * t * size).sqrt());
                }
            }
        }
    }
    best
}
