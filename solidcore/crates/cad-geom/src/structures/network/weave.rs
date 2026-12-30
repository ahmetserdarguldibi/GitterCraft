//! Woven spans and shared-pitch, paired helices. Adapted with the owner's
//! permission from Gitterburg `core/weave` and `core/weave_helical`.
use super::{Layer, Point, Station, TAU, Vec3, Vec3Geom, det, helical_progress};

fn pitch([a, b, c, d]: [Station; 4]) -> f64 {
    [
        (a.p - b.p).len(),
        (b.p - c.p).len(),
        (c.p - d.p).len(),
        (d.p - a.p).len(),
    ]
    .into_iter()
    .fold(f64::INFINITY, f64::min)
}

// The two diagonals on a sphere share the radial projection of the
// four-vertex centroid. At high latitude that is off the parameter midpoint.
fn projected(
    l: &Layer,
    span: Point,
    [a, b, c, d]: [Station; 4],
    mut mid: Station,
) -> Option<Station> {
    let design = &l.design;
    if !design.stations.is_empty()
        || !design.modifiers.is_empty()
        || design.wrap.is_some()
        || design.studio.guides.iter().any(|g| !g.is_empty())
        || l.angle != 0.
    {
        return None;
    }
    let spherical = design.profile == "Sphere";
    if design.pitch_lift.is_none() {
        return (design.profile == "Cylinder" && design.density == 0.).then_some(mid);
    }
    if !(spherical || design.profile == "Cylinder") {
        return None;
    }
    let [x, y, z] = span;
    if x != y || (spherical && x != z) {
        return (design.profile == "Cylinder").then_some(mid);
    }
    // In a volume each layer shares the carrier axis, with a distinct
    // radius. Use the undeformed sample to recover that layer radius.
    let radius = if spherical {
        x * 0.5 + design.clearance
    } else {
        let q = mid.p - Vec3::from(span) * 0.5;
        (q.x * q.x + q.y * q.y).sqrt()
    };
    mid.p = (a.p + b.p + c.p + d.p) * 0.25;
    let mut v = mid.p - Vec3::from(span) * 0.5;
    if !spherical {
        v.z = 0.;
    }
    mid.normal = v.normalized()?;
    mid.p += mid.normal * radius - v;
    Some(mid)
}

fn offset(
    at: &impl Fn(f64, f64) -> Station,
    s: f64,
    t: f64,
    height: f64,
    [du, dv]: [f64; 2],
) -> Station {
    let mut st = at(s, t);
    let u = at(s + du, t).p - at(s - du, t).p;
    let v = at(s, t + dv).p - at(s, t - dv).p;
    let n = u.cross(v);
    st.normal = n * (1. / n.len().max(1e-25));
    st.shifted(height)
}

pub(super) struct Pair {
    pub(super) wires: [Vec<Station>; 2],
}

impl Pair {
    pub(super) fn new(
        l: &Layer,
        span: Point,
        at: &impl Fn(f64, f64) -> Station,
        sign: f64,
        flat: bool,
    ) -> Self {
        let corners = [at(0., 0.), at(1., 0.), at(1., 1.), at(0., 1.)];
        let pitch = pitch(corners);
        let middle = at(0.5, 0.5);
        let lift = sign
            * l.design.pitch_lift.map_or_else(
                || if l.gap > 0. { l.gap } else { 1.45 * middle.r },
                |pct| pitch * pct * 0.01,
            );
        let helix = (l.pattern == "Adaptive Helix" && !flat).then(|| helical_progress(at));
        let reference = l.design.pitch_lift.is_some();
        let wrap_normal = if reference && l.design.wrap.is_some() && helix.is_none() {
            let [a, b, _, d] = corners;
            (b.p - a.p).cross(d.p - a.p).normalized()
        } else {
            None
        };
        let bow = if flat {
            Some(middle)
        } else if helix.is_none() {
            projected(l, span, corners, middle)
        } else {
            None
        };
        let [u, v] = l.design.divisions.map(f64::from);
        let delta = if helix.is_some() {
            [u * 1e-6, v * 1e-6]
        } else {
            [u * 1e-5 / TAU, v * 1e-5]
        };
        let sample = |line: usize, k: usize, n: usize| {
            let t = k as f64 / n as f64;
            let (mut start, end, height) = if line == 0 {
                (corners[0], corners[2], lift)
            } else {
                (corners[1], corners[3], -lift)
            };
            if k == 0 {
                return start;
            }
            if k == n {
                return end;
            }
            if let Some(center) = bow {
                let control = center.shifted(height).p - (start.p + end.p) * 0.5;
                start.p = start.p * (1. - t) + end.p * t + control * (4. * t * (1. - t));
                let st = at(if line == 0 { t } else { 1. - t }, t);
                start.r = st.r;
                start.normal = st.normal;
                return start;
            }
            let f = helix.as_ref().map_or(t, |progress| {
                let i = (12 * k) / n;
                let fraction = (12 * k % n) as f64 / n as f64;
                let left = if i == 0 {
                    0.
                } else {
                    progress.get(i - 1).copied().unwrap_or(1.)
                };
                let right = progress.get(i).copied().unwrap_or(1.);
                left + (right - left) * fraction
            });
            let s = if line == 0 { f } else { 1. - f };
            let wave = det::sin(TAU * 0.5 * t);
            if !reference {
                return at(s, t).shifted(wave * wave * height);
            }
            if let Some(normal) = wrap_normal {
                return Station { normal, ..at(s, t) }.shifted(wave * wave * height);
            }
            offset(at, s, t, wave * wave * height, delta)
        };
        // Refine both wires together. Retain even samples exactly when
        // bisecting each chord so the crossing and welds stay stationary.
        let mut n = 12;
        let mut wires = [0, 1].map(|line| (0..=n).map(|k| sample(line, k, n)).collect::<Vec<_>>());
        while reference
            && helix.is_some()
            && n < 48
            && wires.iter().any(|wire| {
                wire.windows(3)
                    .any(|w| matches!(w,[a,b,c] if (a.p-b.p*2.+c.p).len()>0.016*pitch))
            })
        {
            n *= 2;
            for (line, wire) in wires.iter_mut().enumerate() {
                let mut next = Vec::with_capacity(n + 1);
                for (i, &p) in wire.iter().enumerate() {
                    if i > 0 {
                        next.push(sample(line, 2 * i - 1, n));
                    }
                    next.push(p);
                }
                *wire = next;
            }
        }
        Self { wires }
    }

    pub(super) fn emit(&self, edit: u16, links: bool, push: &mut impl FnMut(&[Station])) {
        let [a, b] = &self.wires;
        if !matches!(edit, 2 | 4) {
            push(a);
        }
        if !matches!(edit, 3 | 4) {
            push(b);
        }
        if (links || edit == 5)
            && !matches!(edit, 2..=4)
            && let (Some(&x), Some(&y)) = (a.get(a.len() / 2), b.get(b.len() / 2))
        {
            push(&[x, y]);
        }
    }
}
