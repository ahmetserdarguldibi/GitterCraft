//! Moving section frames and terminal planes, following Gitterburg's
//! `services/weave_solid` conventions. The host field is positive inside.
use super::{Layer, Segment, Station, Vec3, Vec3Geom};

pub(super) struct Tip {
    pub(super) point: Vec3,
    pub(super) normal: Vec3,
    pub(super) shared: bool,
}

pub(super) fn mark_shared(tips: &mut [Tip]) {
    let mut order = (0..tips.len()).collect::<Vec<_>>();
    order.sort_unstable_by(|a, b| {
        let (Some(x), Some(y)) = (tips.get(*a), tips.get(*b)) else {
            return std::cmp::Ordering::Equal;
        };
        x.point
            .x
            .total_cmp(&y.point.x)
            .then(x.point.y.total_cmp(&y.point.y))
            .then(x.point.z.total_cmp(&y.point.z))
    });
    for pair in order.windows(2) {
        if let &[a, b] = pair
            && let Ok([x, y]) = tips.get_disjoint_mut([a, b])
            && x.point == y.point
        {
            x.shared = true;
            y.shared = true;
        }
    }
}

pub(super) fn trace(path: &[Station], radius: f64, tips: &mut Vec<Tip>, edges: &mut Vec<Segment>) {
    let Some((&start, &end)) = path.first().zip(path.last()) else {
        return;
    };
    let Some(a) = path.iter().find_map(|st| (start.p - st.p).normalized()) else {
        return;
    };
    let Some(b) = path.iter().rev().find_map(|st| (end.p - st.p).normalized()) else {
        return;
    };
    let index = tips.len();
    tips.push(Tip {
        point: start.p,
        normal: a,
        shared: false,
    });
    tips.push(Tip {
        point: end.p,
        normal: b,
        shared: false,
    });
    let mut along = 0.;
    let total = path
        .windows(2)
        .map(|pair| match pair {
            [a, b] => (b.p - a.p).len(),
            _ => 0.,
        })
        .sum::<f64>();
    let mut up = Vec3::ZERO;
    for pair in path.windows(2) {
        let &[a, b] = pair else {
            continue;
        };
        let dir = b.p - a.p;
        let Some(axis) = dir.normalized() else {
            continue;
        };
        if up == Vec3::ZERO || axis.dot(up).abs() > 0.99999 {
            up = if axis.z.abs() < 0.95 {
                Vec3::Z
            } else {
                Vec3::Y
            };
        }
        let Some(side) = up.cross(axis).normalized() else {
            continue;
        };
        up = axis.cross(side);
        let lo = (along < radius).then_some(index);
        along += dir.len();
        let hi = (total - along < radius).then_some(index + 1);
        edges.push(Segment {
            ends: [false; 2],
            a,
            b,
            side,
            planes: [lo, hi].map(|v| v.map_or(0, |k| (k + 1) as u32)),
        });
    }
}

pub(super) fn sample(l: &Layer, step: f64, tips: &[Tip], edge: &Segment, p: Vec3) -> [f64; 2] {
    let dir = edge.b.p - edge.a.p;
    let len = dir.len();
    let axis = dir / len;
    let q = p - edge.a.p;
    let along = q.dot(axis);
    let pos = along.clamp(0., len);
    let r = edge.a.r + (edge.b.r - edge.a.r) * (pos / len);
    let x = q.dot(edge.side);
    let y = q.dot(axis.cross(edge.side));
    let field = |w: f64, axial: f64| {
        let rx = r * l.aspect() - w;
        let ry = r - w;
        let x = x / rx;
        let y = y / ry;
        let scale = rx.min(ry);
        let z = axial / scale;
        let cross = if l.section == "Rectangle" {
            (x * x).max(y * y)
        } else {
            x * x + y * y
        };
        (1. - cross - z * z) * scale * 0.5
    };
    let mut outer = field(0., along - pos);
    let mut inner = if l.wall > 0. {
        field(l.wall, along - pos)
    } else {
        -step
    };
    for id in edge.planes {
        if let Some(tip) = id.checked_sub(1).and_then(|i| tips.get(i as usize)) {
            // A full sample interval across a shared end keeps the joint
            // connected between grid planes. Bound it by the local section.
            let overlap = if tip.shared {
                (0.5 * step).min(r * l.aspect().min(1.))
            } else {
                0.
            };
            outer = outer.min(overlap - (p - tip.point).dot(tip.normal));
            if !tip.shared && l.wall > 0. {
                let axial = along - along.clamp(-step, len + step);
                inner = inner.max(field(l.wall, axial));
            }
        }
    }
    [outer, inner]
}
