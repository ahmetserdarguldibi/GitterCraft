//! Transfer the existing forward-only yarn tree to the active grid device.
//! Edge stations are in the local stock frame. Keep the relative direction
//! in f64 until upload so short segments do not disappear on conversion.
use super::{Layer, Paths};
use crate::structures::{Grid, Point, combine, voxel::compute};
use cad_values::Vec3;

fn packet(data: &mut Vec<f32>, point: Vec3) {
    data.extend([point.x as f32, point.y as f32, point.z as f32]);
}

/// Produce the entire slab, or decline it for host evaluation. A zero value
/// is also a per-sample request to resolve a near-degenerate query on CPU.
pub(in crate::structures) fn sample(
    paths: &Paths,
    layer: &Layer,
    grid: &Grid,
    low: Point,
    values: &mut [f64],
) -> bool {
    if layer.design.joint > 0. {
        return false;
    }
    let Some(device) = compute::device(values.len()) else {
        return false;
    };
    let [nx, ny, nz] = grid.n;
    let plane = nx * ny;
    let rows = 16_777_216 / plane;
    let aspect = layer.aspect();
    if rows == 0
        || paths.edges.len() > 1_000_000
        || paths.nodes.len() > 1_000_000
        || !(0.1..=10.).contains(&aspect)
    {
        return false;
    }
    let offset = combine(grid.point(0), low, |p, b| p - b);
    let extent = offset
        .into_iter()
        .zip(grid.spacing)
        .zip([nx, ny, nz])
        .map(|((p, h), n)| p.abs() + h.abs() * n as f64)
        .fold(layer.thickness, f64::max);
    // Keep the f32 rounding budget inside the host's sign-recheck band.
    // Very thin bores or nearly flat ellipses are better sampled in f64.
    let mut scale = aspect.max(1. / aspect);
    let transported = !paths.tips.is_empty();
    if (layer.section == "Ellipse" || transported) && layer.wall > 0. {
        let r = 0.5 * layer.thickness * (1. + layer.gradient.min(0.) / 100.);
        let inner = (r * aspect - layer.wall) / (r - layer.wall);
        scale = scale.max(inner).max(1. / inner);
    }
    if !scale.is_finite() || extent * scale * 32. * f64::from(f32::EPSILON) > grid.step * 0.005 {
        return false;
    }
    let mut nodes = Vec::new();
    let mut edges = Vec::new();
    // One-based plane IDs allow both tips of a short path on one edge.
    // Keep the shared tip table in the same storage buffer as the edges.
    let plane_base = paths.edges.len() * if transported { 13 } else { 11 };
    let Some(words) = paths
        .tips
        .len()
        .checked_mul(7)
        .and_then(|n| n.checked_add(plane_base))
    else {
        return false;
    };
    if words > 16_777_216 {
        return false;
    }
    if nodes.try_reserve_exact(9 * paths.nodes.len()).is_err()
        || edges.try_reserve_exact(words).is_err()
    {
        return false;
    }
    for node in &paths.nodes {
        packet(&mut nodes, node.bounds.min);
        packet(&mut nodes, node.bounds.max);
        nodes.extend([
            node.range.start as f32,
            node.range.end as f32,
            node.skip as f32,
        ]);
    }
    for edge in &paths.edges {
        packet(&mut edges, edge.a.p);
        packet(&mut edges, edge.b.p - edge.a.p);
        packet(&mut edges, edge.side);
        edges.extend([edge.a.r as f32, (edge.b.r - edge.a.r) as f32]);
        if transported {
            if edge.planes.iter().any(|&i| i as usize > paths.tips.len()) {
                return false;
            }
            edges.extend(edge.planes.map(|i| i as f32));
        }
    }
    for tip in &paths.tips {
        packet(&mut edges, tip.point);
        packet(&mut edges, tip.normal);
        edges.push(if tip.shared { 1. } else { 0. });
    }
    if !nodes.iter().chain(&edges).all(|x| x.is_finite()) {
        return false;
    }
    let kind = match layer.section.as_str() {
        "Ellipse" => 1.,
        "Rectangle" => 2.,
        _ => 0.,
    };
    for (i, part) in values.chunks_mut(plane * rows).enumerate() {
        let mut h = vec![0., nx as f32, ny as f32];
        h.extend(grid.spacing.map(|s| s as f32));
        h.push(30.);
        h.extend(combine(grid.point(i * rows * plane), low, |p, b| p - b).map(|x| x as f32));
        h.extend([grid.step as f32, aspect as f32, layer.wall as f32, kind]);
        if transported {
            h.push(plane_base as f32);
        }
        if !h.iter().all(|v| v.is_finite())
            || !compute::dispatch(&*device, &h, &nodes, &edges, part)
        {
            return false;
        }
    }
    true
}
