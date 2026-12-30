//! Joint poses and approximate soft tissue regions on user-provided voxel bodies.
use super::{
    Layer, Output, Point,
    voxel::{self, Volume},
};
use crate::vec_geom::Vec3Geom;
use crate::{Aabb3, affine};
use cad_values::Vec3;

/// Stable pattern identifiers for structure.anatomy.
pub const PATTERNS: &[&str] = &[
    "Joint",
    "Soft joint",
    "Region placement",
    "Tissue set",
    "Dermis",
    "Fat",
    "Core",
];

/// Each region supplies its retained scalar field and its presentation mesh.
pub type Region = (Volume, Output);

fn direction(axis: &str) -> Result<Point, &'static str> {
    match axis {
        "X" => Ok([1., 0., 0.]),
        "Y" => Ok([0., 1., 0.]),
        "Z" => Ok([0., 0., 1.]),
        "-X" => Ok([-1., 0., 0.]),
        "-Y" => Ok([0., -1., 0.]),
        "-Z" => Ok([0., 0., -1.]),
        _ => Err("Choose X, Y, Z or a reversed axis"),
    }
}

fn rotate(pivot: Point, axis: Point, angle: f64) -> Result<affine::Matrix, &'static str> {
    affine::rotation(pivot, axis, angle).map_err(|_| "Invalid joint motion")
}

/// Arc extrema over all intermediate angles. Every corner follows a
/// circle, and a chord's maximum deviation is bounded by r * angle²/8.
fn swept_bounds(
    bounds: Aabb3,
    pivot: Point,
    axis: Point,
    angle: f64,
) -> Result<Aabb3, &'static str> {
    let mut result = bounds;
    let mut radius: f64 = 0.;
    let delta = angle / 24.;
    for i in 1..=24 {
        let m = rotate(pivot, axis, delta * f64::from(i))?;
        let turned = bounds.image_bounds(|p| {
            radius = radius.max((p - Vec3::from(pivot)).len());
            Vec3::from(affine::apply_point(&m, [p.x, p.y, p.z]))
        });
        result = result.union(&turned);
    }
    let margin = Vec3::from([radius * delta * delta / 8.; 3]);
    Ok(Aabb3 {
        min: result.min - margin,
        max: result.max + margin,
    })
}

fn pose(
    stock: &Volume,
    layer: &Layer,
    origin: Point,
    step: f64,
    available: Option<u64>,
) -> Result<Region, &'static str> {
    let axis = direction(&layer.axis)?;
    let angle = layer.angle;
    if !angle.is_finite() || angle.abs() > std::f64::consts::TAU {
        return Err("Use a joint angle between minus and plus one turn");
    }
    let full = rotate(origin, axis, angle)?;
    let inverse = rotate(origin, axis, -angle)?;
    if layer.pattern == "Joint" || angle == 0. {
        return stock.transformed(&full, &inverse, step, available);
    }
    let distal = direction(&layer.design.profile)?;
    let half = layer.thickness;
    if angle.abs() >= std::f64::consts::PI
        || !(step..=1e5).contains(&half)
        || Vec3::from(axis).dot(Vec3::from(distal)) != 0.
    {
        return Err(
            "Use perpendicular axes, less than 180 degrees and at least one cell of transition",
        );
    }
    let middle = rotate([0.; 3], axis, angle * 0.5)?;
    let normal = Vec3::from(affine::apply_point(&middle, distal));
    let center = Vec3::from(origin);
    let bounds = swept_bounds(stock.bounds, origin, axis, angle)?;
    // The bisector is common to every tissue layer. Outside the band,
    // one half stays fixed and the other follows the rigid attachment.
    let field = |p: Point| {
        let s = (Vec3::from(p) - center).dot(normal);
        if s <= -half {
            return stock.sample(p);
        }
        if s >= half {
            return stock.sample(affine::apply_point(&inverse, p));
        }
        let t = 0.5 * (1. + s / half);
        let blend = t * t * (3. - 2. * t);
        let m = rotate(origin, axis, -angle * blend).unwrap_or(inverse);
        stock.sample(affine::apply_point(&m, p))
    };
    voxel::build(bounds, &[], step, available, Some(&field), |_, _| None)
}

fn place(
    stock: &Volume,
    l: &Layer,
    shift: Point,
    step: f64,
    available: Option<u64>,
) -> Result<Region, &'static str> {
    let changes = [l.start, l.level, l.gradient];
    if !changes.iter().all(|x| (-99.0..=9900.).contains(x)) {
        return Err("Use a regional scale change between -99 and 9900 percent");
    }
    let [x, y, z] = changes.map(|c| 1. + 0.01 * c);
    let origin = (stock.bounds.min + stock.bounds.max) * 0.5;
    let dest = origin + Vec3::from(shift);
    let bounds = stock.bounds.image_bounds(|p| {
        let v = p - origin;
        dest + Vec3::new(v.x * x, v.y * y, v.z * z)
    });
    let field = |p: Point| {
        let v = Vec3::from(p) - dest;
        stock.sample([origin.x + v.x / x, origin.y + v.y / y, origin.z + v.z / z])
    };
    voxel::build(bounds, &[], step, available, Some(&field), |_, _| None)
}

/// Evaluate a local pose, regional transform or tissue extraction on the
/// previous voxel result. The three outputs of a tissue set share thresholds.
pub fn apply(
    stock: &Volume,
    layer: &Layer,
    step: f64,
    available: Option<u64>,
) -> Result<Vec<Region>, &'static str> {
    let origin = [layer.offset_u, layer.offset_v, layer.gap];
    if !(1e-6..=1e6).contains(&step) || !origin.iter().all(|v| v.abs() <= 1e7) {
        return Err("Check position and grid spacing");
    }
    match layer.pattern.as_str() {
        "Joint" | "Soft joint" => Ok(vec![pose(stock, layer, origin, step, available)?]),
        "Region placement" => Ok(vec![place(stock, layer, origin, step, available)?]),
        _ => tissue(stock, layer, step, available),
    }
}

#[derive(Clone, Copy)]
struct Line {
    first: usize,
    stride: usize,
    len: usize,
    pitch: f64,
}
impl Line {
    fn slots(self) -> impl DoubleEndedIterator<Item = usize> {
        (0..self.len).map(move |n| self.first + n * self.stride)
    }
}

// Every axis has contiguous *blocks* made of stride interleaved lines.
fn lines(stock: &Volume, axis: usize) -> impl Iterator<Item = Line> {
    let stride = stock.n.iter().take(axis).product::<usize>();
    let len = stock.n.get(axis).copied().unwrap_or(1);
    let pitch = stock.spacing.get(axis).copied().unwrap_or(1.);
    let block = len * stride;
    (0..stock.data.len() / block).flat_map(move |b| {
        (0..stride).map(move |k| Line {
            first: b * block + k,
            stride,
            len,
            pitch,
        })
    })
}

// Along each ray seed the nearest *interpolated* material boundary, not
// the nearest negative voxel centre. Seed from both sides of each crossing.
fn crossings(line: Line, src: &[f32], dist: &mut [f32]) -> Result<(), &'static str> {
    let mut walk = |i: usize, prior: &mut Option<f64>, d: &mut f64| -> Result<(), &'static str> {
        let v = f64::from(*src.get(i).ok_or(super::MEMORY)?);
        if let Some(prev) = *prior {
            if (v > 0.) == (prev > 0.) {
                *d += line.pitch;
            } else {
                *d = line.pitch * v.abs() / (v - prev).abs();
            }
        }
        *prior = Some(v);
        let value = dist.get_mut(i).ok_or(super::MEMORY)?;
        *value = value.min((*d * *d) as f32);
        Ok(())
    };
    let (mut prior, mut d) = (None, f64::INFINITY);
    for i in line.slots() {
        walk(i, &mut prior, &mut d)?;
    }
    (prior, d) = (None, f64::INFINITY);
    for i in line.slots().rev() {
        walk(i, &mut prior, &mut d)?;
    }
    Ok(())
}

#[derive(Clone, Copy)]
struct Site {
    x: f64,
    y: f64,
    first: f64,
}

// Minimise (x - x_i)^2 + d_i² by retaining the lower envelope of the
// parabolas. At most one push and one removal per site.
fn propagate(line: Line, dist: &mut [f32], hull: &mut Vec<Site>) -> Result<(), &'static str> {
    hull.clear();
    for (k, i) in line.slots().enumerate() {
        let y = f64::from(*dist.get(i).ok_or(super::MEMORY)?);
        if !y.is_finite() {
            continue;
        }
        let x = k as f64 * line.pitch;
        let mut first = f64::NEG_INFINITY;
        while let Some(last) = hull.last() {
            let cut = 0.5 * (x + last.x + (y - last.y) / (x - last.x));
            if cut > last.first {
                first = cut;
                break;
            }
            hull.pop();
        }
        hull.push(Site { x, y, first });
    }
    let mut sites = hull.iter().peekable();
    let Some(mut site) = sites.next() else {
        return Ok(());
    };
    for (k, i) in line.slots().enumerate() {
        let x = k as f64 * line.pitch;
        while let Some(next) = sites.next_if(|n| n.first <= x) {
            site = next;
        }
        let dx = x - site.x;
        *dist.get_mut(i).ok_or(super::MEMORY)? = (site.y + dx * dx) as f32;
    }
    Ok(())
}

fn depths(stock: &Volume, available: u64) -> Result<Volume, &'static str> {
    let n = stock.data.len();
    if stock.n.into_iter().any(|d| d < 3)
        || stock.n.into_iter().try_fold(1usize, usize::checked_mul) != Some(n)
        || stock.spacing.iter().any(|h| !(1e-6..=1e6).contains(h))
    {
        return Err("Invalid tissue grid");
    }
    let longest = stock.n.into_iter().max().unwrap_or(0);
    if n as u64 * 8 + longest as u64 * size_of::<Site>() as u64 > available / 2 {
        return Err(super::MEMORY);
    }
    let mut hull = Vec::new();
    hull.try_reserve_exact(longest).map_err(|_| super::MEMORY)?;
    let mut field = Volume::default();
    field.bounds = stock.bounds;
    field.origin = stock.origin;
    field.spacing = stock.spacing;
    field.n = stock.n;
    field.data = super::filled(n, f32::INFINITY)?.into();
    let mut dist = super::filled(n, f32::INFINITY)?;
    for axis in 0..3 {
        dist.fill(f32::INFINITY);
        for line in lines(stock, axis) {
            crossings(line, &stock.data, &mut dist)?;
        }
        for other in 0..3 {
            if axis != other {
                for line in lines(stock, other) {
                    propagate(line, &mut dist, &mut hull)?;
                }
            }
        }
        for (out, d) in field.data.iter_mut().zip(&dist) {
            *out = out.min(*d);
        }
    }
    for (out, &v) in field.data.iter_mut().zip(&stock.data) {
        if !out.is_finite() || !v.is_finite() {
            return Err("Expected a closed tissue region");
        }
        *out = if v > 0. { out.sqrt() } else { -out.sqrt() };
    }
    Ok(field)
}

fn tissue(
    stock: &Volume,
    layer: &Layer,
    step: f64,
    available: Option<u64>,
) -> Result<Vec<Region>, &'static str> {
    let skin = layer.skin;
    let fat = layer.pitch;
    if !(1.0..=4.).contains(&skin) || !(1.0..=10.).contains(&fat) {
        return Err("Use 1–4 mm dermis and 1–10 mm fat depth");
    }
    let kind = layer.pattern.as_str();
    let intervals = match kind {
        "Tissue set" => &["Core", "Fat", "Dermis"][..],
        "Core" => &["Core"][..],
        "Fat" => &["Fat"][..],
        "Dermis" => &["Dermis"][..],
        _ => return Err("Unknown tissue layer"),
    };
    if (intervals.contains(&"Dermis") && skin < 2. * step)
        || (intervals.contains(&"Fat") && fat < 2. * step)
    {
        return Err("Use at least two grid intervals through each layer");
    }
    let ram = available.unwrap_or(512 << 20);
    let depth = depths(stock, ram)?;
    let budget = (ram.saturating_sub(depth.data.len() as u64 * 4)) / intervals.len() as u64;
    let mut results = Vec::new();
    for &region in intervals {
        let field = |q| {
            let d = depth.sample(q);
            match region {
                "Core" => d - (skin + fat),
                "Fat" => (d - skin).min(skin + fat - d),
                _ => d.min(skin - d),
            }
        };
        let output = voxel::build(
            stock.bounds,
            &[],
            step,
            Some(budget),
            Some(&field),
            |_, _| None,
        )?;
        results.push(output);
    }
    Ok(results)
}

#[cfg(test)]
mod tests {
    use super::super::tests::layer;
    use super::*;

    fn block(low: Point, size: Point) -> Volume {
        voxel::Primitive::Block {
            low: Vec3::from(low),
            size: Vec3::from(size),
        }
        .evaluate(0.5, None)
        .unwrap()
        .0
    }

    #[test]
    fn posed_chain_and_fixed_side() {
        let source = block([2., -1., -1.], [8., 2., 2.]);
        let mut hinge = layer("anatomy", "Joint");
        hinge.offset_u = 1.;
        hinge.angle = std::f64::consts::FRAC_PI_2;
        let moved = apply(&source, &hinge, 0.5, None).unwrap();
        let after = &moved[0].0;
        assert!(after.sample([1., 6., 0.]) > 0.);
        assert!(after.sample([7., 0., 0.]) < 0.);
        let back = layer("anatomy", "Joint");
        let mut undo = back;
        undo.offset_u = 1.;
        undo.angle = -hinge.angle;
        let restored = apply(after, &undo, 0.5, None).unwrap();
        assert!(restored[0].0.sample([7., 0., 0.]) > 0.);

        let body = block([-10., -1., -1.], [20., 2., 2.]);
        let mut soft = layer("anatomy", "Soft joint");
        soft.angle = std::f64::consts::FRAC_PI_2;
        soft.design.profile = "X".into();
        soft.thickness = 3.;
        let output = apply(&body, &soft, 0.5, None).unwrap();
        let posed = &output[0].0;
        assert!(posed.sample([-7., 0., 0.]) > 0.);
        assert!(posed.sample([0., 7., 0.]) > 0.);
        assert!(posed.sample([7., 0., 0.]) < 0.);
        assert!(posed.sample([0., 0., 0.]) > 0.);
        soft.design.profile = "Z".into();
        assert!(apply(&body, &soft, 0.5, None).is_err());
    }

    #[test]
    fn placement_keeps_centre_and_changes_each_span() {
        let source = block([-4., -4., -4.], [8., 8., 8.]);
        let mut p = layer("anatomy", "Region placement");
        p.offset_u = 12.;
        p.start = 50.;
        p.level = -50.;
        p.gradient = 25.;
        let out = apply(&source, &p, 0.5, None).unwrap();
        let grid = &out[0].0;
        assert!(grid.sample([17., 0., 4.5]) > 0.);
        assert!(grid.sample([12., 3., 0.]) < 0.);
        assert!(grid.sample([0., 0., 0.]) < 0.);
        p.level = -100.;
        assert!(apply(&source, &p, 0.5, None).is_err());
    }

    #[test]
    fn tissue_depths_match_block_and_partitions_are_adjacent() {
        let source = block([0.; 3], [20.; 3]);
        let distance = depths(&source, 128 << 20).unwrap();
        for x in [0.5, 2.5, 4., 7., 8.5] {
            assert!((distance.sample([x, 10., 10.]) - x).abs() < 0.05);
        }
        let mut controls = layer("anatomy", "Tissue set");
        controls.skin = 2.;
        controls.pitch = 4.;
        let outputs = apply(&source, &controls, 0.5, None).unwrap();
        assert_eq!(outputs.len(), 3);
        for (position, index) in [(1., 2), (3., 1), (5., 1), (7., 0), (9., 0)] {
            for (i, (field, mesh)) in outputs.iter().enumerate() {
                assert!(!mesh.1.is_empty());
                assert_eq!(field.sample([position, 10., 10.]) > 0., index == i);
            }
        }
        let mut turn = layer("anatomy", "Joint");
        turn.angle = 20f64.to_radians();
        for (part, _) in outputs {
            let result = apply(&part, &turn, 0.5, None).unwrap();
            assert!(!result[0].1.1.is_empty());
        }
        assert!(apply(&source, &controls, 0.5, Some(128)).is_err());
        controls.skin = 0.5;
        assert!(apply(&source, &controls, 0.5, None).is_err());
    }

    #[test]
    fn distance_to_crossings_agrees_with_exhaustive_search() {
        let stock = voxel::Primitive::Ball {
            center: Vec3::new(1., 3., -4.),
            radius: 2.7,
        }
        .evaluate(0.5, None)
        .unwrap()
        .0;
        let distance = depths(&stock, 128 << 20).unwrap();
        let [nx, ny, _] = stock.n;
        let position = |i: usize| {
            let [a, b, c] = stock.spacing;
            Vec3::new(
                (i % nx) as f64 * a,
                (i / nx % ny) as f64 * b,
                (i / nx / ny) as f64 * c,
            )
        };
        let mut points = Vec::new();
        for axis in 0..3 {
            for line in lines(&stock, axis) {
                for (i, j) in line.slots().zip(line.slots().skip(1)) {
                    let a = f64::from(stock.data[i]);
                    let b = f64::from(stock.data[j]);
                    if (a > 0.) != (b > 0.) {
                        points.push(position(i) + (position(j) - position(i)) * (a / (a - b)));
                    }
                }
            }
        }
        for (i, &d) in distance.data.iter().enumerate().step_by(11) {
            let expected = points
                .iter()
                .map(|p| (*p - position(i)).len())
                .fold(f64::INFINITY, f64::min);
            assert!((expected - f64::from(d.abs())).abs() < 1e-5);
        }
    }
}
