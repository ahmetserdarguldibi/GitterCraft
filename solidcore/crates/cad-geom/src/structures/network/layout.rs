//! Surface controls adapted from the owner's Weave topology and cap algorithms.
use super::{
    Design, Envelope, Layer, Mask, Modifier, PATTERNS, Point, Station, Vec3, curves::Curve,
    density, station, weave,
};

#[derive(Debug, Clone, Copy)]
pub(super) struct Cap {
    mode: u16,
    counts: [u16; 2],
    hole: f64,
}

/// Surface layouts stored on an evaluated structure, rebuilt by timeline edits.
#[derive(Debug, Clone, Default)]
pub struct Layout {
    profile: Option<Profile>,
    guides: [Option<Guide>; 2],
    pub(super) ranges: Vec<(usize, [f64; 2])>,
    pub(super) poles: [u16; 2],
    pub(super) caps: [Option<Cap>; 2],
    pub(super) sides: Option<[u16; 4]>,
    rings: Vec<u16>,
    curves: [Option<Curve>; 7],
    thickness: [Option<Curve>; 3],
    tips: Option<[f64; 2]>,
    limits: Option<[f64; 2]>,
    no_wall: bool,
    layers: u16,
}

#[derive(Debug, Clone)]
struct Guide {
    spline: Curve,
    heights: Vec<f64>,
}

impl Guide {
    fn new(data: &[u16]) -> Result<Self, &'static str> {
        let (rows, rest) = data.as_chunks::<3>();
        if !rest.is_empty()
            || !matches!(rows.first(), Some([0, ..]))
            || !matches!(rows.last(), Some([10000, ..]))
            || rows
                .iter()
                .any(|&[_, a, b]| a > 20000 || b >= 10000 || a == 20000 && b != 0)
        {
            return Err("Guide heights must span 0–100 percent with offsets within ±10000 mm");
        }
        let pairs = rows
            .iter()
            .map(|&[h, a, b]| {
                [
                    f64::from(h) * 0.0001,
                    f64::from(a) - 10000. + f64::from(b) * 0.0001,
                ]
            })
            .collect::<Vec<_>>();
        let spline = Curve::interpolate(&pairs, 2, false)?;
        let heights = pairs.iter().map(|p| p[0]).collect();
        Ok(Self { spline, heights })
    }
}

#[derive(Debug, Clone)]
struct Profile {
    curves: [Curve; 3],
    stations: Vec<f64>,
}

impl Profile {
    fn new(method: u16, data: &[u16]) -> Result<Self, &'static str> {
        let (rows, rest) = data.as_chunks::<4>();
        if !rest.is_empty()
            || !matches!(rows.first(), Some([0, ..]))
            || !matches!(rows.last(), Some([10000, ..]))
            || rows.iter().any(|&[_, x, y, angle]| {
                !(100..=40000).contains(&x) || !(100..=40000).contains(&y) || angle > 14400
            })
        {
            return Err("Check section heights, X/Y scale and rotation");
        }
        let stations = rows
            .iter()
            .map(|r| f64::from(r[0]) * 0.0001)
            .collect::<Vec<_>>();
        let component = |column: usize| {
            let pairs = rows
                .iter()
                .zip(&stations)
                .map(|(r, &h)| [h, f64::from(r.get(column).copied().unwrap_or_default())])
                .collect::<Vec<_>>();
            Curve::interpolate(&pairs, method, false)
        };
        let curves = [component(1)?, component(2)?, component(3)?];
        Ok(Self { curves, stations })
    }

    fn map(&self, p: Vec3, [x, y, h]: Point) -> Vec3 {
        let t = p.z / h;
        let [a, b, angle] = self.curves.each_ref().map(|c| c.value(t));
        let u = (p.x - x * 0.5) * a.clamp(100., 40000.) * 0.0001;
        let v = (p.y - y * 0.5) * b.clamp(100., 40000.) * 0.0001;
        let (s, c) = super::det::sin_cos((angle - 7200.).clamp(-7200., 7200.) * super::TAU / 3600.);
        Vec3::new(x * 0.5 + c * u - s * v, y * 0.5 + s * u + c * v, p.z)
    }
}

const INVALID: &str = "Check ring counts, cap pattern and carrier dimensions";

fn mode(n: u16, auto: &str) -> Option<&str> {
    match n {
        0 => Some("Open"),
        1 => Some("Radial"),
        255 => Some(auto),
        _ => PATTERNS
            .get(usize::from(n) - 2)
            .copied()
            .filter(|s| *s != "Gitterburg.Weave/1"),
    }
}

/// Nine equally spaced samples in the same hundredths used by curve controls.
pub fn curve_preset(axis: u16, index: usize) -> Option<Vec<u16>> {
    if axis > 6 {
        return None;
    }
    let mut values = vec![axis, 1];
    for i in 0..=8u16 {
        let t = f64::from(i) / 8.;
        let weight = match index {
            0 => 1.,
            1 => t + 0.5,
            2 => 1.5 - t,
            3 => 1. + (std::f64::consts::PI * t).sin().powi(2),
            4 => 1. + (std::f64::consts::PI * t).cos().powi(2),
            5 => 0.5 + 2. * (t - 0.5).powi(2),
            6 => 1. + 0.4 * (std::f64::consts::TAU * t).sin(),
            7 => 1. + (-((t - 0.5) / 0.19).powi(2)).exp(),
            8 => (t - 0.5).exp(),
            9 => 0.5 + (t * (std::f64::consts::E - 1.)).ln_1p(),
            10 => 1. + 0.6 * (-((t - 0.3) / 0.17).powi(2)).exp(),
            _ => return None,
        };
        let y = if i == 8 && matches!(axis, 4 | 6) {
            *values.get(3)?
        } else {
            (weight * 100.).round() as u16
        };
        values.extend([1250 * i, y]);
    }
    Some(values)
}

impl Layout {
    pub(super) fn guide(&mut self, axis: u16, data: &[u16]) -> Result<(), &'static str> {
        *self
            .guides
            .get_mut(usize::from(axis))
            .ok_or("Choose guide X or Y")? = Some(Guide::new(data)?);
        Ok(())
    }

    pub(super) fn profile(&mut self, method: u16, data: &[u16]) -> Result<(), &'static str> {
        self.profile = Some(Profile::new(method, data)?);
        Ok(())
    }
    pub(super) fn adjust(&mut self, c: &Layer) -> Result<(), &'static str> {
        match (c.pattern.as_str(), c.design.cage.as_slice()) {
            ("Ring counts", rows)
                if (2..=257).contains(&rows.len())
                    && rows.iter().all(|n| (3..=256).contains(n)) =>
            {
                self.rings = rows.to_vec();
            }
            ("Thickness curve", controls) => {
                let (axis, curve) = Curve::new(controls)?;
                if !(2..=4).contains(&axis) {
                    return Err(INVALID);
                }
                self.thickness[usize::from(axis - 2)] = Some(curve);
            }
            ("Tip ratios", &[a, b]) if (10..=400).contains(&a) && (10..=400).contains(&b) => {
                self.tips = Some([a, b].map(|x| f64::from(x) / 100.));
            }
            ("Thickness limits", _)
                if (0.0001..=10000.).contains(&c.offset_u)
                    && (c.offset_u..=10000.).contains(&c.offset_v) =>
            {
                self.limits = Some([c.offset_u, c.offset_v]);
            }
            ("Density curve", controls) => self.set_curve(controls)?,
            ("Cylinder layers", &[wall, depth]) if wall <= 1 && depth <= 256 => {
                self.no_wall = wall == 0;
                self.layers = depth;
            }
            ("Pole angles", &[a, b]) if a <= 8500 && b <= 8500 => self.poles = [a, b],
            ("Box sides", s) if s.iter().all(|&n| n != 1 && mode(n, "").is_some()) => {
                self.sides = Some(s.try_into().map_err(|_| INVALID)?);
            }
            ("Cap pattern", &[side, id, u, v])
                if mode(id, "").is_some()
                    && id != 255
                    && (0.0..10000.).contains(&c.gap)
                    && ((u == 0 && v == 0 && c.gap == 0.)
                        || (3..=256).contains(&u) && (2..=256).contains(&v)) =>
            {
                *self.caps.get_mut(usize::from(side)).ok_or(INVALID)? = Some(Cap {
                    mode: id,
                    counts: [u, v],
                    hole: c.gap,
                });
            }
            _ => return Err(INVALID),
        }
        Ok(())
    }

    pub(super) fn variable_width(&self) -> bool {
        self.limits.is_some() || self.tips.is_some() || self.thickness.iter().any(Option::is_some)
    }

    pub(super) fn radius(&self, p: Vec3, lo: Vec3, hi: Vec3, radius: f64) -> f64 {
        let span = hi - lo;
        let delta = p - (lo + hi) * 0.5;
        let z = ((p.z - lo.z) / span.z.max(1e-10)).clamp(0., 1.);
        let [a, b] = self.tips.unwrap_or([1., 1.]);
        let mut factor = 1. + (a - 1.) * (1. - z).powi(8) + (b - 1.) * z.powi(8);
        for (i, curve) in self.thickness.iter().enumerate() {
            let Some(curve) = curve else { continue };
            let t = match i {
                0 => z,
                1 => (delta.x.hypot(delta.y) / (0.5 * span.x.max(span.y)).max(1e-10)).min(1.),
                _ => (delta.y.atan2(delta.x) / std::f64::consts::TAU).rem_euclid(1.),
            };
            factor *= curve.at(t);
        }
        let [min, max] = self.limits.unwrap_or([0.0001, 10000.]);
        (2. * radius * factor).clamp(min, max) * 0.5
    }

    fn set_curve(&mut self, controls: &[u16]) -> Result<(), &'static str> {
        let (axis, curve) = Curve::new(controls)?;
        *self.curves.get_mut(usize::from(axis)).ok_or(INVALID)? = Some(curve);
        Ok(())
    }

    pub(super) fn validate(&self, d: &Design) -> Result<(), &'static str> {
        let [u, v] = d.divisions;
        let box_grid = d.profile == "Box";
        let levels = if box_grid { d.box_rows.unwrap_or(v) } else { v };
        if !self.rings.is_empty()
            && (self.rings.len() != usize::from(levels) + 1
                || self.rings.first() != Some(&u)
                || self.rings.last() != Some(&u))
            || self.poles != [0; 2] && d.profile != "Sphere"
            || (self.no_wall || self.layers > 0) && (d.profile != "Cylinder" || d.wrap.is_some())
            || self.sides.is_some() && !box_grid
            || self.caps.iter().any(Option::is_some)
                && (d.wrap.is_some()
                    || !matches!(
                        d.profile.as_str(),
                        "Cylinder" | "Hyperboloid" | "Cone" | "Box"
                    ))
            || d.profile == "Cone" && self.caps[1].is_some()
            || box_grid
                && self
                    .caps
                    .iter()
                    .flatten()
                    .any(|c| c.mode == 1 || c.hole != 0.)
        {
            return Err(INVALID);
        }
        self.cells(d, usize::from(u) * usize::from(v))?;
        Ok(())
    }

    pub(super) fn cells(&self, d: &Design, base: usize) -> Result<usize, &'static str> {
        let [u, v] = d.divisions.map(usize::from);
        let mut cells = if self.rings.is_empty() {
            base
        } else {
            let n = self
                .rings
                .windows(2)
                .map(|p| usize::from(p.iter().copied().max().unwrap_or(0)))
                .sum::<usize>();
            if d.profile == "Box" {
                2 * (n + (n * v).div_ceil(u.max(1)) + u * v)
            } else {
                n
            }
        };
        if self.layers > 0 {
            cells *= usize::from(self.layers);
        } else {
            if self.no_wall {
                cells = 0;
            }
            for c in self.caps.iter().flatten().filter(|c| c.mode != 0) {
                let [a, b] = c.counts.map(usize::from);
                if a != 0 {
                    cells += a * b;
                } else if d.profile != "Box" {
                    cells += u;
                }
            }
        }
        if cells > 16384 {
            return Err("Use at most 16384 yarn cells across layers and end faces");
        }
        Ok(cells)
    }

    pub(super) fn axial(&self) -> bool {
        self.curves[2].is_some() || self.curves[5].is_some() || self.curves[6].is_some()
    }

    fn weight(&self, axis: usize, t: f64) -> f64 {
        self.curves
            .get(axis)
            .and_then(Option::as_ref)
            .map_or(1., |c| c.at(t))
    }

    pub(super) fn mass(&self, h: f64, t: f64) -> f64 {
        self.weight(2, h) * self.weight(5, t) * self.weight(6, t)
    }

    pub(super) fn map(&self, axis: usize, t: f64) -> f64 {
        self.curves
            .get(axis)
            .and_then(Option::as_ref)
            .map_or(t, |c| c.map(t))
    }

    pub(super) fn special_bands(&self) -> bool {
        self.no_wall || self.layers > 0 || !self.rings.is_empty()
    }

    fn count(&self, j: u16, u: u16) -> u16 {
        self.rings.get(usize::from(j)).copied().unwrap_or(u)
    }
}

/// Adapt global divisions and individual ring sizes to the mean and local
/// demand of enabled curves. Uses the 201 samples of the saved Weave page.
pub fn adaptive(
    shape: &str,
    divisions: [u16; 3],
    curves: &[Vec<u16>],
    bands: &[[u16; 6]],
    volume: bool,
    wall: bool,
) -> Result<([u16; 3], Vec<u16>), &'static str> {
    let mut layout = Layout::default();
    if curves.len() > 7 || bands.len() > 16 || !bands.iter().all(density::valid) {
        return Err(INVALID);
    }
    for c in curves {
        layout.set_curve(c)?;
    }
    let whole = bands
        .iter()
        .copied()
        .filter(|b| b[5] == 360)
        .collect::<Vec<_>>();
    let box_grid = matches!(shape, "Cube" | "Box");
    let mut levels = Vec::new();
    let mut sums = [0.; 3];
    for k in 0..=200 {
        let t = f64::from(k) / 200.;
        let z = layout.mass(t, t) * density::weight(&whole, 0., t * 100.);
        levels.push(z);
        let factors = if box_grid {
            [layout.weight(0, t), layout.weight(1, t), z]
        } else {
            [
                layout.weight(4, t),
                z,
                if volume { layout.weight(3, t) } else { 1. },
            ]
        };
        for (sum, w) in sums.iter_mut().zip(factors) {
            *sum += w;
        }
    }
    let mut result = divisions;
    let min_v = if matches!(shape, "Torus" | "Capsule") {
        4
    } else {
        2
    };
    for ((n, t), lo) in result.iter_mut().zip(sums).zip([3, min_v, 1]) {
        *n = ((f64::from(*n) * t / 201.).round_ties_even() as u16).max(lo);
        if *n > 256 {
            return Err("Adaptive Weave exceeds 256 divisions per axis");
        }
    }
    let [u, v, w] = result;
    let count = if box_grid { w } else { v };
    let mean = levels.iter().sum::<f64>() / 201.;
    let mut rings = Vec::new();
    if wall || volume {
        for j in 0..=count {
            let x = 200. * f64::from(j) / f64::from(count);
            let i = x.floor() as usize;
            let a = *levels.get(i).ok_or(INVALID)?;
            let b = levels.get(i + 1).copied().unwrap_or(a);
            let f = a + (b - a) * x.fract();
            let n = if j == 0 || j == count {
                u
            } else {
                ((f64::from(u) * (f / mean).sqrt()).round_ties_even() as u16).max(3)
            };
            if n > 256 {
                return Err(INVALID);
            }
            rings.push(n);
        }
        if rings.iter().all(|&n| n == u) {
            rings.clear();
        }
    }
    Ok((result, rings))
}

// Deform in material coordinates after crossing construction. Subdivide at
// local control planes so a narrow wave between coarse rings stays visible.
pub(super) struct Local<'a> {
    profile: Option<&'a Profile>,
    guides: [Option<&'a Guide>; 2],
    stack: Vec<(&'a Modifier, [f64; 2])>,
    span: Point,
    planes: Vec<f64>,
}

impl<'a> Local<'a> {
    pub(super) fn new(d: &'a Design, span: Point) -> Option<Self> {
        let guides = d.layout.guides.each_ref().map(Option::as_ref);
        if d.layout.ranges.is_empty()
            && d.layout.profile.is_none()
            && guides.iter().all(Option::is_none)
        {
            return None;
        }
        let profile = d.layout.profile.as_ref();
        let mut planes = profile
            .into_iter()
            .flat_map(|p| &p.stations)
            .map(|&z| span[2] * z)
            .collect::<Vec<_>>();
        for guide in guides.iter().flatten() {
            for pair in guide.heights.windows(2) {
                if let &[a, b] = pair {
                    for i in 0..=8 {
                        planes.push(span[2] * (a + f64::from(i) * (b - a) / 8.));
                    }
                }
            }
        }
        let mut stack = Vec::new();
        for (i, m) in d.modifiers.iter().enumerate() {
            let range = d
                .layout
                .ranges
                .iter()
                .find(|(k, _)| *k == i)
                .map_or([0., 1.], |v| v.1);
            let n = if matches!(m, Modifier::Wave(_) | Modifier::Twist(_)) {
                16
            } else {
                8
            };
            for j in 0..=n {
                planes.push(
                    span[2] * (range[0] + (range[1] - range[0]) * f64::from(j) / f64::from(n)),
                );
            }
            stack.push((m, range));
        }
        planes.sort_unstable_by(f64::total_cmp);
        planes.dedup();
        Some(Self {
            profile,
            guides,
            stack,
            span,
            planes,
        })
    }

    pub(super) fn point(&self, mut s: Station) -> Station {
        let [w, d, h] = self.span;
        let t = (s.p.z / h).clamp(0., 1.);
        if let Some(profile) = self.profile {
            s.p = profile.map(s.p, self.span);
        }
        if self.guides.iter().any(Option::is_some) {
            // Rotate +Z onto the curve tangent without spinning the section.
            // Outside the envelope extend its end tangent by the excess.
            let [[x, dx], [y, dy]] = self
                .guides
                .map(|guide| guide.map_or([0.; 2], |g| g.spline.tangent(t)));
            let norm = (dx * dx + dy * dy + h * h).sqrt();
            let tangent = Vec3::new(dx, dy, h) * (1. / norm);
            let dot = (s.p.x - w * 0.5) * tangent.x + (s.p.y - d * 0.5) * tangent.y;
            let excess = s.p.z - t * h;
            let shift = excess - dot / (1. + tangent.z);
            s.p = Vec3::new(
                s.p.x + x + tangent.x * shift,
                s.p.y + y + tangent.y * shift,
                t * h - dot + excess * tangent.z,
            );
        }
        for &(m, [lo, hi]) in &self.stack {
            let origin = Vec3::Z * (h * lo);
            s.p = m.at(
                s.p - origin,
                [w, d, h * (hi - lo)],
                ((t - lo) / (hi - lo)).clamp(0., 1.),
            ) + origin;
        }
        s
    }

    pub(super) fn refine(&self, path: &[Station]) -> Vec<Station> {
        let mut out = Vec::new();
        for pair in path.windows(2) {
            let &[a, b] = pair else {
                continue;
            };
            out.push(self.point(a));
            let [z, y] = [a.p.z, b.p.z];
            let lo = self.planes.partition_point(|&p| p <= z.min(y));
            let hi = self.planes.partition_point(|&p| p < z.max(y));
            let mut insert = |&plane: &f64| {
                let t = (plane - z) / (y - z);
                out.push(self.point(Station {
                    p: a.p + (b.p - a.p) * t,
                    r: a.r + (b.r - a.r) * t,
                    ..a
                }));
            };
            if let Some(planes) = self.planes.get(lo..hi) {
                if y > z {
                    planes.iter().for_each(&mut insert);
                } else {
                    planes.iter().rev().for_each(&mut insert);
                }
            }
        }
        if let Some(&s) = path.last() {
            out.push(self.point(s));
        }
        out
    }
}

fn fraction(i: u16, n: u16) -> f64 {
    f64::from(i) / f64::from(n)
}

// Stitch both directions. Omit the second copy when the nearest station
// on the other ring also chooses this station.
fn bridge(a: u16, b: u16, at: impl Fn(u16, bool) -> Station, push: &mut impl FnMut(&[Station])) {
    let nearest = |i: u16, n: u16, m: u16| (fraction(i, n) * f64::from(m)).round_ties_even() as u16;
    for i in 0..=a {
        push(&[at(i, false), at(nearest(i, a, b), true)]);
    }
    for i in 0..=b {
        let k = nearest(i, b, a);
        if nearest(k, a, b) != i {
            push(&[at(k, false), at(i, true)]);
        }
    }
}

fn transition(
    a: u16,
    b: u16,
    at: impl Fn(u16, bool) -> Station,
    nodes: bool,
    push: &mut impl FnMut(&[Station]),
) {
    if !nodes {
        bridge(a, b, &at, push);
    }
    for (side, n) in [(false, a), (true, b)] {
        for i in 0..n {
            let p = at(i, side);
            push(&[p, if nodes { p } else { at(i + 1, side) }]);
        }
    }
}

// Shared emitter for rectangular patches, annuli and constant-width bands.
struct Patch<'a> {
    layer: &'a Layer,
    span: Point,
    flat: bool,
}

impl Patch<'_> {
    fn cell(
        &self,
        [i, j]: [u16; 2],
        at: impl Fn(f64, f64) -> Station,
        edit: u16,
        push: &mut impl FnMut(&[Station]),
    ) {
        let l = self.layer;
        let name = l.pattern.as_str();
        let [a, b, c, d] = [at(0., 0.), at(1., 0.), at(1., 1.), at(0., 1.)];
        if name == "Nodes" {
            for p in [a, b, c, d] {
                push(&[p, p]);
            }
            return;
        }
        let spiral = matches!(name, "Spiral R" | "Spiral L" | "Chevron");
        let collapsed = a.p == b.p || c.p == d.p;
        if collapsed || spiral || matches!(name, "Grid" | "Cross" | "Triangles") {
            push(&[a, b]);
            push(&[d, c]);
            if !spiral || collapsed {
                push(&[a, d]);
                push(&[b, c]);
            }
            if collapsed {
                return;
            }
            let forward = match name {
                "Spiral R" => true,
                "Chevron" => j.is_multiple_of(2),
                "Triangles" => !(i + j).is_multiple_of(2),
                _ => false,
            };
            if (name == "Cross" || forward) && !matches!(edit, 2 | 4) {
                push(&[a, c]);
            }
            if (name == "Cross" || (!forward && name != "Grid")) && !matches!(edit, 3 | 4) {
                push(&[b, d]);
            }
        } else {
            let sign = if super::over(l, i, j) == (edit == 1) {
                -1.
            } else {
                1.
            };
            weave::Pair::new(l, self.span, &at, sign, self.flat).emit(edit, l.design.links, push);
        }
    }
}

pub(super) fn shell(
    l: &Layer,
    span: Point,
    rows: &density::Rows,
    envelope: Option<&Envelope>,
    mask: &Mask,
    push: &mut impl FnMut(&[Station]),
) {
    let d = &l.design;
    let plan = &d.layout;
    if plan.no_wall && plan.layers == 0 {
        return;
    }
    let [u, v] = d.divisions;
    let layers = plan.layers.max(1);
    let radius = |k| plan.map(3, fraction(k, layers));
    let at = |s: f64, t: f64, r: f64| {
        let mut st = station(l, span, s, t, envelope);
        if r != 1. {
            let center = Vec3::new(span[0] * 0.5, span[1] * 0.5, st.p.z);
            st.p = center + (st.p - center) * r;
        }
        st
    };
    let node = |i, j, k| {
        let n = plan.count(j, u);
        let idx = (fraction(i, n) * f64::from(u)).round_ties_even() as u16;
        at(fraction(i, n), rows.at(idx, j), radius(k))
    };
    for k in 1..=layers {
        let r = radius(k);
        let patch = Patch {
            layer: l,
            span,
            flat: false,
        };
        for j in 0..v {
            let a = plan.count(j, u);
            let b = plan.count(j + 1, u);
            if a != b {
                transition(
                    a,
                    b,
                    |i, top| node(i, j + u16::from(top), k),
                    l.pattern == "Nodes",
                    push,
                );
                continue;
            }
            for i in 0..a {
                let col = (fraction(i, a) * f64::from(u)).floor() as u16;
                if mask.cut(i32::from(col), i32::from(j)) {
                    continue;
                }
                let edit = d
                    .studio
                    .crossings
                    .iter()
                    .rev()
                    .find(|[x, y, _]| *x == i && *y == j)
                    .map_or(0, |c| c[2]);
                patch.cell(
                    [i, j],
                    |s, t| {
                        at(
                            (f64::from(i) + s) / f64::from(a),
                            rows.patch(col, j, s, t),
                            r,
                        )
                    },
                    edit,
                    push,
                );
            }
        }
        if plan.layers > 0 && l.pattern != "Nodes" {
            for j in 0..=v {
                if k == 1 && j != 0 {
                    push(&[node(0, j - 1, 0), node(0, j, 0)]);
                }
                for i in 0..plan.count(j, u) {
                    push(&[node(i, j, k - 1), node(i, j, k)]);
                }
            }
        }
    }
}

pub(super) fn caps(
    l: &Layer,
    span: Point,
    push: &mut impl FnMut(&[Station]),
) -> Result<(), &'static str> {
    let plan = &l.design.layout;
    if plan.layers > 0 {
        return Ok(());
    }
    let [u, _] = l.design.divisions;
    for (cap, t) in plan.caps.iter().zip([0., 1.]) {
        let Some(cap) = cap else {
            continue;
        };
        let name = mode(cap.mode, &l.pattern).ok_or(INVALID)?;
        if name == "Open" {
            continue;
        }
        if cap.hole >= span[0] {
            return Err("Choose a cap hole smaller than the carrier diameter");
        }
        let mut face = l.clone();
        face.pattern = name.into();
        // A diametric pair gives the centre even after a guide translation.
        face.design.layout.curves[4] = None;
        let center =
            (station(&face, span, 0., t, None).p + station(&face, span, 0.5, t, None).p) * 0.5;
        let rim = |s| station(l, span, s, t, None);
        let mid = Station {
            p: center,
            ..rim(0.)
        };
        let radial = name == "Radial";
        let nodes = name == "Nodes";
        let [n, levels] = if cap.counts == [0; 2] {
            if nodes {
                push(&[mid, mid]);
                continue;
            }
            [u, if radial { 1 } else { 2 }]
        } else {
            cap.counts
        };
        let first = u16::from(cap.hole == 0.);
        let last = levels + u16::from(n != u);
        let ring = |i: f64, j: f64| {
            let outer = rim(i / f64::from(n));
            if j == f64::from(last) {
                return outer;
            }
            let bore = cap.hole / span[0];
            let r = bore + (1. - bore) * plan.map(3, j / f64::from(last));
            Station {
                p: center + (outer.p - center) * r,
                normal: Vec3::Z * (2. * t - 1.),
                ..outer
            }
        };
        let point = |i, j| ring(f64::from(i), f64::from(j));
        let patch = Patch {
            layer: &face,
            span,
            flat: true,
        };
        for i in 0..n {
            if !nodes {
                if first == 1 {
                    push(&[mid, point(i, 1)]);
                } else {
                    push(&[point(i, 0), point(i + 1, 0)]);
                }
            }
            if radial {
                for j in first..levels {
                    push(&[point(i, j), point(i, j + 1)]);
                }
                for j in (1..last).step_by(2) {
                    push(&[point(i, j), point(i + 1, j)]);
                }
            } else {
                for j in first..levels {
                    patch.cell(
                        [i, j - first],
                        |s, t| ring(f64::from(i) + s, f64::from(j) + t),
                        0,
                        push,
                    );
                }
            }
        }
        if u != n && !nodes {
            bridge(
                u,
                n,
                |i, inner| {
                    if inner {
                        point(i, levels)
                    } else {
                        rim(fraction(i, u))
                    }
                },
                push,
            );
        }
    }
    Ok(())
}

// Each side pair uses the next two axes in cyclic order. With variable rows
// both lateral pairs are sampled by height, preserving shared corners.
pub(super) fn box_grid(l: &Layer, span: Point, push: &mut impl FnMut(&[Station])) {
    let [u, v] = l.design.divisions;
    let w = l.design.box_rows.unwrap_or(v);
    let layout = &l.design.layout;
    let mut d = l.design.clone();
    d.divisions = [u, w];
    let rows = density::Rows::new(&d, span[2], |s, t| station(l, span, s, t, None).p);
    for (axis, nu, nv) in [(Vec3::X, v, w), (Vec3::Y, w, u), (Vec3::Z, u, v)] {
        for side in [0usize, 1] {
            let cap = if axis == Vec3::Z {
                layout.caps.get(side).copied().flatten()
            } else {
                None
            };
            let code = if axis == Vec3::Z {
                cap.map_or_else(
                    || {
                        if d.studio
                            .ends
                            .and_then(|a| a.get(side).copied())
                            .is_some_and(|e| e.kind == 0)
                        {
                            0
                        } else {
                            255
                        }
                    },
                    |c| c.mode,
                )
            } else {
                let index = if axis == Vec3::X { side } else { 2 + side };
                layout
                    .sides
                    .and_then(|s| s.get(index).copied())
                    .unwrap_or(255)
            };
            let Some(name) = mode(code, &l.pattern) else {
                continue;
            };
            if name == "Open" {
                continue;
            }
            let mut face = l.clone();
            face.pattern = name.into();
            let patch = Patch {
                layer: &face,
                span,
                flat: true,
            };
            let end = side as f64;
            let normal = axis * (2. * end - 1.);
            let point = |x: f64, y: f64, z: f64| {
                let p = Vec3::new(
                    layout.map(0, x) * span[0],
                    layout.map(1, y) * span[1],
                    z * span[2],
                );
                Station {
                    p: super::apply_all(&l.design.modifiers, p, span),
                    normal,
                    r: l.thickness * 0.5 * (1. + l.grade(z) * l.gradient * 0.01),
                }
            };
            if axis != Vec3::Z && !layout.rings.is_empty() {
                let n = if axis == Vec3::X { v } else { u };
                let count = |j| {
                    (fraction(layout.count(j, u), u) * f64::from(n))
                        .round_ties_even()
                        .max(1.) as u16
                };
                let at = |s, z| {
                    if axis == Vec3::X {
                        point(end, s, z)
                    } else {
                        point(s, end, z)
                    }
                };
                for j in 0..w {
                    let (a, b) = (count(j), count(j + 1));
                    if a != b {
                        transition(
                            a,
                            b,
                            |i, top| {
                                let k = j + u16::from(top);
                                at(fraction(i, count(k)), rows.at(i, k))
                            },
                            name == "Nodes",
                            push,
                        );
                        continue;
                    }
                    for i in 0..a {
                        patch.cell(
                            [i, j],
                            |s, t| at((f64::from(i) + s) / f64::from(a), rows.patch(i, j, s, t)),
                            0,
                            push,
                        );
                    }
                }
                continue;
            }
            let [nx, ny] = cap.map_or([0; 2], |c| c.counts);
            if nx != 0 && [nx, ny] != [u, v] {
                let inner = |i: f64, j: f64| {
                    point(
                        (i + 1.) / f64::from(nx + 2),
                        (j + 1.) / f64::from(ny + 2),
                        end,
                    )
                };
                for i in 0..nx {
                    for j in 0..ny {
                        patch.cell(
                            [i, j],
                            |s, t| inner(f64::from(i) + s, f64::from(j) + t),
                            0,
                            push,
                        );
                    }
                }
                if name != "Nodes" {
                    for e in [0., 1.] {
                        bridge(
                            u,
                            nx,
                            |i, inside| {
                                if inside {
                                    inner(f64::from(i), e * f64::from(ny))
                                } else {
                                    point(fraction(i, u), e, end)
                                }
                            },
                            push,
                        );
                        bridge(
                            v,
                            ny,
                            |j, inside| {
                                if inside {
                                    inner(e * f64::from(nx), f64::from(j))
                                } else {
                                    point(e, fraction(j, v), end)
                                }
                            },
                            push,
                        );
                    }
                }
                continue;
            }
            for i in 0..nu {
                for j in 0..nv {
                    patch.cell(
                        [i, j],
                        |s, t| {
                            let a = (f64::from(i) + s) / f64::from(nu);
                            let b = (f64::from(j) + t) / f64::from(nv);
                            if axis == Vec3::X {
                                point(end, a, rows.patch(i, j, s, t))
                            } else if axis == Vec3::Y {
                                point(b, end, rows.patch(j, i, t, s))
                            } else {
                                point(a, b, end)
                            }
                        },
                        0,
                        push,
                    );
                }
            }
        }
    }
}
