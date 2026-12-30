//! Parametric yarn networks. The stock defines the envelope; the paths are
//! evaluated directly at grid samples without triangulating a carrier.
#[path = "network_compute.rs"]
pub(super) mod compute;
mod curves;
mod density;
/// Additional Weave surface and density controls.
pub mod layout;
mod reference;
pub use reference::{WeaveReport, weave_report};
mod sections;
mod weave;
use super::modifiers::{Modifier, apply_all};
use super::sleeve::{Envelope, Mask, Opening};
use super::{Layer, MEMORY, Point, profiles};
use crate::{Aabb3, det, vec_geom::Vec3Geom};
use cad_values::Vec3;
use std::f64::consts::TAU;

/// Interlacing and connected grid layouts.
pub const PATTERNS: &[&str] = &[
    "Woven",
    "Grid",
    "Cross",
    "Twill",
    "Basket",
    "Chevron",
    "Spiral R",
    "Spiral L",
    "Triangles",
    "Custom",
    "Reverse Woven",
    "Adaptive Helix",
    "Nodes",
    "Gitterburg.Weave/1",
];
/// Axial carriers, followed in the picker by the external contour catalog.
pub const SHAPES: &[&str] = &[
    "Cylinder",
    "Cone",
    "Sphere",
    "Hyperboloid",
    "Superellipsoid",
    "Capsule",
    "Torus",
    "Box",
    "Stock wrap",
];
/// Independently suppressible changes to the previous structure.
pub const TOOLS: &[&str] = &[
    "Thickness",
    "Section",
    "Density",
    "Twist",
    "Bend",
    "Profile",
    "End rings",
    "Radial caps",
    "Links",
    "Crossing lift",
    "Divisions",
    "Sampling",
    "FFD",
    "Taper",
    "Bulge",
    "Pinch",
    "Wave",
    "Anisotropic pitch",
    "Graded pitch",
    "Phase shift",
    "Cell shear",
    "Cylindrical gradient",
    "Spherical gradient",
    "Fixed blend",
    "Periodic blend",
    "Sigmoid blend",
    "Smooth blend",
    "Wrap angle",
    "Smooth junction",
    "FFD node",
    "Spline profile",
    "Side rails",
    "Oval window",
    "Rectangular window",
    "Strap loops",
    "Clearance",
    "Yarn sketch",
    "Guide X",
    "Guide Y",
    "Crossing edit",
    "End layout",
    "Strap band",
    "Paint mask",
    "Erase mask",
    "Projection",
    "Brick layout",
    "Brick height",
    "Coating",
    "Pore solver",
    "Custom field",
    "Nested blend",
    "Threshold blend",
    "R-function blend",
    "Radial blend",
    "Partition blend",
    "Pitch lift",
    "Waist",
    "Exponent",
    "Density mode",
    "Density band",
    "Ring counts",
    "Density curve",
    "Thickness curve",
    "Joint diameter",
    "Tip ratios",
    "Thickness limits",
    "Cap pattern",
    "Cylinder layers",
    "Pole angles",
    "Box sides",
];
/// Material operations. The original operation is regional replacement.
pub const OPERATIONS: &[&str] = &["", "Union", "Intersect", "Subtract"];

/// Sampled paths in millimetres, before the host modifier stack.
/// One-based IDs match the source graph, including shared junctions.
#[derive(Debug, Clone)]
pub struct Imported {
    /// Point coordinates relative to the centre of the carrier.
    pub nodes: Vec<[f64; 3]>,
    /// Two one-based point IDs per segment.
    pub elements: Vec<[u32; 2]>,
}

/// Additional parameters retained across consecutive timeline edits.
#[derive(Default, Debug, Clone)]
pub struct Design {
    /// Local surface choices and density curves.
    pub layout: layout::Layout,
    /// Diameter of spherical joints at path ends, in millimetres.
    pub joint: f64,
    /// Local edits attached to this layer.
    pub studio: super::studio::Studio,
    /// Frozen external path graph, kept with the evaluated body.
    pub imported: Option<std::sync::Arc<Imported>>,
    /// Frame both free edges of a partial wrap.
    pub rails: bool,
    /// Windows in normalized sleeve coordinates.
    pub openings: Vec<Opening>,
    /// Loop pairs, axial length and radial rise in millimetres.
    pub straps: Option<(u16, f64, f64)>,
    /// Centreline offset, in millimetres.
    pub clearance: f64,
    /// Axial station, X diameter and Y diameter, as percentages.
    pub stations: Vec<[u16; 3]>,
    /// Lattice dimensions and zero-based control node for a single FFD move.
    pub cage: Vec<u16>,
    /// Fraction of the full circumference, absent for closed carriers.
    pub wrap: Option<f64>,
    /// Start, lower and upper sweep, twist in turns and symmetric alignment.
    pub wrap_frame: Option<([f64; 4], bool)>,
    /// Nonuniform lattice periods and grading.
    pub variation: Option<super::variation::Variation>,
    /// Parametric carrier name.
    pub profile: String,
    /// Circumferential and longitudinal cells.
    pub divisions: [u16; 2],
    /// Row-major four by four over-under schedule.
    pub tile: u16,
    /// Both end closures.
    pub caps: String,
    /// Increasing or decreasing longitudinal density in percent.
    pub density: f64,
    /// Crossing height as a percentage of the shortest cell chord.
    pub pitch_lift: Option<f64>,
    /// Third cell count on a Cartesian box carrier.
    pub box_rows: Option<u16>,
    /// Hyperboloid throat diameter as a percentage of the end diameter.
    pub waist: Option<f64>,
    /// Power of a superellipsoid meridian.
    pub exponent: Option<f64>,
    /// Uniform, arc length or curvature-adaptive meridian spacing.
    pub density_mode: u8,
    /// Axial interval, two weights in hundredths, sector centre and width.
    pub density_bands: Vec<[u16; 6]>,
    /// Timeline order matters when changing the centreline.
    pub modifiers: Vec<Modifier>,
    /// Connect both diagonals at the crossing.
    pub links: bool,
    /// Layer composition.
    pub operation: String,
}
impl Design {
    pub(super) fn compose(&self, previous: f64, current: f64) -> f64 {
        if let Some(value) = self
            .variation
            .as_ref()
            .and_then(|v| v.compose(&self.operation, previous, current))
        {
            return value;
        }
        match self.operation.as_str() {
            "Union" => previous.max(current),
            "Intersect" => previous.min(current),
            "Subtract" => previous.min(-current),
            _ => current,
        }
    }
    pub(super) fn validate(&self, l: &Layer) -> Result<(), &'static str> {
        if !OPERATIONS.contains(&self.operation.as_str())
            || (l.surface() && !self.operation.is_empty())
        {
            return Err("Invalid layer operation");
        }
        if !(0.0..=10000.).contains(&self.joint) {
            return Err("Invalid joint diameter");
        }
        if l.family != "network" {
            return Ok(());
        }
        if (l.pattern == "Gitterburg.Weave/1") != self.imported.is_some() {
            return Err("Supply a Gitterburg.Weave/1 graph");
        }
        if let Some(g) = &self.imported {
            if g.nodes.len() > 100000
                || g.elements.len() > 200000
                || g.elements.is_empty()
                || g.nodes
                    .iter()
                    .flatten()
                    .any(|n| !n.is_finite() || n.abs() > 1e6)
            {
                return Err("Use up to 100000 finite nodes and 200000 beam segments");
            }
            if !self.caps.is_empty()
                || self.wrap.is_some()
                || self.links
                || self.density != 0.
                || self.pitch_lift.is_some()
                || self.density_mode != 0
                || !self.density_bands.is_empty()
                || self.clearance != 0.
                || !self.openings.is_empty()
                || self.profile != "Cylinder"
                || !self.stations.is_empty()
                || l.gap != 0.
                || l.angle != 0.
            {
                return Err("Imported paths already define crossings, closures and shape");
            }
        }
        for modifier in &self.modifiers {
            modifier.validate()?;
        }
        let [u, v] = self.divisions;
        if !(3..=256).contains(&u)
            || !(1..=256).contains(&v)
            || u32::from(u) * u32::from(v) > 16384
            || !(SHAPES.contains(&self.profile.as_str())
                || profiles::NAMES.contains(&self.profile.as_str()))
            || !matches!(self.caps.as_str(), "" | "Rings" | "Radial")
            || !(-95.0..=95.).contains(&self.density)
            || self.pitch_lift.is_some_and(|n| !(1.0..=40.).contains(&n))
            || self.waist.is_some_and(|n| !(5.0..=100.).contains(&n))
            || self.exponent.is_some_and(|n| !(0.2..=2.).contains(&n))
            || self.density_mode > 2
            || self.density_bands.len() > 16
            || self.density_bands.iter().any(|b| !density::valid(b))
            || self.modifiers.len() > 32
            || l.axis != "Z"
            || l.start != 0.
            || l.end != 100.
            || l.angle.abs() > TAU * 8.
            || !l.blend.is_empty()
            || l.skin != 0.
            || l.plies != 1
        {
            return Err(
                "Check carrier, divisions (3–256 × 1–256, at most 16384 cells), twist and density",
            );
        }
        self.layout.validate(self)?;
        if self
            .studio
            .crossings
            .iter()
            .any(|[i, j, _]| *i >= u || *j >= v)
        {
            return Err("Choose a zero-based column and row inside the network");
        }
        if let Some(ends) = self.studio.ends {
            if self.profile == "Torus"
                || self.wrap.is_some_and(|w| w < 1.) && ends.iter().any(|e| e.kind >= 2)
            {
                return Err("Use an open or ring end on a partial sleeve, and no caps on a torus");
            }
            if ends.iter().any(|e| e.kind == 4)
                && (self.profile != "Cylinder"
                    || !self.stations.is_empty()
                    || !self.modifiers.is_empty()
                    || self.clearance != 0.
                    || self.studio.guides.iter().any(|g| !g.is_empty()))
            {
                return Err("Solid plates require an unmodified cylinder");
            }
        }
        if !self.studio.straps.is_empty() && !self.wrap.is_some_and(|w| w < 1.) {
            return Err("Apply a partial wrap before adding a strap band");
        }
        if self.studio.ends.is_none() && self.wrap.is_some_and(|w| w < 1.) && self.caps == "Radial"
        {
            return Err("Radial caps need a full wrap");
        }
        if (self.rails || self.straps.is_some()) && !self.wrap.is_some_and(|w| w < 1.) {
            return Err(
                "Apply a wrap angle below 360 degrees before adding side rails or strap loops",
            );
        }
        if self.profile == "Torus" && !self.openings.is_empty() {
            return Err("Windows require a sleeve with distinct ends");
        }
        if self.profile == "Torus"
            && (v < 3 || !self.caps.is_empty() || l.gradient != 0. || l.angle != 0.)
        {
            return Err(
                "Use at least three rows on a closed torus, without caps, twist or thickness gradient",
            );
        }
        Ok(())
    }
}

/// Change the last evaluated layer on this body. No duplicate output mesh.
pub fn adjust(l: &mut Layer, change: &Layer) -> Result<(), &'static str> {
    let d = &mut l.design;
    if d.imported.is_some()
        && !matches!(
            change.pattern.as_str(),
            "Thickness"
                | "Joint diameter"
                | "Thickness curve"
                | "Tip ratios"
                | "Thickness limits"
                | "Section"
                | "Sampling"
                | "Twist"
                | "Bend"
                | "Taper"
                | "Pinch"
                | "Bulge"
                | "Wave"
                | "FFD"
                | "FFD node"
        )
    {
        return Err("Choose a section, sampling, thickness or shape modifier for imported paths");
    }
    let prior = d.modifiers.len();
    match change.pattern.as_str() {
        "Ring counts" | "Density curve" | "Thickness curve" | "Tip ratios" | "Thickness limits"
        | "Cap pattern" | "Cylinder layers" | "Pole angles" | "Box sides"
            if l.family == "network" =>
        {
            d.layout.adjust(change)?;
        }
        "Custom field" if l.family == "tpms" => {
            d.studio.field = Some(
                change
                    .design
                    .studio
                    .field
                    .clone()
                    .ok_or("Enter a periodic function of x, y, z")?,
            );
        }
        "Pore solver"
            if !matches!(
                l.pattern.as_str(),
                "Voronoi Cell"
                    | "Advanced Voronoi"
                    | "Weighted Voronoi"
                    | "Centroidal Voronoi"
                    | "Stochastic Foam"
                    | "Reaction-Diffusion"
                    | "Spinodal / Cahn-Hilliard"
                    | "Gaussian Random Field"
                    | "Stochastic Foam (Reflect)"
                    | "Wang Tile"
                    | "Stochastic Reconstruction"
            ) =>
        {
            return Err("Choose a periodic porous solver");
        }
        "Paint mask" | "Erase mask" | "Projection" | "Brick layout" | "Brick height"
        | "Coating" | "Pore solver" | "Yarn sketch" | "Guide X" | "Guide Y" | "Crossing edit"
        | "End layout" | "Strap band" => {
            d.studio.adjust(&l.family, change)?;
        }
        "Thickness" => {
            l.thickness = change.thickness;
            l.gradient = change.gradient;
            l.grading.clone_from(&change.grading);
        }
        "Joint diameter" if l.family == "network" && (0.0..=10000.).contains(&change.gap) => {
            d.joint = change.gap;
        }
        "Sampling" => l.sampling = change.sampling,
        "Section" if matches!(l.family.as_str(), "network" | "weaven") => {
            l.section.clone_from(&change.section);
            l.wire_width = change.wire_width;
            l.wall = change.wall;
        }
        tool if matches!(l.family.as_str(), "tpms" | "truss" | "porous") => {
            if tool == "Smooth junction" && d.operation.is_empty() {
                return Err("Choose a union, intersection or subtraction before smoothing");
            }
            if tool.ends_with("blend") && l.blend.is_empty() {
                return Err("Select a second lattice pattern before adjusting its blend");
            }
            d.variation
                .get_or_insert_with(Default::default)
                .adjust(tool, change)?;
        }
        _ if l.family != "network" => return Err("Select a Weave structure for this operation"),
        "Wrap angle" => {
            if !(0.0 < change.angle && change.angle <= TAU) {
                return Err("Use a wrap angle above 0 and at most 360 degrees");
            }
            let lower = change.angle / TAU;
            d.wrap_frame = match change.design.cage.as_slice() {
                [] => None,
                &[start, upper, twist, symmetric]
                    if start <= 7200
                        && (50..=3600).contains(&upper)
                        && twist <= 3600
                        && symmetric <= 1 =>
                {
                    Some((
                        [
                            f64::from(start) / 3600. - 1.,
                            lower,
                            f64::from(upper) / 3600.,
                            f64::from(twist) / 3600. - 0.5,
                        ],
                        symmetric == 1,
                    ))
                }
                _ => return Err("Check sleeve start, upper sweep, twist and alignment"),
            };
            d.wrap = Some(
                d.wrap_frame
                    .map_or(lower, |([_, _, upper, _], _)| lower.min(upper)),
            );
        }
        "Side rails" => d.rails = true,
        "Oval window" | "Rectangular window" => {
            let &[x, y, width, height] = change.design.cage.as_slice() else {
                return Err("Specify window centre U, V, width and height as four percentages");
            };
            if x > 100
                || y > 100
                || !(1..=100).contains(&width)
                || !(1..=100).contains(&height)
                || d.openings.len() >= 32
            {
                return Err("Check the window percentages and use at most 32 openings");
            }
            d.openings.push(Opening {
                oval: change.pattern == "Oval window",
                percentages: [x, y, width, height],
            });
        }
        "Strap loops" => {
            if !(1.0..=32.).contains(&change.level)
                || change.level.fract() != 0.
                || !(0.0001..=1e5).contains(&change.pitch)
                || !(0.0001..=1e5).contains(&change.thickness)
            {
                return Err("Use 1 to 32 pairs of loops with positive length and rise");
            }
            d.straps = Some((change.level as u16, change.pitch, change.thickness));
        }
        "Clearance" => {
            if !(0.0..=1e5).contains(&change.offset_u) {
                return Err("Use a nonnegative clearance");
            }
            d.clearance = change.offset_u;
        }
        "Twist" => d.modifiers.push(Modifier::Twist(change.angle)),
        "Bend" => d.modifiers.push(Modifier::Bend(change.angle)),
        "Taper" => d.modifiers.push(Modifier::Taper(change.level)),
        "Pinch" => d.modifiers.push(Modifier::Pinch(change.level)),
        "Bulge" => d.modifiers.push(Modifier::Bulge(change.level)),
        "Wave" => d.modifiers.push(Modifier::Wave(change.offset_u)),
        "FFD" => {
            let mut offsets = vec![[0.; 3]; 12];
            for row in offsets.as_chunks_mut::<3>().0 {
                if let Some(center) = row.get_mut(1) {
                    *center = [0., change.offset_v, 0.];
                }
            }
            d.modifiers.push(Modifier::Ffd {
                dimensions: [2, 2, 3],
                offsets,
            });
        }
        "Profile" => {
            d.stations.clear();
            d.profile.clone_from(&change.design.profile);
        }
        "FFD node" => {
            let &[nx, ny, nz, i, j, k] = change.design.cage.as_slice() else {
                return Err("Set three cage sizes and three node indices");
            };
            if ![nx, ny, nz].iter().all(|n| (2..=7).contains(n)) || i >= nx || j >= ny || k >= nz {
                return Err("Select a node inside the 2 to 7 point grid");
            }
            let mut offsets = vec![[0.; 3]; usize::from(nx * ny * nz)];
            *offsets
                .get_mut(usize::from((i * ny + j) * nz + k))
                .ok_or("Invalid node")? = [change.offset_u, change.offset_v, change.gap];
            d.modifiers.push(Modifier::Ffd {
                dimensions: [nx, ny, nz].map(usize::from),
                offsets,
            });
        }
        "Spline profile" if change.design.cage.first() == Some(&65534) => {
            let &[_, axis, ref rows @ ..] = change.design.cage.as_slice() else {
                return Err("Choose a guide axis");
            };
            d.layout.guide(axis, rows)?;
        }
        "Spline profile" if change.design.cage.first() == Some(&u16::MAX) => {
            let &[_, method, ref rows @ ..] = change.design.cage.as_slice() else {
                return Err("Choose a spline interpolation method");
            };
            d.layout.profile(method, rows)?;
        }
        "Spline profile" => {
            let values = &change.design.cage;
            if !(9..=192).contains(&values.len()) || !values.len().is_multiple_of(3) {
                return Err("Enter 3 to 64 profile rows");
            }
            let mut rows = Vec::new();
            for &[z, x, y] in values.as_chunks::<3>().0 {
                if z > 100 || !(1..=200).contains(&x) || !(1..=200).contains(&y) {
                    return Err("Station 0–100, diameters 1–200 percent");
                }
                rows.push([100 * z, x, y]);
            }
            if !matches!(rows.first(), Some([0, _, _]))
                || !matches!(rows.last(), Some([10000, _, _]))
                || rows
                    .windows(2)
                    .any(|pair| matches!(pair,[[a,..],[b,..]] if a>=b))
            {
                return Err("Stations must increase from 0 to 100");
            }
            d.stations = rows;
            d.profile = "Cylinder".into();
        }
        "Density" => d.density = change.level,
        "Density mode" => {
            if !(0.0..=2.).contains(&change.level) || change.level.fract() != 0. {
                return Err(
                    "Use 0 for uniform spacing, 1 for arc length or 2 for adaptive spacing",
                );
            }
            d.density_mode = change.level as u8;
        }
        "Density band" => {
            let band = change
                .design
                .cage
                .as_slice()
                .try_into()
                .map_err(|_| "Enter six density band parameters")?;
            if !density::valid(&band) || d.density_bands.len() >= 16 {
                return Err(
                    "Use up to 16 bands with 0–100% heights, 10–1000% weights and a 1–360 degree sector",
                );
            }
            d.density_bands.push(band);
        }
        "Waist" if d.profile == "Hyperboloid" => d.waist = Some(change.level),
        "Exponent" if d.profile == "Superellipsoid" => d.exponent = Some(change.level),
        "Pitch lift" => {
            if d.profile == "Box" {
                d.box_rows = match change.design.cage.as_slice() {
                    [] => d.box_rows,
                    &[n] if (1..=256).contains(&n) => Some(n),
                    _ => return Err("Use 1–256 box rows"),
                };
            }
            d.pitch_lift = Some(change.level);
            l.gap = 0.;
        }
        "Crossing lift" => {
            d.pitch_lift = None;
            d.box_rows = None;
            l.gap = change.gap;
        }
        "Divisions" => d.divisions = change.design.divisions,
        "End rings" => d.caps = "Rings".into(),
        "Radial caps" => d.caps = "Radial".into(),
        "Links" => d.links = true,
        _ => return Err("Unknown structure modifier"),
    }
    if d.modifiers.len() > prior && (change.start != 0. || change.end != 100.) {
        if !(0. <= change.start && change.start < change.end && change.end <= 100.) {
            return Err("Use a deformation range between 0 and 100 percent");
        }
        d.layout
            .ranges
            .push((prior, [change.start * 0.01, change.end * 0.01]));
    }
    l.validate()
}

#[derive(Clone, Copy)]
struct Station {
    p: Vec3,
    normal: Vec3,
    r: f64,
}
impl Station {
    fn shifted(mut self, d: f64) -> Self {
        self.p += self.normal * d;
        self
    }
}
struct Segment {
    a: Station,
    b: Station,
    side: Vec3,
    planes: [u32; 2],
    ends: [bool; 2],
}
struct Node {
    bounds: Aabb3,
    range: std::ops::Range<usize>,
    skip: usize,
}
/// A flat bounding hierarchy with forward jumps, shared by all slabs.
pub struct Paths {
    span: Point,
    edges: Vec<Segment>,
    tips: Vec<sections::Tip>,
    nodes: Vec<Node>,
    bounds: Aabb3,
}
fn coordinate(p: Vec3, k: usize) -> f64 {
    match k {
        0 => p.x,
        1 => p.y,
        _ => p.z,
    }
}
fn index(
    edges: &mut [Segment],
    base: usize,
    nodes: &mut Vec<Node>,
    pad: f64,
) -> Result<(), &'static str> {
    let mut b = Aabb3::EMPTY;
    for edge in edges.iter() {
        b.add(edge.a.p);
        b.add(edge.b.p);
    }
    let size = b.max - b.min;
    let delta = Vec3::new(pad, pad, pad);
    b.min -= delta;
    b.max += delta;
    let at = nodes.len();
    let leaf = edges.len() <= 8;
    nodes.push(Node {
        bounds: b,
        range: base..if leaf { base + edges.len() } else { base },
        skip: 0,
    });
    if !leaf {
        let axis = if size.x >= size.y.max(size.z) {
            0
        } else if size.y >= size.z {
            1
        } else {
            2
        };
        let mid = edges.len() / 2;
        edges.select_nth_unstable_by(mid, |a, b| {
            coordinate(a.a.p + a.b.p, axis).total_cmp(&coordinate(b.a.p + b.b.p, axis))
        });
        let (left, right) = edges.split_at_mut(mid);
        index(left, base, nodes, pad)?;
        index(right, base + mid, nodes, pad)?;
    }
    let end = nodes.len();
    nodes.get_mut(at).ok_or(MEMORY)?.skip = end;
    Ok(())
}
#[test]
fn gitterburg_reference_crossings() {
    // core.weave_surfaces.over at all crossings of one 4 by 4 repeat.
    for (name, expected) in [
        ("Woven", 0xf0f0),
        ("Twill", 0x9c63),
        ("Basket", 0xcc33),
        ("Custom", 0xa317),
        ("Reverse Woven", 0x0f0f),
        ("Adaptive Helix", 0x0f0f),
    ] {
        let mut l = super::tests::layer("network", name);
        l.design.tile = 0xa317;
        let mask = (0..16).fold(0u16, |mask, k| {
            mask | (u16::from(over(&l, k % 4, k / 4)) << k)
        });
        assert_eq!(mask, expected, "{name}");
    }
}

fn over(l: &Layer, i: u16, j: u16) -> bool {
    match l.pattern.as_str() {
        "Custom" => l.design.tile & (1 << ((j % 4) * 4 + i % 4)) != 0,
        "Twill" => (i + 256 - j) % 4 < 2,
        "Basket" => (i / 2 + j / 2).is_multiple_of(2),
        "Reverse Woven" | "Adaptive Helix" => j.is_multiple_of(2),
        _ => !j.is_multiple_of(2),
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::layer;
    use super::*;

    fn yarn(pattern: &str, shape: &str) -> Layer {
        let mut l = layer("network", pattern);
        l.design.divisions = [8, 4];
        l.design.profile = shape.into();
        let mut edit = layer("tune", "Pitch lift");
        edit.level = 9.;
        adjust(&mut l, &edit).unwrap();
        l
    }

    fn tune(l: &mut Layer, name: &str, cage: &[u16]) {
        let mut edit = layer("tune", name);
        edit.design.cage = cage.to_vec();
        adjust(l, &edit).unwrap();
    }

    #[test]
    fn reference_curve_interpolation_and_adaptive_counts() {
        for method in 0..=3 {
            let (_, c) = curves::Curve::new(&[2, method, 0, 100, 5000, 200, 10000, 300]).unwrap();
            assert!((c.at(0.25) - 1.5).abs() < 1e-10);
            assert!((c.map(0.5) - (5f64.sqrt() - 1.) / 2.).abs() < 1e-7);
            let (_, p) =
                curves::Curve::new(&[4, method, 0, 100, 2500, 200, 7500, 200, 10000, 100]).unwrap();
            assert!((p.map(0.5) - 0.5).abs() < 1e-10);
        }
        assert!(curves::Curve::new(&[4, 0, 0, 100, 10000, 200]).is_err());
        let (counts, rings) = layout::adaptive(
            "Cylinder",
            [8, 4, 2],
            &[vec![2, 0, 0, 100, 10000, 300]],
            &[],
            true,
            true,
        )
        .unwrap();
        assert_eq!(counts, [8, 8, 2]);
        assert_eq!(rings, [8, 6, 7, 7, 8, 8, 9, 9, 8]);
    }

    #[test]
    fn reference_volume_crossings_share_axis() {
        let mut l = yarn("Woven", "Cylinder");
        tune(&mut l, "Cylinder layers", &[1, 2]);
        let paths = Paths::build(&l, [12.; 3], 0.3, 128 << 20, None).unwrap();
        let (sn, cs) = det::sin_cos(TAU / 16.);
        let lift = 6. * sn * 0.09;
        for radius in [3. - lift, 3. + lift] {
            let target = Vec3::new(6. + cs * radius, 6. + sn * radius, 1.5);
            assert!(paths.edges.iter().any(|e| (e.a.p - target).len() < 1e-10));
        }
    }

    #[test]
    fn weave_presets_support_periodic_axes() {
        for axis in 0..=6 {
            for index in 0..11 {
                let data = layout::curve_preset(axis, index).unwrap();
                assert!(curves::Curve::new(&data).is_ok());
            }
        }
    }

    #[test]
    fn reference_volume_and_world_sections() {
        let mut l = yarn("Grid", "Cylinder");
        let (stock, grid, _) = crate::structures::voxel::generate_domain_at(
            Vec3::new(3., 4., 20.),
            Vec3::new(12., 12., 12.),
            &l,
            Some(0.4),
            None,
        )
        .unwrap();
        let pi = std::f64::consts::PI;
        for (profile, volume) in [
            ("Cylinder", 432. * pi),
            ("Box", 1728.),
            ("Sphere", 288. * pi),
            ("Cone", 144. * pi),
        ] {
            l.design.profile = profile.into();
            let report = weave_report(&l, &stock, &grid).unwrap();
            assert!(
                (report.reference_mm3 / volume - 1.).abs() < 0.002,
                "{profile} {}",
                report.reference_mm3
            );
            assert!(report.material_mm3 > 0.);
            if profile == "Cylinder" {
                assert!(
                    report
                        .sections
                        .iter()
                        .any(|[z, a, _]| (*z - 26.).abs() < 0.5 && (*a - 36. * pi).abs() < 0.1)
                );
                l.design.wrap = Some(0.5);
                let half = weave_report(&l, &stock, &grid).unwrap();
                assert!((half.reference_mm3 / volume - 0.5).abs() < 0.001);
                l.design.wrap = None;
            }
        }
    }

    #[test]
    fn reference_hole_polar_cuts_and_deformation() {
        let mut l = yarn("Grid", "Cylinder");
        let (stock, grid, _) = crate::structures::voxel::generate_domain(
            Vec3::new(12., 12., 3.),
            &l,
            Some(0.25),
            None,
        )
        .unwrap();
        let pi = std::f64::consts::PI;
        l.design.profile = "Torus".into();
        let report = weave_report(&l, &stock, &grid).unwrap();
        assert!((report.reference_mm3 / (2. * pi * pi * 4.5 * 1.5 * 1.5) - 1.).abs() < 0.002);
        let middle = report
            .sections
            .iter()
            .min_by(|a, b| (a[0] - 1.5).abs().total_cmp(&(b[0] - 1.5).abs()))
            .unwrap();
        assert!((middle[1] / (27. * pi) - 1.).abs() < 0.01);
        l.design.profile = "Sphere".into();
        l.design.layout.poles = [6000, 6000];
        let cut = weave_report(&l, &stock, &grid).unwrap();
        assert!((cut.reference_mm3 / (49.5 * pi) - 1.).abs() < 0.002);
        assert!(cut.profile().iter().any(|(z, v)| *z < 0.5 && v.is_none()));
        l.design.profile = "Cylinder".into();
        l.design.layout.poles = [0, 0];
        l.design.modifiers.push(Modifier::Taper(50.));
        let taper = weave_report(&l, &stock, &grid).unwrap();
        assert!((taper.reference_mm3 / (171. * pi) - 1.).abs() < 0.002);
        l.design.modifiers.clear();
        l.design.profile = "Cone".into();
        let over = weave_report(&l, &stock, &stock).unwrap();
        assert!(
            over.percent() > 100.
                && over
                    .profile()
                    .iter()
                    .any(|(_, v)| v.is_some_and(|x| x > 100.))
        );
    }

    #[test]
    fn weave_joint_diameter_adds_spheres_at_path_ends() {
        let mut l = yarn("Grid", "Cylinder");
        let mut change = layer("tune", "Joint diameter");
        change.gap = 3.;
        adjust(&mut l, &change).unwrap();
        let paths = Paths::build(&l, [12.; 3], 0.3, 128 << 20, None).unwrap();
        let end = paths.edges.iter().find(|e| e.ends[0]).unwrap().a.p;
        assert!(paths.sample([end.x, end.y, end.z + 1.2], &l, 0.3) > 0.);
        change.gap = -1.;
        assert!(adjust(&mut l, &change).is_err());
    }

    #[test]
    fn weave_width_profiles_compose_and_clamp() {
        let mut l = yarn("Grid", "Cylinder");
        tune(&mut l, "Thickness curve", &[2, 0, 0, 100, 10000, 200]);
        tune(&mut l, "Tip ratios", &[50, 150]);
        let lo = Vec3::new(0., 0., 0.);
        let hi = Vec3::new(1., 1., 1.);
        assert_eq!(l.design.layout.radius(lo, lo, hi, 1.), 0.5);
        assert_eq!(l.design.layout.radius(hi, lo, hi, 1.), 3.);
        let mut c = layer("tune", "Thickness limits");
        c.offset_u = 1.2;
        c.offset_v = 4.;
        adjust(&mut l, &c).unwrap();
        assert_eq!(l.design.layout.radius(lo, lo, hi, 1.), 0.6);
        assert_eq!(l.design.layout.radius(hi, lo, hi, 1.), 2.);
        c.offset_v = 1.;
        assert!(adjust(&mut l, &c).is_err());
        assert!(Paths::build(&l, [12.; 3], 0.3, 128 << 20, None).is_ok());
    }

    #[test]
    fn reference_ring_transitions_and_volume_spine() {
        let mut l = yarn("Grid", "Cylinder");
        tune(&mut l, "Ring counts", &[8, 6, 7, 9, 8]);
        tune(&mut l, "Cylinder layers", &[1, 2]);
        let paths = Paths::build(&l, [12.; 3], 0.3, 128 << 20, None).unwrap();
        let on_axis = |p: Vec3| (p.x - 6.).abs() < 1e-10 && (p.y - 6.).abs() < 1e-10;
        assert_eq!(
            paths
                .edges
                .iter()
                .filter(|e| on_axis(e.a.p) && on_axis(e.b.p))
                .count(),
            4
        );
        assert_eq!(
            paths
                .edges
                .iter()
                .filter(|e| on_axis(e.b.p) != on_axis(e.a.p))
                .count(),
            38
        );
        let mut change = layer("tune", "Ring counts");
        change.design.cage = vec![8, 6, 7, 9, 9];
        assert!(adjust(&mut l, &change).is_err());
    }

    #[test]
    fn reference_surface_modes_and_pole_cut() {
        let mut l = yarn("Woven", "Cylinder");
        tune(&mut l, "Cylinder layers", &[0, 0]);
        let mut cap = layer("tune", "Cap pattern");
        cap.design.cage = vec![0, 1, 6, 3];
        cap.gap = 4.;
        adjust(&mut l, &cap).unwrap();
        let paths = Paths::build(&l, [12.; 3], 0.25, 128 << 20, None).unwrap();
        assert!(paths.edges.iter().all(|e| e.a.p.z == 0. && e.b.p.z == 0.));
        assert!(
            paths
                .edges
                .iter()
                .any(|e| (e.a.p - Vec3::new(8., 6., 0.)).len() < 1e-10)
        );
        let mut b = yarn("Grid", "Box");
        tune(&mut b, "Box sides", &[0, 0, 0, 0]);
        tune(&mut b, "Cap pattern", &[0, 3, 4, 3]);
        tune(&mut b, "Cap pattern", &[1, 0, 0, 0]);
        let paths = Paths::build(&b, [12.; 3], 0.25, 128 << 20, None).unwrap();
        assert!(paths.edges.iter().all(|e| e.a.p.z == 0. && e.b.p.z == 0.));
        let mut sphere = yarn("Grid", "Sphere");
        tune(&mut sphere, "Pole angles", &[3000, 0]);
        let p = station(&sphere, [12.; 3], 0., 0., None).p;
        assert!((p.x - 9.).abs() < 1e-10);
    }

    #[test]
    fn reference_section_scales_rotate_in_material_space() {
        let mut l = yarn("Grid", "Cylinder");
        tune(
            &mut l,
            "Spline profile",
            &[
                65535, 2, 0, 10000, 10000, 7200, 5000, 5000, 10000, 8100, 10000, 10000, 10000, 7200,
            ],
        );
        let paths = Paths::build(&l, [10.; 3], 0.25, 128 << 20, None).unwrap();
        assert!(
            paths
                .edges
                .iter()
                .any(|e| (e.a.p - Vec3::new(5., 7.5, 5.)).len() < 1e-10)
        );
    }

    #[test]
    fn reference_guide_sweeps_without_spin() {
        let mut l = yarn("Grid", "Cylinder");
        tune(
            &mut l,
            "Spline profile",
            &[65534, 0, 0, 10000, 0, 10000, 10010, 0],
        );
        let paths = Paths::build(&l, [10.; 3], 0.25, 128 << 20, None).unwrap();
        let r = 5. / 2f64.sqrt();
        let target = Vec3::new(10. + r, 5., 5. - r);
        assert!(paths.edges.iter().any(|e| (e.a.p - target).len() < 1e-10));
        let mut invalid = layer("tune", "Spline profile");
        invalid.design.cage = vec![65534, 2, 0, 10000, 0, 10000, 10010, 0];
        assert!(adjust(&mut l, &invalid).is_err());
    }

    #[test]
    fn reference_local_wave_splits_coarse_bands() {
        let mut l = yarn("Grid", "Cylinder");
        let mut edit = layer("tune", "Wave");
        edit.start = 30.;
        edit.end = 40.;
        edit.offset_u = 2.;
        adjust(&mut l, &edit).unwrap();
        let paths = Paths::build(&l, [10.; 3], 0.25, 128 << 20, None).unwrap();
        assert!(
            paths
                .edges
                .iter()
                .any(|e| (e.a.p - Vec3::new(12., 5., 3.25)).len() < 1e-10)
        );
        assert!(
            paths
                .edges
                .iter()
                .all(|e| (3.0..=4.).contains(&e.a.p.z) || e.a.p.x <= 10.)
        );
    }

    #[test]
    fn reference_helix_stations_and_metric() {
        // Independent vector evaluation of the two helices on a 16 x 12 mm
        // hyperboloid, 55% waist. Chord errors are 0.003237 and 0.001124
        // pitches at 13 and 25 stations, respectively.
        let mut l = yarn("Adaptive Helix", "Hyperboloid");
        let span = [16., 16., 12.];
        let at = |s: f64, t: f64| station(&l, span, s / 8., t / 4., None);
        let [a, b] = weave::Pair::new(&l, span, &at, 1., false).wires;
        assert_eq!([a.len(), b.len()], [25; 2]);
        for (point, expected) in [
            (a[6].p, [15.31413767, 9.40412211, 0.86634218]),
            (a[12].p, [14.40899784, 10.65469383, 1.72464164]),
            (b[6].p, [13.94826541, 12.03226585, 0.63365782]),
            (b[12].p, [13.91293696, 10.44921868, 1.27535836]),
        ] {
            assert!((point - Vec3::from(expected)).len() < 1e-8, "{point:?}");
        }
        for (mode, expected) in [(1., 0.2280295), (2., 0.26021788)] {
            let mut edit = layer("tune", "Density mode");
            edit.level = mode;
            adjust(&mut l, &edit).unwrap();
            let rows = density::Rows::new(&l.design, 12., |s, t| station(&l, span, s, t, None).p);
            assert!((rows.at(1, 1) - expected).abs() < 1e-8);
        }
    }

    #[test]
    fn reference_sector_mass_and_periodic_seam() {
        let mut l = yarn("Woven", "Cylinder");
        let mut edit = layer("tune", "Density band");
        edit.design.cage = vec![0, 50, 200, 200, 0, 90];
        adjust(&mut l, &edit).unwrap();
        let rows = density::Rows::new(&l.design, 12., |s, t| {
            station(&l, [16., 16., 12.], s, t, None).p
        });
        assert_eq!(rows.at(0, 2), 0.375);
        assert_eq!(rows.at(8, 2), 0.375);
        assert_eq!(rows.at(1, 2), 0.5);
        assert_eq!(rows.patch(7, 1, 1., 1.), rows.patch(0, 2, 0., 0.));
        edit.design.cage = vec![10, 10, 0, 1, 0, 360];
        assert!(adjust(&mut l, &edit).is_err());
    }

    #[test]
    fn reference_projection_poles_and_box() {
        let sphere = yarn("Woven", "Sphere");
        let paths = Paths::build(&sphere, [16.; 3], 0.1, 128 << 20, None).unwrap();
        // Two triangular fans with one rim chord and one meridian per cell.
        assert_eq!(paths.edges.len(), 2 * 8 * (2 + 2 * 12));
        let [a, b] = weave::Pair::new(
            &sphere,
            [16.; 3],
            &|s, t| station(&sphere, [16.; 3], s / 8., (t + 1.) / 4., None),
            1.,
            false,
        )
        .wires;
        let center = Vec3::new(8., 8., 8.);
        let mid = (a[6].p + b[6].p) * 0.5;
        let toward = (a[0].p + a[12].p + b[0].p + b[12].p) * 0.25 - center;
        assert!((mid - center - toward.normalized().unwrap() * 8.).len() < 1e-10);
        let chord = (a[0].p - b[0].p).len();
        assert!(((a[6].p - b[6].p).len() - chord * 0.18).abs() < 1e-10);
        let mut cube = yarn("Twill", "Box");
        cube.design.box_rows = Some(2);
        let paths = Paths::build(&cube, [16., 12., 8.], 0.1, 128 << 20, None).unwrap();
        assert_eq!(paths.edges.len(), 2 * (8 * 4 + 4 * 2 + 8 * 2) * 2 * 12);
    }

    #[test]
    fn shared_yarn_end_spans_the_sampling_interval_but_free_end_stays_flat() {
        let l = yarn("Woven", "Cylinder");
        let station = |x| Station {
            p: Vec3::new(x, 0., 0.),
            normal: Vec3::Y,
            r: 0.5,
        };
        let mut tips = Vec::new();
        let mut edges = Vec::new();
        for x in [0., 2.] {
            sections::trace(&[station(x), station(x + 2.)], 0.5, &mut tips, &mut edges);
        }
        sections::mark_shared(&mut tips);
        let step = 0.2;
        let field = |i, x| sections::sample(&l, step, &tips, &edges[i], Vec3::new(x, 0., 0.))[0];
        assert!(field(0, -0.01) < 0. && field(1, 4.01) < 0.);
        for x in [2. - 0.49 * step, 2. + 0.49 * step] {
            assert!(field(0, x) > 0. && field(1, x) > 0.);
        }
    }

    #[test]
    fn reference_closed_voxel_shells() {
        for (pattern, shape, section) in [
            ("Woven", "Cylinder", "Round"),
            ("Twill", "Sphere", "Ellipse"),
            ("Adaptive Helix", "Hyperboloid", "Rectangle"),
        ] {
            let mut l = yarn(pattern, shape);
            l.thickness = 0.65;
            l.section = section.into();
            if section != "Round" {
                l.wire_width = 0.85;
            }
            let (_, grid, (_, triangles)) =
                super::super::voxel::generate_domain(Vec3::new(6., 6., 6.), &l, Some(0.25), None)
                    .unwrap();
            assert!(grid.grid().3.iter().any(|v| *v > 0.));
            let mut edges = std::collections::HashSet::new();
            for [a, b, c] in triangles {
                for e in [(a, b), (b, c), (c, a)] {
                    assert!(edges.insert(e), "{shape}");
                }
            }
            assert!(
                !edges.is_empty() && edges.iter().all(|&(a, b)| edges.contains(&(b, a))),
                "{shape}"
            );
        }
    }

    #[test]
    fn reference_sleeve_orientation() {
        let mut l = yarn("Woven", "Cylinder");
        let mut edit = layer("tune", "Wrap angle");
        edit.angle = TAU * 0.75;
        edit.design.cage = vec![3600, 1800, 2700, 1];
        adjust(&mut l, &edit).unwrap();
        let sample = |l: &Layer, s, t| station(l, [16., 10., 12.], s, t, None).p;
        // Symmetric alignment keeps the bisector stationary at 135 degrees.
        let bisector = Vec3::new(8. - 4. * 2f64.sqrt(), 5. + 2.5 * 2f64.sqrt(), 12.);
        assert!((sample(&l, 0.5, 1.) - bisector).len() < 1e-10);
        edit.design.cage = vec![3600, 1800, 2700, 0];
        adjust(&mut l, &edit).unwrap();
        assert!((sample(&l, 0., 1.) - Vec3::new(8., 10., 12.)).len() < 1e-10);
        assert!((sample(&l, 1., 1.) - Vec3::new(8., 0., 12.)).len() < 1e-10);
    }

    #[test]
    fn reference_section_frames_flat_ends_and_bore() {
        let mut l = yarn("Woven", "Cylinder");
        l.section = "Rectangle".into();
        l.wire_width = 2.;
        let station = |x| Station {
            p: Vec3::new(x, 0., 0.),
            normal: Vec3::Y,
            r: 0.5,
        };
        let mut tips = Vec::new();
        let mut edges = Vec::new();
        sections::trace(&[station(0.), station(3.)], 1.2, &mut tips, &mut edges);
        let sample = |l: &Layer, p: [f64; 3]| {
            let [outer, inner] = sections::sample(l, 0.05, &tips, &edges[0], p.into());
            outer.min(-inner)
        };
        assert!(sample(&l, [1., 0.95, 0.45]) > 0.);
        assert!(sample(&l, [1., 0., 0.51]) < 0.);
        assert!(sample(&l, [-0.01, 0., 0.]) < 0.);
        l.section = "Ellipse".into();
        assert!(sample(&l, [1., 0.95, 0.45]) < 0.);
        l.wall = 0.2;
        assert!(sample(&l, [1., 0.79, 0.]) < 0.);
        assert!(sample(&l, [1., 0.85, 0.]) > 0.);
    }
}

fn station(l: &Layer, size: Point, s: f64, t: f64, envelope: Option<&Envelope>) -> Station {
    carrier(l, size, s, t, envelope, 1.)
}

fn carrier(
    l: &Layer,
    [x, y, z]: Point,
    s: f64,
    t: f64,
    envelope: Option<&Envelope>,
    radial: f64,
) -> Station {
    let d = &l.design;
    let s = d.layout.map(4, s);
    let t = t - d.density * 0.01 * t * (1. - t);
    let turns = if let Some(([start, lower, upper, twist], symmetric)) = d.wrap_frame {
        let arc = lower + t * (upper - lower);
        let shift = if symmetric {
            (lower - arc) * 0.5
        } else {
            t * twist
        };
        (start + shift + arc * if arc == 1. && s == 1. { 0. } else { s }).rem_euclid(1.)
    } else {
        (s * d.wrap.unwrap_or(1.)).rem_euclid(1.)
    } + l.angle * t / TAU;
    let (sn, cs) = det::sin_cos(turns * TAU);
    let h = 2. * t - 1.;
    let normal = Vec3::new(cs, sn, 0.);
    let (a, b, c, n) = match d.profile.as_str() {
        _ if !d.stations.is_empty() => {
            let radius = |axis| profiles::interpolate(&d.stations, axis, t).unwrap_or(1.);
            (cs * radius(1), sn * radius(2), h, normal)
        }
        "Stock wrap" => {
            let r = envelope.map_or(0., |e| e.radius(turns, t));
            (cs * 2. * r / x, sn * 2. * r / y, h, normal)
        }
        "Sphere" | "Superellipsoid" => {
            let [lo, hi] = d.layout.poles.map(|v| f64::from(v) / 9000.);
            let (lat, ring) = det::sin_cos((h + lo * (1. - t) - hi * t) * TAU / 4.);
            let power = |w: f64| {
                if d.profile == "Sphere" {
                    w
                } else if w.abs() < 1e-14 {
                    0.
                } else {
                    w.signum() * det::powf(w.abs(), d.exponent.unwrap_or(0.65))
                }
            };
            (
                power(ring) * power(cs),
                power(ring) * power(sn),
                power(lat),
                Vec3::new(ring * cs, ring * sn, lat),
            )
        }
        "Box" => {
            let m = sn.abs().max(cs.abs());
            (cs / m, sn / m, h, normal)
        }
        "Cone" => (cs * (1. - t), sn * (1. - t), h, normal),
        "Capsule" => {
            let (a, r) = det::sin_cos(TAU * (t - t.clamp(0.25, 0.75)));
            let end = (x.min(y) / z).min(1.);
            (
                r * cs,
                r * sn,
                (2. * h).clamp(-1., 1.) * (1. - end) + end * a,
                Vec3::new(cs * r, sn * r, a),
            )
        }
        "Torus" => {
            let (r, a) = det::sin_cos(TAU * t);
            let fraction = (z / x.min(y)).min(if d.pitch_lift.is_some() { 0.5 } else { 0.45 });
            let rho = 1. - fraction + fraction * r;
            (rho * cs, rho * sn, -a, Vec3::new(cs * r, sn * r, -a))
        }
        "Hyperboloid" => {
            let waist = d.waist.unwrap_or(55.) * 0.01;
            let r = (waist * waist + (1. - waist * waist) * h * h).sqrt();
            (cs * r, sn * r, h, normal)
        }
        _ => {
            let [rx, ry] = profiles::radii(&d.profile, t).unwrap_or([1., 1.]);
            (rx * cs, ry * sn, h, normal)
        }
    };
    let mut p = Vec3::new(
        (1. + radial * a) * x * 0.5,
        (1. + radial * b) * y * 0.5,
        (1. + c) * z * 0.5,
    ) + n * d.clearance;
    if d.pitch_lift.is_some()
        && d.stations.is_empty()
        && ((t == 0. && d.layout.poles[0] == 0 || t == 1. && d.layout.poles[1] == 0)
            && matches!(d.profile.as_str(), "Sphere" | "Superellipsoid" | "Capsule")
            || t == 1. && d.profile == "Cone")
    {
        p.x = x * 0.5;
        p.y = y * 0.5;
    }
    let span = [x, y, z];
    let guide = |points: &[[f64; 2]]| {
        let i = points.partition_point(|a| a[1] < t);
        let Some(&[b, z]) = points.get(i).or_else(|| points.last()) else {
            return 0.;
        };
        let &[a, y] = points.get(i.saturating_sub(1)).unwrap_or(&[b, z]);
        a + (b - a) * ((t - y) / (z - y).max(1e-12)).clamp(0., 1.) - 0.5
    };
    let [gx, gy] = &d.studio.guides;
    let p = p + Vec3::new(x * guide(gx), y * guide(gy), 0.);
    let mapped = apply_all(&d.modifiers, p, span);
    let axis = if d.modifiers.is_empty() {
        n
    } else {
        (apply_all(&d.modifiers, p + n * (z * 1e-5), span) - mapped)
            .normalized()
            .unwrap_or(n)
    };
    Station {
        p: mapped,
        normal: axis,
        r: l.thickness * 0.5 * (1. + l.grade(t) * l.gradient * 0.01),
    }
}
// Weight angular advance by meridian travel per local surface width. The two
// half-spans are normalized independently to keep their common crossing fixed.
fn helical_progress(at: &impl Fn(f64, f64) -> Station) -> [f64; 12] {
    let width = |t| (at(0.501, t).p - at(0.499, t).p).len();
    let mut rates = [0.; 12];
    let mut last = at(0.5, 0.).p;
    let mut w = width(0.);
    for (k, rate) in rates.iter_mut().enumerate() {
        let t = (k + 1) as f64 / 12.;
        let p = at(0.5, t).p;
        let next = width(t);
        *rate = (p - last).len() / (w + next).max(1e-12);
        w = next;
        last = p;
    }
    let mean = (rates.iter().sum::<f64>() / 12.).max(1e-12);
    for (half, items) in rates.chunks_mut(6).enumerate() {
        for rate in items.iter_mut() {
            *rate = (*rate / mean).clamp(0.25, 4.);
        }
        let total = items.iter().sum::<f64>();
        let mut cumulative = 0.;
        for rate in items.iter_mut() {
            cumulative += *rate;
            *rate = 0.5 * (half as f64 + cumulative / total);
        }
    }
    rates
}

impl Paths {
    pub(super) fn build(
        l: &Layer,
        span: Point,
        step: f64,
        budget: usize,
        stock: Option<&super::voxel::Volume>,
    ) -> Result<Self, &'static str> {
        let local = layout::Local::new(&l.design, span);
        let mut source;
        let l = if local.is_some() {
            source = l.clone();
            source.design.modifiers.clear();
            &source
        } else {
            l
        };
        let reference = l.design.pitch_lift.is_some();
        let [u, v] = l.design.divisions;
        let box_grid = (reference
            || l.design.layout.sides.is_some()
            || l.design.layout.caps.iter().any(Option::is_some)
            || l.design.layout.special_bands())
            && l.design.profile == "Box";
        let cells = if box_grid {
            let [a, b, c] = [u, v, l.design.box_rows.unwrap_or(v)].map(usize::from);
            if c == 0 || c > 256 || a * b + b * c + c * a > 8192 {
                return Err("Use a box with at most 16384 surface cells");
            }
            2 * (a * b + b * c + c * a)
        } else {
            usize::from(u) * usize::from(v)
        };
        let cells = l.design.layout.cells(&l.design, cells)?;
        let studio = &l.design.studio;
        let [bottom, top] = studio.ends.unwrap_or_default();
        let extra_rings = if studio.ends.is_some() {
            usize::from(u) * 26 * 12
        } else {
            0
        };
        let strokes = studio.strokes.iter().map(|s| s.len() * 32).sum::<usize>();
        let bands = studio
            .straps
            .iter()
            .map(|[_, w]| {
                let rows = (span[2] * f64::from(*w) / 100. / l.thickness).ceil();
                if rows > 128. {
                    return Err("Use a narrower band or a thicker yarn");
                }
                Ok(rows as usize + 1)
            })
            .collect::<Result<Vec<_>, _>>()?;
        let band_edges = bands.iter().sum::<usize>() * usize::from(u) * 12;
        let limit = l.design.imported.as_ref().map_or_else(
            || {
                extra_rings
                    + strokes
                    + band_edges
                    + cells
                        * if box_grid {
                            28
                        } else if reference && l.pattern == "Adaptive Helix" {
                            146
                        } else if reference {
                            32
                        } else {
                            72
                        }
                    + usize::from(u) * 28
                    + usize::from(v) * 24
                    + 192
            },
            |graph| graph.elements.len(),
        );
        let mask = Mask::new(&l.design)?;
        let envelope = if l.design.profile == "Stock wrap" {
            if budget < 256 * 1024 {
                return Err(MEMORY);
            }
            Some(Envelope::scan(
                stock.ok_or("Stock wrap requires a voxel body")?,
                span,
            )?)
        } else {
            None
        };
        let native = reference && l.pattern != "Nodes";
        let cost = size_of::<Segment>()
            + size_of::<Node>()
            + if native {
                2 * (size_of::<sections::Tip>() + size_of::<usize>())
            } else {
                0
            };
        let limit = if local.is_some() {
            (budget / 2 / cost).min(limit.saturating_mul(8))
        } else {
            limit
        };
        if limit > budget / 2 / cost {
            return Err(MEMORY);
        }
        let mut edges = Vec::new();
        edges
            .try_reserve_exact(if local.is_some() {
                limit.min(65536)
            } else {
                limit
            })
            .map_err(|_| MEMORY)?;
        let mut tips = Vec::new();
        let aspect = l.aspect().max(1.);
        let radius = 0.5
            * l.thickness
            * (1. + l.aspect() * l.aspect()).sqrt()
            * (1. + l.gradient.max(0.) * 0.01);
        let mut exceeded = false;
        let mut push = |path: &[Station]| {
            let refined;
            let path = if let Some(map) = &local {
                refined = map.refine(path);
                &refined
            } else {
                path
            };
            if edges.len() + path.len().saturating_sub(1) > limit
                || local.is_some() && edges.try_reserve(path.len()).is_err()
            {
                exceeded = true;
                return;
            }
            let first = edges.len();
            if native {
                if tips.try_reserve(2).is_err() {
                    exceeded = true;
                    return;
                }
                sections::trace(path, radius, &mut tips, &mut edges);
            } else {
                for pair in path.windows(2) {
                    let &[a, b] = pair else {
                        continue;
                    };
                    let tangent = match (b.p - a.p).normalized() {
                        Some(tangent) => tangent,
                        None if l.pattern == "Nodes" => Vec3::Z,
                        None => continue,
                    };
                    let side = tangent
                        .cross(a.normal + b.normal)
                        .normalized()
                        .or_else(|| tangent.cross(Vec3::Z).normalized())
                        .unwrap_or(Vec3::X);
                    edges.push(Segment {
                        a,
                        b,
                        side,
                        planes: [0; 2],
                        ends: [false; 2],
                    });
                }
            }
            if l.design.joint > 0.
                && let Some(run) = edges.get_mut(first..)
            {
                if let Some(e) = run.first_mut() {
                    e.ends[0] = true;
                }
                if let Some(e) = run.last_mut() {
                    e.ends[1] = true;
                }
            }
        };
        let name = l.pattern.as_str();
        if let Some(graph) = &l.design.imported {
            let center = Vec3::from(span) * 0.5;
            let node = |id: u32| -> Result<Station, &'static str> {
                let point = id
                    .checked_sub(1)
                    .and_then(|i| graph.nodes.get(i as usize))
                    .ok_or("Invalid one-based path index")?;
                let local = Vec3::from(*point);
                let p = local + center;
                let t = (p.z / span[2]).clamp(0., 1.);
                Ok(Station {
                    p: apply_all(&l.design.modifiers, p, span),
                    normal: Vec3::new(local.x, local.y, 0.)
                        .normalized()
                        .unwrap_or(Vec3::Z),
                    r: l.thickness * 0.5 * (1. + l.grade(t) * l.gradient * 0.01),
                })
            };
            for &[i, j] in &graph.elements {
                let (a, b) = (node(i)?, node(j)?);
                if (a.p - b.p).len2() <= 1e-20 {
                    return Err("Coincident graph endpoints");
                }
                push(&[a, b]);
            }
        } else if box_grid {
            layout::box_grid(l, span, &mut push);
        } else {
            let rows = density::Rows::new(&l.design, span[2], |s, t| {
                station(l, span, s, t, envelope.as_ref()).p
            });
            layout::caps(l, span, &mut push)?;
            if l.design.layout.special_bands() {
                layout::shell(l, span, &rows, envelope.as_ref(), &mask, &mut push);
            } else {
                for i in 0..u {
                    for j in 0..v {
                        let (col, row) = (i32::from(i), i32::from(j));
                        if mask.cut(col, row) {
                            continue;
                        }
                        let at = |s: f64, t: f64| {
                            station(
                                l,
                                span,
                                (f64::from(i) + s) / f64::from(u),
                                rows.patch(i, j, s, t),
                                envelope.as_ref(),
                            )
                        };
                        if name == "Nodes" {
                            for st in [at(0., 0.), at(0., 1.), at(1., 0.), at(1., 1.)] {
                                push(&[st, st]);
                            }
                            continue;
                        }
                        let spiral = matches!(name, "Spiral R" | "Spiral L" | "Chevron");
                        let grid = matches!(name, "Grid" | "Cross" | "Triangles") || spiral;
                        let edit = studio
                            .crossings
                            .iter()
                            .rev()
                            .find(|[x, y, _]| *x == i && *y == j)
                            .map_or(0, |c| c[2]);
                        let sign = if over(l, i, j) == (edit == 1) {
                            -1.
                        } else {
                            1.
                        };
                        let pole = reference
                            && (j == 0
                                && l.design.layout.poles[0] == 0
                                && matches!(
                                    l.design.profile.as_str(),
                                    "Sphere" | "Superellipsoid" | "Capsule"
                                )
                                || j + 1 == v
                                    && l.design.layout.poles[1] == 0
                                    && matches!(
                                        l.design.profile.as_str(),
                                        "Sphere" | "Superellipsoid" | "Capsule" | "Cone"
                                    ));
                        let mut path = |a: f64, b: f64, c: f64, d: f64| {
                            let n = if pole && name == "Adaptive Helix" {
                                24
                            } else if reference && l.design.wrap.is_none() {
                                1
                            } else {
                                12
                            };
                            let p = (0..=n)
                                .map(|k| {
                                    let f = f64::from(k) / f64::from(n);
                                    at(a + (c - a) * f, b + (d - b) * f)
                                })
                                .collect::<Vec<_>>();
                            push(&p);
                        };
                        let edge_ring = |kind| {
                            if reference {
                                kind == 1 || kind == 3
                            } else {
                                kind != 0
                            }
                        };
                        let ring = studio.ends.is_none()
                            && !l.design.caps.is_empty()
                            && (!reference || l.design.caps == "Rings");
                        if grid
                            || pole
                            || j == 0 && (ring || edge_ring(bottom.kind))
                            || mask.cut(col, row - 1)
                        {
                            path(0., 0., 1., 0.);
                        }
                        if pole
                            || j + 1 == v
                                && (grid || ring || edge_ring(top.kind))
                                && l.design.profile != "Torus"
                            || mask.cut(col, row + 1)
                        {
                            path(0., 1., 1., 1.);
                        }
                        if pole
                            || grid && !spiral
                            || i == 0 && l.design.rails
                            || mask.cut(col - 1, row)
                        {
                            path(0., 0., 0., 1.);
                        }
                        if (grid && !spiral || l.design.rails)
                            && i + 1 == u
                            && l.design.wrap.is_some_and(|w| w < 1.)
                            || mask.cut(col + 1, row)
                        {
                            path(1., 0., 1., 1.);
                        }
                        if !pole && grid && name != "Grid" {
                            let one = spiral || name == "Triangles";
                            let forward = match name {
                                "Spiral R" => true,
                                "Chevron" => j % 2 == 0,
                                "Triangles" => (i + j) % 2 != 0,
                                _ => false,
                            };
                            if (!one || forward) && !matches!(edit, 2 | 4) {
                                path(0., 0., 1., 1.);
                            }
                            if (!one || !forward) && !matches!(edit, 3 | 4) {
                                path(1., 0., 0., 1.);
                            }
                        }
                        if !pole && !grid {
                            weave::Pair::new(l, span, &at, sign, false).emit(
                                edit,
                                l.design.links,
                                &mut push,
                            );
                        }
                        if studio.ends.is_none()
                            && l.design.layout.caps.iter().all(Option::is_none)
                            && l.design.caps == "Radial"
                        {
                            for (end, t) in [(j == 0, 0.), (j + 1 == v, 1.)] {
                                if end {
                                    let rim = at(0., t);
                                    let center = Station {
                                        p: (rim.p + at(f64::from(u) / 2., t).p) * 0.5,
                                        ..rim
                                    };
                                    push(&[rim, center]);
                                }
                            }
                        }
                    }
                }
            }
            let at = |s: f64, h: f64| station(l, span, s, h, envelope.as_ref());
            for stroke in &studio.strokes {
                for pair in stroke.windows(2) {
                    let &[[a, b], [c, d]] = pair else {
                        continue;
                    };
                    let mut prior = at(a, b);
                    for k in 1..=32 {
                        let t = f64::from(k) / 32.;
                        let next = at(a + (c - a) * t, b + (d - b) * t);
                        push(&[prior, next]);
                        prior = next;
                    }
                }
            }
            for (&[mid, width], rows) in studio.straps.iter().zip(bands) {
                for row in 0..rows {
                    let h = (f64::from(mid)
                        + f64::from(width) * (row as f64 / (rows - 1) as f64 - 0.5))
                        / 100.;
                    // A straight bridge across the gap, between actual sleeve edges.
                    push(&[at(0., h), at(1., h)]);
                }
            }
            for (h, end) in [(0., bottom), (1., top)] {
                if !matches!(end.kind, 2 | 3) {
                    continue;
                }
                let center = (at(0., h).p + at(0.5, h).p) * 0.5;
                let radial = |t: f64, r: f64| {
                    let rim = at(t, h);
                    Station {
                        p: center + (rim.p - center) * r,
                        ..rim
                    }
                };
                for i in 0..u {
                    let t = f64::from(i) / f64::from(u);
                    push(&[radial(t, end.bore), radial(t, 1.)]);
                }
                let count = if end.kind == 2 { 1 } else { end.rings };
                for j in 0..count {
                    let r = end.bore + (1. - end.bore) * f64::from(j) / f64::from(count);
                    if r == 0. {
                        continue;
                    }
                    let mut prior = radial(0., r);
                    for k in 1..=u * 12 {
                        let next = radial(f64::from(k) / f64::from(u * 12), r);
                        push(&[prior, next]);
                        prior = next;
                    }
                }
            }
            if let Some((count, length, rise)) = l.design.straps {
                let count = count.min((v / 2).max(1));
                let rows = ((f64::from(v) * length / span[2]).round_ties_even() as u16)
                    .clamp(1, (v - count + 1) / count);
                for side in [0., 1.] {
                    let anchor =
                        |j: f64| station(l, span, side, j / f64::from(v), envelope.as_ref());
                    for k in 0..count {
                        let f = if count == 1 {
                            0.5
                        } else {
                            f64::from(k) / f64::from(count - 1)
                        };
                        let start = (f * f64::from(v - rows)).round_ties_even();
                        let a = anchor(start);
                        let b = anchor(start + f64::from(rows));
                        push(&[a, a.shifted(rise)]);
                        push(&[a.shifted(rise), b.shifted(rise)]);
                        push(&[b.shifted(rise), b]);
                        if !l.design.rails {
                            for r in 0..rows * 12 {
                                push(&[
                                    anchor(start + f64::from(r) / 12.),
                                    anchor(start + f64::from(r + 1) / 12.),
                                ]);
                            }
                        }
                    }
                }
            }
        }
        if exceeded {
            return Err(MEMORY);
        }
        if edges.is_empty() {
            return Err("Empty Weave structure");
        }
        sections::mark_shared(&mut tips);
        let variable = l.design.layout.variable_width();
        let mut max_radius = 0.5 * l.thickness * (1. + l.gradient.max(0.) * 0.01);
        if variable || native && l.gradient != 0. {
            let mut levels = Aabb3::EMPTY;
            for edge in &edges {
                levels.add(edge.a.p);
                levels.add(edge.b.p);
            }
            for edge in &mut edges {
                for st in [&mut edge.a, &mut edge.b] {
                    let t = (st.p.z - levels.min.z) / (levels.max.z - levels.min.z).max(1e-12);
                    if native && l.gradient != 0. {
                        st.r = l.thickness * 0.5 * (1. + l.grade(t) * l.gradient * 0.01);
                    }
                    if variable {
                        let ratio = l.aspect();
                        st.r = l
                            .design
                            .layout
                            .radius(st.p, levels.min, levels.max, st.r * ratio)
                            / ratio;
                        max_radius = max_radius.max(st.r);
                    }
                }
            }
        }
        let mut bounds = Aabb3::EMPTY;
        for edge in &edges {
            for st in [edge.a, edge.b] {
                let r = st.r
                    * aspect
                    * if l.section == "Rectangle" {
                        std::f64::consts::SQRT_2
                    } else {
                        1.
                    };
                let r = r.max(l.design.joint * 0.5);
                let pad = Vec3::new(r, r, r);
                bounds.add(st.p - pad);
                bounds.add(st.p + pad);
            }
        }
        let mut nodes = Vec::new();
        nodes.try_reserve_exact(edges.len()).map_err(|_| MEMORY)?;
        index(
            &mut edges,
            0,
            &mut nodes,
            (3. * max_radius * aspect).max(0.5 * l.design.joint) + step,
        )?;
        Ok(Self {
            span,
            edges,
            tips,
            nodes,
            bounds,
        })
    }
    /// World-space yarn paths before section sampling and voxelisation.
    pub fn centrelines(
        layer: &Layer,
        stock: &super::voxel::Volume,
        step: f64,
        available: Option<u64>,
    ) -> Result<Vec<[Vec3; 2]>, &'static str> {
        layer.validate()?;
        let budget = usize::try_from(available.unwrap_or(512 << 20)).unwrap_or(usize::MAX) / 2;
        let paths = Self::build(layer, stock.bounds.size().into(), step, budget, Some(stock))?;
        let origin = stock.bounds.min;
        Ok(paths
            .edges
            .iter()
            .map(|e| [origin + e.a.p, origin + e.b.p])
            .collect())
    }
    pub(super) fn bytes(&self) -> usize {
        self.tips.capacity() * size_of::<sections::Tip>()
            + self.edges.capacity() * size_of::<Segment>()
            + self.nodes.capacity() * size_of::<Node>()
    }
    pub(super) fn margin(&self, span: Point) -> f64 {
        let hi = self.bounds.max - Vec3::from(span);
        let lo = self.bounds.min;
        hi.x.max(hi.y)
            .max(hi.z)
            .max(-lo.x)
            .max(-lo.y)
            .max(-lo.z)
            .max(0.)
    }
    /// Gitterburg measures the lattice from the lowest path sample on
    /// each axis, padded by the section diagonal and 2.5 grid intervals.
    /// Extend by whole intervals to retain the stock and its guard cells.
    pub(super) fn reference_margin(&self, l: &Layer, step: f64, pad: f64) -> Point {
        let mut low = Aabb3::EMPTY;
        for edge in &self.edges {
            low.add(edge.a.p);
            low.add(edge.b.p);
        }
        let half_diagonal = 0.5
            * l.thickness
            * (1. + l.aspect() * l.aspect()).sqrt()
            * (1. + l.gradient.max(0.) * 0.01);
        let border = half_diagonal.max(l.design.joint * 0.5) + 2.5 * step;
        Point::from(low.min).map(|v| {
            let margin = border - v;
            margin + ((pad - margin) / step).ceil().max(0.) * step
        })
    }
    pub(super) fn expand(&self, b: &mut Aabb3, low: Point) {
        b.add(self.bounds.min + Vec3::from(low));
        b.add(self.bounds.max + Vec3::from(low));
    }
    pub(super) fn sample(&self, q: Point, l: &Layer, step: f64) -> f64 {
        let p = Vec3::from(q);
        let mut outer = -step;
        let mut inner = -step;
        let mut i = 0;
        while let Some(node) = self.nodes.get(i) {
            if !node.bounds.contains(p) {
                i = node.skip;
                continue;
            }
            i += 1;
            for edge in self.edges.get(node.range.clone()).unwrap_or_default() {
                if l.design.joint > 0. {
                    for (end, at) in edge.ends.into_iter().zip([edge.a.p, edge.b.p]) {
                        if end {
                            outer = outer.max(0.5 * l.design.joint - (p - at).len());
                        }
                    }
                }
                if !self.tips.is_empty() {
                    let [o, i] = sections::sample(l, step, &self.tips, edge, p);
                    outer = outer.max(o);
                    inner = inner.max(i);
                    continue;
                }
                let dir = edge.b.p - edge.a.p;
                let t = if dir.len2() == 0. {
                    0.
                } else {
                    ((p - edge.a.p).dot(dir) / dir.len2()).clamp(0., 1.)
                };
                let r = edge.a.r + (edge.b.r - edge.a.r) * t;
                let delta = p - (edge.a.p + dir * t);
                let half = r * l.aspect();
                let side = delta.dot(edge.side).abs();
                let normal = (delta.len2() - side * side).max(0.).sqrt();
                let gap = |w: f64| match l.section.as_str() {
                    "Rectangle" => (half - w - side).min(r - w - normal),
                    "Ellipse" => r - w - super::radial(normal, side * (r - w) / (half - w)),
                    _ => r - w - delta.len(),
                };
                outer = outer.max(gap(0.));
                if l.wall > 0. {
                    inner = inner.max(gap(l.wall));
                }
            }
        }
        let mut value = outer.min(-inner);
        if let Some([bottom, top]) = l.design.studio.ends {
            let [x, y, z] = self.span;
            let radius = super::radial(2. * p.x / x - 1., 2. * p.y / y - 1.);
            let scale = x.min(y) * 0.5;
            for (end, h) in [(bottom, p.z), (top, z - p.z)] {
                if end.kind == 4 {
                    let bore = if end.bore == 0. {
                        f64::INFINITY
                    } else {
                        (radius - end.bore) * scale
                    };
                    value = value.max(
                        bore.min((1. - radius) * scale)
                            .min(h)
                            .min(end.thickness - h),
                    );
                }
            }
        }
        value
    }
}
