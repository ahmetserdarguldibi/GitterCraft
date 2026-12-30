//! Regional material fields. TPMS equations and analytic partials adapted from
//! Gitterburg dd89767, `rust/gitterburg_core/src/tpms.rs`.
mod advanced;
pub mod anatomy;
mod balance;
mod catalog;
mod cells;
mod density;
pub mod fem;
mod implicit;
mod isoline;
pub mod layer_cache;
mod midsurface;
pub mod modifiers;
pub mod network;
mod porosity;
pub mod printing;
pub mod profiles;
mod sleeve;
pub mod stop;
pub mod studio;
pub mod truss;
pub mod variation;
pub mod voxel;
use std::f64::consts::TAU;
const GYROID: &str = "Gyroid";
const SCHWARZ_PRIMITIVE: &str = "S. Primitive";
const SCHWARZ_DIAMOND_SURFACE: &str = "S. Diamond Surface";
const SCHWARZ_DIAMOND: &str = "S. Diamond";
const NEOVIUS: &str = "Neovius";
const LIDINOID: &str = "Lidinoid";
const IWP: &str = "IWP";
const FRD: &str = "FRD";
const PMY: &str = "PMY";
const FISCHER_KOCH_S: &str = "Fischer Koch S";
const FISCHER_KOCH_Y: &str = "Fischer Koch Y";
const SPLIT_P: &str = "Split P";
const TUBULAR_P: &str = "Tubular P";
const TUBULAR_G: &str = "Tubular G";
const SCHWARZ_CLP: &str = "Schwarz CLP";
const LONSDALEITE: &str = "Lonsdaleite";
const OCTO: &str = "Octo";
const SCHWARZ_H: &str = "Schwarz H";
const KP_MINIMAL: &str = "KP Minimal";
const BATWING: &str = "Batwing (genus 25)";
const MANTA: &str = "Manta (genus 19)";
const LEGACY_C_I2_Y: &str = "C(IÃƒÂ¢Ã¢â‚¬Å¡Ã¢â‚¬Å¡ÃƒÂ¢Ã‹â€ Ã¢â‚¬â„¢Y**) (PNS)";
const C_I2_Y: &str = "C(I₂−Y**) (PNS)";

pub(crate) type FieldEvaluator<T> = fn(T, T, T) -> T;

trait Trig:
    Copy + std::ops::Add<Output = Self> + std::ops::Sub<Output = Self> + std::ops::Mul<Output = Self>
{
    fn constant(value: f64) -> Self;
    fn sin(self) -> Self;
    fn cos(self) -> Self;
}

/// A nodal value and its three analytic partial derivatives.
#[derive(Clone, Copy)]
pub(crate) struct FieldGradient {
    pub value: f64,
    pub partials: [f64; 3],
}

impl Trig for FieldGradient {
    fn constant(value: f64) -> Self {
        Self {
            value,
            partials: [0.0; 3],
        }
    }

    fn sin(self) -> Self {
        let (value, slope) = crate::det::sin_cos(self.value);
        Self {
            value,
            partials: self.partials.map(|d| d * slope),
        }
    }

    fn cos(self) -> Self {
        let (slope, value) = crate::det::sin_cos(self.value);
        Self {
            value,
            partials: self.partials.map(|d| -d * slope),
        }
    }
}

fn combine<T, U>([x, y, z]: [T; 3], [a, b, c]: [U; 3], f: impl Fn(T, U) -> f64) -> Point {
    [f(x, a), f(y, b), f(z, c)]
}
fn projected<T>([x, y, z]: [T; 3], axis: usize) -> [T; 3] {
    match axis {
        0 => [y, z, x],
        1 => [z, x, y],
        _ => [x, y, z],
    }
}

impl std::ops::Add for FieldGradient {
    type Output = Self;

    fn add(self, rhs: Self) -> Self {
        Self {
            value: self.value + rhs.value,
            partials: combine(self.partials, rhs.partials, |a, b| a + b),
        }
    }
}

impl std::ops::Sub for FieldGradient {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self {
        Self {
            value: self.value - rhs.value,
            partials: combine(self.partials, rhs.partials, |a, b| a - b),
        }
    }
}

impl std::ops::Mul for FieldGradient {
    type Output = Self;

    fn mul(self, rhs: Self) -> Self {
        Self {
            value: self.value * rhs.value,
            partials: combine(self.partials, rhs.partials, |a, b| {
                std::ops::Add::add(a * rhs.value, self.value * b)
            }),
        }
    }
}

const fn supported_fields<T: Trig>() -> [(&'static str, FieldEvaluator<T>); 22] {
    [
        (GYROID, gyroid),
        (SCHWARZ_PRIMITIVE, schwarz_primitive),
        (SCHWARZ_DIAMOND_SURFACE, schwarz_diamond_surface),
        (SCHWARZ_DIAMOND, schwarz_diamond),
        (NEOVIUS, neovius),
        (LIDINOID, lidinoid),
        (IWP, iwp),
        (FRD, frd),
        (PMY, pmy),
        (FISCHER_KOCH_S, fischer_koch_s),
        (FISCHER_KOCH_Y, fischer_koch_y),
        (SPLIT_P, split_p),
        (TUBULAR_P, tubular_p),
        (TUBULAR_G, tubular_g),
        (SCHWARZ_CLP, schwarz_clp),
        (LONSDALEITE, lonsdaleite),
        (OCTO, octo),
        (SCHWARZ_H, schwarz_h),
        (KP_MINIMAL, kp_minimal),
        (BATWING, batwing),
        (MANTA, manta),
        (C_I2_Y, c_i2_y),
    ]
}

pub(crate) fn gradient_evaluator_for(name: &str) -> Option<FieldEvaluator<FieldGradient>> {
    evaluator(name)
}

fn evaluator<T: Trig>(name: &str) -> Option<FieldEvaluator<T>> {
    let name = if name == LEGACY_C_I2_Y { C_I2_Y } else { name };
    supported_fields::<T>()
        .iter()
        .find_map(|(field_name, evaluator)| (*field_name == name).then_some(*evaluator))
}

fn gyroid<T: Trig>(x: T, y: T, z: T) -> T {
    x.sin() * y.cos() + y.sin() * z.cos() + z.sin() * x.cos()
}

fn schwarz_primitive<T: Trig>(x: T, y: T, z: T) -> T {
    x.cos() + y.cos() + z.cos()
}

fn schwarz_diamond_surface<T: Trig>(x: T, y: T, z: T) -> T {
    x.cos() * y.cos() * z.cos() - x.sin() * y.sin() * z.sin()
}

fn schwarz_diamond<T: Trig>(x: T, y: T, z: T) -> T {
    x.sin() * y.sin() * z.sin()
        + x.sin() * y.cos() * z.cos()
        + x.cos() * y.sin() * z.cos()
        + x.cos() * y.cos() * z.sin()
}

fn neovius<T: Trig>(x: T, y: T, z: T) -> T {
    T::constant(3.0) * (x.cos() + y.cos() + z.cos())
        + T::constant(4.0) * x.cos() * y.cos() * z.cos()
}

fn lidinoid<T: Trig>(x: T, y: T, z: T) -> T {
    x.sin() * (T::constant(2.0) * y).sin() * z.cos()
        + (T::constant(2.0) * x).sin() * y.cos() * z.sin()
        + x.cos() * y.sin() * (T::constant(2.0) * z).sin()
        - (T::constant(2.0) * x).cos() * (T::constant(2.0) * y).cos()
        - (T::constant(2.0) * x).cos() * (T::constant(2.0) * z).cos()
        - (T::constant(2.0) * y).cos() * (T::constant(2.0) * z).cos()
        + T::constant(0.3)
}

fn iwp<T: Trig>(x: T, y: T, z: T) -> T {
    T::constant(2.0) * (x.cos() * y.cos() + y.cos() * z.cos() + z.cos() * x.cos())
        - ((T::constant(2.0) * x).cos()
            + (T::constant(2.0) * y).cos()
            + (T::constant(2.0) * z).cos())
}

fn frd<T: Trig>(x: T, y: T, z: T) -> T {
    T::constant(4.0) * x.cos() * y.cos() * z.cos()
        - ((T::constant(2.0) * x).cos() * (T::constant(2.0) * y).cos()
            + (T::constant(2.0) * y).cos() * (T::constant(2.0) * z).cos()
            + (T::constant(2.0) * z).cos() * (T::constant(2.0) * x).cos())
}

fn pmy<T: Trig>(x: T, y: T, z: T) -> T {
    T::constant(2.0) * x.cos() * y.cos() * z.cos()
        + (T::constant(2.0) * x).sin() * y.sin()
        + (T::constant(2.0) * y).sin() * z.sin()
        + (T::constant(2.0) * z).sin() * x.sin()
}

fn fischer_koch_s<T: Trig>(x: T, y: T, z: T) -> T {
    (T::constant(2.0) * x).cos() * y.sin() * z.cos()
        + x.cos() * (T::constant(2.0) * y).cos() * z.sin()
        + x.sin() * y.cos() * (T::constant(2.0) * z).cos()
}

fn fischer_koch_y<T: Trig>(x: T, y: T, z: T) -> T {
    x.cos() * y.cos() * z.cos()
        + x.sin() * y.sin() * z.sin()
        + (T::constant(2.0) * x).sin() * y.sin()
        + x.cos() * (T::constant(2.0) * y).sin()
        + x.sin() * (T::constant(2.0) * z).sin()
        + (T::constant(2.0) * x).sin() * z.cos()
        + (T::constant(2.0) * y).sin() * z.sin()
        + y.cos() * (T::constant(2.0) * z).sin()
}

fn split_p<T: Trig>(x: T, y: T, z: T) -> T {
    T::constant(1.1)
        * ((T::constant(2.0) * x).sin() * y.cos() * z.sin()
            + (T::constant(2.0) * y).sin() * z.cos() * x.sin()
            + (T::constant(2.0) * z).sin() * x.cos() * y.sin())
        - T::constant(0.2)
            * ((T::constant(2.0) * x).cos() * (T::constant(2.0) * y).cos()
                + (T::constant(2.0) * y).cos() * (T::constant(2.0) * z).cos()
                + (T::constant(2.0) * z).cos() * (T::constant(2.0) * x).cos())
        - T::constant(0.4)
            * ((T::constant(2.0) * x).cos()
                + (T::constant(2.0) * y).cos()
                + (T::constant(2.0) * z).cos())
}

fn tubular_p<T: Trig>(x: T, y: T, z: T) -> T {
    x.cos() + y.cos() + z.cos()
        - T::constant(0.5) * (x.cos() * y.cos() + y.cos() * z.cos() + z.cos() * x.cos())
}

fn tubular_g<T: Trig>(x: T, y: T, z: T) -> T {
    gyroid(x, y, z)
        - T::constant(0.2)
            * ((T::constant(2.0) * x).cos()
                + (T::constant(2.0) * y).cos()
                + (T::constant(2.0) * z).cos())
}

fn schwarz_clp<T: Trig>(x: T, y: T, z: T) -> T {
    gyroid(x, y, z)
        + T::constant(0.3)
            * ((T::constant(2.0) * x).cos() * (T::constant(2.0) * y).cos()
                + (T::constant(2.0) * y).cos() * (T::constant(2.0) * z).cos()
                + (T::constant(2.0) * z).cos() * (T::constant(2.0) * x).cos())
}

fn lonsdaleite<T: Trig>(x: T, y: T, z: T) -> T {
    x.cos() * y.cos()
        + y.cos() * z.cos()
        + z.cos() * x.cos()
        + T::constant(0.5) * (x.cos() + y.cos() + z.cos())
}

fn octo<T: Trig>(x: T, y: T, z: T) -> T {
    T::constant(4.0) * (x.cos() * y.cos() + y.cos() * z.cos() + z.cos() * x.cos())
        - T::constant(3.0) * x.cos() * y.cos() * z.cos()
}

fn schwarz_h<T: Trig>(x: T, y: T, z: T) -> T {
    x.cos() + y.cos() + z.cos() + x.cos() * y.cos() + y.cos() * z.cos() + z.cos() * x.cos()
}

fn kp_minimal<T: Trig>(x: T, y: T, z: T) -> T {
    T::constant(0.5) * (x.cos() + y.cos() + z.cos()) + x.cos() * y.cos() * z.cos()
}

// Brakke model fits and the harmonic order are documented in core/tpms_nodal_fields.py.
fn batwing<T: Trig>(x: T, y: T, z: T) -> T {
    cubic_fourier(
        x,
        y,
        z,
        [-0.0069, 1.0, -0.0209, 0.0130, -0.0077, 0.0422, -0.0296],
    )
}

fn manta<T: Trig>(x: T, y: T, z: T) -> T {
    cubic_fourier(
        x,
        y,
        z,
        [-0.0641, 1.0, -0.2492, 0.0218, 0.0979, 0.0466, 0.0145],
    )
}

fn cubic_fourier<T: Trig>(x: T, y: T, z: T, [a, b, c, d, e, f, g]: [f64; 7]) -> T {
    let [a, b, c, d, e, f, g] = [a, b, c, d, e, f, g].map(T::constant);
    let (cx, cy, cz) = (x.cos(), y.cos(), z.cos());
    let (c2x, c2y, c2z) = (
        (T::constant(2.0) * x).cos(),
        (T::constant(2.0) * y).cos(),
        (T::constant(2.0) * z).cos(),
    );
    let (c3x, c3y, c3z) = (
        (T::constant(3.0) * x).cos(),
        (T::constant(3.0) * y).cos(),
        (T::constant(3.0) * z).cos(),
    );
    a * (cx + cy + cz)
        + b * cx * cy * cz
        + c * (cx * (c2y + c2z) + cy * (c2x + c2z) + cz * (c2x + c2y))
        + d * (c3x + c3y + c3z)
        + e * (cx * c2y * c2z + cy * c2x * c2z + cz * c2x * c2y)
        + f * (c3x * cy * cz + c3y * cx * cz + c3z * cx * cy)
        + g * (c3x * (c2y + c2z) + c3y * (c2x + c2z) + c3z * (c2x + c2y))
}

fn c_i2_y<T: Trig>(x: T, y: T, z: T) -> T {
    let (c2x, c2y, c2z) = (
        (T::constant(2.0) * x).cos(),
        (T::constant(2.0) * y).cos(),
        (T::constant(2.0) * z).cos(),
    );
    T::constant(2.0)
        * ((T::constant(2.0) * x).sin() * y.cos() * z.sin()
            + x.sin() * (T::constant(2.0) * y).sin() * z.cos()
            + x.cos() * y.sin() * (T::constant(2.0) * z).sin())
        + c2x * c2y
        + c2y * c2z
        + c2x * c2z
}

/// A layer's numerical parameters after document expression evaluation.
#[derive(Clone, Debug)]
pub struct Layer {
    /// Indexed yarn path settings and composition with previous layers.
    pub design: network::Design,
    /// Exact source face when picked.
    pub face: Option<usize>,
    /// Frozen grayscale tile, 64 by 64 samples, or empty for procedural relief.
    pub heights: Vec<u8>,
    /// Yarn cross section.
    pub section: String,
    /// Volume, Surface or Overlay. Empty retains the original directional overlay.
    pub placement: String,
    /// Number of interlaced plies.
    pub plies: u8,
    /// Stand-off above the source face in mm.
    pub gap: f64,
    /// Maximum sample spacing in mm, zero for automatic.
    pub sampling: f64,
    /// Hollow wire wall in mm, zero for solid.
    pub wall: f64,
    /// Width across a noncircular section, zero keeps the original aspect.
    pub wire_width: f64,
    /// Texture translation along U in millimeters.
    pub offset_u: f64,
    /// Texture translation along V in millimeters.
    pub offset_v: f64,
    /// Thickness interpolation: linear (empty), Smooth, Quadratic.
    pub grading: String,
    /// TPMS field isovalue.
    pub level: f64,
    /// Sheet (empty), Positive or Negative labyrinth.
    pub phase: String,
    /// Generator family.
    pub family: String,
    /// Pattern identifier.
    pub pattern: String,
    /// Optional second field for a gradual transition.
    pub blend: String,
    /// Projection or grading axis.
    pub axis: String,

    /// Cell period in millimetres.
    pub pitch: f64,
    /// Wall or strand size in millimetres.
    pub thickness: f64,
    /// Outer shell thickness in millimetres.
    pub skin: f64,
    /// Pattern rotation in radians.
    pub angle: f64,

    /// Start of the affected interval in percent.
    pub start: f64,
    /// End of the affected interval in percent.
    pub end: f64,
    /// Relative thickness change over the interval in percent.
    pub gradient: f64,
}
const TRUSS: &[&str] = &[
    "BCC",
    "FCC",
    "Octet",
    "Cubic",
    "BCC-Z",
    "FCC-Z",
    "Diamond",
    "Diamond Truss",
    "Tetrahedral Truss",
    "Kelvin",
    "Kelvin Cell",
    "Re-entrant",
    "Chiral auxetic",
];
const POROUS: &[&str] = &["Voronoi", "Open cell", "Closed cell", "Stochastic"];
const WEAVE: &[&str] = &[
    "Plain", "Twill", "Basket", "Satin", "Braided", "Helical", "3D",
];
const TEXTURE: &[&str] = &[
    "Diamond",
    "Ribbed",
    "Dimple",
    "Honeycomb",
    "Hexagonal",
    "Roughness",
    "Voronoi",
    "Circle",
    "Square",
    "Hexagon",
    "Triangle",
    "Stripes",
    "Bricks",
    "Hexagons",
    "Dots",
    "Grid",
    "Knurling",
    "Weave",
    "Diamonds",
    "Noise",
    "Stone",
    "Fur",
    "Leather",
    "Hammered",
    "Wood",
    "Carbon",
    "Ripples",
    "Roof Tiles",
    "Stone Wall",
];
/// Replay one structure modifier on the preceding generator.
pub fn adjust(l: &mut Layer, change: &Layer) -> Result<(), &'static str> {
    if advanced::TOOLS.contains(&change.pattern.as_str()) {
        advanced::adjust(l, change)
    } else {
        network::adjust(l, change)
    }
}
/// Display names also used as stable pattern identifiers.
pub fn patterns(family: &str) -> Vec<&'static str> {
    match family {
        "tpms" => supported_fields::<FieldGradient>()
            .into_iter()
            .map(|(name, _)| name)
            .collect(),
        "truss" => TRUSS.iter().chain(catalog::TRUSS).copied().collect(),
        "porous" => POROUS.iter().chain(catalog::POROUS).copied().collect(),
        "weaven" => WEAVE.to_vec(),
        "anatomy" => anatomy::PATTERNS.to_vec(),
        "network" => network::PATTERNS.to_vec(),
        "tune" => network::TOOLS
            .iter()
            .chain(advanced::TOOLS)
            .copied()
            .collect(),
        "texture" => TEXTURE.iter().chain(catalog::TEXTURE).copied().collect(),
        _ => vec![],
    }
}

fn noise(x: f64, y: f64, z: f64) -> f64 {
    let mut h = 12345u32;
    for n in [x, y, z] {
        h = (h ^ (n as i32 as u32)).wrapping_mul(0x85ebca6b);
        h ^= h >> 13;
    }
    f64::from(h) / f64::from(u32::MAX)
}

// Nearest three jittered sites distinguish cell interiors, walls and struts.
fn voronoi(x: f64, y: f64, z: f64, flat: bool) -> [f64; 3] {
    let (mut a, mut b, mut c) = (10.0, 10.0, 10.0);
    for i in -1..=1 {
        for j in -1..=1 {
            for k in -1..=1 {
                if flat && k != 0 {
                    continue;
                }
                let (u, v, w) = (
                    x.floor() + f64::from(i),
                    y.floor() + f64::from(j),
                    z.floor() + f64::from(k),
                );
                let dx = x - u - 0.25 - 0.5 * noise(u, v, w);
                let dy = y - v - 0.25 - 0.5 * noise(v, w, u + 7.0);
                let dz = if flat {
                    0.0
                } else {
                    z - w - 0.25 - 0.5 * noise(w, u, v + 13.0)
                };
                let d = dx * dx + dy * dy + dz * dz;
                if d < a {
                    c = b;
                    b = a;
                    a = d;
                } else if d < b {
                    c = b;
                    b = d;
                } else if d < c {
                    c = d;
                }
            }
        }
    }
    [a.sqrt(), b.sqrt(), c.sqrt()]
}
fn grid(x: f64) -> f64 {
    (x - x.round()).abs()
}
fn radial(x: f64, y: f64) -> f64 {
    (x * x + y * y).sqrt()
}
// Gitterburg research_lattice_graphs.py: nearest bonds of the FCC basis
// displaced by a quarter period. Measure a periodic segment via its midpoint.
fn diamond(x: f64, y: f64, z: f64) -> f64 {
    let mut best = f64::INFINITY;
    for [u, v, w] in [[0., 0., 0.], [0., 0.5, 0.5], [0.5, 0., 0.5], [0.5, 0.5, 0.]] {
        for [i, j, k] in [[1., 1., 1.], [1., -1., -1.], [-1., 1., -1.], [-1., -1., 1.]] {
            let centre = |p: f64| p - p.round();
            let a = centre(x - u - 0.125 * i);
            let b = centre(y - v - 0.125 * j);
            let c = centre(z - w - 0.125 * k);
            let t = ((a * i + b * j + c * k) / 3.).clamp(-0.125, 0.125);
            best = best.min(radial(radial(a - i * t, b - j * t), c - k * t));
        }
    }
    best
}
fn lattice(name: &str, x: f64, y: f64, z: f64) -> f64 {
    field_distance(name, x, y, z, 0., "")
}
fn field_distance(name: &str, x: f64, y: f64, z: f64, level: f64, phase: &str) -> f64 {
    if let Some(distance) = truss::distance(name, [x, y, z]) {
        return distance;
    }
    let [mut a, mut b, mut c] = [grid(x), grid(y), grid(z)];
    if a > b {
        std::mem::swap(&mut a, &mut b);
    }
    if b > c {
        std::mem::swap(&mut b, &mut c);
    }
    if a > b {
        std::mem::swap(&mut a, &mut b);
    }
    let diag = |p: f64, q: f64, r: f64| radial(p, (q - r) * std::f64::consts::FRAC_1_SQRT_2);
    match name {
        "Diamond" => diamond(x, y, z),
        // Fold the periodic truncated octahedron into its ordered octant.
        // Edges join permutations of (0, 1/4, 1/2) differing by one adjacent swap.
        "Kelvin" => diag(a, b + c, 0.75).min(diag(0.5 - c, a + b, 0.25)),
        "Chiral auxetic" => {
            let dx = x - x.round();
            let dy = y - y.round();
            let ring = (radial(dx, dy) - 0.18).abs();
            let tangent = |x: f64, y: f64| (0.36 * x + 0.9329523031752481 * y - 0.18).abs();
            let sx = x - x.floor();
            let sy = y - y.floor();
            let planar = ring.min(tangent(sx, dy)).min(tangent(sy, -dx));
            radial(planar, grid(z)).min(radial(dx - 0.18, dy))
        }
        "Octet" => diag(a, b, c).min(diag(0.5 - c, a + b, 0.5)),
        "Re-entrant" => radial(grid(y), grid(grid(x) - 0.6 * grid(z)))
            .min(radial(grid(x), grid(grid(y) - 0.6 * grid(z))))
            .min(radial(grid(x), grid(y))),
        "Voronoi" => cells::edge_distance([x, y, z]),
        "Open cell" | "Closed cell" | "Stochastic" => {
            let [first, second, _] = voronoi(x, y, z, false);
            match name {
                "Open cell" => 0.7 - first,
                "Closed cell" => (second - first) * 0.5,
                _ => 0.55 - first,
            }
        }
        _ => {
            let Some(field) = gradient_evaluator_for(name) else {
                return catalog::distance(name, x, y, z).unwrap_or(f64::INFINITY);
            };
            implicit::sheet(field, [x, y, z], level, phase)
        }
    }
}
/// Aim for five tiles across the longest span, limiting relief on thin parts.
pub fn texture_sizes([x, y, z]: Point) -> (f64, f64) {
    let pitch = (x.max(y).max(z) / 5.).clamp(0.001, 1e6);
    let height = (pitch / 6.).min(x.min(y).min(z) / 5.).max(pitch / 20.);
    (pitch, height.max(0.0001))
}

/// Two repeats of a texture, sampled at pixel centres for the pattern picker.
pub fn texture_swatch(name: &str) -> Vec<u8> {
    (0..48 * 48)
        .map(|i| {
            let x = (f64::from(i % 48) + 0.5) / 24.;
            let y = (f64::from(47 - i / 48) + 0.5) / 24.;
            (255. * relief(name, x, y)).round() as u8
        })
        .collect()
}

fn relief(name: &str, x: f64, y: f64) -> f64 {
    let hex = |u: f64, v: f64| u.max(0.5 * u + 0.8660254037844386 * v);
    let d = hex(grid(x), grid(y / 1.7320508075688772) * 1.7320508075688772).min(hex(
        grid(x + 0.5),
        grid(y / 1.7320508075688772 + 0.5) * 1.7320508075688772,
    ));
    let wave = |u: f64| 0.5 + 0.5 * crate::det::cos(TAU * u);
    let u = grid(x);
    let v = grid(y);
    let edge = |distance: f64| {
        let t = ((0.35 - distance) / 0.021).clamp(0., 1.);
        t * t * (3. - 2. * t)
    };
    let grain = || noise((x * 5.).floor(), (y * 5.).floor(), 0.);
    match name {
        "Circle" => edge(radial(u, v)),
        "Square" => edge(u.max(v)),
        "Hexagon" => edge((v / 0.8660254037844386).max(u + v / 1.7320508075688772)),
        "Triangle" => {
            let h = y - y.round();
            edge((-h).max(2. * u + h))
        }
        "Stripes" => edge(u),
        "Bricks" | "Roof Tiles" | "Stone Wall" => {
            let row = (2. * y).floor();
            let shift = if name == "Stone Wall" {
                noise(row, 0., 1.)
            } else {
                row * 0.5
            };
            let a = grid(x + shift - 0.5);
            let b = (2. * y).rem_euclid(1.);
            let joint = ((0.46 - a).min(b.min(1. - b) - 0.06) * 14.).clamp(0., 1.);
            joint
                * match name {
                    "Roof Tiles" => (1. - a) * (1. - 0.65 * b),
                    "Stone Wall" => {
                        0.5 + 0.35 * noise((x + shift).floor(), row, 0.) + 0.15 * grain()
                    }
                    _ => 1.,
                }
        }
        "Hexagons" => edge(d),
        "Dots" => (1. - 12. * (u * u + v * v)).max(0.),
        "Grid" => (1. - 7. * u.min(v)).max(0.),
        "Knurling" => wave(x + y) * wave(x - y),
        "Weave" | "Carbon" => {
            let (a, b) = if (x.round() + y.round()).rem_euclid(2.) == 0. {
                (u, v)
            } else {
                (v, u)
            };
            let yarn = wave(a) * (1. - 0.8 * b);
            if name == "Carbon" {
                yarn * (0.65 + 0.35 * wave(4. * a))
            } else {
                yarn
            }
        }
        "Diamonds" => (1. - 2. * (u + v)).max(0.),
        "Noise" => grain(),
        "Fur" => wave(3. * x + 0.4 * wave(y)) * (0.5 + 0.5 * grain()),
        "Stone" | "Leather" | "Hammered" => {
            let [a, b, _] = voronoi(x, y, 0., true);
            match name {
                "Hammered" => (a * a * 2.).min(1.),
                "Leather" => ((b - a) * 6.).min(1.) * (0.8 + 0.2 * grain()),
                _ => (1. - a).max(0.) * (0.65 + 0.35 * grain()),
            }
        }
        "Wood" => wave(2. * x + 0.3 * wave(y) + 0.1 * wave(x + y)),
        "Ripples" => wave(2. * radial(u, v)),
        "Diamond" => 1.0 - 2.0 * grid(x + y).max(grid(x - y)),
        "Dimple" => (1.0 - 3.0 * radial(grid(x), grid(y))).max(0.0),
        "Honeycomb" => ((d - 0.36) * 8.0).clamp(0.0, 1.0),
        "Hexagonal" => 1.0 - 2.0 * d,
        "Roughness" => noise((x * 4.).floor(), (y * 4.).floor(), 0.),
        "Voronoi" => {
            let [a, b, _] = voronoi(x, y, 0., true);
            (1.0 - 5.0 * (b - a)).max(0.)
        }
        _ => catalog::relief(name, x, y).unwrap_or_else(|| 0.5 + 0.5 * crate::det::cos(TAU * x)),
    }
}
// Crossing schedules from Gitterburg core/weave_surfaces.py, interpolated between crossings.
use cad_values::Vec3;
type Point = [f64; 3];
type Output = (Vec<Vec3>, Vec<[u32; 3]>);

impl Layer {
    /// True for a sampled open isosurface without solid material.
    pub fn open_surface(&self) -> bool {
        self.design.studio.advanced.open
    }
    fn grade(&self, t: f64) -> f64 {
        match self.grading.as_str() {
            "Smooth" => t * t * (3. - 2. * t),
            "Quadratic" => t * t,
            _ => t,
        }
    }
    fn aspect(&self) -> f64 {
        if self.family == "truss" {
            1.
        } else if self.wire_width > 0. {
            self.wire_width / self.thickness
        } else if self.section == "Ellipse" {
            1. / 0.65
        } else {
            1.
        }
    }
    #[cfg(test)]
    fn core(&self, x: f64, y: f64, z: f64, t: f64, depth: f64) -> f64 {
        self.material([x, y, z], t, depth, &[None, None], [self.pitch; 3])
    }
    fn material(
        &self,
        [x, y, z]: Point,
        t: f64,
        depth: f64,
        [primary, secondary]: &[Option<porosity::Field>; 2],
        span: Point,
    ) -> f64 {
        let first = if let Some(field) = &self.design.studio.field {
            field.distance([x, y, z], self.level, &self.phase)
        } else {
            primary.as_ref().map_or_else(
                || {
                    if self.pattern == "Beam graph" {
                        catalog::graph_distance(&self.design.cage, [x, y, z])
                    } else {
                        field_distance(&self.pattern, x, y, z, self.level, &self.phase)
                    }
                },
                |p| p.distance(x, y, z),
            )
        };
        let extent = if self.phase.is_empty() {
            0.5 * self.thickness * (1. + self.grade(t) * self.gradient / 100.)
        } else {
            0.
        };
        let core = if self.blend.is_empty() {
            extent - first * self.pitch
        } else {
            let mix = self.design.variation.as_ref();
            let n = mix.map_or(1., variation::Variation::ratio);
            let [a, b, c] = [x, y, z].map(|p| p * n);
            let other = secondary.as_ref().map_or_else(
                || {
                    if self.blend == "Beam graph" {
                        catalog::graph_distance(&self.design.cage, [a, b, c])
                    } else {
                        lattice(&self.blend, a, b, c)
                    }
                },
                |p| p.distance(a, b, c),
            );
            let r = extent / self.pitch;
            mix.map_or_else(
                || extent - (first * (1. - t) + other * t) * self.pitch,
                |v| self.pitch * v.fusion(r - first, r - other, t),
            )
        };
        let core = truss::union_at(self, [x, y, z], core, span, t);
        depth.min(if self.skin > 0. {
            core.max(self.skin - depth)
        } else {
            core
        })
    }
    fn surface(&self) -> bool {
        self.family == "texture"
            || (self.family == "weaven" && matches!(self.placement.as_str(), "" | "Overlay"))
    }
    fn reach(&self) -> f64 {
        let size = self.thickness * (1. + self.gradient.max(0.) / 100.);
        if self.family == "weaven" {
            self.gap + size * (2. * f64::from(self.plies) - 0.5)
        } else {
            size + self.design.studio.pad()
        }
    }
    fn validate(&self) -> Result<(), &'static str> {
        self.design.validate(self)?;
        truss::validate(self)?;
        density::validate(self)?;
        if [self.offset_u, self.offset_v]
            .iter()
            .any(|v| !(-1e6..=1e6).contains(v))
            || (self.family != "texture" && (self.offset_u != 0. || self.offset_v != 0.))
        {
            return Err("Use finite U and V offsets for textures only");
        }
        if !(0.0..=1e6).contains(&self.sampling)
            || (self.sampling > 0. && self.sampling < 1e-6)
            || !self.level.is_finite()
            || self.level.abs() > 1e4
            || !matches!(self.phase.as_str(), "" | "Positive" | "Negative")
            || ((self.level != 0. || !self.phase.is_empty()) && self.family != "tpms")
            || (!self.phase.is_empty() && (!self.blend.is_empty() || self.gradient != 0.))
        {
            return Err(
                "Check sampling and TPMS level. Single phases require zero gradient and no blend",
            );
        }
        if !matches!(self.grading.as_str(), "" | "Smooth" | "Quadratic")
            || !(0.0..=1e6).contains(&self.wire_width)
            || (self.family != "truss"
                && self.wire_width > 0.
                && (!matches!(self.family.as_str(), "network" | "weaven")
                    || self.section == "Round"
                    || self.wire_width < 0.0001
                    || self.family != "network"
                        && self.wire_width * (1. + self.gradient.max(0.) / 100.) >= self.pitch))
        {
            return Err(
                "Check grading and wire width. Use width for elliptical or rectangular sections only",
            );
        }
        if self.wall != 0.
            && (!matches!(self.family.as_str(), "network" | "weaven")
                || !self.wall.is_finite()
                || self.wall < 0.0001
                || 2. * self.wall
                    >= self.thickness * self.aspect().min(1.) * (1. + self.gradient.min(0.) / 100.))
        {
            return Err("Wire wall must be zero or less than half the smallest diameter");
        }
        if !(self.placement.is_empty()
            || (self.family == "texture" && self.placement == "Engrave")
            || (self.family == "weaven"
                && matches!(self.placement.as_str(), "Volume" | "Surface" | "Overlay")))
        {
            return Err("Choose Volume, Surface or Overlay for Weave");
        }
        if self.family == "weaven" && !self.blend.is_empty() {
            return Err("Weave cannot morph into a lattice");
        }
        if !(1..=8).contains(&self.plies)
            || !(0.0..=1e6).contains(&self.gap)
            || (self.family != "truss"
                && !matches!(self.section.as_str(), "Round" | "Ellipse" | "Rectangle"))
        {
            return Err("Choose a yarn section, 1 to 8 plies and a nonnegative stand-off");
        }
        if !self.heights.is_empty() && (self.family != "texture" || self.heights.len() != 4096) {
            return Err("A height tile requires 64 by 64 samples");
        }
        if self.pattern == "Beam graph" || self.blend == "Beam graph" {
            let graph = &self.design.cage;
            if graph.len() > 192
                || !graph.len().is_multiple_of(6)
                || graph.iter().any(|p| *p > 100)
                || graph
                    .as_chunks::<6>()
                    .0
                    .iter()
                    .any(|e| e.get(..3) == e.get(3..))
            {
                return Err("Use up to 32 nonzero beams with XYZ endpoints in 0 to 100 percent");
            }
        }
        if !(patterns(&self.family).contains(&self.pattern.as_str())
            || (self.family == "tpms" && self.pattern == LEGACY_C_I2_Y))
            || (!self.blend.is_empty()
                && (self.surface()
                    || self.blend != LEGACY_C_I2_Y
                        && !["tpms", "truss", "porous"]
                            .iter()
                            .any(|f| patterns(f).contains(&self.blend.as_str()))))
        {
            return Err("Unknown structure pattern or morph target");
        }
        if (!self.surface() && (self.axis == "Radial" || self.face.is_some()))
            || !((self.surface() && self.axis == "Auto")
                || matches!(
                    self.axis.as_str(),
                    "X" | "Y" | "Z" | "-X" | "-Y" | "-Z" | "Radial"
                ))
            || !(self.start >= 0.
                && self.start < self.end
                && self.end <= 100.
                && self.pitch >= 0.001
                && self.pitch <= 1e6
                && self.thickness >= 0.0001
                && self.skin >= 0.
                && self.skin <= 1e6
                && self.angle.is_finite()
                && (self.gradient.abs() <= 95.
                    || self.family == "network" && (0.0..=300.).contains(&self.gradient))
                && (self.family == "network"
                    || self.design.studio.density > 0.
                    || !self.phase.is_empty()
                    || self.thickness * (1. + self.gradient.max(0.) / 100.) < self.pitch))
        {
            return Err(
                "Check axis, 0–100% interval, gradient (±95%, up to +300% for Weave), pitch and thickness",
            );
        }
        Ok(())
    }
}

const MEMORY: &str =
    "Not enough available memory for this structure. Increase sampling spacing or split the body";

#[derive(Default)]
struct Mesh {
    streaming: bool,
    reuse: bool,
    saved: [usize; 2],
    vertices: Vec<Vec3>,
    faces: Vec<[u32; 3]>,
    edges: std::collections::HashMap<(usize, usize), u32>,
    /// Cells whose contours meet, by their lowest sample.
    crossed: Vec<usize>,
    budget: usize,
}

impl Mesh {
    fn commit(&mut self, disk: &mut dyn voxel::SurfaceStore) -> Result<(), &'static str> {
        let nv = self.saved[0]
            .checked_add(self.vertices.len())
            .ok_or(MEMORY)?;
        let nf = self.saved[1].checked_add(self.faces.len()).ok_or(MEMORY)?;
        if nv > i32::MAX as usize {
            return Err(MEMORY);
        }
        disk.append(&self.vertices, &self.faces)?;
        self.saved = [nv, nf];
        self.vertices.clear();
        self.faces.clear();
        Ok(())
    }
    // Allow for Vec growth and the downstream mesh body and connectivity pass.
    // One cube emits at most 12 triangles and 19 distinct tetrahedral edges.
    fn reserve_cell(&mut self) -> Result<(), &'static str> {
        let points = self.vertices.len().saturating_add(19);
        let faces = self.faces.len().saturating_add(12);
        if points > u32::MAX as usize
            || faces > u32::MAX as usize
            || points
                .saturating_mul(96)
                .saturating_add(faces.saturating_mul(96))
                > self.budget
        {
            return Err(MEMORY);
        }
        self.vertices.try_reserve(19).map_err(|_| MEMORY)?;
        self.faces.try_reserve(12).map_err(|_| MEMORY)?;
        self.edges.try_reserve(19).map_err(|_| MEMORY)
    }

    fn bytes(&self) -> usize {
        self.vertices
            .len()
            .saturating_add(self.faces.len())
            .saturating_mul(96)
            .saturating_add(if self.streaming {
                0
            } else {
                self.saved[0]
                    .saturating_mul(48)
                    .saturating_add(self.saved[1].saturating_mul(24))
            })
    }

    fn spill(&mut self, stream: &mut Option<Box<dyn layer_cache::Stream>>) {
        if self
            .vertices
            .len()
            .saturating_add(self.faces.len())
            .saturating_mul(96)
            < self.budget / 4
        {
            return;
        }
        if stream.is_none() {
            *stream = layer_cache::stream();
        }
        if let Some(file) = stream
            && file.append(&self.vertices, &self.faces)
        {
            self.saved[0] += self.vertices.len();
            self.saved[1] += self.faces.len();
            self.vertices = Vec::new();
            self.faces = Vec::new();
        }
    }

    fn finish(
        mut self,
        mut stream: Option<Box<dyn layer_cache::Stream>>,
    ) -> Result<Output, &'static str> {
        if self.saved != [0, 0] {
            let [nv, nf] = self.saved;
            self.vertices.try_reserve_exact(nv).map_err(|_| MEMORY)?;
            self.faces.try_reserve_exact(nf).map_err(|_| MEMORY)?;
            self.vertices.resize(self.vertices.len() + nv, Vec3::ZERO);
            self.faces.resize(self.faces.len() + nf, [0; 3]);
            self.vertices.rotate_right(nv);
            self.faces.rotate_right(nf);
            if !stream
                .as_mut()
                .is_some_and(|s| s.restore(&mut self.vertices[..nv], &mut self.faces[..nf]))
            {
                return Err("Could not restore temporary mesh layers");
            }
        }
        Ok((self.vertices, self.faces))
    }

    /// Add the next layer of cells. Its vertices on the edges of the plane below are already
    /// here. Only edges in the plane `top` up can be met by the layer after it.
    fn append(&mut self, part: Mesh, top: usize) -> Result<(), &'static str> {
        // Only the common plane can reuse IDs. Resolve it in the final
        // remap directly, without a second Option<(usize, usize)> per point.
        let mut ids = filled(part.vertices.len(), u32::MAX)?;
        for (edge, &local) in &part.edges {
            if let Some(&id) = self.edges.get(edge) {
                *ids.get_mut(local as usize).ok_or(MEMORY)? = id;
            }
        }
        self.edges.clear();
        self.vertices.try_reserve(ids.len()).map_err(|_| MEMORY)?;
        self.faces
            .try_reserve(part.faces.len())
            .map_err(|_| MEMORY)?;
        for (point, id) in part.vertices.into_iter().zip(&mut ids) {
            if *id != u32::MAX {
                continue;
            }
            *id = u32::try_from(
                self.saved[0]
                    .checked_add(self.vertices.len())
                    .ok_or(MEMORY)?,
            )
            .map_err(|_| MEMORY)?;
            self.vertices.push(point);
        }
        for (edge, local) in part.edges {
            if edge.0 >= top {
                self.edges.try_reserve(1).map_err(|_| MEMORY)?;
                self.edges
                    .insert(edge, *ids.get(local as usize).ok_or(MEMORY)?);
            }
        }
        self.crossed.extend(part.crossed);
        for face in part.faces {
            let [a, b, c] = face.map(|i| ids.get(i as usize).copied());
            self.faces
                .push([a.ok_or(MEMORY)?, b.ok_or(MEMORY)?, c.ok_or(MEMORY)?]);
        }
        if self.bytes() > self.budget {
            Err(MEMORY)
        } else {
            Ok(())
        }
    }
}

fn filled<T: Clone>(n: usize, value: T) -> Result<Vec<T>, &'static str> {
    let mut v = Vec::new();
    v.try_reserve_exact(n).map_err(|_| MEMORY)?;
    v.resize(n, value);
    Ok(v)
}

struct Grid {
    first: usize,
    full_z: usize,
    origin: Point,
    spacing: Point,
    step: f64,
    n: [usize; 3],
}
impl Grid {
    fn point(&self, i: usize) -> Point {
        let [nx, ny, _] = self.n;
        let ijk = [i % nx, (i / nx) % ny, i / (nx * ny) + self.first];
        combine(
            self.origin,
            combine(self.spacing, ijk, |h, i| h * i as f64),
            |x, d| x + d,
        )
    }
    fn scan(
        &self,
        axis: usize,
        ray: &mut impl FnMut(Point, Point) -> Option<Vec<(f64, Option<usize>)>>,
        values: &mut [f64],
        nearest: &mut [Option<usize>],
        direction: &mut [i8],
        shell_depths: &mut [Point],
    ) -> Result<(), &'static str> {
        let [nx, ny, _] = self.n;
        let [su, sv, sa] = projected([1, nx, nx * ny], axis);
        let [nu, nv, na] = projected(self.n, axis);
        let dir = match axis {
            0 => [1., 0., 0.],
            1 => [0., 1., 0.],
            _ => [0., 0., 1.],
        };
        // Every ray starts outside the original stock, even inside a slab.
        let [du, dv, da] = projected([0, 0, self.first], axis);
        let [gu, gv, _] = projected([nx, ny, self.full_z], axis);
        for i in 0..nu {
            if i + du == 0 || i + du + 1 == gu {
                continue;
            }
            for j in 0..nv {
                if j + dv == 0 || j + dv + 1 == gv {
                    continue;
                }
                let base = i * su + j * sv;
                let mut origin = self.point(base);
                if axis == 2 {
                    origin[2] = self.origin[2];
                }
                let mut hits = ray(origin, dir).ok_or("Source solid ray query failed")?;
                if !hits.iter().all(|(x, _)| x.is_finite() && *x >= 0.) {
                    return Err("Invalid solid crossing");
                }
                hits.sort_by(|a, b| a.0.total_cmp(&b.0));
                hits.dedup_by(|a, b| (a.0 - b.0).abs() < self.step * 1e-7);
                if hits.len() % 2 != 0 {
                    return Err("Ambiguous solid crossing at a tangent or open surface");
                }
                let mut cursor = 0;
                for k in 0..na {
                    let s = (k + da) as f64 * self.spacing.get(axis).ok_or("Invalid scan axis")?;
                    while hits.get(cursor).is_some_and(|h| h.0 < s) {
                        cursor += 1;
                    }
                    let left = cursor
                        .checked_sub(1)
                        .and_then(|m| hits.get(m))
                        .map_or(f64::INFINITY, |h| s - h.0);
                    let right = hits.get(cursor).map_or(f64::INFINITY, |h| h.0 - s);
                    let d = left.min(right);
                    if let Some(ds) = shell_depths.get_mut(base + k * sa) {
                        *ds.get_mut(axis).ok_or("Invalid scan axis")? = d;
                    }
                    if let Some(val) = values.get_mut(base + k * sa) {
                        if d < val.abs() {
                            let ix = base + k * sa;
                            let boundary = if left < right {
                                cursor.saturating_sub(1)
                            } else {
                                cursor
                            };
                            *nearest.get_mut(ix).ok_or("Missing face sample")? =
                                hits.get(boundary).and_then(|hit| hit.1);
                            *direction.get_mut(ix).ok_or("Missing direction sample")? =
                                (axis as i8 + 1) * if boundary % 2 == 0 { -1 } else { 1 };
                        }
                        if cursor % 2 == 1 {
                            *val = if val.is_sign_negative() {
                                -val.abs().min(d)
                            } else {
                                val.min(d)
                            }
                        } else {
                            *val = -val.abs().min(d);
                        }
                    }
                }
            }
        }
        Ok(())
    }
}

/// Sample exact solid crossings, then compose regions in timeline order. The source
/// never becomes a display triangulation, even when a second layer is added.
pub fn build(
    bounds: crate::Aabb3,
    layers: &[Layer],
    ray: impl FnMut(Point, Point) -> Option<Vec<(f64, Option<usize>)>>,
) -> Result<Output, &'static str> {
    build_with_memory(bounds, layers, None, ray)
}

/// Use a snapshot of available bytes. Unknown hosts (including wasm) get
/// a conservative working allowance. Resolution is independent of free RAM.
pub fn build_with_memory(
    bounds: crate::Aabb3,
    layers: &[Layer],
    available: Option<u64>,
    ray: impl FnMut(Point, Point) -> Option<Vec<(f64, Option<usize>)>>,
) -> Result<Output, &'static str> {
    let bytes = usize::try_from(available.unwrap_or(512 << 20)).unwrap_or(usize::MAX);
    if layers.is_empty() {
        return Err("Select a structure layer");
    }
    generate(bounds, layers, bytes / 2, ray, None, None)
}

fn generate(
    bounds: crate::Aabb3,
    layers: &[Layer],
    budget: usize,
    mut ray: impl FnMut(Point, Point) -> Option<Vec<(f64, Option<usize>)>>,
    mut volume: Option<&mut voxel::Builder<'_>>,
    mut disk: Option<&mut dyn voxel::SurfaceStore>,
) -> Result<Output, &'static str> {
    if layers.len() > 32 {
        return Err("Use 1–32 structure layers per body");
    }
    let a = bounds.min;
    let b = bounds.max;
    let low = [a.x, a.y, a.z];
    let high = [b.x, b.y, b.z];
    let span: Point = combine(high, low, |a, b| a - b);
    if !span.iter().all(|v| *v > 0. && v.is_finite()) {
        return Err("Structures need a closed solid");
    }
    let mut step = volume.as_ref().map_or(f64::INFINITY, |v| v.step);
    let mut pad: f64 = 0.;
    for l in layers {
        l.validate()?;
        if l.open_surface() {
            return Err("A zero surface is an open sheet. Use its surface output separately");
        }
        if let Some([n, _]) = l.design.studio.reference_pores {
            step = step.min(span.into_iter().fold(0., f64::max) / (2. * f64::from(n)));
        } else if l.family != "network" {
            step = step.min(
                l.design
                    .variation
                    .as_ref()
                    .map_or(l.pitch, |v| v.minimum_pitch(l.pitch))
                    / 12.,
            );
        }
        let narrow = l.thickness * l.aspect().min(1.) * (1. + l.gradient.min(0.) / 100.);
        if l.design.studio.density > 0. {
            step = step.min(l.pitch / 32.);
        } else if l.phase.is_empty() && l.design.studio.reference_pores.is_none() {
            step = step.min(narrow / 2.);
        }
        if l.sampling > 0. {
            step = step.min(l.sampling);
        }
        if l.wall > 0. {
            step = step.min(l.wall / 2.).min((narrow - 2. * l.wall) / 2.);
        }
        if l.skin > 0. {
            step = step.min(l.skin / 1.5);
        }
        if l.surface() {
            pad = pad.max(l.reach() + step);
        }
    }
    // Prefer five samples across the narrowest wire or sheet.
    let curved = volume.is_some()
        || layers
            .iter()
            .any(|l| matches!(l.family.as_str(), "tpms" | "weaven") || !l.blend.is_empty());
    if curved {
        let mut target = step;
        for l in layers {
            if !matches!(l.family.as_str(), "tpms" | "weaven" | "network") && l.blend.is_empty() {
                continue;
            }
            if l.family != "network" {
                target = target.min(
                    l.design
                        .variation
                        .as_ref()
                        .map_or(l.pitch, |v| v.minimum_pitch(l.pitch))
                        / 28.,
                );
            }
            if l.phase.is_empty() && l.design.studio.density == 0. {
                let narrow = l.thickness * l.aspect().min(1.) * (1. + l.gradient.min(0.) / 100.);
                target = target.min(narrow / 5.);
                if l.wall > 0. {
                    target = target.min(l.wall / 3.).min((narrow - 2. * l.wall) / 3.);
                }
            }
        }
        step = target;
    }
    // Refine small automatic voxel jobs without making a large build
    // arbitrarily expensive. Never coarsen an existing sampling request.
    if volume.as_ref().is_some_and(|v| !v.fixed) {
        let floor = span.into_iter().fold(0.0_f64, f64::max) / 160.;
        for l in layers {
            if l.design.studio.reference_pores.is_some()
                || l.design.studio.density > 0.
                || !l.design.studio.advanced.simple()
            {
                continue;
            }
            let samples = match l.family.as_str() {
                "network" | "weaven" => 8.,
                "truss" | "tpms" => 6.,
                "porous" | "texture" => 5.,
                _ => continue,
            };
            let width = l.thickness * l.aspect().min(1.) * (1. + l.gradient.min(0.) / 100.);
            step = step.min((width / samples).max(floor));
        }
    }
    if let Some(v) = volume.as_ref().filter(|v| v.fixed) {
        step = layers
            .iter()
            .filter(|l| l.sampling > 0.)
            .fold(v.step, |h, l| h.min(l.sampling));
        for layer in layers.iter().filter(|l| l.surface()) {
            pad = pad.max(layer.reach() + step);
        }
    }
    // Build the yarn index once, shared by slabs and contour refinement.
    let tiles: Vec<_> = layers
        .iter()
        .map(|l| {
            Ok([
                porosity::for_layer(l, span, low, volume.as_ref().and_then(|v| v.field))?,
                porosity::prepare(&l.blend),
            ])
        })
        .collect::<Result<_, &'static str>>()?;
    let mut networks = Vec::new();
    let mut budget = budget;
    for layer in layers {
        if layer.family == "network" {
            let stock = match volume.as_ref().and_then(|v| v.job) {
                Some(voxel::compute::Job::Grid(stock, None)) => Some(stock),
                _ => None,
            };
            let paths = network::Paths::build(layer, span, step, budget, stock)?;
            budget = budget.checked_sub(paths.bytes()).ok_or(MEMORY)?;
            pad = pad.max(paths.margin(span) + step);
            networks.push(Some(paths));
        } else {
            networks.push(None);
        }
    }
    // Sample immediately inside both bounding planes. A small inward
    // offset avoids grazing CAD ray queries and keeps the final contour
    // ring close to a planar cut instead of rounding it by a full cell.
    // Distinct insets keep periodic wire contacts off the centre
    // sample, where zero has no unique material side.
    let inset = 0.015;
    let upper_inset = 0.027;
    let intervals = span.map(|d| (d / step).ceil().max(1.));
    let spacing = if curved && pad == 0. {
        combine(span, intervals, |d, m| d / (m + inset + upper_inset))
    } else {
        [step; 3]
    };
    let reference_grid = match (layers, networks.as_slice()) {
        ([l], [Some(paths)])
            if volume.is_some()
                && l.face.is_none()
                && l.design.pitch_lift.is_some()
                && l.design.operation.is_empty() =>
        {
            Some((
                paths.reference_margin(l, step, pad + step),
                l.thickness * l.aspect().min(1.) * 0.00025,
            ))
        }
        _ => None,
    };
    let margin = if let Some((m, _)) = reference_grid {
        m
    } else if curved && pad == 0. {
        spacing.map(|h| h * (1. - inset))
    } else {
        [pad + step * 1.273; 3]
    };
    let n = if curved && pad == 0. {
        intervals.map(|m| (m + 3.) as usize)
    } else {
        combine(span, margin, |d, m| ((d + 2. * m) / step).ceil() + 1.).map(|n| n as usize)
    };
    let [nx, ny, full_z] = n;
    if n.iter().any(|&d| d < 3) {
        return Err(MEMORY);
    }
    let plane = nx.checked_mul(ny).ok_or(MEMORY)?;
    let total = plane.checked_mul(full_z).ok_or(MEMORY)?;
    // Bound hostile requests even for empty fields. Slabs share one plane.
    // Two active slices of edge IDs (up to 12 edges per XY site including
    // diagonals and hash-table growth), plus 64 bytes per sampled node.
    // Overlapping strands can have separate contour loops on the same face.
    // Stored fields saturate at one cell. Recover the distance to the
    // zero crossing so deeper cuts and raised tiles follow every side.
    let texture_stock = match volume.as_ref().and_then(|v| v.job) {
        Some(voxel::compute::Job::Grid(stock, None))
            if layers.iter().any(|l| l.surface() && l.axis == "Auto") =>
        {
            Some(stock)
        }
        _ => None,
    };
    // A regional weave can meet an existing relief or sheet in one cell.
    // Use a common face diagonal on both sides of these layer boundaries.
    // A single continuous yarn field can use Marching Cubes with the
    // shared-face saddle decision in isoline. Keep regional cuts conforming.
    let yarn =
        matches!(layers, [l] if l.family == "network" && l.face.is_none()) && volume.is_some();
    let tetrahedral = (!yarn && networks.iter().any(Option::is_some))
        || layers.iter().any(|l| l.design.studio.reference_pores.is_some() || l.design.studio.density > 0. || !l.design.studio.advanced.simple())
        || texture_stock.is_some()
        // Weighted cell walls can cross the same cube face more than once.
        || (volume.is_some() && layers.iter().any(|l| l.pattern == "Advanced Voronoi"))
        || (layers.len() > 1 && layers.iter().any(|l| l.family == "weaven"));
    let cache = plane
        .checked_mul(if curved && !tetrahedral { 640 } else { 1280 })
        .ok_or(MEMORY)?;
    let row_bytes = plane.checked_mul(64).ok_or(MEMORY)?;
    if total > budget || cache > budget / 2 {
        return Err(MEMORY);
    }
    // Keep most memory for the accumulating output. Use at least two
    // planes when they fit, even on a wide, shallow model.
    let planes = ((budget - cache) / 128 / row_bytes).max(2).min(full_z);
    if planes < 2 {
        return Err(MEMORY);
    }
    // Non-projected CPU fields need two scalar arrays and at most two
    // shared edge roots per sample. Under pressure trade the unused face
    // scratch for parallel layers, keeping the same total reservation.
    #[cfg(not(target_arch = "wasm32"))]
    let (planes, row_bytes) = if planes <= rayon::current_num_threads()
        && volume.as_ref().is_some_and(|v| v.field.is_some())
        && texture_stock.is_none()
        && !voxel::compute::available()
        && !layers
            .iter()
            .any(|l| l.surface() || l.placement == "Surface")
    {
        ((planes * 2).min(full_z), row_bytes / 2)
    } else {
        (planes, row_bytes)
    };
    let planes = if disk.is_some() {
        planes.min(5)
    } else {
        planes
    };
    let mut remaining = budget - cache - planes * row_bytes;
    let mut packed_budget = None;
    if let Some(v) = volume.as_mut() {
        let bytes = total.checked_mul(4).ok_or(MEMORY)?;
        if bytes > remaining / 2 {
            if layers.iter().any(|l| l.design.studio.advanced.volume) {
                return Err(MEMORY);
            }
            remaining /= 2;
            packed_budget = Some(remaining);
        } else {
            remaining -= bytes;
            v.grid.data = filled(total, 0.)?.into();
        }
        for paths in networks.iter().flatten() {
            paths.expand(&mut v.grid.bounds, low);
        }
        v.grid.origin = combine(low, margin, |x, m| x - m);
        v.grid.spacing = spacing;
        v.grid.n = n;
    }
    let surfaces = layers
        .iter()
        .map(|l| advanced::Surface::build(l, span, &mut remaining))
        .collect::<Result<Vec<_>, _>>()?;
    let calibration = layers
        .iter()
        .map(|l| {
            if l.design.studio.density == 0. {
                return Ok(None);
            }
            let v = volume
                .as_ref()
                .ok_or("Relative density requires Voxel/Grid stock")?;
            let field = v.field.ok_or("Relative density requires a volume field")?;
            let grid = Grid {
                first: 0,
                full_z,
                origin: v.grid.origin,
                spacing,
                step,
                n,
            };
            density::calibrate(l, &grid, low, span, field, total, remaining).map(Some)
        })
        .collect::<Result<Vec<_>, _>>()?;
    let mut mesh = Mesh {
        streaming: disk.is_some(),
        reuse: disk.is_none() && !layers.is_empty() && layer_cache::repeated(n),
        budget: remaining,
        ..Mesh::default()
    };
    let match_volume = layers.iter().any(|l| l.design.studio.advanced.volume);
    if match_volume
        && !matches!(layers,[l] if l.design.studio.density_end==0. && l.design.studio.advanced.regions.is_empty() && l.design.studio.advanced.ramps.is_empty() && l.skin==0. && l.start==0. && l.end==100.)
    {
        return Err("Volume match needs one uniform full-length material layer without skin");
    }
    let mut stream = None;
    let mut retry_linear = false;
    let mut pins = isoline::Pins::new();
    let mut selected = vec![false; layers.len()];
    for first in (0..full_z - 1).step_by(planes - 1) {
        let depth = planes.min(full_z - first);
        stop::point()?;
        let n = [nx, ny, depth];
        let count = plane * depth;
        let grid = Grid {
            first,
            full_z,
            origin: combine(low, margin, |x, m| x - m),
            spacing,
            step,
            n,
        };
        let mut distances = filled(count, f64::INFINITY)?;
        // Analytic interior layers have neither a picked face nor a projection.
        // Their consumers already read absent entries as None and zero.
        let scan = texture_stock.is_some() || volume.as_ref().and_then(|v| v.field).is_none();
        let needs_projection = layers
            .iter()
            .any(|l| l.surface() || l.placement == "Surface");
        let mut nearest = filled(
            if scan || (needs_projection && layers.iter().any(|l| l.face.is_some())) {
                count
            } else {
                0
            },
            None,
        )?;
        let mut direction = filled(if scan || needs_projection { count } else { 0 }, 0)?;
        let mut shell_depths = if layers.iter().any(|l| l.placement == "Surface") {
            filled(count, [f64::INFINITY; 3])?
        } else {
            Vec::new()
        };
        if let Some(stock) = texture_stock {
            for axis in 0..3 {
                grid.scan(
                    axis,
                    &mut |origin, _| stock.texture_crossings(origin, axis),
                    &mut distances,
                    &mut nearest,
                    &mut direction,
                    &mut shell_depths,
                )?;
            }
        } else if let Some(field) = volume.as_ref().and_then(|v| v.field) {
            if volume
                .as_ref()
                .and_then(|v| v.job)
                .is_some_and(|job| job.run(&grid, field, &mut distances))
            {
                // Device readback completed, including CPU sign checks.
            } else if volume.as_ref().is_some_and(|v| v.unit_lipschitz) {
                voxel::octants(field, &grid, &mut distances, [0; 3], n)?;
            } else {
                voxel::sample(field, &grid, &mut distances);
            }
            if layers
                .iter()
                .any(|l| l.surface() || l.placement == "Surface")
            {
                let picked_stock = match volume.as_ref().and_then(|v| v.job) {
                    Some(voxel::compute::Job::Grid(stock, None))
                        if layers.iter().any(|l| l.face.is_some()) =>
                    {
                        Some(stock)
                    }
                    _ => None,
                };
                for (i, dir) in direction.iter_mut().enumerate() {
                    let p = grid.point(i);
                    let mut best = -1.;
                    for axis in 0..3 {
                        let mut q = p;
                        let h = spacing.get(axis).copied().ok_or(MEMORY)?;
                        *q.get_mut(axis).ok_or(MEMORY)? += h;
                        let plus = field(q);
                        *q.get_mut(axis).ok_or(MEMORY)? -= 2. * h;
                        let delta = plus - field(q);
                        if delta.abs() > best {
                            best = delta.abs();
                            *dir = (axis as i8 + 1) * if delta > 0. { -1 } else { 1 };
                        }
                    }
                    if let Some(stock) = picked_stock {
                        *nearest.get_mut(i).ok_or(MEMORY)? = stock.surface_id(p, *dir);
                    }
                    if let Some(depth) = shell_depths.get_mut(i) {
                        *depth
                            .get_mut(dir.unsigned_abs() as usize - 1)
                            .ok_or(MEMORY)? = distances.get(i).copied().ok_or(MEMORY)?.abs();
                    }
                }
            }
        } else {
            grid.scan(
                2,
                &mut ray,
                &mut distances,
                &mut nearest,
                &mut direction,
                &mut shell_depths,
            )?;
            if volume.is_some()
                || layers.iter().any(|l| {
                    l.skin > 0. || l.surface() || l.family == "weaven" || l.family == "tpms"
                })
            {
                grid.scan(
                    0,
                    &mut ray,
                    &mut distances,
                    &mut nearest,
                    &mut direction,
                    &mut shell_depths,
                )?;
                grid.scan(
                    1,
                    &mut ray,
                    &mut distances,
                    &mut nearest,
                    &mut direction,
                    &mut shell_depths,
                )?;
            }
        }
        // Cache the orientation and evaluate the same field at grid nodes and
        // fractional edge locations. Only the CAD probe data is interpolated.
        let fields: Vec<_> = layers
            .iter()
            .zip(&networks)
            .zip(&tiles)
            .zip(&calibration)
            .zip(&surfaces)
            .map(|((((l, paths), tile), threshold), surface)| {
                let axis = match l.axis.as_str() {
                    "X" | "-X" => 0,
                    "Y" | "-Y" => 1,
                    _ => 2,
                };
                let [su, sv, sa] = projected(span, axis);
                let engrave = l.placement == "Engrave";
                let inside = if engrave { l.reach() + step } else { step };
                let (sn, cs) = crate::det::sin_cos(
                    l.angle + if l.pattern == "Braided" { TAU / 8. } else { 0. },
                );
                move |q: Point,
                      depth: f64,
                      face_id: Option<usize>,
                      dir: i8,
                      depths: Point,
                      previous: f64|
                      -> Option<f64> {
                    if let Some([sigma, level]) = l.design.studio.advanced.radial {
                        let [u, v, h] = projected(q, axis);
                        let p = [u * cs - v * sn, u * sn + v * cs, h].map(|v| v * TAU / l.pitch);
                        let value = midsurface::radial(p, sigma) - level;
                        let core = match l.phase.as_str() {
                            "Positive" => value,
                            "Negative" => -value,
                            _ => l.thickness * 0.5 - value.abs(),
                        };
                        return Some(l.design.compose(previous, depth.min(core)));
                    }
                    if let Some(surface) = surface {
                        return Some(l.design.compose(
                            previous,
                            depth.min(l.thickness * 0.5 - surface.distance(q)),
                        ));
                    }
                    if let Some(cal) = threshold {
                        if depth < 0. {
                            return None;
                        }
                        let core = cal.material(l, q, span, depth)?;
                        return Some(l.design.compose(previous, core));
                    }
                    if let Some(paths) = paths {
                        return Some(l.design.compose(previous, paths.sample(q, l, step)));
                    }
                    if !depth.is_finite() || depth < -pad - step || (l.surface() && depth > inside)
                    {
                        return None;
                    }
                    let [qu, qv, qa] = projected(q, axis);
                    let sign = if l.axis.starts_with('-') { -1. } else { 1. };
                    let (a, b, f) = if l.surface() {
                        if let Some(face) = l.face {
                            if face_id != Some(face) {
                                return None;
                            }
                        } else if l.axis == "Radial" {
                            if dir.abs() == 3 {
                                return None;
                            }
                        } else if l.axis != "Auto" && dir != (axis as i8 + 1) * sign as i8 {
                            return None;
                        }
                        let (a, b, f) = if l.axis == "Auto" {
                            // Project onto the local tangent coordinate plane on both
                            // sides of each axis, including vertical picked faces.
                            let normal = usize::from(dir.unsigned_abs()).checked_sub(1)?;
                            let [u, v, _] = projected(q, normal);
                            let [width, height, _] = projected(span, normal);
                            if !(0. ..=width).contains(&u) || !(0. ..=height).contains(&v) {
                                return None;
                            }
                            (u, v, u / width)
                        } else if l.axis == "Radial" {
                            let x = q[0] - span[0] * 0.5;
                            let y = q[1] - span[1] * 0.5;
                            if radial(x, y) < step || q[2] < 0. || q[2] > span[2] {
                                return None;
                            }
                            // Close the angular seam on a full repeat of the interlace.
                            let repeat = match l.pattern.as_str() {
                                "Twill" | "Basket" => 4.,
                                "Satin" => 5.,
                                "Plain" | "3D" => 2.,
                                _ => 1.,
                            };
                            let turns =
                                (TAU * span[0] * 0.5 / (l.pitch * repeat)).round().max(1.) * repeat;
                            (
                                crate::det::atan2(y, x) * turns * l.pitch / TAU,
                                q[2],
                                q[2] / span[2],
                            )
                        } else {
                            if qu < 0. || qu > su || qv < 0. || qv > sv {
                                return None;
                            }
                            (qu, qv, qu / su)
                        };
                        (a, b, f)
                    } else {
                        (qu, qv, if sign > 0. { qa / sa } else { 1. - qa / sa })
                    };
                    let t = (f * 100. - l.start) / (l.end - l.start);
                    if !(0.0..=1.0).contains(&t) {
                        return None;
                    }

                    let x = (a * cs - b * sn - l.offset_u) / l.pitch;
                    let y = (a * sn + b * cs - l.offset_v) / l.pitch;
                    let z = qa / l.pitch;
                    let thick = l.thickness * (1. + l.grade(t) * l.gradient / 100.);
                    let relief_height = if engrave { -thick } else { thick };
                    let r = 0.5 * thick / l.pitch;
                    let wire = |u, v, h| {
                        let aspect = l.aspect();
                        let sweep = implicit::Sweep::at(&l.pattern, u, v, h, r);
                        let outer = (r - sweep.distance(&l.section, aspect)) * l.pitch;
                        if l.wall > 0. {
                            // The bore follows the same centreline. Reduce both semi-axes
                            // independently so the specified wall holds on both axes.
                            let w = l.wall / l.pitch;
                            let inner_aspect = (r * aspect - w) / (r - w);
                            let inner =
                                (r - w - sweep.distance(&l.section, inner_aspect)) * l.pitch;
                            outer.min(-inner)
                        } else {
                            outer
                        }
                    };
                    let d = match l.family.as_str() {
                        "texture" => {
                            let normal = if l.axis == "Auto" {
                                usize::from(dir.unsigned_abs()).checked_sub(1)?
                            } else {
                                axis
                            };
                            let [width, height, _] = projected(span, normal);
                            let uv = if l.axis == "Radial" {
                                let turn =
                                    crate::det::atan2(q[1] - span[1] * 0.5, q[0] - span[0] * 0.5)
                                        / TAU;
                                [turn.rem_euclid(1.), q[2] / span[2]]
                            } else {
                                [a / width, b / height]
                            };
                            depth
                                + l.design
                                    .studio
                                    .texture(l, q, span, uv, [x, y], relief_height)
                        }
                        "weaven" if !l.surface() => {
                            // The two yarn centres alternate at half and one and a half
                            // diameters. Repeat through the stock, or stop at the last
                            // inward ply. Keep the period fixed even for graded yarns.
                            let shell = l.placement == "Surface";
                            let period = 2. * l.thickness + if shell { 0. } else { l.gap };
                            let center = if l.pattern == "Helical" { 0.5 } else { 1. };
                            let yarn = |x, y, along: f64| {
                                let mut ply = ((along - center * l.thickness) / period).round();
                                if shell {
                                    ply = ply.clamp(0., f64::from(l.plies) - 1.);
                                }
                                let h = (along - ply * period - 0.5 * l.thickness) / l.pitch;
                                wire(x, y, h)
                            };
                            if shell {
                                // Intersect each inward ply with the stock, then unite adjacent
                                // projections at edges instead of cutting a yarn at the bisector.
                                let reach = 2. * f64::from(l.plies) * l.thickness;
                                let mut best = f64::NEG_INFINITY;
                                for (normal, dist) in depths.iter().enumerate() {
                                    let along = dist - l.gap;
                                    if along > reach + step {
                                        continue;
                                    }
                                    let [u, v, _] = projected(q, normal);
                                    let d = yarn(
                                        (u * cs - v * sn) / l.pitch,
                                        (u * sn + v * cs) / l.pitch,
                                        along,
                                    );
                                    best = best.max(d.min(reach - along));
                                }
                                best.min(depth - l.gap)
                            } else {
                                let along = if sign > 0. { qa } else { sa - qa };
                                let d = yarn(x, y, along);
                                depth.min(if l.skin > 0. {
                                    d.max(l.skin - depth)
                                } else {
                                    d
                                })
                            }
                        }
                        "weaven" => {
                            let mut best = f64::NEG_INFINITY;
                            for ply in 0..l.plies {
                                let h = (-depth - l.gap - 2. * f64::from(ply) * thick) / l.pitch;
                                best = best.max(wire(x, y, h));
                            }
                            best
                        }
                        _ => {
                            if let Some(v) = l.design.variation.as_ref() {
                                l.material(
                                    v.phases([x, y, z], l.pitch, [su, sv, sa]),
                                    v.fraction([qu, qv, qa], [su, sv, sa], t),
                                    depth,
                                    tile,
                                    [su, sv, sa],
                                )
                            } else {
                                l.material([x, y, z], t, depth, tile, [su, sv, sa])
                            }
                        }
                    };
                    Some(if engrave {
                        previous.min(d)
                    } else if l.surface() {
                        previous.max(d.min(l.reach() + depth).min(step - depth))
                    } else if depth >= 0. {
                        l.design.compose(previous, d)
                    } else {
                        previous
                    })
                }
            })
            .collect();
        let mut values = filled(count, 0.)?;
        let shell = |i| shell_depths.get(i).copied().unwrap_or([f64::INFINITY; 3]);
        let accelerated = volume.is_some()
            && layers.len() == 1
            && layers.first().is_some_and(|l| {
                l.design.operation.is_empty()
                    && l.design.variation.is_none()
                    && l.design.studio.field.is_none()
                    && l.design.studio.advanced.simple()
                    && (l.family != "truss" || l.wire_width == 0.)
                    && if let Some(Some(paths)) = networks.first() {
                        l.design.studio.ends.is_none()
                            && network::compute::sample(paths, l, &grid, low, &mut values)
                    } else {
                        voxel::compute::sheet(
                            l,
                            &grid,
                            low,
                            span,
                            tiles.first().and_then(|t| t.first()?.as_ref()),
                            calibration
                                .first()
                                .and_then(Option::as_ref)
                                .map(|c| c.limits),
                            &mut values,
                        )
                    }
            });
        if !accelerated {
            values.copy_from_slice(&distances);
        }
        for (field, active) in fields.iter().zip(&mut selected) {
            let visit = |i: usize, value: &mut f64| -> bool {
                let depth = distances.get(i).copied().unwrap_or(f64::INFINITY);
                let mut hit = false;
                let active = &mut hit;
                let q = combine(grid.point(i), low, |a, b| a - b);
                if accelerated {
                    let core = *value;
                    *value = depth;
                    if networks.first().is_some_and(Option::is_some)
                        && core.is_finite()
                        && core.abs() > step * 0.005
                    {
                        *value = core;
                        return true;
                    }
                    if depth >= 0.
                        && (0. ..=span[2]).contains(&q[2])
                        && core.is_finite()
                        && core.abs() > step * 0.005
                    {
                        *value = core.min(depth);
                        return true;
                    }
                }
                if let Some(d) = field(
                    q,
                    depth,
                    nearest.get(i).copied().flatten(),
                    direction.get(i).copied().unwrap_or(0),
                    shell(i),
                    *value,
                ) {
                    *active = true;
                    *value = d;
                }
                hit
            };
            #[cfg(not(target_arch = "wasm32"))]
            let hit = {
                use rayon::prelude::*;
                values
                    .par_iter_mut()
                    .with_min_len(4096)
                    .enumerate()
                    .map(|(i, value)| visit(i, value))
                    .reduce(|| false, |a, b| a | b)
            };
            #[cfg(target_arch = "wasm32")]
            let hit = values
                .iter_mut()
                .enumerate()
                .fold(false, |hit, (i, value)| visit(i, value) | hit);
            *active |= hit;
            stop::point()?;
        }
        // The reference field excludes |normalized squared radius - 1| < .001.
        // Our signed field scales this quantity by half the smaller radius.
        let zero_band = reference_grid.map_or(step * 1e-6, |(_, band)| band.min(step));
        for (i, value) in values.iter_mut().enumerate() {
            let [nx, ny, _] = n;
            let edge = |k: usize, m: usize| k == 0 || k + 1 == m;
            if edge(i % nx, nx) || edge((i / nx) % ny, ny) || edge(first + i / (nx * ny), full_z) {
                *value = -step;
            }
            *value = value.max(-step).min(step);
            if value.abs() < zero_band {
                *value = -zero_band;
            }
        }
        if let (Some(limit), Some(v)) = (packed_budget, volume.as_mut()) {
            let committed = if first + depth == full_z {
                count
            } else {
                count - plane
            };
            v.grid.data.append_packed(
                values.get(..committed).ok_or(MEMORY)?,
                step as f32,
                limit,
            )?;
        } else if let Some(v) = volume.as_mut() {
            let slice = v
                .grid
                .data
                .get_mut(first * plane..first * plane + count)
                .ok_or(MEMORY)?;
            for (out, &value) in slice.iter_mut().zip(&values) {
                *out = value as f32;
            }
        }
        if match_volume || retry_linear || volume.as_ref().is_some_and(|v| v.stock_only) {
            continue;
        }
        // Refine crossings on the analytic field. Interpolate the CAD clipping
        // distance separately so the sheet cannot move a cut past the stock.
        let refine = |i: usize, j: usize, linear: f64| {
            let linear = if volume.is_some() {
                linear.clamp(0.001, 0.999)
            } else {
                linear
            };
            // Both sides of a yarn junction must use the same sampled union.
            if yarn {
                return linear;
            }
            let (Some(&di), Some(&dj)) = (distances.get(i), distances.get(j)) else {
                return linear;
            };
            if layers.is_empty() || !curved || !di.is_finite() || !dj.is_finite() {
                return linear;
            }
            let a = grid.point(i);
            let b = grid.point(j);
            let field = |s: f64| {
                let q = combine(combine(a, b, |x, y| x + s * (y - x)), low, |x, y| x - y);
                let depth = di + s * (dj - di);
                let k = if s < 0.5 { i } else { j };
                let face = nearest.get(k).copied().flatten();
                let dir = direction.get(k).copied().unwrap_or(0);
                let depths = combine(shell(i), shell(j), |x, y| {
                    if x.is_finite() && y.is_finite() {
                        x + s * (y - x)
                    } else if s < 0.5 {
                        x
                    } else {
                        y
                    }
                });
                fields
                    .iter()
                    .fold(depth, |v, f| f(q, depth, face, dir, depths, v).unwrap_or(v))
            };
            let (mut left, mut right) = (0., 1.);
            let sample = |t| field(t).max(-step).min(step);
            let (mut lo, mut hi) = (sample(left), sample(right));
            if (lo > 0.) != values.get(i).is_some_and(|v| *v > 0.)
                || (hi > 0.) != values.get(j).is_some_and(|v| *v > 0.)
            {
                return linear;
            }
            let mut best = linear;
            let mut error = f64::INFINITY;
            let mut last_left = None;
            for iteration in 0..24 {
                let t = if iteration >= 6 {
                    (left + right) * 0.5
                } else {
                    left + (right - left) * lo / (lo - hi)
                };
                let d = sample(t);
                if d.abs() < error {
                    best = t;
                    error = d.abs();
                }
                if error < step * 1e-6 {
                    break;
                }
                // Illinois regula falsi limits stagnation near a small gradient.
                let replace_left = (d > 0.) == (lo > 0.);
                if replace_left {
                    left = t;
                    lo = d;
                    if last_left == Some(true) {
                        hi *= 0.5;
                    }
                } else {
                    right = t;
                    hi = d;
                    if last_left == Some(false) {
                        lo *= 0.5;
                    }
                }
                last_left = Some(replace_left);
            }
            if error > step * 1e-4 {
                best = (left + right) * 0.5;
            }
            // Keep near-coincident intersections distinct on incident grid
            // edges. Bound the perturbation to one thousandth of a cell.
            best.clamp(0.001, 0.999)
        };
        if tetrahedral {
            // Face changes can switch the tile projection inside one cell.
            // Interpolate the retained scalar linearly within each tetrahedron.
            // Independent nonlinear edge roots can invert thin tetrahedral cuts.
            contour(&grid, &values, |_, _, t| t.clamp(0.001, 0.999), &mut mesh)?;
        } else if curved {
            match isoline::extract(
                &grid,
                &values,
                refine,
                &mut pins,
                &mut mesh,
                reference_grid.is_some(),
            ) {
                Err(isoline::INTERSECTION)
                    if yarn
                        || (volume.is_some()
                            && layers.iter().all(|l| {
                                matches!(l.family.as_str(), "tpms" | "truss" | "porous" | "weaven")
                            })) =>
                {
                    // A refined saddle can invert a thin cut. Restart the entire
                    // contour on the retained field so neighbouring slabs share
                    // exactly one interpolation and face diagonal.
                    if let Some(out) = disk.as_deref_mut() {
                        out.reset()?;
                    }
                    mesh = Mesh {
                        streaming: disk.is_some(),
                        budget: remaining,
                        ..Mesh::default()
                    };
                    stream = None;
                    retry_linear = true;
                }
                result => result?,
            }
        } else {
            contour(&grid, &values, refine, &mut mesh)?;
        }
        if let Some(out) = disk.as_deref_mut() {
            if !retry_linear {
                mesh.commit(out)?;
            }
        } else {
            #[cfg(not(target_arch = "wasm32"))]
            if first + depth < full_z && rayon::current_num_threads() > 1 {
                mesh.spill(&mut stream);
            }
        }
    }
    if retry_linear && let Some(v) = volume.as_ref() {
        let grid = Grid {
            first: 0,
            full_z,
            origin: v.grid.origin,
            spacing,
            step,
            n,
        };
        if packed_budget.is_some() || disk.is_some() {
            let mut pair = filled(plane * 2, 0f32)?;
            for first in 0..full_z - 1 {
                for (i, x) in pair.iter_mut().enumerate() {
                    *x = v.grid.data.value(first * plane + i).ok_or(MEMORY)?;
                }
                let local = Grid {
                    first,
                    n: [nx, ny, 2],
                    ..grid
                };
                contour(&local, &pair, |_, _, t| t.clamp(0.001, 0.999), &mut mesh)?;
                if let Some(out) = disk.as_deref_mut() {
                    mesh.commit(out)?;
                } else {
                    #[cfg(not(target_arch = "wasm32"))]
                    if rayon::current_num_threads() > 1 {
                        mesh.spill(&mut stream);
                    }
                }
            }
        } else {
            contour(
                &grid,
                &v.grid.data,
                |_, _, t| t.clamp(0.001, 0.999),
                &mut mesh,
            )?;
        }
    }
    if match_volume && let [l] = layers {
        let v = volume.as_mut().ok_or("Volume match requires a grid")?;
        let grid = Grid {
            first: 0,
            full_z,
            origin: v.grid.origin,
            spacing,
            step,
            n,
        };
        let stock = v.field.ok_or("Volume match needs a stock field")?;
        let bytes = total.checked_mul(16).ok_or(MEMORY)?;
        mesh.budget = remaining.checked_sub(bytes).ok_or(MEMORY)?;
        let values = balance::solve(&grid, &mut v.grid.data, stock, l.design.studio.density)?;
        contour(&grid, &values, |_, _, t| t.clamp(0.001, 0.999), &mut mesh)?;
    }
    if selected.contains(&false) {
        return Err(
            "No samples on the selected region. Check the projection or decrease the pitch",
        );
    }
    if let Some(v) = volume.as_ref().filter(|v| v.stock_only)
        && (0..v.grid.data.len()).any(|i| v.grid.data.value(i).is_some_and(|s| s > 0.))
    {
        return Ok((Vec::new(), Vec::new()));
    }
    if mesh.faces.is_empty() && mesh.saved[1] == 0 {
        return Err("Structure contains no material");
    }
    if disk.is_some() {
        return Ok((Vec::new(), Vec::new()));
    }
    mesh.finish(stream)
}

/// Contour the cell layers of a slab independently and join them in order. A layer meets the
/// one below in the edges of their common plane, so numbering each layer's new vertices after
/// those of the layers under it gives the mesh of a single pass, whatever the thread count.
fn by_layer(
    grid: &Grid,
    mesh: &mut Mesh,
    range: std::ops::Range<usize>,
    contour: impl Fn(usize, &mut Mesh) -> Result<(), &'static str> + Sync,
) -> Result<(), &'static str> {
    let [nx, ny, _] = grid.n;
    let plane = nx.checked_mul(ny).ok_or(MEMORY)?;
    let layers = range.end;
    #[cfg(not(target_arch = "wasm32"))]
    let threads = rayon::current_num_threads() * 2;
    #[cfg(target_arch = "wasm32")]
    let threads = 1;
    if threads <= 2 && !mesh.streaming {
        // One pass needs no join, on the web or on a single core.
        for k in range {
            stop::point()?;
            // No lower slice can be referenced again.
            mesh.edges
                .retain(|&(i, _), _| i >= (grid.first + k) * plane);
            contour(k, mesh)?;
        }
        return Ok(());
    }
    let mut from = range.start;
    while from < layers {
        stop::point()?;
        let left = mesh.budget.saturating_sub(mesh.bytes());
        // Each layer in flight holds its own edge table.
        // Disk slabs retire all joined triangles before the next slab.
        // Divide their remaining allocation between at most four workers.
        let batch = if mesh.streaming {
            (left / plane.saturating_mul(512).max(1)).clamp(1, threads.min(4))
        } else {
            (left / 4 / plane.saturating_mul(1280).max(1)).clamp(1, threads)
        };
        let to = layers.min(from + batch);
        let allowance = if mesh.streaming {
            left / (to - from)
        } else {
            left
        };
        let part = |k: usize| {
            let mut part = Mesh {
                reuse: mesh.reuse,
                budget: allowance,
                ..Mesh::default()
            };
            contour(k, &mut part).map(|()| part)
        };
        #[cfg(not(target_arch = "wasm32"))]
        let parts: Vec<_> = {
            use rayon::prelude::*;
            (from..to).into_par_iter().map(part).collect()
        };
        #[cfg(target_arch = "wasm32")]
        let parts: Vec<_> = (from..to).map(part).collect();
        for (k, part) in (from..to).zip(parts) {
            mesh.append(part?, (grid.first + k + 1) * plane)?;
        }
        from = to;
    }
    Ok(())
}

// Six tetrahedra share the same body diagonal in every cell. Neighbours
// share both their face diagonal and interpolated edge vertices.
fn contour<T: Copy + Into<f64> + Sync>(
    grid: &Grid,
    values: &[T],
    refine: impl Fn(usize, usize, f64) -> f64 + Sync,
    mesh: &mut Mesh,
) -> Result<(), &'static str> {
    by_layer(grid, mesh, 0..grid.n[2].saturating_sub(1), |k, part| {
        layer_cache::layer(grid, k, values, part, 1, &refine, |out, edge| {
            contour_layer(grid, values, edge, k, out)
        })
    })
}

fn contour_layer<T: Copy + Into<f64>>(
    grid: &Grid,
    values: &[T],
    refine: &(impl Fn(usize, usize, f64) -> f64 + ?Sized),
    k: usize,
    mesh: &mut Mesh,
) -> Result<(), &'static str> {
    let [nx, ny, _] = grid.n;
    let offset = grid.first * nx * ny;
    let sample = |i: usize| values.get(i).copied().map_or(-grid.step, Into::into);
    let z = nx * ny;
    for j in 0..ny - 1 {
        for i in 0..nx - 1 {
            let root = k * z + j * nx + i;
            let top = root + z + nx + 1;
            if [1, nx, z, nx + 1, z + 1, z + nx, z + nx + 1]
                .iter()
                .all(|s| (sample(root + *s) > 0.) == (sample(root) > 0.))
            {
                continue;
            }
            mesh.reserve_cell()?;
            let Mesh {
                vertices,
                faces,
                edges,
                ..
            } = mesh;
            let mut crossing = |i: usize, j: usize| {
                *edges
                    .entry((offset + i.min(j), offset + i.max(j)))
                    .or_insert_with(|| {
                        let a = grid.point(i);
                        let b = grid.point(j);
                        let t = refine(i, j, sample(i) / (sample(i) - sample(j)));
                        let p: Point = combine(a, b, |x, y| x + (y - x) * t);
                        let id = vertices.len() as u32;
                        vertices.push(Vec3::new(p[0], p[1], p[2]));
                        id
                    })
            };
            for (a, b) in [(1, nx), (nx, z), (z, 1), (nx, 1), (z, nx), (1, z)] {
                let mut ids = [root, root + a, root + a + b, top];
                let mut reverse =
                    matches!((a,b),(m,1) if m==nx) || (a, b) == (z, nx) || (a, b) == (1, z);
                let mut n = 0;
                for t in 0..4 {
                    if ids.get(t).is_some_and(|&id| sample(id) > 0.) {
                        if t != n {
                            ids.swap(t, n);
                            reverse = !reverse;
                        }
                        n += 1;
                    }
                }
                let [u, v, w, x] = ids;
                let mut emit = |a, b, c| faces.push(if reverse { [a, c, b] } else { [a, b, c] });
                match n {
                    1 => emit(crossing(u, v), crossing(u, w), crossing(u, x)),
                    3 => emit(crossing(x, u), crossing(x, v), crossing(x, w)),
                    2 => {
                        let (p, q, r, s) = (
                            crossing(u, w),
                            crossing(u, x),
                            crossing(v, x),
                            crossing(v, w),
                        );
                        emit(p, q, r);
                        emit(p, r, s);
                    }
                    _ => {}
                }
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn cube(side: f64, layers: &[Layer]) -> Result<Output, &'static str> {
        cube_with_ram(side, layers, None)
    }
    fn cube_with_ram(
        side: f64,
        layers: &[Layer],
        ram: Option<u64>,
    ) -> Result<Output, &'static str> {
        let bounds = crate::Aabb3 {
            min: Vec3::new(0., 0., 0.),
            max: Vec3::new(side, side, side),
        };
        build_with_memory(bounds, layers, ram, |p, d| {
            let axis = d.iter().position(|n| *n == 1.)?;
            if (0..3).any(|i| i != axis && !(0.0..=side).contains(&p[i])) {
                return Some(vec![]);
            }
            Some(vec![
                (-p[axis], Some(2 * axis)),
                (side - p[axis], Some(2 * axis + 1)),
            ])
        })
    }
    #[test]
    fn slabs_match_single_grid_and_reject_insufficient_memory() {
        for l in [
            layer("tpms", "Gyroid"),
            layer("weaven", "Plain"),
            layer("truss", "BCC"),
        ] {
            let layers = &[l];
            let whole = cube_with_ram(4., layers, Some(2 << 30)).unwrap();
            let chunked = cube_with_ram(4., layers, Some(24 << 20)).unwrap();
            assert_eq!(whole.1, chunked.1);
            assert_eq!(whole.0, chunked.0);
            assert_eq!(cube_with_ram(4., layers, Some(1024)).unwrap_err(), MEMORY);
        }
    }
    #[test]
    fn voxel_profile_extrusion_retains_hole_and_both_caps() {
        use cad_values::{Loop2, Plane, Region2, Vec2};
        let ring = Region2 {
            outer: Loop2::circle(Vec2::ZERO, 4.),
            holes: vec![Loop2::circle(Vec2::ZERO, 1.)],
        };
        let (grid, _) = voxel::extrude(&Plane::XY, &[ring], -2., 3., 0.2, None).unwrap();
        for z in [-1.5, 0., 2.5] {
            assert!(grid.sample([0., 0., z]) < 0.);
            assert!(grid.sample([2., 0., z]) > 0.);
            assert!(grid.sample([4.5, 0., z]) < 0.);
        }
        assert!(grid.sample([2., 0., -2.5]) < 0.);
        assert!(grid.sample([2., 0., 3.5]) < 0.);
    }

    #[test]
    fn voxel_primitives_use_signed_fields() {
        use voxel::Primitive::*;
        let o = Vec3::ZERO;
        for (shape, inside) in [
            (
                Block {
                    low: o,
                    size: Vec3::new(4., 4., 4.),
                },
                [2., 2., 2.],
            ),
            (
                Ball {
                    center: o,
                    radius: 2.,
                },
                [0.; 3],
            ),
            (
                Ring {
                    center: o,
                    major: 3.,
                    minor: 1.,
                },
                [3., 0., 0.],
            ),
            (
                Frustum {
                    base: o,
                    axis: Vec3::new(0., 1., 0.),
                    bottom: 2.,
                    top: 0.,
                    height: 4.,
                },
                [0., 1., 0.],
            ),
            (
                Frustum {
                    base: o,
                    axis: Vec3::new(0., 0., 1.),
                    bottom: 2.,
                    top: 2.,
                    height: 4.,
                },
                [0., 0., 3.],
            ),
        ] {
            let (v, _) = shape.evaluate(0.2, None).unwrap();
            assert!(v.sample(inside) > 0.);
            assert!(v.sample([9.; 3]) < 0.);
        }
    }

    #[test]
    fn voxel_material_history_and_scalar_export() {
        use voxel::Boolean;
        let block = |lo: f64, hi: f64| {
            let bounds = crate::Aabb3 {
                min: Vec3::new(lo, lo, lo),
                max: Vec3::new(hi, hi, hi),
            };
            voxel::rasterize(bounds, 0.25, Some(256 << 20), |p, d| {
                let a = d.iter().position(|v| *v == 1.)?;
                Some(vec![(lo - p[a], None), (hi - p[a], None)])
            })
            .unwrap()
            .0
        };
        let stock = block(0., 6.);
        for bevel in [false, true] {
            let (rounded, _) = stock.opening(2., bevel, 0.25, None).unwrap();
            assert!(rounded.sample([0.1, 0.1, 0.1]) <= 0.);
            assert!(rounded.sample([3.; 3]) > 0.);
            assert!(stock.opening(8., bevel, 0.25, None).is_err());
        }
        let hole = block(2., 4.);
        for (op, center, edge) in [
            (Boolean::Difference, false, true),
            (Boolean::Union, true, true),
            (Boolean::Intersection, true, false),
        ] {
            let (v, _) = stock.boolean(&hole, op, 0.25, None).unwrap();
            assert_eq!(v.sample([3.; 3]) > 0., center);
            assert_eq!(v.sample([1.; 3]) > 0., edge);
        }
        assert_eq!(stock.material_fraction(), Some(1.));
        let dual = stock.dual_mesh(None).unwrap();
        assert!(!dual.triangles.is_empty());
        assert!(stock.dual_mesh(Some(64)).is_err());
        assert!(
            stock
                .chords([3.; 3])
                .unwrap()
                .iter()
                .all(|l| (l - 6.).abs() < 0.01)
        );
        assert!(stock.chords([-1.; 3]).is_none());
        let (wall, _) = stock.shell(1., 0.25, None).unwrap();
        assert!(wall.sample([3.; 3]) < 0.);
        assert!(wall.sample([0.5, 3., 3.]) > 0.);
        let m = crate::affine::translation_of([10., 0., 0.]);
        let back = crate::affine::translation_of([-10., 0., 0.]);
        let (copy, _) = stock.transformed(&m, &back, 0.25, None).unwrap();
        assert!(copy.sample([13., 3., 3.]) > 0.);
        let bytes = copy.nrrd().unwrap();
        assert!(bytes.starts_with(b"NRRD0005"));
        let end = bytes.windows(2).position(|w| w == b"\n\n").unwrap() + 2;
        assert_eq!(
            bytes.len() - end,
            copy.grid().2.iter().product::<usize>() * 4
        );
        for (family, pattern) in [
            ("tpms", "Gyroid"),
            ("tpms", "S. Diamond"),
            ("tpms", "S. Primitive"),
            ("truss", "BCC"),
            ("weaven", "Plain"),
            ("weaven", "Twill"),
            ("porous", "Voronoi"),
        ] {
            let layer = layer(family, pattern);
            let (grid, output) = stock
                .structure(&[layer], 0.5, None)
                .unwrap_or_else(|e| panic!("{pattern}: {e}"));
            assert!(!output.1.is_empty());
            assert!(grid.grid().3.iter().any(|&s| s > 0.));
        }
    }

    #[test]
    fn yarn_network_ordered_controls_and_hybrid_layers() {
        let mut yarn = layer("network", "Adaptive Helix");
        yarn.design.profile = "Cylinder".into();
        yarn.design.divisions = [8, 4];
        let mut edit = layer("tune", "Spline profile");
        edit.design.cage = vec![0, 100, 100, 50, 70, 80, 100, 100, 100];
        network::adjust(&mut yarn, &edit).unwrap();
        assert_eq!(
            profiles::interpolate(&yarn.design.stations, 1, 0.5),
            Some(0.7)
        );
        edit.pattern = "FFD node".into();
        edit.design.cage = vec![3, 3, 3, 1, 1, 1];
        edit.offset_u = 2.;
        network::adjust(&mut yarn, &edit).unwrap();
        let p = modifiers::apply_all(&yarn.design.modifiers, Vec3::new(5., 5., 5.), [10.; 3]);
        assert!((p.x - 7.).abs() < 1e-12);
        edit.design.cage = vec![65535; 6];
        assert!(network::adjust(&mut yarn, &edit).is_err());
        let mut lattice = layer("truss", "Cubic");
        lattice.blend = "BCC".into();
        let mut blend = layer("tune", "Fixed blend");
        blend.level = 100.;
        network::adjust(&mut lattice, &blend).unwrap();
        assert!(lattice.core(0.5, 0.5, 0.5, 0., 2.) > 0.);
        lattice.design.operation = "Subtract".into();
        assert_eq!(lattice.design.compose(1., 0.3), -0.3);
    }

    #[test]
    fn round_yarn_auto_sampling_resolves_the_section_and_preserves_manual_spacing() {
        use crate::vec_geom::Vec3Geom;
        let mut l = layer("network", "Woven");
        l.design.profile = "Cylinder".into();
        l.design.divisions = [8, 4];
        let size = Vec3::new(8., 8., 8.);
        let (_, auto, (positions, triangles)) =
            voxel::generate_domain(size, &l, None, None).unwrap();
        let (_, manual, _) = voxel::generate_domain(size, &l, Some(0.25), None).unwrap();
        assert!(auto.grid().1.iter().all(|&s| s <= l.thickness / 8. + 1e-9));
        assert!(manual.grid().1.iter().all(|&s| (s - 0.25).abs() < 1e-9));
        let normals = auto.yarn_normals(&positions, &triangles).unwrap();
        assert_eq!(normals.len(), triangles.len());
        assert!(
            normals
                .iter()
                .flatten()
                .all(|n| (n.len2() - 1.).abs() < 1e-8)
        );
        assert!(normals.iter().any(|n| n[0] != n[1]));
        let level = crate::simplify::Level {
            positions,
            triangles,
            error: 0.,
        };
        let shaded = level.smoothed();
        assert_eq!(shaded.normals.len(), level.triangles.len() * 3);
        assert!(shaded.normals.iter().all(|n| (n.len2() - 1.).abs() < 1e-8));
        assert!(shaded.normals.chunks_exact(3).any(|n| n[0] != n[1]));
    }

    #[test]
    fn yarn_network_carriers_generate_closed_grids() {
        let stock = voxel::Primitive::Block {
            low: Vec3::ZERO,
            size: Vec3::new(6., 6., 6.),
        }
        .evaluate(0.25, None)
        .unwrap()
        .0;
        for (i, name) in network::PATTERNS.iter().enumerate() {
            let mut layer = layer("network", name);
            layer.design.profile = network::SHAPES.get(i).copied().unwrap_or("Forearm").into();
            if *name == "Gitterburg.Weave/1" {
                layer.design.profile = "Cylinder".into();
                layer.design.imported = Some(std::sync::Arc::new(network::Imported {
                    nodes: vec![[-2., 0., -2.], [0., 0., 2.], [2., 0., -2.]],
                    elements: vec![[1, 2], [2, 3]],
                }));
            }
            layer.design.divisions = [8, 4];
            layer.thickness = 0.65;
            let (volume, (_, faces)) = stock
                .structure_at(std::slice::from_ref(&layer), 0.25, None, true)
                .unwrap_or_else(|e| panic!("{name}: {e}"));
            let (_, independent, (_, direct_faces)) =
                voxel::generate_domain(Vec3::new(6., 6., 6.), &layer, Some(0.25), None)
                    .unwrap_or_else(|e| panic!("{name}: {e}"));
            assert_eq!(independent.grid().3, volume.grid().3, "{name}");
            assert_eq!(direct_faces, faces, "{name}");
            assert!(volume.grid().3.iter().any(|v| *v > 0.));
            let mut edges = std::collections::HashSet::new();
            for [a, b, c] in faces {
                for edge in [(a, b), (b, c), (c, a)] {
                    assert!(edges.insert(edge), "{name}");
                }
            }
            assert!(
                !edges.is_empty() && edges.iter().all(|&(a, b)| edges.contains(&(b, a))),
                "{name}"
            );
        }
    }

    #[test]
    fn yarn_network_sleeve_follows_stock_and_frames_windows() {
        let stock = voxel::Primitive::Block {
            low: Vec3::new(3., -4., 9.),
            size: Vec3::new(16., 16., 12.),
        }
        .evaluate(0.25, None)
        .unwrap()
        .0;
        let mut l = layer("network", "Grid");
        l.design.profile = "Stock wrap".into();
        l.design.divisions = [8, 6];
        l.thickness = 0.6;
        let paths = |l: &Layer| {
            network::Paths::build(l, [16., 16., 12.], 0.15, 128 << 20, Some(&stock)).unwrap()
        };
        let mesh = paths(&l);
        assert!(mesh.sample([16., 16., 6.], &l, 0.15) > 0.);
        assert!(mesh.sample([13.66, 13.66, 6.], &l, 0.15) < 0.);
        let mut cut = layer("tune", "Rectangular window");
        cut.design.cage = vec![50, 50, 30, 40];
        network::adjust(&mut l, &cut).unwrap();
        let mesh = paths(&l);
        assert!(mesh.sample([0., 8., 6.], &l, 0.15) < 0.);
        assert!(mesh.sample([0., 8., 4.], &l, 0.15) > 0.);
        let mut wrap = layer("tune", "Wrap angle");
        wrap.angle = TAU * 0.75;
        network::adjust(&mut l, &wrap).unwrap();
        network::adjust(&mut l, &layer("tune", "Side rails")).unwrap();
        let mut loops = layer("tune", "Strap loops");
        loops.level = 1.;
        loops.pitch = 4.;
        loops.thickness = 2.;
        network::adjust(&mut l, &loops).unwrap();
        let mesh = paths(&l);
        assert!(mesh.sample([18., 8., 6.], &l, 0.15) > 0.);
        assert!(mesh.sample([17., 8., 6.], &l, 0.15) < 0.);
        let mut offset = layer("tune", "Clearance");
        offset.offset_u = 1.;
        network::adjust(&mut l, &offset).unwrap();
        let mesh = paths(&l);
        assert!(mesh.sample([19., 8., 6.], &l, 0.15) > 0.);
        assert!(mesh.sample([18., 8., 6.], &l, 0.15) < 0.);
        let (v, (_, faces)) = stock.structure_at(&[l], 0.25, None, true).unwrap();
        assert!(!faces.is_empty());
        assert!(v.sample([22., 4., 15.]) > 0.);
    }

    #[test]
    fn yarn_network_crossings_and_bore() {
        let mut l = layer("network", "Woven");
        l.design.profile = "Cylinder".into();
        l.design.divisions = [8, 4];
        l.gap = 0.8;
        let span = [16., 16., 12.];
        let measure = |l: &Layer| {
            let paths = network::Paths::build(l, span, 0.1, 128 << 20, None).unwrap();
            let (sn, cs) = crate::det::sin_cos(TAU / 16.);
            let at = |r: f64| paths.sample([8. + cs * r, 8. + sn * r, 1.5], l, 0.1);
            [at(7.2), at(8.), at(8.8), at(9.2)]
        };
        let [a, b, c, d] = measure(&l);
        assert!(a > 0. && b < 0. && c > 0. && d > 0.);
        l.wall = 0.2;
        let [a, b, c, d] = measure(&l);
        assert!(a < 0. && b < 0. && c < 0. && d > 0.);
        l.design.divisions = [0, 0];
        assert!(l.validate().is_err());
    }

    #[test]
    fn long_grid_exceeds_previous_axis_and_volume_limits() {
        let bounds = crate::Aabb3 {
            min: Vec3::ZERO,
            max: Vec3::new(18., 18., 180.),
        };
        let (_, faces) =
            build_with_memory(bounds, &[layer("truss", "BCC")], Some(2 << 30), |p, _| {
                Some(vec![(-p[2], None), (180. - p[2], None)])
            })
            .unwrap();
        assert!(faces.len() > 1_200_000);
    }
    pub(super) fn layer(family: &str, pattern: &str) -> Layer {
        Layer {
            design: Default::default(),
            face: None,
            heights: vec![],
            section: "Round".into(),
            placement: String::new(),
            plies: 1,
            gap: 0.,
            sampling: 0.,
            wall: 0.,
            wire_width: 0.,
            offset_u: 0.,
            offset_v: 0.,
            grading: String::new(),
            level: 0.,
            phase: String::new(),
            family: family.into(),
            pattern: pattern.into(),
            axis: "Z".into(),
            blend: String::new(),
            pitch: 4.,
            thickness: 1.,
            angle: 0.,
            skin: 0.,
            start: 0.,
            end: 100.,
            gradient: 0.,
        }
    }
    #[test]
    fn structure_analytic_normal_offsets() {
        // At the origin the Gyroid normal is (1,1,1)/sqrt(3).
        // Along that normal the local foot remains the origin by symmetry.
        for distance in [0.04, 0.08, 0.1] {
            let x = distance / 3_f64.sqrt();
            assert!((lattice("Gyroid", x, x, x) - distance).abs() < 1e-6);
        }
        // Plain weave warp z = r*(1+cos(pi*x)) in the first span.
        // Offset the midpoint along its normal and recover the original radius.
        let r = 0.1;
        let k = std::f64::consts::PI * r;
        let dz = r / (1. + k * k).sqrt();
        for side in [-1., 1.] {
            let d = implicit::Sweep::at("Plain", 0.5 + side * k * dz, 0., r + side * dz, r);
            assert!((d.distance("Round", 1.) - r).abs() < 1e-8);
        }
    }

    #[test]
    fn reference_network_diagonal_contacts_are_closed_in_all_orientations() {
        let grid = Grid {
            first: 0,
            full_z: 4,
            origin: [0.; 3],
            step: 1.,
            spacing: [1.; 3],
            n: [4; 3],
        };
        // Two opposite corners of weight w in a -1 cell. The trilinear
        // midpoint (2w - 6)/8 is below zero for 1 and above for 4.
        // The exterior collar closes either two spheres or one dumbbell.
        for (a, b) in [(21, 42), (22, 41), (25, 38), (26, 37)] {
            for (weight, chi) in [(1., 4), (4., 2)] {
                let mut values = [-1.; 64];
                values[a] = weight;
                values[b] = weight;
                let mut mesh = Mesh {
                    budget: usize::MAX,
                    ..Mesh::default()
                };
                isoline::extract(
                    &grid,
                    &values,
                    |_, _, t| t,
                    &mut isoline::Pins::new(),
                    &mut mesh,
                    true,
                )
                .unwrap();
                let mut edges = std::collections::HashSet::new();
                for &[x, y, z] in &mesh.faces {
                    for edge in [(x, y), (y, z), (z, x)] {
                        assert!(edges.insert(edge));
                    }
                }
                assert!(edges.iter().all(|&(x, y)| edges.contains(&(y, x))));
                assert_eq!(
                    mesh.vertices.len() + mesh.faces.len(),
                    edges.len() / 2 + chi
                );
            }
        }
    }

    #[test]
    fn structure_cubical_saddles_share_opposite_edges() {
        // Embed every 2x2x2 sign configuration in an outside collar,
        // including exact saddle ties and both bilinear pairings.
        let grid = Grid {
            first: 0,
            full_z: 4,
            origin: [0.; 3],
            step: 1.,
            spacing: [1.; 3],
            n: [4; 3],
        };
        for mask in 1..256 {
            for weight in [0.6, 1., 1.4] {
                let mut values = [-1.; 64];
                for (bit, index) in [21, 22, 25, 26, 37, 38, 41, 42].into_iter().enumerate() {
                    if mask & (1 << bit) != 0 {
                        values[index] = weight;
                    }
                }
                let mut mesh = Mesh {
                    budget: usize::MAX,
                    ..Mesh::default()
                };
                isoline::extract(
                    &grid,
                    &values,
                    |_, _, t| t,
                    &mut isoline::Pins::new(),
                    &mut mesh,
                    false,
                )
                .unwrap();
                let (points, faces) = (mesh.vertices, mesh.faces);
                let mut edges = std::collections::HashSet::new();
                for [a, b, c] in faces {
                    let [p, q, r] = [a, b, c].map(|i| points[i as usize]);
                    use crate::vec_geom::Vec3Geom;
                    assert!((q - p).cross(r - p).len2() > 1e-18, "{mask}");
                    for edge in [(a, b), (b, c), (c, a)] {
                        assert!(edges.insert(edge), "{mask} {weight}");
                    }
                }
                assert!(
                    edges.iter().all(|&(a, b)| edges.contains(&(b, a))),
                    "{mask} {weight}"
                );
            }
        }
    }

    #[test]
    fn structure_gyroid_sheet_accuracy() {
        let (points, _) = cube(8., &[layer("tpms", "Gyroid")]).unwrap();
        // Interior vertices should lie on the sheet at half the specified thickness.
        let mut errors = Vec::new();
        for p in points {
            if [p.x, p.y, p.z].iter().all(|x| (1.0..7.0).contains(x)) {
                errors.push((4. * lattice("Gyroid", p.x / 4., p.y / 4., p.z / 4.) - 0.5).abs());
            }
        }
        assert!(!errors.is_empty());
        let mean = errors.iter().sum::<f64>() / errors.len() as f64;
        eprintln!(
            "Gyroid mean residual {mean} mm, {} interior vertices",
            errors.len()
        );
        assert!(mean < 0.001);
    }
    #[test]
    fn structure_weave_respects_bore() {
        let bounds = crate::Aabb3 {
            min: Vec3::new(-6., -6., 0.),
            max: Vec3::new(6., 6., 8.),
        };
        for placement in ["Volume", "Surface"] {
            let mut l = layer("weaven", "Twill");
            l.placement = placement.into();
            let (points, _) = build(bounds, &[l], |p, d| {
                if d[2] == 1. {
                    return Some(if (2.5..=6.).contains(&radial(p[0], p[1])) {
                        vec![(-p[2], None), (8. - p[2], None)]
                    } else {
                        vec![]
                    });
                }
                let i = usize::from(d[1] == 1.);
                let mut hits = Vec::new();
                if (0.0..=8.).contains(&p[2]) {
                    for radius in [2.5, 6.] {
                        let chord = radius * radius - p[1 - i] * p[1 - i];
                        if chord > 0. {
                            hits.extend([
                                (-p[i] - chord.sqrt(), None),
                                (-p[i] + chord.sqrt(), None),
                            ]);
                        }
                    }
                }
                Some(hits)
            })
            .unwrap();
            // A crossing stays on an edge of length at most sqrt(3) times the grid step.
            let tol = 3_f64.sqrt() / 3.;
            assert!(
                points
                    .iter()
                    .all(|p| (2.5 - tol..=6. + tol).contains(&radial(p.x, p.y))),
                "{placement}: {:?}",
                points
                    .iter()
                    .find(|p| !(2.5 - tol..=6. + tol).contains(&radial(p.x, p.y)))
            );
            assert!(
                points
                    .iter()
                    .any(|p| radial(p.x, p.y) < 3. && (2.0..6.).contains(&p.z))
            );
        }
    }
    #[test]
    fn structure_weave_replaces_stock() {
        let mut weave = layer("weaven", "Plain");
        for placement in ["Volume", "Surface"] {
            weave.placement = placement.into();
            let (points, _) = cube(10., &[weave.clone()]).unwrap();
            let depth = |p: &Vec3| {
                [p.x, p.y, p.z, 10. - p.x, 10. - p.y, 10. - p.z]
                    .into_iter()
                    .fold(f64::INFINITY, f64::min)
            };
            assert!(
                points.iter().all(|p| depth(p) >= -1e-5),
                "{placement}: {:?}",
                points.iter().find(|p| !(depth(p) >= -1e-5))
            );
            assert_eq!(points.iter().any(|p| depth(p) > 2.2), placement == "Volume");
            assert!(points.iter().any(|p| p.z < 0.1));
            assert!(points.iter().any(|p| p.z > 9.9));
        }
    }
    #[test]
    fn structure_composed_regions_preserve_skin_and_face() {
        let mut bottom = layer("truss", "BCC");
        bottom.end = 50.;
        let mut top = layer("tpms", "Gyroid");
        top.start = 50.;
        top.skin = 0.75;
        top.blend = "Octet".into();
        top.gradient = 20.;
        let mut relief = layer("texture", "Ribbed");
        relief.face = Some(5);
        let (points, _) = cube(6., &[bottom.clone(), top.clone(), relief.clone()]).unwrap();
        assert!(points.iter().any(|p| p.z > 6.5));
        assert!(points.iter().all(|p| p.z > -0.4));
        relief.face = Some(99);
        assert!(cube(6., &[bottom, top, relief]).is_err());
    }
    // Gitterburg core/libraries.py evaluated at the same pitch coordinates.
    // Its structural graph distances are in radians per period.
    #[test]
    fn gitterburg_reference_relief() {
        // services.texture.procedural_height, scale 1.
        let uv = [(0.12, 0.31), (-0.41, 0.76), (0.712, -0.528), (0.003, 0.614)];
        for (name, heights) in [
            (
                "Striped Wave",
                [
                    0.9990133642141358,
                    0.95241352623301,
                    0.7297899303107442,
                    0.5188450913349673,
                ],
            ),
            ("Brick Relief", [0.85, 0.85, 0.85, 0.15]),
            (
                "Stone Grain",
                [
                    0.5100307078552999,
                    0.5096343896531144,
                    0.35075250360310484,
                    0.6458008051802163,
                ],
            ),
            (
                "Fur-like",
                [
                    0.47109582617410173,
                    0.7528861915757781,
                    0.20544286852307594,
                    0.21056306292400676,
                ],
            ),
            (
                "Perlin Noise",
                [
                    0.6398472809779479,
                    0.6240169753419126,
                    0.2279515934125121,
                    0.7260234970699191,
                ],
            ),
        ] {
            for ((u, v), expected) in uv.into_iter().zip(heights) {
                assert!(
                    (catalog::relief(name, u, v).unwrap() - expected).abs() < 1e-12,
                    "{name}"
                );
            }
        }
    }

    #[test]
    fn gitterburg_reference_fields() {
        let points = [
            [0.13, 0.28, 0.46],
            [-0.76, 0.04, 1.33],
            [0.74, 0.53, 0.89],
            [0.34, 0.69, -0.16],
        ];
        let mut differences = Vec::new();
        for (family, name, expected) in [
            (
                "tpms",
                "Gyroid",
                [
                    -0.9177820476126874,
                    0.9018883683652728,
                    0.8759933303612851,
                    -0.3566034681419377,
                ],
            ),
            (
                "tpms",
                "S. Primitive",
                [
                    -0.4714173697856673,
                    0.5496200065562282,
                    -0.2745645274822125,
                    -0.3681245526846789,
                ],
            ),
            (
                "tpms",
                "S. Diamond Surface",
                [
                    -0.0538345756056626,
                    -0.2467977948725159,
                    0.16672962252858312,
                    -0.5571356589643632,
                ],
            ),
            (
                "tpms",
                "S. Diamond",
                [
                    -0.3728165628283983,
                    -0.2024268356439759,
                    0.6059166156285788,
                    0.5966874319422014,
                ],
            ),
            (
                "tpms",
                "Neovius",
                [
                    -0.9172862825936264,
                    1.5316631483880498,
                    -0.6335977120791781,
                    -0.681604175184263,
                ],
            ),
            (
                "tpms",
                "Lidinoid",
                [
                    1.0008828484027499,
                    0.9689104034385541,
                    1.0179587678437623,
                    -0.9243695889883601,
                ],
            ),
            (
                "tpms",
                "IWP",
                [
                    -1.1033751754038117,
                    -0.22046562401871583,
                    -1.612178968987717,
                    1.006306502116628,
                ],
            ),
            (
                "tpms",
                "FRD",
                [
                    1.3083777754068586,
                    0.6901468279806721,
                    1.1242218077092012,
                    -0.3792780137691838,
                ],
            ),
            (
                "tpms",
                "PMY",
                [
                    0.7860996765683275,
                    -0.44792720238560285,
                    0.8172603392420059,
                    -0.2892813273905487,
                ],
            ),
            (
                "tpms",
                "Fischer Koch S",
                [
                    -0.21824370510688193,
                    -0.3508884651868436,
                    0.3641539227619694,
                    0.014667415484111768,
                ],
            ),
            (
                "tpms",
                "Fischer Koch Y",
                [
                    -0.2884645917398385,
                    -1.049061400899658,
                    1.6888751439641885,
                    -0.2506858757952133,
                ],
            ),
            (
                "tpms",
                "Split P",
                [
                    0.08720450961337041,
                    0.2698460409470774,
                    -0.10097593864322864,
                    0.007247083308487778,
                ],
            ),
            (
                "tpms",
                "Tubular P",
                [
                    -0.16650849459128908,
                    0.7676451166233098,
                    0.09721943997484217,
                    -0.22456937557594708,
                ],
            ),
            (
                "tpms",
                "Tubular G",
                [
                    -0.8945299825379472,
                    1.0322153316151947,
                    0.8509847105293854,
                    -0.04049802603162661,
                ],
            ),
            (
                "tpms",
                "Schwarz CLP",
                [
                    -1.1612056322057325,
                    0.6596852585868808,
                    0.5957555491587625,
                    -0.11598921915025043,
                ],
            ),
            (
                "tpms",
                "Lonsdaleite",
                [
                    -0.8455264352815901,
                    -0.161240216856049,
                    -0.8808501986552155,
                    -0.47117263055980313,
                ],
            ),
            (
                "tpms",
                "Octo",
                [
                    -2.811995371627557,
                    -1.6563032270761764,
                    -3.116843642432032,
                    -1.465518529022185,
                ],
            ),
            (
                "tpms",
                "Schwarz H",
                [
                    -1.0812351201744237,
                    0.1135697864220651,
                    -1.0181324623963217,
                    -0.6552349069021426,
                ],
            ),
            (
                "tpms",
                "KP Minimal",
                [
                    -0.11146722820198976,
                    0.24551078545795543,
                    -0.08975829614924141,
                    -0.07836990562489599,
                ],
            ),
            (
                "tpms",
                "Batwing (genus 25)",
                [
                    0.050988020341606,
                    0.05287792006875251,
                    -0.007996963564708665,
                    0.10928487514479053,
                ],
            ),
            (
                "tpms",
                "Manta (genus 19)",
                [
                    -0.11945212376056061,
                    0.39425398171834514,
                    -0.1727807061826691,
                    0.022844488078446936,
                ],
            ),
            (
                "tpms",
                "C(I₂−Y**) (PNS)",
                [
                    -1.0324701491249495,
                    -1.0842102909068125,
                    -1.3664602763377012,
                    -0.04259668805984723,
                ],
            ),
            (
                "truss",
                "BCC",
                [
                    0.23366642891095848,
                    0.20992061991778388,
                    0.2557342370508884,
                    0.13638181696985865,
                ],
            ),
            (
                "truss",
                "FCC",
                [
                    0.1819340539866025,
                    0.07516648189186456,
                    0.18479718612576324,
                    0.16140012391568972,
                ],
            ),
            (
                "truss",
                "Octet Truss",
                [
                    0.1819340539866025,
                    0.07516648189186456,
                    0.18479718612576324,
                    0.13638181696985865,
                ],
            ),
            (
                "truss",
                "Cubic",
                [
                    0.3087069808086627,
                    0.24331050121192885,
                    0.28231188426986203,
                    0.3488552708502482,
                ],
            ),
            (
                "truss",
                "BCC-Z",
                [
                    0.23366642891095848,
                    0.20992061991778396,
                    0.25573423705088844,
                    0.13638181696985868,
                ],
            ),
            (
                "truss",
                "FCC-Z",
                [
                    0.18193405398660253,
                    0.07516648189186459,
                    0.1847971861257633,
                    0.1614001239156897,
                ],
            ),
            (
                "truss",
                "Diamond Truss",
                [
                    0.12727922061357855,
                    0.08316122578271812,
                    0.24913182588073066,
                    0.12982505711358452,
                ],
            ),
            (
                "truss",
                "Kelvin Cell",
                [
                    0.007817359599705687,
                    0.1334166406412632,
                    0.017320508075688874,
                    0.11709445380166858,
                ],
            ),
            (
                "truss",
                "Rhombic Dodecahedron",
                [
                    0.12727922061357855,
                    0.15641824275533417,
                    0.14988884770611416,
                    0.024494897427831803,
                ],
            ),
            (
                "truss",
                "Tetrahedral Truss",
                [
                    0.18193405398660253,
                    0.07516648189186459,
                    0.1847971861257633,
                    0.1614001239156897,
                ],
            ),
            (
                "truss",
                "X-Braced Cubic",
                [
                    0.1819340539866025,
                    0.07516648189186459,
                    0.1847971861257633,
                    0.13638181696985868,
                ],
            ),
            (
                "truss",
                "Pyramidal Lattice",
                [
                    0.23366642891095848,
                    0.20992061991778396,
                    0.25573423705088844,
                    0.13638181696985868,
                ],
            ),
            (
                "truss",
                "Kagome-type Lattice",
                [
                    0.30870698080866266,
                    0.2433105012119288,
                    0.1847971861257633,
                    0.1614001239156897,
                ],
            ),
        ] {
            assert!(patterns(family).contains(&name), "{name}");
            for ([x, y, z], reference) in points.into_iter().zip(expected) {
                let value = if family == "tpms" {
                    let [a, b, c] = [x, y, z].map(|q| FieldGradient::constant(q * TAU));
                    gradient_evaluator_for(name).unwrap()(a, b, c).value
                } else {
                    lattice(name, x, y, z)
                };
                if !value.is_finite() || (value - reference).abs() > 1e-8 {
                    differences.push((name, value, reference));
                }
            }
        }
        assert!(differences.is_empty(), "{differences:?}");
    }

    #[test]
    fn standalone_voxel_catalog() {
        let mut failures = Vec::new();
        for family in ["tpms", "truss", "weaven", "porous", "texture"] {
            let names = patterns(family);
            eprintln!("{family}: {} patterns", names.len());
            for name in names {
                let mut l = layer(family, name);
                if family == "texture" {
                    l.axis = "Auto".into();
                } else if family == "weaven" {
                    l.placement = "Volume".into();
                } else if name == "Beam graph" {
                    l.design.cage = vec![0, 0, 0, 100, 100, 100];
                }
                match voxel::generate_domain(Vec3::new(8., 8., 8.), &l, Some(0.4), None) {
                    Ok((_, grid, (points, faces))) => {
                        assert!(!faces.is_empty() && !points.is_empty(), "{family} {name}");
                        assert!(grid.data.iter().all(|v| v.is_finite()), "{family} {name}");
                        assert!(grid.data.iter().any(|v| *v > 0.), "{family} {name}");
                        assert!(grid.data.iter().any(|v| *v < 0.), "{family} {name}");
                    }
                    Err(why) => failures.push((family, name, why)),
                }
            }
        }
        assert!(failures.is_empty(), "{failures:?}");
    }

    #[test]
    fn structure_schedules_and_fields() {
        assert_eq!(patterns("tpms").len(), 22);
        assert_eq!(lattice("Gyroid", 0., 0., 0.), 0.);
        assert_eq!(lattice("BCC", 0.25, 0.25, 0.25), 0.);
        assert_eq!(
            implicit::Sweep::at("Twill", 0., 0., 0.2, 0.1).distance("Round", 1.),
            0.
        );
        assert_eq!(relief("Diamond", 0., 0.), 1.);
        assert!(cube(10000., &[layer("truss", "BCC")]).is_err());
    }
    #[test]
    fn structure_phase_weave_wall_and_grading() {
        let mut tpms = layer("tpms", "Gyroid");
        tpms.phase = "Positive".into();
        tpms.level = 0.1;
        let a = tpms.core(0., 0., 0., 0., 10.);
        tpms.phase = "Negative".into();
        assert!(a < 0. && (tpms.core(0., 0., 0., 0., 10.) + a).abs() < 1e-12);
        let mut braid = layer("weaven", "Twill");
        braid.placement = "Volume".into();
        braid.section = "Rectangle".into();
        braid.wire_width = 1.5;
        braid.grading = "Smooth".into();
        assert_eq!(braid.grade(0.25), 0.15625);
        braid.sampling = 0.1;
        let solid = cube(3., &[braid.clone()]).unwrap();
        braid.wall = 0.25;
        let hollow = cube(3., &[braid.clone()]).unwrap();
        assert!(hollow.1.len() > solid.1.len());
        braid.wall = 0.5;
        assert!(cube(3., &[braid]).is_err());
    }
    #[test]
    fn texture_auto_equation_engraves_full_block() {
        let (stock, _) = voxel::Primitive::Block {
            low: Vec3::ZERO,
            size: Vec3::new(15., 10., 10.),
        }
        .evaluate(0.5, None)
        .unwrap();
        let mut tile = layer("texture", "Diamond");
        tile.axis = "Auto".into();
        tile.placement = "Engrave".into();
        (tile.pitch, tile.thickness) = texture_sizes([15., 10., 10.]);
        tile.heights = (0..4096)
            .map(|i| {
                let u = (f64::from(i % 64) + 0.5) / 64.;
                (255. * 4. * u * (1. - u)).round() as u8
            })
            .collect();
        let (grid, _) = stock.structure(&[tile], 0.5, None).unwrap();
        assert!(grid.sample([7.5, 5., 9.8]) < 0.);
        assert!(grid.sample([7.5, 5., 9.2]) > 0.);
    }

    #[test]
    fn weave_grid_overlay_follows_selected_side() {
        let (stock, _) = voxel::Primitive::Block {
            low: Vec3::ZERO,
            size: Vec3::new(12., 12., 10.),
        }
        .evaluate(0.5, None)
        .unwrap();
        let mut weave = layer("weaven", "Plain");
        weave.placement = "Overlay".into();
        weave.axis = "Auto".into();
        weave.pitch = 6.;
        weave.thickness = 1.;
        weave.face = Some(stock.face_at([6., 0., 5.]).unwrap());
        let (grid, (points, _)) = stock.structure(&[weave], 0.5, None).unwrap();
        assert!(grid.sample([6., 6., 5.]) > 0.);
        assert!(points.iter().any(|p| p.y < -0.5));
        // A contour cell on the shared rim can straddle both faces. The
        // opposite face and top beyond the rim must stay at stock height.
        assert!(points.iter().all(|p| p.y <= 12.01));
        assert!(points.iter().filter(|p| p.y > 0.5).all(|p| p.z <= 10.01));
    }

    #[test]
    fn texture_grid_body_and_face_raise_and_cut() {
        let (stock, _) = voxel::Primitive::Block {
            low: Vec3::ZERO,
            size: Vec3::new(6., 6., 6.),
        }
        .evaluate(0.25, None)
        .unwrap();
        let mut tile = layer("texture", "Circle");
        tile.axis = "Auto".into();
        tile.heights = vec![255; 4096];
        for face in [None, Some(stock.face_at([0., 3., 3.]).unwrap())] {
            tile.face = face;
            for cut in [false, true] {
                tile.placement = if cut { "Engrave" } else { "" }.into();
                let (grid, _) = stock.structure(&[tile.clone()], 0.25, None).unwrap();
                for side in 0..6 {
                    let mut p = [3.; 3];
                    let offset = if cut { 0.6 } else { -0.6 };
                    p[side / 2] = if side % 2 == 0 { offset } else { 6. - offset };
                    let affected = face.is_none() || side == 0;
                    assert_eq!(
                        grid.sample(p) > 0.,
                        affected != cut,
                        "{face:?} side {side} cut {cut}"
                    );
                }
            }
        }
    }

    #[test]
    fn texture_follows_body_or_one_face() {
        let mut tile = layer("texture", "Circle");
        tile.axis = "Auto".into();
        tile.heights = vec![255; 4096];
        for face in [None, Some(0), Some(3), Some(5)] {
            tile.face = face;
            let (points, _) = cube(6., &[tile.clone()]).unwrap();
            for side in 0..6 {
                let raised = points.iter().any(|p| {
                    let [u, v, w] = projected([p.x, p.y, p.z], side / 2);
                    (1. ..5.).contains(&u)
                        && (1. ..5.).contains(&v)
                        && if side % 2 == 0 { w < -0.6 } else { w > 6.6 }
                });
                assert_eq!(
                    raised,
                    face.is_none_or(|f| f == side),
                    "{face:?} side {side}"
                );
            }
        }
    }

    #[test]
    fn texture_profiles_and_engraving() {
        for pattern in patterns("texture") {
            let mut lo = 1.0_f64;
            let mut hi = 0.0_f64;
            for i in -20..20 {
                for j in -20..20 {
                    let h = relief(pattern, f64::from(i) / 13., f64::from(j) / 13.);
                    assert!((0.0..=1.0).contains(&h), "{pattern}: {h}");
                    lo = lo.min(h);
                    hi = hi.max(h);
                }
            }
            assert!(hi - lo > 0.1, "{pattern}");
        }
        let mut raised = layer("texture", "Circle");
        raised.offset_u = 2.;
        raised.offset_v = 2.;
        let (points, _) = cube(6., &[raised]).unwrap();
        assert!(
            points
                .iter()
                .any(|p| (p.x - 2.).abs() < 0.5 && (p.y - 2.).abs() < 0.5 && p.z > 6.9)
        );
        assert!(
            !points
                .iter()
                .any(|p| (p.x - 4.).abs() < 0.5 && (p.y - 4.).abs() < 0.5 && p.z > 6.5)
        );
        let mut cut = layer("texture", "Circle");
        cut.placement = "Engrave".into();
        cut.face = Some(5);
        for heights in [vec![], vec![255; 4096]] {
            cut.heights = heights;
            let (points, _) = cube(6., &[cut.clone()]).unwrap();
            assert!(points.iter().all(|p| p.z <= 6.01));
            assert!(points.iter().any(|p| p.x > 1.
                && p.x < 5.
                && p.y > 1.
                && p.y < 5.
                && p.z > 4.
                && p.z < 5.7));
        }
    }

    #[test]
    fn structure_layers_follow_redefined_stock_through_weave() {
        let mut layers = vec![];
        for (family, name, end) in [
            ("truss", "Octet", 50.),
            ("tpms", "Gyroid", 100.),
            ("texture", "Diamond", 30.),
            ("weaven", "Twill", 30.),
            ("porous", "Voronoi", 30.),
        ] {
            let mut l = layer(family, name);
            l.end = end;
            if family == "weaven" {
                l.placement = "Volume".into();
            } else if family == "texture" {
                l.axis = "Auto".into();
            } else if family == "tpms" {
                l.start = 50.;
            }
            layers.push(l);
            let (_, faces) = cube(5., &layers).unwrap();
            assert!(!faces.is_empty());
        }
    }

    #[test]
    fn structure_custom_beams_join_across_periodic_faces() {
        let mut l = layer("truss", "Beam graph");
        l.design.cage = vec![0, 0, 0, 100, 100, 100, 0, 100, 100, 100, 0, 0];
        assert!(l.validate().is_ok());
        for p in [-1.8, -0.1, 0., 0.25, 0.9, 1.2] {
            assert!((l.core(p, p + 1., p - 1., 0., 3.) - 0.5).abs() < 1e-12);
            assert!((l.core(p, 1. - p, 1. - p, 0., 3.) - 0.5).abs() < 1e-12);
        }
        assert!(l.core(0.5, 0., 0., 0., 3.) < 0.);
        assert!(cube(4., &[l.clone()]).is_ok());
        for bad in [vec![0; 6], vec![1; 5], vec![0, 0, 0, 101, 1, 1]] {
            l.design.cage = bad;
            assert!(l.validate().is_err());
        }
    }

    #[test]
    fn structure_mesh_is_closed_and_oriented() {
        for family in ["tpms", "truss", "porous", "texture", "weaven"] {
            for name in patterns(family) {
                let (points, faces) = cube(4., &[layer(family, name)]).unwrap();
                let mut directed = std::collections::HashSet::new();
                let mut volume = 0.;
                for [a, b, c] in faces {
                    for edge in [(a, b), (b, c), (c, a)] {
                        assert!(directed.insert(edge), "{name}");
                    }
                    let [p, q, r] = [a, b, c].map(|i| points[i as usize]);
                    volume += p.x * (q.y * r.z - q.z * r.y)
                        + p.y * (q.z * r.x - q.x * r.z)
                        + p.z * (q.x * r.y - q.y * r.x);
                }
                assert!(
                    directed.iter().all(|&(a, b)| directed.contains(&(b, a))),
                    "{name}"
                );
                assert!(volume > 0., "{name}");
                if matches!(family, "tpms" | "truss" | "porous") {
                    assert!(volume < 6. * 64., "{name}");
                }
            }
        }
    }
}
