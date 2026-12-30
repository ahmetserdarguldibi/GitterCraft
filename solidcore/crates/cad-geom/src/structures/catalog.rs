//! Additional periodic struts, cellular infill and relief in units of one pitch.

use super::{grid, noise, radial, voronoi};
use crate::det::{cos, exp, sin};
use std::f64::consts::{PI, TAU};

pub(super) const TRUSS: &[&str] = &[
    "Octet Truss",
    "Rhombic Dodecahedron",
    "X-Braced Cubic",
    "Pyramidal Lattice",
    "Kagome-type Lattice",
    "Beam graph",
];
// Each beam lies in the unit cell. Relative to its midpoint the segment
// stays in [-0.5,0.5]^3. A closest periodic copy of the query must be
// within [-1,1]^3, leaving only two candidates on each axis.
pub(super) fn graph_distance(controls: &[u16], point: super::Point) -> f64 {
    let fallback = [
        0, 50, 50, 100, 50, 50, 50, 0, 50, 50, 100, 50, 50, 50, 0, 50, 50, 100,
    ];
    let data = if controls.is_empty() {
        &fallback[..]
    } else {
        controls
    };
    let mut best = f64::INFINITY;
    for &[ax, ay, az, bx, by, bz] in data.as_chunks::<6>().0 {
        let a = [ax, ay, az].map(|x| f64::from(x) * 0.01);
        let b = [bx, by, bz].map(|x| f64::from(x) * 0.01);
        let [dx, dy, dz] = super::combine(b, a, |x, y| x - y);
        let length2 = dx * dx + dy * dy + dz * dz;
        if length2 == 0. {
            continue;
        }
        let mid = super::combine(a, b, |x, y| 0.5 * (x + y));
        let [u, v, w] = super::combine(point, mid, |x, y| (x - y).rem_euclid(1.));
        for x in [u, u - 1.] {
            for y in [v, v - 1.] {
                for z in [w, w - 1.] {
                    let t = ((x * dx + y * dy + z * dz) / length2).clamp(-0.5, 0.5);
                    let (p, q, r) = (x - t * dx, y - t * dy, z - t * dz);
                    best = best.min(p * p + q * q + r * r);
                }
            }
        }
    }
    best.sqrt()
}

pub(super) const POROUS: &[&str] = &[
    "Voronoi Cell",
    "Advanced Voronoi",
    "Centroidal Voronoi",
    "Weighted Voronoi",
    "Stochastic Foam",
    "Gaussian Random Field",
    "Reaction-Diffusion",
    "Wang Tile",
    "Stochastic Reconstruction",
    "Spinodal / Cahn-Hilliard",
    "Stochastic Foam (Reflect)",
];
pub(super) const TEXTURE: &[&str] = &[
    "Striped Wave",
    "Brick Relief",
    "Barrel Tiles",
    "Hexagonal Wave",
    "Rounded Dots",
    "Cross Knurl",
    "Perlin Noise",
    "Fur-like",
    "Wood Grain",
    "Carbon Fiber",
    "Pebbles",
    "Stone Grain",
    "Leather Grain",
    "Hammered Metal",
    "Loom Weave",
    "Rounded Grid",
    "Faceted Diamonds",
    "Concentric Rings",
];

pub(super) fn distance(name: &str, x: f64, y: f64, z: f64) -> Option<f64> {
    Some(match name {
        "Voronoi Cell" => {
            let [first, second, _] = voronoi(x, y, z, false);
            second - first
        }
        "Advanced Voronoi" => power_gap(x, y, z),
        "Centroidal Voronoi" => power_walls(x, y, z, 0.),
        "Weighted Voronoi" => power_walls(x, y, z, 0.125),
        "Stochastic Foam" => foam(x, y, z),
        _ => return None,
    })
}

// Sites on Z³ and Z³ + (1/2,1/2,1/2). The equal-weight cells are centrally
// symmetric about their sites, hence centroidal without any iteration.
// For the weighted diagram, subtract 'weight' from the squared corner-site
// distance. Every cell is bounded by axial and diagonal bisector planes.
fn power_walls(x: f64, y: f64, z: f64, weight: f64) -> f64 {
    let [a, b, c] = [x, y, z].map(grid);
    let delta = a + b + c - 0.75 - weight;
    let axial = if delta <= 0. {
        0.5 - a.max(b).max(c)
    } else {
        a.min(b).min(c)
    };
    axial.min(delta.abs() / 3_f64.sqrt())
}

// Periodic analogue of the weighted, twice-relaxed Gitterburg preset.
// The eight sites and their power weights are independent of mesh spacing.
// Reproduction details are in docs/voxel-catalog.md.
pub(super) const SITES: [[f64; 4]; 8] = [
    [
        0.31804320216178894,
        1.7413930892944336,
        1.2402245998382568,
        0.22535279393196106,
    ],
    [
        0.8851693868637085,
        0.9149789810180664,
        1.6328202486038208,
        0.2879665791988373,
    ],
    [
        0.21980959177017212,
        1.5603808164596558,
        0.42291876673698425,
        0.1551949679851532,
    ],
    [
        0.02628743276000023,
        0.8108552694320679,
        1.9414416551589966,
        0.07953355461359024,
    ],
    [
        1.3767021894454956,
        1.7510558366775513,
        1.3774491548538208,
        0.19410467147827148,
    ],
    [
        1.4081742763519287,
        1.1294299364089966,
        0.27792254090309143,
        0.022336039692163467,
    ],
    [
        1.6694821119308472,
        0.6708246469497681,
        0.9060471653938293,
        0.2896709144115448,
    ],
    [
        0.7752218246459961,
        0.1859603375196457,
        0.13873955607414246,
        0.22108253836631775,
    ],
];

// Retain the two smallest squared distances minus weights. Reflect each
// site to its nearest image. Its second nearest image differs along the
// largest residual axis d, hence its power increases by (2-d)² - d².
fn power_gap(x: f64, y: f64, z: f64) -> f64 {
    let mut best = f64::INFINITY;
    let mut second = f64::INFINITY;
    for [sx, sy, sz, w] in SITES {
        let [a, b, c] = [x - sx, y - sy, z - sz].map(|d| 2. * grid(0.5 * d));
        let p = a * a + b * b + c * c - w;
        if p < best {
            second = best.min(p + 4. * (1. - a.max(b).max(c)));
            best = p;
        } else {
            second = second.min(p);
        }
    }
    second - best
}

// Smoothed white noise on a fixed physical lattice. Compact Gaussian
// weights vanish with zero derivative at the support boundary. Evaluating
// in pitch coordinates keeps the pores stable under mesh refinement.
fn foam(x: f64, y: f64, z: f64) -> f64 {
    let stencil = |p: f64| {
        [-1., 0., 1.].map(|offset| {
            let site = p.round() + offset;
            let d = p - site;
            let window = 1. - d * d / 2.25;
            (site, exp(-1.5 * d * d) * window * window)
        })
    };
    let [xs, ys, zs] = [x, y, z].map(stencil);
    let mut sum = 0.;
    let mut mass = 0.;
    for (i, a) in xs {
        for (j, b) in ys {
            for (k, c) in zs {
                let w = a * b * c;
                sum += w * (noise(i, j, k) - 0.5);
                mass += w;
            }
        }
    }
    sum / mass
}

// Freeze the permutation of Gitterburg's seed-42 generator so a future
// random-number library update cannot change the relief in a saved file.
// Reproduce with numpy.random.default_rng(42).permutation(256).
const PERMUTATION: [u8; 256] = [
    168, 26, 239, 179, 245, 227, 128, 3, 210, 38, 88, 51, 46, 75, 183, 80, 62, 79, 225, 165, 201,
    231, 94, 215, 211, 204, 209, 158, 50, 82, 134, 172, 166, 98, 138, 251, 70, 224, 234, 191, 100,
    54, 174, 130, 92, 144, 7, 143, 229, 252, 242, 96, 121, 24, 135, 89, 184, 84, 212, 101, 185,
    180, 37, 241, 198, 155, 150, 95, 20, 253, 214, 33, 8, 162, 171, 25, 118, 29, 228, 115, 249,
    243, 9, 124, 59, 203, 187, 107, 4, 108, 67, 232, 132, 72, 255, 133, 208, 112, 104, 27, 170, 56,
    126, 186, 2, 32, 68, 146, 147, 148, 48, 55, 127, 66, 52, 221, 86, 28, 199, 81, 106, 120, 12,
    248, 161, 153, 0, 196, 177, 91, 131, 39, 149, 13, 145, 156, 5, 85, 159, 240, 250, 189, 173,
    152, 78, 219, 119, 220, 114, 83, 123, 45, 103, 90, 18, 246, 87, 200, 111, 73, 169, 21, 151, 93,
    213, 65, 230, 99, 71, 206, 192, 154, 125, 238, 117, 74, 178, 10, 116, 188, 157, 63, 1, 42, 122,
    17, 167, 247, 53, 76, 254, 40, 69, 216, 129, 197, 105, 226, 217, 11, 142, 43, 223, 160, 61, 57,
    207, 23, 164, 218, 15, 176, 60, 109, 137, 190, 31, 222, 16, 44, 244, 233, 195, 34, 30, 58, 202,
    35, 77, 182, 49, 6, 102, 175, 139, 236, 41, 110, 22, 19, 163, 64, 47, 113, 237, 140, 181, 235,
    14, 141, 194, 36, 97, 193, 205, 136,
];

fn perlin(x: f64, y: f64, z: f64) -> f64 {
    let kernel = |p: f64| {
        let f = p - p.floor();
        let w = f * f * f * (10. + f * (6. * f - 15.));
        let i = p.floor().rem_euclid(256.) as u8;
        [(i, f, 1. - w), (i.wrapping_add(1), f - 1., w)]
    };
    let [xs, ys, zs] = [x, y, z].map(kernel);
    let perm = |key: u8| {
        PERMUTATION
            .get(usize::from(key))
            .copied()
            .unwrap_or_default()
    };
    let mut sample = 0.;
    for (i, dx, wx) in xs {
        for (j, dy, wy) in ys {
            let plane = perm(perm(i).wrapping_add(j));
            for (k, dz, wz) in zs {
                let code = perm(plane.wrapping_add(k)) & 15;
                let a = if code < 8 { dx } else { dy };
                let b = match code {
                    0..=3 => dy,
                    12 | 14 => dx,
                    _ => dz,
                };
                let first = if code & 1 == 0 { a } else { -a };
                let second = if code & 2 == 0 { b } else { -b };
                sample += wx * wy * wz * (first + second);
            }
        }
    }
    (1. + sample) * 0.5
}

fn pebbles(x: f64, y: f64) -> f64 {
    let jitter = |i: f64, j: f64| (sin(127.1 * i + 311.7 * j) * 43758.5453).rem_euclid(1.);
    let mut nearest = f64::INFINITY;
    for du in [-1., 0., 1.] {
        let i = x.floor() + du;
        for dv in [-1., 0., 1.] {
            let j = y.floor() + dv;
            nearest = nearest.min(radial(x - i - jitter(i, j), y - j - jitter(j, i + 17.)));
        }
    }
    nearest * 1.8
}

pub(super) fn relief(name: &str, x: f64, y: f64) -> Option<f64> {
    let wave = |v: f64| 0.5 + 0.5 * sin(TAU * v);
    Some(
        match name {
            "Striped Wave" => wave(2. * x),
            "Brick Relief" | "Barrel Tiles" => {
                let u = (2. * x + 0.5 * y.floor()).rem_euclid(1.);
                let v = y.rem_euclid(1.);
                let joint = grid(u).min(grid(v));
                if name == "Brick Relief" {
                    (joint * 25.).clamp(0.15, 0.85)
                } else {
                    0.18 + 0.57 * sin(PI * u) + 0.25 * (1. - v)
                }
            }
            "Hexagonal Wave" => 0.5 + (cos(TAU * x) + 2. * cos(PI * x) * cos(PI * 1.732 * y)) / 6.,
            "Rounded Dots" => {
                let d = radial(grid(x + 0.5), grid(y + 0.5));
                let height = (1. - 3.2 * d).max(0.);
                height * height
            }
            "Cross Knurl" => 0.5 + 0.25 * (cos(5. * TAU * y) - cos(5. * TAU * x)),
            "Perlin Noise" => perlin(x, y, 0.),
            "Fur-like" => 0.7 * wave(9. * (x + 0.15 * y)) + 0.3 * perlin(3. * x, 3. * y, 0.5),
            "Wood Grain" => {
                let growth = perlin(x, 0.6 * y, 2.8);
                0.5 + 0.42 * sin(15. * PI * (x + 0.16 * growth)) + 0.08 * growth
            }
            "Carbon Fiber" => 0.5 + 0.28 * sin(12. * PI * (x + y)) + 0.22 * sin(12. * PI * (x - y)),
            "Pebbles" => pebbles(x, y),
            "Stone Grain" => 0.75 * perlin(x, y, 0.25) + 0.25 * perlin(4. * x, 4. * y, 0.75),
            "Leather Grain" => {
                0.72 * perlin(1.8 * x, 1.8 * y, 1.7) + 0.28 * perlin(10. * x, 10. * y, 4.2)
            }
            "Hammered Metal" => {
                let d = perlin(2.4 * x, 2.4 * y, 6.);
                0.85 * (1. - (2. * d - 1.).abs()) + 0.15 * d
            }
            "Loom Weave" => {
                let (a, b) = (3. * PI * x, 3. * PI * y);
                let sign = if sin(a) * sin(b) >= 0. { 1. } else { -1. };
                0.5 + 0.25 * (sin(2. * a) + sign * sin(2. * b))
            }
            "Rounded Grid" => crate::det::powi(0.5 + 0.5 * cos(TAU * grid(x).min(grid(y))), 10),
            "Faceted Diamonds" => (1. - 2. * (grid(x + 0.5) + grid(y + 0.5))).max(0.),
            "Concentric Rings" => wave(7. * radial(x - 0.5, y - 0.5)),
            _ => return None,
        }
        .clamp(0., 1.),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn periodic_power_gap_agrees_with_explicit_replicas() {
        for [x, y, z] in [[0., 0., 0.], [1.5, 0.75, 0.125], [2., 1.25, 0.75]] {
            let mut powers = Vec::new();
            for [sx, sy, sz, w] in SITES {
                for i in [-2., 0., 2.] {
                    for j in [-2., 0., 2.] {
                        for k in [-2., 0., 2.] {
                            let a = x - sx - i;
                            let b = y - sy - j;
                            let c = z - sz - k;
                            powers.push(a * a + b * b + c * c - w);
                        }
                    }
                }
            }
            powers.sort_by(f64::total_cmp);
            let gap = powers[1] - powers[0];
            assert!((power_gap(x - 2., y + 2., z) - gap).abs() < 1e-12);
        }
    }
    #[test]
    fn power_bisectors_and_translation() {
        assert_eq!(power_walls(0.25, 0.25, 0.25, 0.), 0.);
        assert_eq!(power_walls(0.25, 0.25, 0.375, 0.125), 0.);
        assert_eq!(power_walls(0.5, 0., 0., 0.), 0.);
        let offset = 0.125 / 3_f64.sqrt();
        assert_eq!(power_walls(-0.75, 0.25, 1.25, 0.125), offset);
    }

    #[test]
    fn texture_extrema_and_continuity() {
        assert_eq!(relief("Striped Wave", 0.125, 0.), Some(1.));
        assert_eq!(relief("Rounded Dots", 0.5, 0.5), Some(1.));
        assert_eq!(relief("Brick Relief", 0., 0.5), Some(0.15));
        assert_eq!(relief("Brick Relief", 0., 1.5), Some(0.85));
        assert_eq!(perlin(0., 0., 0.), 0.5);
        assert!((perlin(-1e-8, 2., 0.) - perlin(1e-8, 2., 0.)).abs() < 2e-8);
        assert!((foam(0.5 - 1e-8, 1., -1.) - foam(0.5 + 1e-8, 1., -1.)).abs() < 1e-7);
    }
}
