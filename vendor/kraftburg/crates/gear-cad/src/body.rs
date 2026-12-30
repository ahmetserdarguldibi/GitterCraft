//! Boundary representation: edges shared by faces that lie on exact surfaces.
//!
//! Parts are built from closed contours that run counter-clockwise seen from +z,
//! walls between two contours, and caps.

use std::f64::consts::{PI, TAU};

use crate::V3;
use crate::spline::{Basis, parameters};
use crate::triangulate;

/// One smooth piece of a contour.
#[derive(Clone, Debug)]
pub struct Segment {
    pub curve: Curve,
    /// From start to end; exact for lines, sampled for arcs, the interpolated
    /// points of splines.
    pub points: Vec<V3>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Curve {
    Line,
    /// Counter-clockwise around +z.
    Arc {
        center: V3,
        radius: f64,
    },
    Spline,
}

pub type Contour = Vec<Segment>;

impl Segment {
    pub fn line(a: V3, b: V3) -> Self {
        Self { curve: Curve::Line, points: vec![a, b] }
    }

    pub fn spline(points: Vec<V3>) -> Self {
        if points.len() == 2 {
            return Self::line(points[0], points[1]);
        }
        Self { curve: Curve::Spline, points }
    }

    pub fn arc(center: V3, radius: f64, from: f64, sweep: f64) -> Self {
        // Every two degrees: finer than printers and equal on matching circles.
        let count = (sweep / (PI / 90.0)).ceil().max(2.0) as usize;
        let points = (0..=count)
            .map(|i| {
                let (s, c) = (from + sweep * i as f64 / count as f64).sin_cos();
                [center[0] + radius * c, center[1] + radius * s, center[2]]
            })
            .collect();
        Self { curve: Curve::Arc { center, radius }, points }
    }
}

pub fn circle(center: [f64; 2], radius: f64, z: f64) -> Contour {
    let center = [center[0], center[1], z];
    vec![Segment::arc(center, radius, 0.0, PI), Segment::arc(center, radius, PI, PI)]
}

#[derive(Clone, Debug)]
pub struct Edge {
    /// Indices of the vertices.
    pub ends: [usize; 2],
    pub curve: Curve,
    pub points: Vec<V3>,
}

#[derive(Clone, Debug)]
pub enum Surface {
    /// Normal is the cross product of `u` and `v`.
    Plane { origin: V3, u: V3, v: V3 },
    /// Around the direction of z.
    Cylinder { origin: V3, radius: f64 },
    /// Around the direction of z; the radius changes by `slope` for each mm of z.
    Cone { origin: V3, radius: f64, slope: f64 },
    /// Spline surface through a grid of points; rows run along the contour. The
    /// normal is the cross product of row and column directions.
    Patch(Vec<Vec<V3>>),
}

#[derive(Clone, Debug)]
pub struct Face {
    pub surface: Surface,
    /// The normal of the surface points out of the material.
    pub outward: bool,
    /// Edges with their direction; the outer bound comes first.
    pub bounds: Vec<Vec<(usize, bool)>>,
    pub triangles: Vec<[V3; 3]>,
}

/// Edges of a closed contour in order.
pub type Loop = Vec<usize>;

#[derive(Clone, Debug, Default)]
pub struct Body {
    pub vertices: Vec<V3>,
    pub edges: Vec<Edge>,
    pub faces: Vec<Face>,
}

fn sub(a: V3, b: V3) -> V3 {
    std::array::from_fn(|i| a[i] - b[i])
}

pub(crate) fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub(crate) fn unit(a: V3) -> V3 {
    let length = dot(a, a).sqrt();
    a.map(|v| v / length)
}

/// Two crossing triangles for each cell of the grid, normals along row x column.
fn grid_triangles(grid: &[Vec<V3>], outward: bool) -> Vec<[V3; 3]> {
    let mut triangles = Vec::new();
    for rows in grid.windows(2) {
        for i in 0..rows[0].len() - 1 {
            let [a, b, c, d] = [rows[0][i], rows[0][i + 1], rows[1][i + 1], rows[1][i]];
            triangles.extend([[a, b, c], [a, c, d]]);
        }
    }
    orient(triangles, outward)
}

fn orient(mut triangles: Vec<[V3; 3]>, forward: bool) -> Vec<[V3; 3]> {
    if !forward {
        for t in &mut triangles {
            t.swap(1, 2);
        }
    }
    triangles
}

impl Body {
    /// Adds the edges of a contour.
    pub fn contour(&mut self, contour: &Contour) -> Loop {
        let first = self.vertices.len();
        let count = contour.len();
        self.vertices.extend(contour.iter().map(|s| s.points[0]));
        contour
            .iter()
            .enumerate()
            .map(|(i, segment)| {
                let ends = [first + i, first + (i + 1) % count];
                let mut points = segment.points.clone();
                // Rounding must not open the contour.
                if let Some(last) = points.last_mut() {
                    *last = self.vertices[ends[1]];
                }
                self.edges.push(Edge { ends, curve: segment.curve, points });
                self.edges.len() - 1
            })
            .collect()
    }

    /// Wall between two contours of the same structure, `high` above `low`. With
    /// `outside` the material is within the contours, otherwise around them.
    pub fn wall(&mut self, low: &Loop, high: &Loop, outside: bool) {
        self.wall_through(low, high, &[], outside);
    }

    /// Wall that also passes through contours between both ends, given as points
    /// for each segment.
    pub fn wall_through(&mut self, low: &Loop, high: &Loop, between: &[Vec<Vec<V3>>], outside: bool) {
        let rails: Vec<usize> = (0..low.len())
            .map(|i| {
                let ends = [self.edges[low[i]].ends[0], self.edges[high[i]].ends[0]];
                let mut points = vec![self.vertices[ends[0]]];
                points.extend(between.iter().map(|row| row[i][0]));
                points.push(self.vertices[ends[1]]);
                self.edges.push(Edge { ends, curve: if points.len() == 2 { Curve::Line } else { Curve::Spline }, points });
                self.edges.len() - 1
            })
            .collect();
        for i in 0..low.len() {
            let next = (i + 1) % low.len();
            let (a, b) = (&self.edges[low[i]], &self.edges[high[i]]);
            let mut grid = vec![a.points.clone()];
            for (k, row) in between.iter().enumerate() {
                let mut row = row[i].clone();
                // The same point as in the neighbouring face.
                if let Some(last) = row.last_mut() {
                    *last = self.edges[rails[next]].points[k + 1];
                }
                grid.push(row);
            }
            grid.push(b.points.clone());
            let surface = match (a.curve, b.curve) {
                (Curve::Arc { center, radius }, Curve::Arc { center: end, radius: top }) if between.is_empty() => {
                    if (radius - top).abs() < 1e-9 {
                        Surface::Cylinder { origin: center, radius }
                    } else {
                        Surface::Cone { origin: center, radius, slope: (top - radius) / (end[2] - center[2]) }
                    }
                }
                (Curve::Line, Curve::Line) if between.is_empty() && is_flat(&grid) => {
                    let u = unit(sub(grid[0][1], grid[0][0]));
                    let up = sub(grid[1][0], grid[0][0]);
                    let along = dot(up, u);
                    Surface::Plane { origin: grid[0][0], u, v: unit(std::array::from_fn(|i| up[i] - along * u[i])) }
                }
                _ => Surface::Patch(grid.clone()),
            };
            let mut bound = vec![(low[i], true), (rails[next], true), (high[i], false), (rails[i], false)];
            if !outside {
                bound.reverse();
                for edge in &mut bound {
                    edge.1 = !edge.1;
                }
            }
            self.faces.push(Face { surface, outward: outside, bounds: vec![bound], triangles: grid_triangles(&grid, outside) });
        }
    }

    fn loop_points(&self, edges: &Loop) -> Vec<V3> {
        edges
            .iter()
            .flat_map(|&e| {
                let points = &self.edges[e].points;
                points[..points.len() - 1].iter().copied()
            })
            .collect()
    }

    fn cap_bounds(outer: &Loop, holes: &[&Loop], up: bool) -> Vec<Vec<(usize, bool)>> {
        let bound = |edges: &Loop, forward: bool| -> Vec<(usize, bool)> {
            let directed = edges.iter().map(|&e| (e, forward));
            if forward { directed.collect() } else { directed.rev().collect() }
        };
        std::iter::once(bound(outer, up)).chain(holes.iter().map(|h| bound(h, !up))).collect()
    }

    /// Level face of any shape.
    pub fn cap(&mut self, outer: &Loop, holes: &[&Loop], up: bool) {
        let flat = |points: &[V3]| points.iter().map(|p| [p[0], p[1]]).collect::<Vec<_>>();
        let mut all = self.loop_points(outer);
        let z = all[0][2];
        let outline = flat(&all);
        let mut inner = Vec::new();
        for hole in holes {
            let mut points = self.loop_points(hole);
            points.reverse();
            inner.push(flat(&points));
            all.extend(points);
        }
        let triangles = triangulate::polygon(&outline, &inner).into_iter().map(|t| t.map(|i| all[i])).collect();
        self.faces.push(Face { surface: level(z), outward: up, bounds: Self::cap_bounds(outer, holes, up), triangles: orient(triangles, up) });
    }

    /// Face between two contours around the z axis, each of which every ray from
    /// the axis crosses once. It is level, or a cone when `slope` (mm of radius for
    /// each mm of z) is given with the point `(radius, z)` it passes through.
    pub fn round_cap(&mut self, outer: &Loop, hole: &Loop, up: bool, cone: Option<([f64; 2], f64)>) {
        let (outside, inside) = (self.loop_points(outer), self.loop_points(hole));
        let radius = |p: &V3| p[0].hypot(p[1]);
        let least = outside.iter().map(radius).fold(f64::INFINITY, f64::min);
        let most = inside.iter().map(radius).fold(0.0, f64::max);
        let level_z = outside[0][2];
        let height = |r: f64| cone.map_or(level_z, |([r0, z0], slope)| z0 + (r - r0) / slope);
        // Helper circles keep teeth and coarse circles from cutting into each other.
        let ring = |points: &[V3], share: f64| -> Vec<V3> {
            let r = most + (least - most) * share;
            points
                .iter()
                .map(|p| {
                    let k = r / radius(p);
                    [p[0] * k, p[1] * k, height(r)]
                })
                .collect()
        };
        let (upper, lower) = (ring(&outside, 0.6), ring(&inside, 0.4));
        let mut triangles = Vec::new();
        for (a, b) in [(&outside, &upper), (&lower, &inside)] {
            for i in 0..a.len() {
                let j = (i + 1) % a.len();
                triangles.extend([[a[i], a[j], b[j]], [a[i], b[j], b[i]]]);
            }
        }
        let flat = |points: &[V3]| points.iter().map(|p| [p[0], p[1]]).collect::<Vec<_>>();
        let all: Vec<V3> = upper.iter().chain(&lower).copied().collect();
        triangles.extend(triangulate::between_circles(&flat(&upper), &flat(&lower)).into_iter().map(|t| t.map(|i| all[i])));
        let (surface, outward) = match cone {
            None => (level(level_z), up),
            Some(([r, z], slope)) => (
                Surface::Cone { origin: [0.0, 0.0, z], radius: r, slope },
                // The normal of a widening cone points down.
                up != (slope > 0.0),
            ),
        };
        self.faces.push(Face { surface, outward, bounds: Self::cap_bounds(outer, &[hole], up), triangles: orient(triangles, up) });
    }

    pub fn triangles(&self) -> impl Iterator<Item = &[V3; 3]> {
        self.faces.iter().flat_map(|f| &f.triangles)
    }

    /// Volume of the mesh in mm³.
    pub fn volume(&self) -> f64 {
        self.triangles().map(|[a, b, c]| dot(*a, cross(*b, *c)) / 6.0).sum()
    }

    /// Whether every edge joins exactly two faces, in the model and in the mesh.
    pub fn is_closed(&self) -> bool {
        let mut uses = vec![(0, 0); self.edges.len()];
        for &(edge, forward) in self.faces.iter().flat_map(|f| f.bounds.iter().flatten()) {
            if forward {
                uses[edge].0 += 1;
            } else {
                uses[edge].1 += 1;
            }
        }
        let mut sides = std::collections::HashMap::<[[u64; 3]; 2], i32>::new();
        // Adding zero turns -0 into 0.
        let key = |p: V3| p.map(|v| (v + 0.0).to_bits());
        for t in self.triangles() {
            for i in 0..3 {
                let (a, b) = (key(t[i]), key(t[(i + 1) % 3]));
                if a < b {
                    *sides.entry([a, b]).or_default() += 1;
                } else if b < a {
                    *sides.entry([b, a]).or_default() -= 1;
                }
            }
        }
        !self.faces.is_empty() && uses.iter().all(|u| *u == (1, 1)) && sides.values().all(|n| *n == 0)
    }
}

fn level(z: f64) -> Surface {
    Surface::Plane { origin: [0.0, 0.0, z], u: [1.0, 0.0, 0.0], v: [0.0, 1.0, 0.0] }
}

fn is_flat(grid: &[Vec<V3>]) -> bool {
    let [a, b, c, d] = [grid[0][0], grid[0][1], grid[1][1], grid[1][0]];
    let normal = cross(sub(b, a), sub(d, a));
    let size = dot(normal, normal).sqrt();
    size > 0.0 && (dot(normal, sub(c, a)) / size).abs() < 1e-9
}

/// Rotates and shifts a contour made of splines and lines.
pub fn turned(contour: &Contour, angle: f64, z: f64) -> Contour {
    let (s, c) = (angle % TAU).sin_cos();
    contour
        .iter()
        .map(|segment| {
            let points = segment.points.iter().map(|p| [p[0] * c - p[1] * s, p[0] * s + p[1] * c, z]).collect();
            Segment {
                curve: match segment.curve {
                    Curve::Arc { center, radius } => Curve::Arc { center: [center[0], center[1], z], radius },
                    other => other,
                },
                points,
            }
        })
        .collect()
}

/// Control points of the spline through `points`.
pub(crate) fn interpolate(points: &[V3]) -> (Basis, Vec<V3>) {
    let basis = Basis::new(&parameters(points));
    let control = basis.control_points(points);
    (basis, control)
}
