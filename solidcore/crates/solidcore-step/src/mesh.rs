//! Closed mesh STEP export. Cubic triangular patches use one shared space
//! curve per edge and exact straight trims in the parameter triangle.
use crate::vec::Vec3Geom;
use solidcore_record::{Vec3, step::model::*};
use std::collections::{BTreeMap, BTreeSet};

type Tri = [u32; 3];
fn sides([a, b, c]: Tri) -> [(u32, u32); 3] {
    [(a, b), (b, c), (c, a)]
}
fn key(a: u32, b: u32) -> (u32, u32) {
    (a.min(b), a.max(b))
}

#[derive(Default)]
struct Joint {
    uses: Vec<(usize, bool, Vec3)>,
    limit: f64,
    // Displacements of the two interior Bezier controls, low index first.
    delta: [Vec3; 2],
}

fn unit(v: Vec3) -> Result<Vec3, String> {
    let n = v.len();
    if n > 0. && n.is_finite() { Ok(v / n) } else { Err("Degenerate mesh triangle".into()) }
}

// Interpolate cubic samples at 0, 1/3, 2/3 and 1 in Bernstein form.
fn controls([a, b, c, d]: [Vec3; 4]) -> [Vec3; 4] {
    [a, (b * 18. - c * 9. - a * 5. + d * 2.) / 6., (c * 18. - b * 9. - d * 5. + a * 2.) / 6., d]
}

// The displacement field has triangular Bernstein coefficients 0 at
// corners and centre, and the bounded edge offsets elsewhere. Convexity
// bounds the distance to the original triangle throughout u+v <= 1.
// Convert the polynomial extension to a tensor product on the unit square.
fn patch([a, b, c]: [Vec3; 3], [[ab, ba], [bc, cb], [ca, ac]]: [[Vec3; 2]; 3]) -> Surface {
    let samples = [0., 1. / 3., 2. / 3., 1.];
    let rows = samples.map(|u| {
        controls(samples.map(|v| {
            let w = 1. - u - v;
            (b - a) * u + (c - a) * v + ((ab * w + ba * u) * (w * u) + (bc * u + cb * v) * (u * v) + (ca * v + ac * w) * (v * w)) * 3.
        }))
    });
    let columns = [0, 1, 2, 3].map(|j| controls(rows.map(|row| row[j])));
    let mut net = [0, 1, 2, 3].map(|i| columns.map(|column| a + column[i]));
    // Preserve the exact shared endpoints, including when a + (b - a)
    // differs from b by one ulp.
    net[0][0] = a;
    net[3][0] = b;
    net[0][3] = c;
    let points = net.into_iter().map(|row| row.into_iter().map(Into::into).collect()).collect();
    Surface::BSpline(BSplineSurface {
        u_degree: 3,
        v_degree: 3,
        points,
        weights: Some(vec![vec![1.; 4]; 4]),
        u_knots: vec![0., 1.],
        v_knots: vec![0., 1.],
        u_mults: vec![4, 4],
        v_mults: vec![4, 4],
    })
}

/// Export selected mesh bodies in world millimetres. None writes facets.
/// Some(t) fits rational cubic patches with maximum displacement t mm.
/// Adjacent patches meet positionally. Tangency across seams is not guaranteed.
pub fn mesh_step(inputs: &[(&str, &[Vec3], &[Tri])], tolerance: Option<f64>) -> Result<String, String> {
    if tolerance.is_some_and(|t| !t.is_finite() || t <= 0.) {
        return Err("Positive STEP tolerance required".into());
    }
    let mut budget = if tolerance.is_some() { 150_000usize } else { 1_000_000 };
    let mut model = Model::default();
    let mut face_id = 0;
    for &(name, points, tris) in inputs {
        budget = budget.checked_sub(tris.len()).ok_or("Too many triangles for B-rep STEP. Use tessellated STEP or reduce sampling density")?;
        if tris.is_empty() {
            return Err("Empty mesh".into());
        }
        let at = |i: u32| points.get(i as usize).copied().ok_or("Missing mesh point");
        let mut normals = BTreeMap::<u32, Vec3>::new();
        let mut joints = BTreeMap::<(u32, u32), Joint>::new();
        for (i, &tri) in tris.iter().enumerate() {
            let [a, b, c] = tri.map(at);
            let (a, b, c) = (a?, b?, c?);
            let cross = (b - a).cross(c - a);
            let n = unit(cross)?;
            let altitude = cross.len() / (a - b).len().max((b - c).len()).max((a - c).len());
            for (p, q) in sides(tri) {
                *normals.entry(p).or_default() += cross;
                let joint = joints.entry(key(p, q)).or_default();
                joint.limit = if joint.uses.is_empty() { tolerance.unwrap_or(0.) } else { joint.limit };
                joint.limit = joint.limit.min(altitude / 16.);
                joint.uses.push((i, p < q, n));
            }
        }
        let mut adjacent = vec![Vec::new(); tris.len()];
        for (&(p, q), joint) in &mut joints {
            let [(i, f, n), (j, g, m)] = joint.uses.as_slice() else { return Err("STEP requires exactly two faces at every mesh edge".into()) };
            if f == g {
                return Err("Inconsistent mesh winding".into());
            }
            adjacent.get_mut(*i).ok_or("Missing face")?.push(*j);
            adjacent.get_mut(*j).ok_or("Missing face")?.push(*i);
            if tolerance.is_some() && (0.75..1.0 - 1e-12).contains(&n.dot(*m)) {
                let shift = |a, b| -> Result<Vec3, String> {
                    let normal = unit(*normals.get(&a).ok_or("Missing normal")?)?;
                    let d = -(at(b)? - at(a)?).dot(normal) / 3.;
                    Ok(normal * d.max(-joint.limit).min(joint.limit))
                };
                joint.delta = [shift(p, q)?, shift(q, p)?];
            }
        }
        let mut visited = BTreeSet::new();
        for seed in 0..tris.len() {
            if !visited.insert(seed) {
                continue;
            }
            let mut stack = vec![seed];
            let mut body = Body {
                step_id: 0,
                name: Some(name.into()),
                kind: if tolerance.is_some() { BodyKind::ManifoldSolid } else { BodyKind::Faceted },
                unit_mm: 1.,
                uncertainty_mm: None,
                shells: vec![],
                faces: vec![],
                edges: vec![],
                vertices: vec![],
            };
            let mut vertices = BTreeMap::new();
            let mut edges = BTreeMap::new();
            let mut volume = 0.;
            let origin = at(*tris.get(seed).and_then(|t| t.first()).ok_or("Missing triangle")?)?;
            while let Some(i) = stack.pop() {
                for &next in adjacent.get(i).ok_or("Missing neighbours")? {
                    if visited.insert(next) {
                        stack.push(next);
                    }
                }
                let tri = *tris.get(i).ok_or("Missing triangle")?;
                let [a, b, c] = tri.map(at);
                let (a, b, c) = (a?, b?, c?);
                volume += (a - origin).dot((b - origin).cross(c - origin));
                face_id += 1;
                let mut boundary = vec![];
                let mut shifts = [[Vec3::ZERO; 2]; 3];
                let uv = [[0., 0.], [1., 0.], [0., 1.]];
                for (k, (p, q)) in sides(tri).into_iter().enumerate() {
                    let pair = key(p, q);
                    let [da, db] = joints.get(&pair).ok_or("Missing edge")?.delta;
                    let forward = p < q;
                    shifts[k] = if forward { [da, db] } else { [db, da] };
                    let x = at(pair.0)?;
                    let y = at(pair.1)?;
                    let mut vertex = |id, point: Vec3| {
                        *vertices.entry(id).or_insert_with(|| {
                            let index = body.vertices.len();
                            body.vertices.push(Vertex { step_id: 0, point: point.into() });
                            index
                        })
                    };
                    let start = vertex(pair.0, x);
                    let end = vertex(pair.1, y);
                    let edge = *edges.entry(pair).or_insert_with(|| {
                        let index = body.edges.len();
                        let curve = if tolerance.is_some() {
                            Curve::BSpline(BSplineCurve {
                                degree: 3,
                                points: vec![x.into(), (x + (y - x) / 3. + da).into(), (y + (x - y) / 3. + db).into(), y.into()],
                                weights: None,
                                knots: vec![0., 1.],
                                mults: vec![4, 4],
                            })
                        } else {
                            Curve::Line { origin: x.into(), dir: ((y - x) / (y - x).len()).into(), magnitude: (y - x).len() }
                        };
                        body.edges.push(Edge { step_id: 0, start, end, curve, same_sense: true, t_start: 0., t_end: 1. });
                        index
                    });
                    if tolerance.is_some() {
                        let mut trim = vec![uv[k], uv[(k + 1) % 3]];
                        if !forward {
                            trim.reverse();
                        }
                        model.pcurves.insert((face_id, 0, k), vec![trim]);
                    }
                    boundary.push(OrientedEdge { edge, forward });
                }
                let surface = if tolerance.is_some() {
                    patch([a, b, c], shifts)
                } else {
                    let x = unit(b - a)?;
                    let z = unit((b - a).cross(c - a))?;
                    Surface::Plane { frame: Frame { origin: a.into(), x: x.into(), y: z.cross(x).into(), z: z.into() } }
                };
                body.faces.push(Face {
                    step_id: face_id,
                    surface,
                    same_sense: true,
                    loops: vec![Loop { outer: true, orientation: true, bound: Bound::Edges(boundary) }],
                });
            }
            if !volume.is_finite() || volume <= 0. {
                return Err("Inward or zero-volume shell. Nested cavities require tessellated STEP".into());
            }
            body.shells.push(Shell { step_id: 0, closed: true, orientation: true, faces: (0..body.faces.len()).collect() });
            model.bodies.push(body);
        }
    }
    if model.bodies.is_empty() {
        return Err("No mesh bodies selected".into());
    }
    solidcore_step_export::write(&model).map_err(|e| e.message)
}
