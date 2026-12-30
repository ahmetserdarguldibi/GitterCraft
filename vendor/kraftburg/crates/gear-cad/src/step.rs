//! STEP files (ISO 10303-21, AP214): solids with exact surfaces and assemblies.

use std::fmt::Write;

use crate::body::{Curve, Surface, cross, interpolate, unit};
use crate::{Body, Part, Placement, V3};

/// Collects numbered entities.
#[derive(Default)]
struct File {
    text: String,
    count: usize,
}

const UP: V3 = [0.0, 0.0, 1.0];
const RIGHT: V3 = [1.0, 0.0, 0.0];

fn number(v: f64) -> String {
    // STEP numbers need a decimal point.
    let v = if v.abs() < 1e-14 { 0.0 } else { v };
    let text = format!("{v:?}");
    match text.split_once('e') {
        Some((digits, power)) if !digits.contains('.') => format!("{digits}.E{power}"),
        Some((digits, power)) => format!("{digits}E{power}"),
        None => text,
    }
}

fn list(items: impl IntoIterator<Item = String>) -> String {
    let items: Vec<String> = items.into_iter().collect();
    format!("({})", items.join(","))
}

fn refs(items: &[usize]) -> String {
    list(items.iter().map(|i| format!("#{i}")))
}

/// Quoted text; other letters than ASCII are written as UTF-16 codes.
fn quoted(text: &str) -> String {
    let mut out = String::from("'");
    for c in text.chars() {
        match c {
            '\'' => out.push_str("''"),
            '\\' => out.push_str("\\\\"),
            ' '..='~' => out.push(c),
            _ => {
                out.push_str("\\X2\\");
                for unit in c.encode_utf16(&mut [0; 2]) {
                    let _ = write!(out, "{unit:04X}");
                }
                out.push_str("\\X0\\");
            }
        }
    }
    out.push('\'');
    out
}

impl File {
    fn add(&mut self, entity: impl AsRef<str>) -> usize {
        self.count += 1;
        let _ = writeln!(self.text, "#{}={};", self.count, entity.as_ref());
        self.count
    }

    fn point(&mut self, p: V3) -> usize {
        self.add(format!("CARTESIAN_POINT('',{})", list(p.map(number))))
    }

    fn direction(&mut self, d: V3) -> usize {
        self.add(format!("DIRECTION('',{})", list(d.map(number))))
    }

    fn axes(&mut self, origin: V3, axis: V3, zero: V3) -> usize {
        let (o, a, z) = (self.point(origin), self.direction(axis), self.direction(zero));
        self.add(format!("AXIS2_PLACEMENT_3D('',#{o},#{a},#{z})"))
    }

    fn spline(&mut self, points: &[V3]) -> usize {
        let (basis, control) = interpolate(points);
        let ids: Vec<usize> = control.into_iter().map(|p| self.point(p)).collect();
        let (knots, counts) = basis.knot_groups();
        self.add(format!(
            "B_SPLINE_CURVE_WITH_KNOTS('',{},{},.UNSPECIFIED.,.F.,.F.,{},{},.UNSPECIFIED.)",
            basis.degree,
            refs(&ids),
            list(counts.iter().map(usize::to_string)),
            list(knots.into_iter().map(number)),
        ))
    }

    fn surface(&mut self, surface: &Surface) -> usize {
        match surface {
            Surface::Plane { origin, u, v } => {
                let axes = self.axes(*origin, cross(*u, *v), *u);
                self.add(format!("PLANE('',#{axes})"))
            }
            Surface::Cylinder { origin, radius } => {
                let axes = self.axes(*origin, UP, RIGHT);
                self.add(format!("CYLINDRICAL_SURFACE('',#{axes},{})", number(*radius)))
            }
            Surface::Cone { origin, radius, slope } => {
                // A STEP cone always widens along its axis.
                let axis = UP.map(|v| v * slope.signum());
                let axes = self.axes(*origin, axis, RIGHT);
                self.add(format!("CONICAL_SURFACE('',#{axes},{},{})", number(*radius), number(slope.abs().atan())))
            }
            Surface::Patch(grid) => {
                // First along the rows, then across them.
                let along: Vec<_> = grid.iter().map(|row| interpolate(row)).collect();
                let count = grid[0].len();
                let mut across = Vec::new();
                for i in 0..count {
                    let column: Vec<V3> = grid.iter().map(|row| row[i]).collect();
                    across.push(column);
                }
                let (basis_v, _) = interpolate(&across[0]);
                let basis_u = &along[0].0;
                let ids: Vec<String> = (0..count)
                    .map(|i| {
                        let column: Vec<V3> = along.iter().map(|(_, c)| c[i]).collect();
                        let control = basis_v.control_points(&column);
                        let ids: Vec<usize> = control.into_iter().map(|p| self.point(p)).collect();
                        refs(&ids)
                    })
                    .collect();
                let ((ku, mu), (kv, mv)) = (basis_u.knot_groups(), basis_v.knot_groups());
                self.add(format!(
                    "B_SPLINE_SURFACE_WITH_KNOTS('',{},{},{},.UNSPECIFIED.,.F.,.F.,.F.,{},{},{},{},.UNSPECIFIED.)",
                    basis_u.degree,
                    basis_v.degree,
                    list(ids),
                    list(mu.iter().map(usize::to_string)),
                    list(mv.iter().map(usize::to_string)),
                    list(ku.into_iter().map(number)),
                    list(kv.into_iter().map(number)),
                ))
            }
        }
    }

    fn solid(&mut self, name: &str, body: &Body) -> usize {
        let vertices: Vec<usize> = body
            .vertices
            .iter()
            .map(|p| {
                let point = self.point(*p);
                self.add(format!("VERTEX_POINT('',#{point})"))
            })
            .collect();
        let edges: Vec<usize> = body
            .edges
            .iter()
            .map(|edge| {
                let start = edge.points[0];
                let curve = match edge.curve {
                    Curve::Line => {
                        let end = edge.points[edge.points.len() - 1];
                        let along = unit(std::array::from_fn(|i| end[i] - start[i]));
                        let (p, d) = (self.point(start), self.direction(along));
                        let v = self.add(format!("VECTOR('',#{d},1.)"));
                        self.add(format!("LINE('',#{p},#{v})"))
                    }
                    Curve::Arc { center, radius } => {
                        let zero = unit(std::array::from_fn(|i| start[i] - center[i]));
                        let axes = self.axes(center, UP, zero);
                        self.add(format!("CIRCLE('',#{axes},{})", number(radius)))
                    }
                    Curve::Spline => self.spline(&edge.points),
                };
                let [a, b] = edge.ends.map(|v| vertices[v]);
                self.add(format!("EDGE_CURVE('',#{a},#{b},#{curve},.T.)"))
            })
            .collect();
        let faces: Vec<usize> = body
            .faces
            .iter()
            .map(|face| {
                let surface = self.surface(&face.surface);
                let bounds: Vec<usize> = face
                    .bounds
                    .iter()
                    .enumerate()
                    .map(|(i, bound)| {
                        let ids: Vec<usize> = bound
                            .iter()
                            .map(|&(edge, forward)| {
                                let sense = if forward { ".T." } else { ".F." };
                                self.add(format!("ORIENTED_EDGE('',*,*,#{},{sense})", edges[edge]))
                            })
                            .collect();
                        let edge_loop = self.add(format!("EDGE_LOOP('',{})", refs(&ids)));
                        let kind = if i == 0 { "FACE_OUTER_BOUND" } else { "FACE_BOUND" };
                        self.add(format!("{kind}('',#{edge_loop},.T.)"))
                    })
                    .collect();
                let sense = if face.outward { ".T." } else { ".F." };
                self.add(format!("ADVANCED_FACE('',{},#{surface},{sense})", refs(&bounds)))
            })
            .collect();
        let shell = self.add(format!("CLOSED_SHELL('',{})", refs(&faces)));
        self.add(format!("MANIFOLD_SOLID_BREP({},#{shell})", quoted(name)))
    }

    /// Product with its shape; returns `(product definition, representation)`.
    fn product(&mut self, context: &Context, name: &str, representation: String) -> [usize; 2] {
        let name = quoted(name);
        let product = self.add(format!("PRODUCT({name},{name},'',(#{}))", context.product));
        self.add(format!("PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,(#{product}))"));
        let formation = self.add(format!("PRODUCT_DEFINITION_FORMATION('','',#{product})"));
        let definition = self.add(format!("PRODUCT_DEFINITION('design','',#{formation},#{})", context.definition));
        let shape = self.add(format!("PRODUCT_DEFINITION_SHAPE('','',#{definition})"));
        let representation = self.add(representation);
        self.add(format!("SHAPE_DEFINITION_REPRESENTATION(#{shape},#{representation})"));
        [definition, representation]
    }

    fn part(&mut self, context: &Context, name: &str, body: &Body) -> [usize; 2] {
        let solid = self.solid(name, body);
        self.product(context, name, format!("ADVANCED_BREP_SHAPE_REPRESENTATION({},(#{},#{solid}),#{})", quoted(name), context.origin, context.units))
    }

    fn finish(self, name: &str) -> String {
        format!(
            "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('Kraftburg'),'2;1');\nFILE_NAME({},'',(''),(''),'Kraftburg','Kraftburg','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN {{ 1 0 10303 214 1 1 1 1 }}'));\nENDSEC;\nDATA;\n{}ENDSEC;\nEND-ISO-10303-21;\n",
            quoted(name),
            self.text
        )
    }
}

struct Context {
    product: usize,
    definition: usize,
    units: usize,
    origin: usize,
}

impl Context {
    fn new(file: &mut File) -> Self {
        let application = file.add("APPLICATION_CONTEXT('core data for automotive mechanical design processes')");
        file.add(format!("APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#{application})"));
        let product = file.add(format!("PRODUCT_CONTEXT('',#{application},'mechanical')"));
        let definition = file.add(format!("PRODUCT_DEFINITION_CONTEXT('part definition',#{application},'design')"));
        let length = file.add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))");
        let angle = file.add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
        let solid = file.add("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())");
        let accuracy = file.add(format!("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-4),#{length},'distance_accuracy_value','')"));
        let units = file.add(format!(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{accuracy}))GLOBAL_UNIT_ASSIGNED_CONTEXT((#{length},#{angle},#{solid}))REPRESENTATION_CONTEXT('',''))"
        ));
        let origin = file.axes([0.0; 3], UP, RIGHT);
        Self { product, definition, units, origin }
    }
}

/// One part at the origin.
pub fn part(name: &str, body: &Body) -> String {
    let mut file = File::default();
    let context = Context::new(&mut file);
    file.part(&context, name, body);
    file.finish(name)
}

/// All parts in their places, each part defined once.
pub fn assembly(name: &str, parts: &[Part]) -> String {
    let mut file = File::default();
    let context = Context::new(&mut file);
    let mut uses: Vec<([usize; 2], usize, &str)> = Vec::new();
    for part in parts {
        let ids = file.part(&context, &part.name, &part.body);
        for Placement { axes, origin } in &part.places {
            let place = file.axes(*origin, axes[2], axes[0]);
            uses.push((ids, place, &part.name));
        }
    }
    let mut items = vec![context.origin];
    items.extend(uses.iter().map(|u| u.1));
    let [whole, whole_shape] = file.product(&context, name, format!("SHAPE_REPRESENTATION({},{},#{})", quoted(name), refs(&items), context.units));
    for (i, ([definition, shape], place, name)) in uses.into_iter().enumerate() {
        let name = quoted(name);
        let usage = file.add(format!("NEXT_ASSEMBLY_USAGE_OCCURRENCE('{}',{name},'',#{whole},#{definition},$)", i + 1));
        let usage_shape = file.add(format!("PRODUCT_DEFINITION_SHAPE('','',#{usage})"));
        let transform = file.add(format!("ITEM_DEFINED_TRANSFORMATION('','',#{},#{place})", context.origin));
        let relation = file.add(format!(
            "(REPRESENTATION_RELATIONSHIP('','',#{shape},#{whole_shape})REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{transform})SHAPE_REPRESENTATION_RELATIONSHIP())"
        ));
        file.add(format!("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{relation},#{usage_shape})"));
    }
    file.finish(name)
}
