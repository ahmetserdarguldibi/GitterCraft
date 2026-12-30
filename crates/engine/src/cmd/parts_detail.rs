//! Geometry choices shared by insertion and in-place reconstruction.
use super::*;
use cad_geom::machine::{self, Point, circle, ring};
use machine_elements::{DETAIL_KEY, DETAIL_LEVELS};

pub(crate) fn saved(s: &Session, comp: u64) -> &'static str {
    let v = s
        .doc
        .components
        .iter()
        .find(|c| c.id == comp)
        .and_then(|c| c.metadata.get(DETAIL_KEY))
        .and_then(|data| data.get("level"))
        .and_then(Value::as_str);
    DETAIL_LEVELS[machine_elements::detail_index(v)]
}

pub(crate) fn read(s: &Session, p: &Value, comp: Option<u64>, cmd: &str) -> Result<&'static str> {
    match p.get("detail") {
        None | Some(Value::Null) => Ok(comp.map_or("standard", |id| saved(s, id))),
        Some(v) => {
            DETAIL_LEVELS.into_iter().find(|key| v.as_str() == Some(*key)).ok_or_else(|| bad(cmd, "detail must be simplified, standard or detailed"))
        }
    }
}

pub(crate) fn save(s: &mut Session, comp: u64, level: &str) -> Result<()> {
    let c = s.doc_mut().components.iter_mut().find(|c| c.id == comp).ok_or_else(|| bad("detail", "missing component"))?;
    if level == "standard" {
        c.metadata.remove(DETAIL_KEY);
    } else {
        c.metadata.set(solidcraft_doc::metadata::Owner::Component, DETAIL_KEY, json!({"level":level})).map_err(|e| bad("detail", e.to_string()))?;
    }
    Ok(())
}

pub(super) fn threads(level: &str, requested: ThreadMode, sh: &Shape) -> ThreadMode {
    match level {
        "simplified" => ThreadMode::Cosmetic,
        "detailed" if modeled_turns("", sh).is_some() => ThreadMode::Modeled,
        _ => requested,
    }
}

pub(super) fn simple(s: &mut Session, family: &str, sh: &Shape, name: Option<&str>) -> Result<()> {
    use Element::*;
    let turn = |a, b, h| ring(a * 0.5, b * 0.5, 0., h);
    let blank = |s: &mut Session, a, b, h| revolve(s, &turn(a, b, h), "new", name);
    match *sh {
        Shape::Screw { d, len, head, .. } => {
            let (dia, z, k) = match head {
                Head::Dome { dk, k, .. } | Head::Round { dk, k, .. } => (dk, 0., k),
                Head::Countersunk { dk, k } => (dk, -k, 0.),
                Head::Hex { s, k } => (s * 2. / cad_geom::det::sqrt(3.), 0., k),
            };
            revolve_points(s, [(0., -len), (d / 2., -len), (d / 2., z), (dia / 2., z), (dia / 2., k), (0., k)], "new", name)
        }
        Shape::Shoulder { shoulder, len, thread, thread_length, head_diameter, head_height, .. } => {
            let tip = -len - thread_length;
            revolve(
                s,
                &[
                    (0., tip),
                    (thread / 2., tip),
                    (thread / 2., -len),
                    (shoulder / 2., -len),
                    (shoulder / 2., 0.),
                    (head_diameter / 2., 0.),
                    (head_diameter / 2., head_height),
                    (0., head_height),
                ],
                "new",
                name,
            )
        }
        Shape::Nut { d, s: af, m, .. } => blank(s, d, af * 2. / cad_geom::det::sqrt(3.), m),
        Shape::Rod { d, len, .. } => revolve(s, &ring(0., d / 2., -len, len), "new", name),
        Shape::SpringWasher { inner, outer, free_height, .. } => blank(s, inner, outer, free_height),
        Shape::Bearing { bore, outer, width, .. } | Shape::Catalogue(Bearing { bore, outer, width }) => blank(s, bore, outer, width),
        Shape::Catalogue(e) => match e {
            Disc { inner, outer, height, .. } => blank(s, inner, outer, height),
            Clip { free, radial, thickness, .. } => {
                revolve(s, &cad_geom::profile::sector_section(free, radial, thickness, family == "circlip_internal"), "new", name)
            }
            Belt { outside, width, depth, .. } => revolve(s, &cad_geom::profile::trapezoid_section(outside, width, depth, 0.), "new", name),
            Chain { pitch, span, depth, plate, .. } => link_plate(s, pitch, depth, 0., span + 2. * plate, name),
            Flange { bore, outer, length, .. } => blank(s, bore, outer, length),
            _ => build_element(s, family, e, name),
        },
        Shape::Ring { .. } => build_shape(s, family, sh, ThreadMode::Cosmetic, name),
    }
}

fn cylinder(s: &mut Session, (x, y): Point, z: f64, d: f64, h: f64, op: &str) -> Result<()> {
    run(s, "solid.cylinder", json!({"base":[x,y,z],"diameter":format!("{d} mm"),"height":format!("{h} mm"),"axis":[0,0,1],"operation":op}))?;
    Ok(())
}

fn link_plate(s: &mut Session, pitch: f64, depth: f64, z: f64, h: f64, name: Option<&str>) -> Result<()> {
    run(s, "sketch.create", json!({"plane":"XY","offset":format!("{z} mm")}))?;
    run(s, "sketch.slot.center_to_center", json!({"p0":[0,0],"p1":[pitch,0],"width":depth}))?;
    fix_all(s)?;
    run(s, "sketch.finish", json!({}))?;
    run(s, "solid.extrude", json!({"distance":format!("{h} mm"),"operation":"new","body_name":name}))?;
    Ok(())
}

pub(super) fn full(s: &mut Session, family: &str, size: &str, sh: &Shape, mode: ThreadMode, name: Option<&str>) -> Result<()> {
    use Element::*;
    match *sh {
        Shape::Bearing { bore, outer, width, .. } | Shape::Catalogue(Bearing { bore, outer, width }) => {
            bearing(s, family, size, bore, outer, width, name)
        }
        Shape::Catalogue(Belt { outside, datum, width, depth }) => {
            let [compression, tensile, cover] = machine::belt_layers(outside, datum, width, depth);
            revolve(s, &compression, "new", name)?;
            revolve(s, &tensile, "new", None)?;
            revolve(s, &cover, "new", None)?;
            Ok(())
        }
        Shape::Catalogue(Die { hole, rod, length }) => {
            let (points, turns, height) = machine::spring(hole, rod, length);
            run(s, "sketch.create", json!({"plane":"XZ"}))?;
            run(s, "sketch.line", json!({"points":points,"closed":true}))?;
            fix_all(s)?;
            let section = super::super::sketch_store::active(s).ok_or_else(|| bad("solid.coil", "missing section"))?;
            run(s, "sketch.finish", json!({}))?;
            run(
                s,
                "solid.coil",
                json!({"sketch":section,"axis":"Z","revolutions":turns,"height":format!("{height} mm"),"operation":"new","body_name":name}),
            )?;
            Ok(())
        }
        Shape::Catalogue(Clip { free, nominal, radial, thickness }) => {
            let internal = family == "circlip_internal";
            let hole = if nominal <= 25. {
                1.7
            } else if nominal <= 40. {
                2.
            } else {
                2.5
            };
            let eyes = machine::clip_eyes(free, radial, internal, hole);
            revolve_angle(s, &cad_geom::profile::sector_section(free, radial, thickness, internal), None, "new", name, "340 deg")?;
            for eye in eyes {
                cylinder(s, eye, 0., hole * 1.6, thickness, "join")?;
            }
            for eye in eyes {
                cylinder(s, eye, -1., hole, thickness + 2., "cut")?;
            }
            Ok(())
        }
        Shape::Catalogue(Chain { pitch, roller, span, pin, depth, plate }) => {
            let bush = pin + (roller - pin) * 0.44;
            link_plate(s, pitch, depth, 0., plate, name)?;
            link_plate(s, pitch, depth, plate + span, plate, None)?;
            let total = 2. * plate + span;
            for x in [0., pitch] {
                let p = (x, 0.);
                cylinder(s, p, -1., bush, total + 2., "cut")?;
                cylinder(s, p, plate, roller, span, "new")?;
                cylinder(s, p, plate, bush * 1.01, span, "cut")?;
                cylinder(s, p, 0., bush, total, "new")?;
                cylinder(s, p, -1., pin * 1.01, total + 2., "cut")?;
                cylinder(s, p, 0., pin, total, "new")?;
            }
            Ok(())
        }
        Shape::Catalogue(Flange { bore, hub, outer, length, flange }) => flanged(s, bore, hub, outer, length, flange, name),
        Shape::Catalogue(Sleeve { bore, outer, length }) => clamp(s, bore, outer, length, name),
        Shape::Screw { pitch: None, .. } | Shape::Nut { pitch: None, .. } if family.ends_with("_inch") => {
            let (_, _, p) = unified(size).ok_or_else(|| bad("parts.insert", "missing unified pitch"))?;
            let mut part = sh.clone();
            if let Shape::Screw { pitch, .. } | Shape::Nut { pitch, .. } = &mut part {
                *pitch = Some(p);
            }
            check_turns(family, &part, ThreadMode::Modeled).map_err(|e| bad("parts.insert", e))?;
            build_shape(s, family, &part, ThreadMode::Modeled, name)
        }
        _ => build_shape(s, family, sh, mode, name),
    }
}

fn bearing(s: &mut Session, family: &str, size: &str, bore: f64, outer: f64, width: f64, name: Option<&str>) -> Result<()> {
    let thrust = family == "thrust_bearing";
    let double = matches!(family, "spherical_bearing" | "self_aligning_bearing");
    let rollers = matches!(family, "cylindrical_bearing" | "spherical_bearing" | "tapered_bearing");
    let tapered = family == "tapered_bearing";
    let balls = if family == "bearing" { machine_elements::deep_groove_balls(size) } else { None };
    let layout = machine::rolling(bore, outer, width, double, thrust, balls);
    let (p, r, h) = (layout.pitch, layout.radius, layout.half_length);
    for high in [false, true] {
        let id = if high { None } else { name };
        if rollers {
            let sign = if high { 1. } else { -1. };
            let back = if high { outer / 2. } else { bore / 2. };
            let face = p + sign * r;
            let slope = if tapered { sign * r * 0.15 * width / (2. * h) } else { 0. };
            let mut section = vec![(back, 0.), (face - slope, 0.)];
            if high && !tapered {
                let ledge = face - 0.26 * r;
                let end = 0.09 * width;
                section = vec![(back, 0.), (ledge, 0.), (ledge, end), (face, end), (face, width - end), (ledge, width - end), (ledge, width)];
            } else {
                section.push((face + slope, width));
            }
            section.push((back, width));
            revolve(s, &section, "new", id)?;
        } else {
            let t = machine::track(&layout, bore, outer, width, thrust, high, family == "angular_bearing");
            let mut path = Vec::new();
            let mut last = t.start;
            for [start, through, end] in t.grooves {
                path.push(Seg::Line(vec![last, start]));
                path.push(Seg::Arc { through, end });
                last = end;
            }
            path.push(Seg::Line(vec![last, t.end, t.back[0], t.back[1]]));
            revolve_profile(s, &path, "new", id)?;
        }
    }
    for &z in &layout.rows {
        // Cut pockets before putting the rolling elements in the cage.
        let (a, b) = if thrust {
            (1.20 * r, 0.16 * r)
        } else if rollers {
            (0.16 * r, 1.16 * h)
        } else {
            (0.16 * r, 1.16 * r)
        };
        revolve(s, &ring(p - a, p + a, z - b, 2. * b), "new", None)?;
        for (x, y) in circle(p, layout.count) {
            if thrust {
                cylinder(s, (x, y), z - 0.25 * r, 2.04 * r, 0.5 * r, "cut")?;
            } else if rollers {
                let scale = 1. - 0.48 * r / p;
                let u = r * if tapered { 1.17 } else { 1.03 };
                let v = 1.03 * h;
                let plane = json!({"origin":[x*scale,y*scale,z],"x_dir":[-y/p,x/p,0],"y_dir":[0,0,1]});
                run(s, "sketch.create", json!({"plane":plane}))?;
                run(s, "sketch.line", json!({"points":[[-u,-v],[u,-v],[u,v],[-u,v]],"closed":true}))?;
                fix_all(s)?;
                run(s, "sketch.finish", json!({}))?;
                run(s, "solid.extrude", json!({"distance":format!("{} mm",0.9*r),"direction":"positive","operation":"cut"}))?;
            } else {
                let reach = 0.45 * r;
                let scale = 1. - reach / p;
                let d = 2.04 * r;
                run(
                    s,
                    "solid.cylinder",
                    json!({"diameter":format!("{d} mm"),"height":format!("{} mm",2.*reach),"axis":[x/p,y/p,0],"base":[x*scale,y*scale,z],"operation":"cut"}),
                )?;
            }
        }
        for (x, y) in circle(p, layout.count) {
            if tapered {
                run(
                    s,
                    "solid.cone",
                    json!({"base":[x,y,z-h],"axis":[0,0,1],"radius":format!("{} mm",0.85*r),"top_radius":format!("{} mm",1.15*r),"height":format!("{} mm",2.*h),"operation":"new"}),
                )?;
            } else if family == "spherical_bearing" {
                let plane = json!({"origin":[x,y,z],"x_dir":[x/p,y/p,0],"y_dir":[0,0,-1]});
                run(s, "sketch.create", json!({"plane":plane}))?;
                draw_loop(
                    s,
                    &[
                        Seg::Line(vec![(0., -h), (0.87 * r, -h)]),
                        Seg::Arc { through: (r, 0.), end: (0.87 * r, h) },
                        Seg::Line(vec![(0.87 * r, h), (0., h)]),
                    ],
                )?;
                fix_all(s)?;
                run(s, "sketch.finish", json!({}))?;
                run(s, "solid.revolve", json!({"axis":"y","operation":"new"}))?;
            } else if rollers {
                cylinder(s, (x, y), z - h, 2. * r, 2. * h, "new")?;
            } else {
                run(s, "solid.sphere", json!({"center":[x,y,z],"radius":format!("{r} mm"),"operation":"new"}))?;
            }
        }
    }
    Ok(())
}

fn flanged(s: &mut Session, bore: f64, hub: f64, outer: f64, length: f64, flange: f64, name: Option<&str>) -> Result<()> {
    let mid = length / 2.;
    let (a, b, c) = (bore / 2., hub / 2., outer / 2.);
    let (lo, hi) = (mid - flange, mid + flange);
    revolve(s, &[(a, 0.), (b, 0.), (b, lo), (c, lo), (c, mid), (a, mid)], "new", name)?;
    revolve(s, &[(a, length), (b, length), (b, hi), (c, hi), (c, mid), (a, mid)], "new", None)?;
    let (pcd, n) = match bore as u32 {
        25 | 30 => (90., 3),
        35 | 40 => (100., 3),
        45 | 50 => (125., 3),
        55 | 60 => (140., 4),
        70 => (160., 6),
        _ => (180., 8),
    };
    let (d, af, k, m) = if bore <= 50. { (11., 16., 6.4, 8.4) } else { (13., 18., 7.5, 10.8) };
    for pos in circle(pcd / 2., n) {
        cylinder(s, pos, lo - 1., d, 2. * flange + 2., "cut")?;
        for (z, height) in [(lo - k, k), (hi, m)] {
            run(s, "sketch.create", json!({"plane":"XY","offset":format!("{z} mm")}))?;
            run(s, "sketch.polygon.circumscribed", json!({"center":pos,"radius":af/2.,"sides":6}))?;
            fix_all(s)?;
            run(s, "sketch.finish", json!({}))?;
            run(s, "solid.extrude", json!({"distance":format!("{height} mm"),"operation":"new"}))?;
        }
        cylinder(s, pos, hi, d - 1., m + 1., "cut")?;
        cylinder(s, pos, lo, d, hi - lo, "new")?;
        cylinder(s, pos, hi, d - 1., m + 2., "new")?;
    }
    Ok(())
}

fn clamp(s: &mut Session, bore: f64, outer: f64, length: f64, name: Option<&str>) -> Result<()> {
    let section = ring(bore / 2., outer / 2., 0., length);
    revolve_angle(s, &section, None, "new", name, "180 deg")?;
    revolve_angle(s, &section.map(|(r, z)| (-r, z)), None, "new", None, "180 deg")?;
    let d = (outer - bore) * 0.14;
    for x in [-(outer + bore) / 4., (outer + bore) / 4.] {
        for z in [length * 0.25, length * 0.75] {
            let mut drill = |y: f64, diameter: f64, h: f64, op: &str| -> Result<()> {
                run(
                    s,
                    "solid.cylinder",
                    json!({"base":[x,y,z],"diameter":format!("{diameter} mm"),"height":format!("{h} mm"),"axis":[0,1,0],"operation":op}),
                )?;
                Ok(())
            };
            let seat = 0.18 * outer;
            drill(-outer, d * 1.04, 2. * outer, "cut")?;
            drill(seat, d * 1.92, outer, "cut")?;
            drill(-outer, d * 1.92, outer - seat, "cut")?;
            drill(-seat, d, 2. * seat, "new")?;
            drill(seat, 1.6 * d, d, "new")?;
            drill(-seat - d, 1.6 * d, d, "new")?;
        }
    }
    Ok(())
}
