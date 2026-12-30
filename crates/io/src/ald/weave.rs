//! Editable yarn settings from a saved geometry page.
use super::*;
use cad_geom::structures::network::{PATTERNS, layout::adaptive};

fn hundredths(value: &Value) -> Result<u16> {
    integer(&json!((number(value)? * 100.).round()))
}

fn interpolation(method: &Value) -> Result<u16> {
    match method.as_str() {
        Some("Linear") => Ok(0),
        Some("PCHIP") | None => Ok(1),
        Some("Cubic spline") => Ok(2),
        Some("B-spline") => Ok(3),
        _ => Err(bad("unknown Weave interpolation")),
    }
}

fn curve_controls(axis: &str, curve: &Value) -> Result<Vec<u16>> {
    let axis = ["X", "Y", "Z", "R", "theta", "latitude", "tube"].iter().position(|s| *s == axis).ok_or_else(|| bad("unknown Weave curve axis"))?;
    let mut controls = vec![axis as u16, interpolation(&curve["method"])?];
    let rows = list(&curve["rows"])?;
    if !(2..=101).contains(&rows.len()) {
        return Err(bad("invalid Weave density curve length"));
    }
    for row in rows {
        let [x, y] = list(row)? else {
            return Err(bad("expected Weave curve position and weight"));
        };
        controls.extend([hundredths(x)?, hundredths(y)?]);
    }
    Ok(controls)
}

fn mode(name: &str) -> Result<u16> {
    match name {
        "Open" => Ok(0),
        "Radial" => Ok(1),
        "Auto" => Ok(255),
        _ => PATTERNS
            .iter()
            .position(|s| *s == name && name != "Gitterburg.Weave/1")
            .map(|i| i as u16 + 2)
            .ok_or_else(|| bad("unknown Weave face mode")),
    }
}

fn surfaces(w: &Value, shape: &str, pattern: &str, suppressed: bool, divisions: [u16; 3], recipe: &mut Recipe) -> Result<()> {
    let advanced = &w["advanced"][shape];
    let box_grid = matches!(shape, "Cube" | "Box");
    if !suppressed {
        if shape == "Sphere" && !advanced["polar"].is_null() {
            let [a, b] = list(&advanced["polar"])? else {
                return Err(bad("expected two pole angles"));
            };
            let controls = [hundredths(a)?, hundredths(b)?];
            if controls != [0; 2] {
                recipe.modifiers.push(json!({"pattern":"Pole angles","controls":controls}));
            }
        }
        if box_grid && !advanced["sides"].is_null() {
            let sides = list(&advanced["sides"])?;
            if sides.len() != 4 {
                return Err(bad("expected four wall modes"));
            }
            let controls = sides.iter().map(|v| mode(text(v)?)).collect::<Result<Vec<_>>>()?;
            if controls != [255; 4] {
                recipe.modifiers.push(json!({"pattern":"Box sides","controls":controls}));
            }
        }
    }
    let count = match shape {
        "Cylinder" | "Box" | "Cube" | "Hyperboloid" | "Spline" => 2,
        "Cone" => 1,
        _ => 0,
    };
    let [u, v, _] = divisions;
    for side in 0..count {
        let name = if suppressed { "Auto" } else { w["caps"][shape].get(side).map(text).transpose()?.unwrap_or("Auto") };
        let actual = match name {
            "Auto" if shape == "Spline" => "Open",
            "Auto" if box_grid || pattern == "Nodes" => pattern,
            "Auto" => "Radial",
            other => other,
        };
        let code = mode(actual)?;
        let mut counts = [0, 0];
        let mut hole = 0.;
        if !suppressed
            && actual != "Open"
            && let Some(row) = w["surface_spacing"][shape]["rows"].get(side)
        {
            let [body, a, b, h] = list(row)? else {
                return Err(bad("invalid surface spacing"));
            };
            if !box_grid {
                hole = number(h)?;
            }
            if body == false {
                counts = [integer(a)?, integer(b)?];
            } else if hole != 0. {
                counts = [u, v];
            }
            if box_grid && counts == [u, v] {
                counts = [0, 0];
            }
        }
        if !(box_grid && name == "Auto" && counts == [0; 2]) {
            recipe.modifiers.push(json!({"pattern":"Cap pattern","controls":[side,code,counts[0],counts[1]],"gap":hole}));
        }
    }
    Ok(())
}

pub(super) fn weave(w: &Value) -> Result<Recipe> {
    let [shape, layout, x, y, z, u, v, third, _] = list(&w["fields"])? else {
        return Err(bad("expected nine saved Weave fields"));
    };
    let shape =
        catalog(shape, &["Sphere", "Cylinder", "Cube", "Box", "Torus", "Cone", "Capsule", "Hyperboloid", "Superellipsoid", "Spline", "Wrap"])?;
    let pattern = catalog(
        layout,
        &[
            "Grid",
            "Cross",
            "Nodes",
            "Woven",
            "Twill",
            "Basket",
            "Chevron",
            "Spiral R",
            "Spiral L",
            "Triangles",
            "Custom",
            "Reverse Woven",
            "Adaptive Helix",
        ],
    )?;
    let profile = match shape {
        "Cube" => "Box",
        "Spline" | "Wrap" => "Cylinder",
        other => other,
    };
    let size = cad_geom::structures::voxel::weave_envelope(shape, [number(x)?, number(y)?, number(z)?]);
    let volume = shape == "Cylinder" && w["cylinder"]["volume"] == true;
    let body = shape != "Cylinder" || w["cylinder"]["wall"] != false || w["caps"][shape] == json!(["Open", "Open"]);
    let advanced = &w["advanced"][shape];
    let mut divisions = [integer(u)?, integer(v)?, integer(third)?];
    let mut curves = Vec::new();
    let mut enabled_bands = Vec::new();
    let s = &w["solid"];
    let width = at(s, "width", 2.)?;
    let depth = at(s, "depth", 1.5)?;
    let (section, thickness, wire_width) = match s.get("section").and_then(Value::as_str).unwrap_or("Circle") {
        "Circle" => ("Round", width, 0.),
        "Square" => ("Rectangle", width, width),
        "Rectangle" => ("Rectangle", depth, width),
        "Ellipse" => ("Ellipse", depth, width),
        _ => return Err(bad("unknown yarn section")),
    };
    let wall = if s["hollow"] == true { at(s, "wall", 0.5)? } else { 0. };
    let mut rows = divisions[1];
    if rows > 0 && matches!(shape, "Torus" | "Capsule") {
        rows = rows.max(4);
    }
    divisions[1] = rows;
    let mut recipe = Recipe {
        carrier: Carrier::Box,
        size,
        command: "structure.network",
        params: json!({"pattern":pattern,"profile":profile,"columns":integer(u)?,"rows":rows,"pitch":6,
          "section":section,"thickness":thickness,"wire_width":wire_width,"wall":wall,"sampling":at(s,"mesh_mm",0.)?,
          "gradient":at(s,"top",100.)?-100.}),
        modifiers: vec![],
        warnings: vec!["Weave uses host crossing paths and cap layouts. Review local edits, guide interpolation and thickness before export.".into()],
    };
    let joint = at(s, "joint", 0.)?;
    if !(0.0..=10000.).contains(&joint) {
        return Err(bad("invalid joint diameter"));
    }
    if joint > 0. {
        recipe.modifiers.push(json!({"pattern":"Joint diameter","gap":joint}));
    }
    let suppressed = |tool: &str| w["workbench"]["suppressed"].as_array().is_some_and(|v| v.iter().any(|s| s == tool));
    let options = &w["weaving"][shape];
    let lift = at(options, "lift", if shape == "Wrap" { 6. } else { 9. })?;
    recipe.params["level"] = json!(lift);

    match shape {
        "Hyperboloid" => recipe.modifiers.push(json!({"pattern":"Waist","level":at(options,"waist",55.)?})),
        "Superellipsoid" => recipe.modifiers.push(json!({"pattern":"Exponent","level":at(options,"exponent",0.65)?})),
        _ => {}
    }
    if !suppressed("thickness") {
        if let Some(settings) = advanced["thickness"]["curves"].as_object() {
            for (axis, curve) in settings {
                if curve["enabled"] != true {
                    continue;
                }
                if !matches!(axis.as_str(), "Z" | "R" | "theta") {
                    return Err(bad("invalid thickness axis"));
                }
                let controls = curve_controls(axis, curve)?;
                recipe.modifiers.push(json!({"pattern":"Thickness curve","controls":controls}));
            }
        }
        if !advanced["tips"].is_null() {
            let [a, b] = list(&advanced["tips"])? else {
                return Err(bad("invalid tip ratios"));
            };
            let tips = [integer(&json!(number(a)?.round()))?, integer(&json!(number(b)?.round()))?];
            if !tips.iter().all(|v| (10..=400).contains(v)) {
                return Err(bad("invalid tip ratios"));
            }
            if tips != [100, 100] {
                recipe.modifiers.push(json!({"pattern":"Tip ratios","controls":tips}));
            }
        }
        if !advanced["limits"].is_null() {
            let [a, b] = list(&advanced["limits"])? else {
                return Err(bad("invalid thickness limits"));
            };
            let (lo, hi) = (number(a)?, number(b)?);
            if !(0.0001..=10000.).contains(&lo) || !(lo..=10000.).contains(&hi) {
                return Err(bad("invalid thickness limits"));
            }
            if [lo, hi] != [0.0001, 10000.] {
                recipe.modifiers.push(json!({"pattern":"Thickness limits","offset_u":lo,"offset_v":hi}));
            }
        }
    }
    let dist = &w["density"][shape];
    if !suppressed("density") && !dist.is_null() {
        let mode = match dist["mode"].as_str() {
            None | Some("Uniform") => 0,
            Some("Arc length") => 1,
            Some("Adaptive") => 2,
            _ => return Err(bad("unknown spacing mode")),
        };
        if mode != 0 {
            recipe.modifiers.push(json!({"pattern":"Density mode","level":mode}));
        }
        if let Some(bands) = dist["bands"].as_array() {
            if bands.len() > 16 {
                return Err(bad("too many density bands"));
            }
            for row in bands {
                let [start, end, lo, hi, centre, width, on] = list(row)? else { return Err(bad("invalid density band")) };
                if on == false {
                    continue;
                }
                let values = [number(start)?, number(end)?, number(lo)? * 100., number(hi)? * 100., number(centre)?, number(width)?];
                let controls = values.into_iter().map(|v| integer(&json!(v.round()))).collect::<Result<Vec<_>>>()?;
                recipe.modifiers.push(json!({"pattern":"Density band","controls":controls}));
                enabled_bands.push(controls.try_into().map_err(|_| bad("invalid Weave density band"))?);
            }
        }
        if let Some(settings) = dist["curves"].as_object() {
            for (axis, curve) in settings {
                if curve["enabled"] == false {
                    continue;
                }
                let controls = curve_controls(axis, curve)?;
                recipe.modifiers.push(json!({"pattern":"Density curve","controls":controls}));
                curves.push(controls);
            }
        }
    }
    if !suppressed("density") && advanced["adaptive"] == true {
        let (adapted, rings) = adaptive(shape, divisions, &curves, &enabled_bands, volume, body).map_err(bad)?;
        divisions = adapted;
        recipe.params["columns"] = json!(divisions[0]);
        recipe.params["rows"] = json!(divisions[1]);
        if !rings.is_empty() {
            recipe.modifiers.push(json!({"pattern":"Ring counts","controls":rings}));
        }
    }
    if profile == "Box" {
        recipe.params["controls"] = json!([divisions[2]]);
    }
    if let Some(bits) = w["weaving"][shape].get("tile") {
        let bits = list(bits)?;
        if bits.len() != 16 || bits.iter().any(|b| b != 0 && b != 1) {
            return Err(bad("invalid repeat tile"));
        }
        let mask = bits.iter().enumerate().fold(0u16, |acc, (i, b)| if b == 1 { acc | (1 << i) } else { acc });
        recipe.params["tile"] = json!(mask);
    }
    if shape == "Wrap" {
        let wrap = &w["wrap"];
        if wrap["scan_on"] == true {
            return Err(bad("use the sampled network export for scanned wraps"));
        }
        let sweep = at(wrap, "sweep", 280.)?;
        let upper = at(wrap, "upper", 280.)?;
        let controls = [
            integer(&json!(((at(wrap, "start", 40.)? + 360.) * 10.).round()))?,
            integer(&json!((upper * 10.).round()))?,
            integer(&json!(((at(wrap, "twist", 0.)? + 180.) * 10.).round()))?,
            u16::from(wrap["symmetric"] != false),
        ];
        recipe.modifiers.push(json!({"pattern":"Wrap angle","angle":format!("{sweep} deg"),"controls":controls}));
        if wrap["rails"] == true && sweep.min(upper) < 360. {
            recipe.modifiers.push(json!({"pattern":"Side rails"}));
        }
        if wrap["rim"] == true {
            recipe.modifiers.push(json!({"pattern":"End rings"}));
        }
        if wrap["cut"] == true {
            let tool = if wrap["oval"] == false { "Rectangular window" } else { "Oval window" };
            let controls = ["across", "along", "width", "height"].map(|k| integer(&wrap[k])).into_iter().collect::<Result<Vec<_>>>()?;
            recipe.modifiers.push(json!({"pattern":tool,"controls":controls}));
        }
        if wrap["straps"] == true {
            recipe.modifiers.push(json!({"pattern":"Strap loops","level":at(wrap,"count",2.)?,
                "pitch":at(wrap,"length",20.)?,"thickness":at(wrap,"rise",6.)?}));
        }
        let offset = at(wrap, "offset", 0.)?;
        if offset > 0. {
            recipe.modifiers.push(json!({"pattern":"Clearance","offset_u":offset}));
        }
    } else if !volume {
        surfaces(w, shape, pattern, suppressed("surfaces"), divisions, &mut recipe)?;
    }
    if volume || !body {
        let depth = if volume { divisions[2] } else { 0 };
        if volume && depth == 0 {
            return Err(bad("expected a positive cylinder layer count"));
        }
        recipe.modifiers.push(json!({"pattern":"Cylinder layers","controls":[u16::from(body),depth]}));
    }
    let p = &w["profiles"][shape];
    if !suppressed("profile") {
        if let Some(rows) = p["sections"].as_array() {
            if !(2..=101).contains(&rows.len()) {
                return Err(bad("invalid spline section count"));
            }
            let mut controls = vec![u16::MAX, interpolation(&p["method"])?];
            let mut edited = false;
            for row in rows {
                let [h, x, y, angle] = list(row)? else {
                    return Err(bad("invalid spline section"));
                };
                let x = hundredths(x)?;
                let y = hundredths(y)?;
                let angle = integer(&json!((7200. + 10. * number(angle)?).round()))?;
                edited |= [x, y, angle] != [10000, 10000, 7200];
                controls.extend([hundredths(h)?, x, y, angle]);
            }
            if edited {
                recipe.modifiers.push(json!({"pattern":"Spline profile","controls":controls}));
            }
        }
        if let Some(rows) = p["axis"].as_array() {
            if !(2..=101).contains(&rows.len()) {
                return Err(bad("invalid guide station count"));
            }
            for axis in 0..=1 {
                let mut controls = vec![65534, axis];
                let mut edited = false;
                for row in rows {
                    let [h, x, y] = list(row)? else {
                        return Err(bad("invalid guide station"));
                    };
                    let delta = number(if axis == 0 { x } else { y })?;
                    if delta.abs() > 10000. {
                        return Err(bad("invalid guide displacement"));
                    }
                    edited |= delta != 0.;
                    let offset = ((delta + 10000.) * 10000.).round() as u32;
                    controls.extend([hundredths(h)?, (offset / 10000) as u16, (offset % 10000) as u16]);
                }
                if edited {
                    recipe.modifiers.push(json!({"pattern":"Spline profile","controls":controls}));
                }
            }
        }
    }
    if let Some(changes) = p["stack"].as_array().filter(|_| !suppressed("deform")) {
        if changes.len() > 24 {
            return Err(bad("too many deformations"));
        }
        for row in changes {
            let [kind, amount, start, end, enabled] = list(row)? else {
                return Err(bad("invalid deformation"));
            };
            if enabled == false {
                continue;
            }
            let amount = number(amount)?;
            let key = match text(kind)? {
                "Bend" | "Twist" => "angle",
                "Wave" => "offset_u",
                "Bulge" | "Pinch" | "Taper" => "level",
                _ => return Err(bad("unknown deformation")),
            };
            let mut params = json!({"pattern":kind,"start":number(start)?,"end":number(end)?});
            params[key] = if key == "angle" { json!(format!("{amount} deg")) } else { json!(amount) };
            recipe.modifiers.push(params);
        }
    }
    Ok(recipe)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn voxel_weave_import_preserves_adaptive_layers_and_ranges() {
        let r = weave(&json!({
            "fields":[1,3,12,12,18,8,4,2,0],
            "advanced":{"Cylinder":{"adaptive":true,"tips":[80,120],"limits":[0.2,2.],
                "thickness":{"curves":{"R":{"method":"Linear","rows":[[0,1],[100,2]],"enabled":true}}}}},
            "density":{"Cylinder":{"curves":{"Z":{"method":"Linear","rows":[[0,1],[100,3]],"enabled":true}}}},
            "profiles":{"Cylinder":{"sections":[[0,100,100,0],[100,125,70,90]],"stack":[["Twist",30,20,75,true]]}},
            "cylinder":{"volume":true,"wall":false}
        }))
        .unwrap();
        assert_eq!(r.params["rows"], 8);
        let find = |name: &str| r.modifiers.iter().find(|m| m["pattern"] == name).unwrap();
        assert_eq!(find("Thickness curve")["controls"], json!([3, 0, 0, 100, 10000, 200]));
        assert_eq!(find("Tip ratios")["controls"], json!([80, 120]));
        assert_eq!(find("Thickness limits")["offset_u"], 0.2);
        assert_eq!(find("Ring counts")["controls"], json!([8, 6, 7, 7, 8, 8, 9, 9, 8]));
        assert_eq!(find("Cylinder layers")["controls"], json!([0, 2]));
        assert_eq!(find("Twist")["angle"], "30 deg");
        assert_eq!(find("Twist")["start"], 20.);
        assert_eq!(find("Spline profile")["controls"], json!([65535, 1, 0, 10000, 10000, 7200, 10000, 12500, 7000, 8100]));
        assert!(!r.modifiers.iter().any(|m| m["pattern"] == "Cap pattern"));
    }

    #[test]
    fn voxel_weave_import_keeps_signed_guide_offsets() {
        let r = weave(&json!({"fields":[0,3,12,12,18,8,4,2,0],
            "profiles":{"Sphere":{"axis":[[0,-1.25,0],[50,0,0],[100,2.75,0]]}}}))
        .unwrap();
        assert_eq!(r.modifiers[0]["controls"], json!([65534, 0, 0, 9998, 7500, 5000, 10000, 0, 10000, 10002, 7500]));
    }

    #[test]
    fn voxel_weave_import_preserves_cap_hole_and_modes() {
        let r = weave(&json!({"fields":[1,3,12,12,18,8,4,2,0],
            "caps":{"Cylinder":["Open","Twill"]},
            "surface_spacing":{"Cylinder":{"rows":[[true,8,4,0],[false,7,3,2.5]]}},
            "cylinder":{"volume":false,"wall":false}}))
        .unwrap();
        assert_eq!(r.modifiers[0]["controls"], json!([0, 0, 0, 0]));
        assert_eq!(r.modifiers[1]["controls"], json!([1, 5, 7, 3]));
        assert_eq!(r.modifiers[1]["gap"], 2.5);
        assert_eq!(r.modifiers[2]["pattern"], "Cylinder layers");
    }
}
