//! Editable generators for grouped fields and sampled minimal surfaces.
use super::*;

pub(super) fn shell(page: &Page<'_>, carrier: Carrier, size: [f64; 3]) -> Result<Recipe> {
    let mut warnings = Vec::new();
    let mut params = json!({"pattern":"Gyroid","pitch":1.,"thickness":page.option("thickness",0.12)?});
    if page.mode == "Equation" {
        params["phase"] = json!("Negative");
    } else {
        // Saved Weierstrass thickness is the cutoff applied to an unsigned
        // distance. The host thickness is the full width across both sides.
        let width = 2. * page.option("thickness", 0.12)?;
        params["thickness"] = json!(width);
        params["pitch"] = json!((width * 2.).max(1.));
    }
    let modifier = if page.mode == "Equation" && page.item("type").is_some_and(|v| v == "RBF") {
        json!({"pattern":"RBF field","pitch":page.option("rbf_sigma",1.)?,"level":page.option("rbf_level",0.18)?})
    } else if page.mode == "Equation" {
        let equation = text(page.field("Equation_custom_eq")?)?.trim().replace("**", "^").replace("np.", "");
        if equation.len() > 256 || equation.is_empty() {
            return Err(bad("expected a field expression up to 256 bytes"));
        }
        params["pitch"] = json!(page.option("cell", 1.)?);
        if page.item("type").is_some_and(|v| v == "Discrete" || v == "Parametric") {
            return Err(bad("only implicit and RBF equations are supported"));
        }
        warnings.push("Check the custom expression in the periodic x,y,z cell in radians. Only supported scalar expressions can be replayed.".into());
        json!({"pattern":"Angular field","equation":equation.replace('X',"x").replace('Y',"y").replace('Z',"z")})
    } else {
        let parametric = page.mode == "Weierstrass Parametric";
        let surface = match page.item("surface").and_then(Value::as_str).unwrap_or("Enneper") {
            "Enneper" => 0,
            "Catenoid" => 1,
            "Helicoid" => 2,
            _ => return Err(bad("unknown Weierstrass surface")),
        };
        let count = |key: &str, default| integer(&json!(page.option(key, default)?));
        let mut data = json!({"pattern":if parametric{"Parametric surface"}else{"Implicit surface"},
            "pitch":page.option(if parametric{"scale"}else{"a"},1.)?,
            "controls":[surface,count("repeat_count_x",1.)?,count("repeat_count_y",1.)?,count("repeat_count_z",1.)?,count("samples",48.)?]});
        if parametric {
            data["offset_u"] = json!(page.option("umin", -1.5)?);
            data["offset_v"] = json!(page.option("umax", 1.5)?);
        } else if page.item("custom_eq").is_some() {
            warnings.push("The selected analytic surface is used. Review any manual changes to the implicit equation.".into());
        }
        data
    };
    Ok(Recipe { carrier, size, params, command: "structure.tpms", modifiers: vec![modifier], warnings })
}

fn material(name: &str) -> Result<(&'static str, &'static str)> {
    for (family, command) in [("tpms", "structure.tpms"), ("truss", "structure.truss"), ("porous", "structure.porous")] {
        if let Ok(label) = pattern_for(family, name) {
            return Ok((label, command));
        }
    }
    Err(bad(&format!("unknown region material {}", name.chars().take(80).collect::<String>())))
}
fn ratio(v: f64) -> Result<u16> {
    if !(0.0..=100.).contains(&v) {
        return Err(bad("weight must be in 0–100%"));
    }
    Ok((v * 100.).round() as u16)
}
fn region(name: &str, pitch: f64, density: f64, lo: f64, hi: f64, controls: Value) -> Result<Value> {
    let (pattern, _) = material(name)?;
    if !(pitch > 0. && density > 0. && density < 100. && lo >= 0. && lo < hi && hi <= 1.) {
        return Err(bad("invalid region dimensions, density or transition limits"));
    }
    Ok(json!({"pattern":"Material region","blend":pattern,"pitch":pitch,"level":density,"start":100.*lo,"end":100.*hi,"controls":controls}))
}

pub(super) fn assembly(state: &Value, page: &Page<'_>, carrier: Carrier, size: [f64; 3]) -> Result<Recipe> {
    let mut modifiers = Vec::new();
    let mut warnings = vec!["Region thresholds are calibrated independently on the host grid. Check intermediate blends and transitions.".into()];
    let read = |key: &str, default| page.get(key).map_or(Ok(default), number);
    let (base, pitch, density, axis) = if matches!(page.mode, "Morph" | "Gyroid-Diamond Morphing") {
        let name = text(page.field("morph_material_1")?)?;
        let pitch = page.option("cell", 1.)?;
        let density = read("morph_density", 30.)?;
        let fixed = page.get("morph_blend_mode").is_some_and(|v| v == "Fixed blend" || v == 1);
        let controls = if fixed { json!([4, ratio(read("morph_blend_ratio", 50.)?)?]) } else { json!([1]) };
        let (lo, hi) = if fixed { (0., 1.) } else { (read("morph_start", 0.)?, read("morph_end", 1.)?) };
        let mut second = region(text(page.field("morph_material_2")?)?, pitch, density, lo, hi, controls)?;
        if page.get("morph_phase_enabled").is_some_and(|v| v == true) {
            let shift = |axis: &str| read(&format!("morph_phase_{axis}"), 0.).map(|x| pitch * x / 100.);
            let mut offset = json!({"offset_u":shift("x")?,"offset_v":shift("y")?,"gap":shift("z")?});
            if page.get("morph_phase_target").is_some_and(|v| v == 0 || v.as_str().is_some_and(|s| s.ends_with('1'))) {
                offset["pattern"] = json!("Phase shift");
                for (key, axis) in [("offset_u", "x"), ("offset_v", "y"), ("gap", "z")] {
                    offset[key] = json!(-shift(axis)?);
                }
                modifiers.push(offset);
                for (key, axis) in [("offset_u", "x"), ("offset_v", "y"), ("gap", "z")] {
                    second[key] = json!(-shift(axis)?);
                }
            } else {
                for key in ["offset_u", "offset_v", "gap"] {
                    second[key] = offset[key].take();
                }
            }
        }
        modifiers.push(second);
        if let Some(third) = page.get("morph_material_3").and_then(Value::as_str).filter(|s| !matches!(*s, "None" | "")) {
            modifiers.push(region(third, pitch, density, 0., 1., json!([4, ratio(read("morph_third_ratio", 25.)?)?]))?);
        }
        warnings.push("Morph uses field weights and smooth transitions. Review variant, phase modulation and local thickness.".into());
        (name, pitch, density, page.get("morph_axis").and_then(Value::as_str).unwrap_or("Z"))
    } else {
        let hybrid = page.mode == "Hybrid";
        let saved = &state["fusion_sequential_states"][page.mode];
        let regions = list(if hybrid { &state["hybrid_regions"] } else { &saved["regions"] })?;
        let merges = list(if hybrid { &state["hybrid_merge_regions"] } else { &saved["merge_regions"] })?;
        let Some((first, rest)) = regions.split_first() else { return Err(bad("missing regions")) };
        if rest.is_empty() || regions.len() > 16 || rest.len() != merges.len() {
            return Err(bad("expected 2–16 regions with one transition per pair"));
        }
        let pitch = at(first, "cell", read("hy_cell", 1.)?)?;
        let axis = if hybrid { page.get("hy_axis") } else { page.item("axis") }.and_then(Value::as_str).unwrap_or("Z");
        let length = match axis {
            "X" => size[0],
            "Y" => size[1],
            _ => size[2],
        };
        let mut previous = 0.;
        for (i, (r, m)) in rest.iter().zip(merges).enumerate() {
            let options = &m["parameters"];
            let center = m.get("boundary_position").filter(|v| !v.is_null()).map_or(Ok((i + 1) as f64 / regions.len() as f64), number)?;
            if !(previous < center && center < 1.) {
                return Err(bad("region boundaries must increase between 0 and 1"));
            }
            previous = center;
            let width = at(options, "width", at(options, "transition_width", 1. / regions.len() as f64)?)?.max(0.00001);
            let code = match text(&m["method"])? {
                "Linear Interpolation (Lerp)" => 0,
                "Hermite Interpolation / Smoothstep" => 1,
                "Raised Cosine Transition" => 2,
                "Nothing" | "Masking / Spatial Partitioning" => 3,
                "Wendland C2 Compact Blend" => 8,
                method => {
                    warnings.push(format!("Review {}. A smooth transition was substituted.", method.chars().take(80).collect::<String>()));
                    1
                }
            };
            let mut lo = (center - 0.5 * width).max(0.);
            let mut hi = (center + 0.5 * width).min(1.);
            if m["interphase_enabled"] == true {
                let half = number(&m["interphase_thickness"])? / (2. * length);
                if !(0. < half && half < center && half < 1. - center) {
                    return Err(bad("invalid interphase thickness"));
                }
                let name = text(&m["interphase_structure"])?;
                let a = center - half;
                let b = center + half;
                let eps = half.min(0.0001);
                modifiers.push(region(name, at(m, "interphase_cell", pitch)?, at(m, "interphase_density", 30.)?, a - eps, a + eps, json!([3]))?);
                lo = b - eps;
                hi = b + eps;
            }
            modifiers.push(region(text(&r["tpms"])?, at(r, "cell", pitch)?, number(&r["density"])?, lo, hi, json!([code]))?);
        }
        (text(&first["tpms"])?, pitch, number(&first["density"])?, axis)
    };
    let (pattern, command) = material(base)?;
    if command == "structure.porous" {
        return Err(bad("a porous primary region needs a generated field"));
    }
    Ok(Recipe {
        carrier,
        size,
        command,
        params: json!({"pattern":pattern,"pitch":pitch,"thickness":pitch/6.,"density":density,"axis":axis}),
        modifiers,
        warnings,
    })
}
