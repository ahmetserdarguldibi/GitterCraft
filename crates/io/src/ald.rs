//! Read the saved active geometry page in a Gitterburg version 5 project.
//! A project stores editor state, not evaluated mesh data. No referenced
//! paths are opened. Custom fields go through the bounded scalar expression evaluator.

use super::{IoError, Result};
use serde_json::{Value, json};

/// Built-in carrier generated before the first structure.
pub enum Carrier {
    Box,
    Cylinder,
    Sphere,
}

/// A new body and its successive, independently editable structure features.
pub struct Recipe {
    pub carrier: Carrier,
    /// Carrier size, in mm.
    pub size: [f64; 3],
    /// Primary operation, limited to built-in generators.
    pub command: &'static str,
    /// Numeric options and the catalog pattern.
    pub params: Value,
    /// Ordered changes to the first structure.
    pub modifiers: Vec<Value>,
    /// Differences that should be reviewed in the newly created design.
    pub warnings: Vec<String>,
}

fn bad(why: &str) -> IoError {
    IoError::Invalid(format!("Gitterburg project: {why}"))
}
fn number(v: &Value) -> Result<f64> {
    v.as_f64()
        .or_else(|| v.as_str()?.trim().replace(',', ".").parse::<f64>().ok())
        .filter(|x| x.is_finite() && x.abs() <= 1e6)
        .ok_or_else(|| bad("missing or invalid numeric parameter"))
}
fn integer(v: &Value) -> Result<u16> {
    let n = number(v)?;
    if !(0.0..=65535.).contains(&n) || n.fract() != 0. {
        return Err(bad("expected an integer count"));
    }
    Ok(n as u16)
}
fn text(v: &Value) -> Result<&str> {
    v.as_str().ok_or_else(|| bad("missing or invalid option"))
}
fn list(v: &Value) -> Result<&[Value]> {
    v.as_array().map(Vec::as_slice).ok_or_else(|| bad("missing or invalid list"))
}
fn at(v: &Value, key: &str, fallback: f64) -> Result<f64> {
    v.get(key).filter(|x| !x.is_null()).map_or(Ok(fallback), number)
}
fn catalog<'a>(id: &Value, choices: &'a [&str]) -> Result<&'a str> {
    choices.get(usize::from(integer(id)?)).copied().ok_or_else(|| bad("unknown Weave index"))
}

mod materials;
mod weave;
use weave::weave;

fn pattern_for(family: &str, name: &str) -> Result<&'static str> {
    cad_geom::structures::patterns(family)
        .into_iter()
        .find(|label| label.eq_ignore_ascii_case(name))
        .ok_or_else(|| bad(&format!("unsupported {family} pattern. Export a generated mesh for this page")))
}

fn thickness(name: &str, pitch: f64, percent: f64) -> Result<f64> {
    cad_geom::structures::voxel::import_thickness(name, pitch, percent).map_err(bad)
}

struct Page<'a> {
    saved: &'a Value,
    inputs: &'a Value,
    mode: &'a str,
}
impl Page<'_> {
    fn get(&self, key: &str) -> Option<&Value> {
        self.saved.get(key).or_else(|| self.inputs.get(key)).filter(|v| !v.is_null())
    }
    fn field(&self, key: &str) -> Result<&Value> {
        self.get(key).ok_or_else(|| bad(&format!("missing {key}")))
    }
    fn item(&self, suffix: &str) -> Option<&Value> {
        self.get(&format!("{}_{suffix}", self.mode))
    }
    fn length(&self, key: &str) -> Result<f64> {
        number(self.field(key)?)
    }
    fn option(&self, suffix: &str, fallback: f64) -> Result<f64> {
        self.item(suffix).map_or(Ok(fallback), number)
    }
    fn porous(&self, carrier: Carrier, size: [f64; 3]) -> Result<Recipe> {
        let mut pattern = pattern_for("porous", self.mode)?;
        let density = if pattern == "Stochastic Reconstruction" { 100. - self.option("target_porosity", 70.)? } else { self.option("dens", 30.)? };
        let mut settings = None;
        let (pitch, wall) = if matches!(pattern, "Voronoi Cell" | "Advanced Voronoi" | "Stochastic Foam") {
            if pattern == "Advanced Voronoi" {
                let yes = |s: &str| self.item(&format!("{s}_voronoi")).or_else(|| self.item(s)).is_none_or(|v| v == true);
                pattern = match (yes("weighted"), yes("centroidal")) {
                    (true, false) => "Weighted Voronoi",
                    (false, true) => "Centroidal Voronoi",
                    (false, false) => "Voronoi Cell",
                    _ => pattern,
                };
            }
            let pitch = self.option("cell", 1.)?;
            let wall = if let Some(v) = self
                .item("field_thickness")
                .filter(|_| self.item("dens").is_none() || self.item("thickness_control_mode").is_some_and(|v| v == "thickness"))
            {
                number(v)?
            } else {
                let (count, smooth, weight) = if pattern == "Stochastic Foam" {
                    (60., self.option("foam_sigma", 1.6)?, 0.)
                } else {
                    (self.option("seed_count", 24.)?, self.option("centroidal_iterations", 2.)?.max(0.1), self.option("weight_scale", 0.35)?)
                };
                settings = Some([
                    integer(&json!(self.option("random_seed", 42.)?))?,
                    integer(&json!(count))?,
                    integer(&json!(density.round()))?,
                    integer(&json!((smooth * 100.).round()))?,
                    integer(&json!(self.option("grid_size", 32.)?))?,
                    integer(&json!(32768. + (1000. * weight).round()))?,
                ]);
                pitch / 4.
            };
            (pitch, wall)
        } else {
            let iterations = match pattern {
                "Reaction-Diffusion" => 90.,
                "Spinodal / Cahn-Hilliard" => 200.,
                _ => 60.,
            };
            let pitch =
                self.option("target_pore_size", if pattern == "Stochastic Reconstruction" { 3. } else { size.into_iter().fold(0., f64::max) })?;
            let (resolution, sigma, threshold) = match pattern {
                "Wang Tile" => {
                    let tile = self.option("tile_size", 6.)?;
                    (tile * self.option("grid_tile_count", 4.)?, tile, self.option("porosity_bias", 0.)?)
                }
                "Stochastic Foam (Reflect)" => (self.option("grid_size", 24.)?, self.option("foam_sigma", 1.6)?, self.option("threshold", 0.)?),
                _ => {
                    let n = match pattern {
                        "Reaction-Diffusion" => 32.,
                        "Spinodal / Cahn-Hilliard" => 28.,
                        _ => 24.,
                    };
                    (
                        self.option("grid_size", n)?,
                        self.option("correlation_length", self.option("smoothing_sigma", 1.5)?)?,
                        self.option("threshold", 0.)?,
                    )
                }
            };
            let controls = [
                integer(&json!(self.option("random_seed", 42.)?))?,
                integer(&json!(self.option("iteration_count", iterations)?))?,
                integer(&json!(density.round()))?,
                integer(&json!((100. * sigma).round()))?,
                integer(&json!(resolution))?,
                integer(&json!(32768. + (1000. * threshold).round()))?,
            ];
            if !(1..=500).contains(&controls[1])
                || !(1..=99).contains(&controls[2])
                || !(10..=6400).contains(&controls[3])
                || !(8..=128).contains(&controls[4])
            {
                return Err(bad("pore solver values out of range. Export a generated mesh"));
            }
            settings = Some(controls);
            (pitch, pitch * 0.25)
        };
        let mut params = json!({"pattern":pattern,"pitch":pitch,"thickness":wall});
        if let Some(controls) = settings {
            let mut values = controls.to_vec();
            let coefficient = |key, default, scale: f64| integer(&json!((self.option(key, default)? * scale).round()));
            if pattern == "Reaction-Diffusion" {
                for (key, default) in
                    [("du", 0.16), ("dv", 0.08), ("feed_rate", 0.0367), ("kill_rate", 0.0649), ("time_step", 1.), ("initial_noise", 0.03)]
                {
                    values.push(coefficient(key, default, 10000.)?);
                }
            } else if pattern == "Spinodal / Cahn-Hilliard" {
                for (key, default) in [("mobility", 1.), ("epsilon", 0.5), ("time_step", 1.), ("initial_noise", 0.05)] {
                    values.push(coefficient(key, default, 1000.)?);
                }
                values.push(match self.item("connectivity_method").and_then(Value::as_str).unwrap_or("Bridge Islands") {
                    "Bridge Islands" => 1,
                    "Remove Islands" => 2,
                    "Off" | "None" => 0,
                    _ => return Err(bad("unknown connectivity method")),
                });
                let direction = self.item("build_direction").and_then(Value::as_str).unwrap_or("Z+");
                values
                    .push(["X+", "X-", "Y+", "Y-", "Z+", "Z-"].iter().position(|&s| s == direction).ok_or_else(|| bad("invalid build direction"))?
                        as u16);
            }
            params["controls"] = json!(values);
        }
        Ok(Recipe{
            carrier,size,command:"structure.porous",params,
            modifiers:Vec::new(),warnings:vec!["The host regenerates porous cells. Check topology, density, seed placement and size. Advanced solvers use the host grid, integer material percentage and quantized coefficients.".into()],
        })
    }
}

fn periodic(state: &Value, tab: &str, mode: &str) -> Result<Recipe> {
    let (family, command, pages) = match tab {
        "tpms" => ("tpms", "structure.tpms", "tpms_features"),
        "lattice" | "truss" => ("truss", "structure.truss", "truss_features"),
        "porous" => ("porous", "structure.porous", "porous_features"),
        "fusion" => ("tpms", "structure.tpms", "fusion_features"),
        _ => return Err(bad("unsupported active page. Export its generated mesh as NPZ")),
    };
    let page = Page { mode, inputs: &state["inputs"], saved: &state[pages]["pages"][mode]["inputs"] };
    let length = |key: &str| page.length(key);
    let dim = |axis: &str| length(&format!("{mode}_l{axis}"));
    let diameter = || length(&format!("{mode}_radius")).map(|r| r * 2.);
    let (carrier, size) = match page.item("bound").and_then(Value::as_str).unwrap_or("Cuboid") {
        "Cuboid" => (Carrier::Box, [dim("x")?, dim("y")?, dim("z")?]),
        "Cylindrical" => (Carrier::Cylinder, [diameter()?, diameter()?, dim("z")?]),
        "Spherical" => (Carrier::Sphere, [diameter()?; 3]),
        _ => return Err(bad("unsupported boundary. Import a generated mesh")),
    };
    if family == "porous" {
        return page.porous(carrier, size);
    }
    if matches!(mode, "Equation" | "Weierstrass Implicit" | "Weierstrass Parametric") {
        return materials::shell(&page, carrier, size);
    }
    if mode == "Hybrid" || mode == "Gyroid-Diamond Morphing" || mode == "Morph" || state["fusion_sequential_states"][mode]["regions"].is_array() {
        return materials::assembly(state, &page, carrier, size);
    }
    let primary = text(page.field(&format!("{mode}_type"))?)?;
    let pattern = pattern_for(family, primary)?;
    let mut modifiers = Vec::new();
    let mut params = json!({"pattern":pattern});
    let mut warnings = vec!["Check the regenerated density, orientation, morphology and page-specific modifiers. Density is calibrated on the selected grid. Check sampling before exporting.".into()];
    if family == "truss" {
        let diameter = page.option("node_sphere_diameter_mm", 0.)?;
        let shape = page.item("node_junction_shape").and_then(Value::as_str).unwrap_or("Sphere");
        if diameter > 0. && shape != "None" {
            params["section"] = json!(shape);
            params["wire_width"] = json!(diameter);
        }
    }
    let pitch = match mode {
        "Normal" => length("Normal_cell")?,
        "Anisotropic" => {
            let x = length("aniso_cx")?;
            modifiers.push(json!({"pattern":"Anisotropic pitch","pitch":x,"wire_width":length("aniso_cy")?,"thickness":length("aniso_cz")?}));
            x
        }
        "Graded" => {
            let x = length("gr_xs")?;
            modifiers.push(json!({"pattern":"Graded pitch","pitch":x,"wire_width":length("gr_ys")?,"thickness":length("gr_zs")?,
                "offset_u":length("gr_xe")?,"offset_v":length("gr_ye")?,"gap":length("gr_ze")?}));
            warnings.push("Graded start and end values are interpreted as millimetres. Confirm the original project used lengths.".into());
            x
        }
        "Shift" => {
            let pitch = length("Shift_cell")?;
            modifiers.push(shear(text(page.field("shift_axis")?)?, length("shift_angle")?)?);
            pitch
        }
        "Hierarchic" => {
            let pitch = length("hi_c1")?;
            let second = text(page.field("hi_type2")?)?;
            params["blend"] = json!(
                ["tpms", "truss", "porous"]
                    .into_iter()
                    .find_map(|f| pattern_for(f, second).ok())
                    .ok_or_else(|| bad("unsupported secondary pattern"))?
            );
            let ratio = pitch / length("hi_c2")?;
            if !(1.0..=8.).contains(&ratio) {
                return Err(bad("unsupported nested pitch ratio"));
            }
            modifiers.push(json!({"pattern":"Nested blend","level":ratio}));
            warnings.push("Nested blending uses the host mixing rule. Check the secondary lattice ratio.".into());
            pitch
        }
        "Gradient" if state["gradient_mode"] == "cell_pitch" => {
            let base = length("g_cell")?;
            let mut starts = [base; 3];
            let mut ends = [base; 3];
            for (i, axis) in ["x", "y", "z"].into_iter().enumerate() {
                if page.get(&format!("g_{axis}_en")).is_some_and(|v| v == true) {
                    starts[i] = size[i] / length(&format!("g_{axis}_s"))?;
                    ends[i] = size[i] / length(&format!("g_{axis}_e"))?;
                }
            }
            if starts.into_iter().chain(ends).any(|v| !(0.001..=1e6).contains(&v)) {
                return Err(bad("invalid cell count in pitch gradient"));
            }
            modifiers.push(json!({"pattern":"Graded pitch","pitch":starts[0],"wire_width":starts[1],"thickness":starts[2],
                "offset_u":ends[0],"offset_v":ends[1],"gap":ends[2]}));
            warnings.push("Cell counts are converted to pitch endpoints. Review the interpolation at intermediate coordinates.".into());
            params["density"] = json!(length("g_cp_dens")?);
            params["thickness"] = json!(base / 6.);
            base
        }
        "Gradient" => {
            if state["gradient_mode"].as_str().is_some_and(|s| s != "density") {
                return Err(bad("unknown gradient mode"));
            }
            let pitch = length("g_cell")?;
            let helical = page.get("g_helical_en") == Some(&Value::Bool(true));
            let axes: Vec<_> =
                ["x", "y", "z"].into_iter().enumerate().filter(|(_, axis)| page.get(&format!("g_{axis}_en")).is_some_and(|v| v == true)).collect();
            params["density"] = json!(30.);
            for (id, axis) in &axes {
                let start = length(&format!("g_{axis}_s"))?;
                let end = length(&format!("g_{axis}_e"))?;
                if !(start > 0. && start < 100. && end > 0. && end < 100.) {
                    return Err(bad("gradient percentages outside 0–100"));
                }
                params["density"] = json!(start);
                let middle = page.get(&format!("g_{axis}_m")).filter(|v| v.as_str().is_none_or(|s| !s.trim().is_empty())).map(number).transpose()?;
                if axes.len() == 1 && !helical && middle.is_none() {
                    params["density_end"] = json!(end);
                    params["axis"] = json!(axis.to_ascii_uppercase());
                    match state["gradient_coord_system"].as_str() {
                        Some("spherical") => modifiers.push(json!({"pattern":"Spherical gradient"})),
                        Some("cylindrical") => modifiers.push(json!({"pattern":"Cylindrical gradient"})),
                        _ => {}
                    }
                } else {
                    let helix = helical && *axis == "z";
                    let turns = if helix { page.get("g_helical_turns").map_or(Ok(1.), number)? } else { 0. };
                    let mut controls = vec![*id as u16, (start * 100.).round() as u16, (end * 100.).round() as u16];
                    if let Some(mid) = middle {
                        if !(0. < mid && mid < 100.) {
                            return Err(bad("invalid gradient middle density"));
                        }
                        controls.push((mid * 100.).round() as u16);
                    }
                    modifiers.push(json!({"pattern":if helix{"Helical gradient"}else{"Gradient axis"},
                        "angle":format!("{} deg",360.*turns),"controls":controls}));
                }
            }
            if page.get("g_helical_soft").is_some_and(|v| v == true)
                || axes.len() > 1 && matches!(state["gradient_coord_system"].as_str(), Some("spherical" | "cylindrical"))
            {
                warnings.push("Review the unsmoothed Cartesian gradient and helix in the imported body.".into());
            }
            params["thickness"] = json!(pitch / 6.);
            warnings.push("The gradient interpolates calibrated contour thresholds. Review intermediate density.".into());
            pitch
        }
        _ => return Err(bad("this page needs a generated mesh export")),
    };
    params["pitch"] = json!(pitch);
    if mode == "Normal"
        && let Some(kind) = page.item("unit_cell_system").or_else(|| page.get("unit_cell_system")).and_then(Value::as_str)
        && matches!(kind, "Tetragonal" | "Orthorhombic")
    {
        let ratio = |key: &str| page.item(key).or_else(|| page.get(key)).map_or(Ok(1.), number);
        let y = if kind == "Orthorhombic" { ratio("unit_cell_b_over_a")? } else { 1. };
        modifiers.push(json!({"pattern":"Anisotropic pitch","pitch":pitch,"wire_width":pitch*y,"thickness":pitch*ratio("unit_cell_c_over_a")?}));
    }
    if let Some(origin) = page.item("phase_origin_mm").or_else(|| page.get("phase_origin_mm")) {
        let [x, y, z] = list(origin)? else { return Err(bad("expected three origin coordinates")) };
        modifiers.push(json!({"pattern":"Phase shift","offset_u":-number(x)?,"offset_v":-number(y)?,"gap":-number(z)?}));
    }
    if params["thickness"].is_null() {
        let key = match mode {
            "Anisotropic" => "aniso_dens",
            "Graded" => "gr_dens",
            "Hierarchic" => "hi_dens",
            "Shift" => "Shift_dens",
            _ => "Normal_dens",
        };
        let use_thickness = page
            .item("thickness_control_mode")
            .or_else(|| page.get("thickness_control_mode"))
            .or_else(|| state.get("thickness_control_mode"))
            .is_some_and(|mode| mode == "thickness");
        let value = if params["blend"].is_null()
            && !use_thickness
            && let Some(pct) = page.get(key)
        {
            let density = number(pct)?;
            if !(0. < density && density < 100.) {
                return Err(bad("invalid relative density"));
            }
            params["density"] = json!(density);
            pitch / 6.
        } else if let Some(v) = page.item("field_thickness") {
            number(v)?
        } else {
            thickness(pattern, pitch, length(key)?)?
        };
        params["thickness"] = json!(value);
    }
    Ok(Recipe { carrier, size, command, params, modifiers, warnings })
}
/// Read the active page without resolving external assets or linked models.
pub fn read(bytes: &[u8]) -> Result<Recipe> {
    if bytes.len() > 4 << 20 {
        return Err(bad("project exceeds 4 MiB"));
    }
    let state: Value = serde_json::from_slice(bytes.strip_prefix(b"\xef\xbb\xbf").unwrap_or(bytes)).map_err(|e| bad(&e.to_string()))?;
    if state["version"] != 5 {
        return Err(bad("expected a version 5 .ald.json project"));
    }
    if state["imported_geometry_path"].as_str().is_some_and(|v| !v.is_empty()) {
        return Err(bad("import the external geometry or generated NPZ separately"));
    }
    let tab = text(&state["main_tab_id"])?;
    let mode = text(&state["sub_tab_id"])?;
    let mut recipe = if mode == "Weave" { weave(&state["weave"])? } else { periodic(&state, tab, mode)? };
    let feature_tree = match tab {
        "tpms" => "tpms_features",
        "lattice" | "truss" => "truss_features",
        "porous" => "porous_features",
        _ => "",
    };
    adapt_options(&mut recipe, &state[feature_tree], mode);
    if !recipe.size.iter().all(|x| (0.001..=1e6).contains(x)) {
        return Err(bad("invalid carrier dimensions"));
    }
    recipe.warnings.push("The editable conversion excludes editor history and external assets. Review the regenerated bodies.".into());
    Ok(recipe)
}

fn shear(axis: &str, degrees: f64) -> Result<Value> {
    if !matches!(axis, "X" | "Y" | "Z") || degrees.abs() >= 89. {
        return Err(bad("invalid shear direction or angle"));
    }
    Ok(json!({"pattern":"Cell shear","axis":axis,"angle":format!("{degrees} deg")}))
}

fn saved_modifier(key: &str, fields: &Value, recipe: &mut Recipe) -> Result<Value> {
    let read = |k: &str| number(&fields[k]);
    match key {
        "Shift" => shear(text(&fields["shift_axis"])?, read("shift_angle")?),
        "Anisotropic" => Ok(json!({"pattern":"Anisotropic pitch","pitch":read("cell_x")?,"wire_width":read("cell_y")?,"thickness":read("cell_z")?})),
        "Graded" => Ok(json!({"pattern":"Graded pitch","pitch":read("gr_xs")?,"wire_width":read("gr_ys")?,"thickness":read("gr_zs")?,
            "offset_u":read("gr_xe")?,"offset_v":read("gr_ye")?,"gap":read("gr_ze")?})),
        "Hierarchic" if recipe.params["blend"].is_null() && recipe.params["phase"].is_null() => {
            let ratio = number(&recipe.params["pitch"])? / read("secondary_cell")?;
            if !(1.0..=8.).contains(&ratio) {
                return Err(bad("nested pitch ratio outside 1 to 8"));
            }
            if let Some(pct) = recipe.params["density"].as_f64() {
                recipe.params["thickness"] = json!(thickness(text(&recipe.params["pattern"])?, number(&recipe.params["pitch"])?, pct)?);
                recipe.params["density"] = json!(0);
            }
            recipe.params["blend"] = json!(pattern_for("tpms", text(&fields["tpms_secondary"])?)?);
            recipe.warnings.push("Check the nested interface. Blend strength uses the host intersection.".into());
            Ok(json!({"pattern":"Nested blend","level":ratio}))
        }
        _ => Err(bad("unsupported modifier")),
    }
}

fn adapt_options(recipe: &mut Recipe, tree: &Value, mode: &str) {
    if recipe.command == "structure.tpms" {
        match tree["morphology"].as_str() {
            Some("Solid") if recipe.params["blend"].is_null() && recipe.params["gradient"].is_null() => {
                recipe.params["phase"] = json!(if tree["phase"] == "Phase B" { "Positive" } else { "Negative" });
                if recipe.params["density"].is_null() {
                    recipe.warnings.push("No saved density. Check the phase at zero level.".into());
                }
            }
            Some("Surface") if mode == "Equation" => recipe.modifiers.push(json!({"pattern":"Zero surface"})),
            Some(_) if mode == "Equation" || mode.starts_with("Weierstrass ") => {}
            Some("Surface")
                if recipe.params["blend"].is_null()
                    && !recipe.modifiers.iter().any(|m| {
                        matches!(
                            m["pattern"].as_str(),
                            Some("Implicit surface" | "Parametric surface" | "Gradient axis" | "Helical gradient" | "Material region")
                        )
                    }) =>
            {
                recipe.modifiers.push(json!({"pattern":"Zero surface"}))
            }
            Some("Surface" | "Solid") => recipe.warnings.push("This morphology uses a finite sheet in the converted design.".into()),
            _ => {}
        }
    }
    let Some(keys) = tree["features"][mode].as_array() else {
        return;
    };
    if keys.len() > 32 {
        recipe.warnings.push("The branch exceeds 32 modifiers. Only generator settings are carried over.".into());
        return;
    }
    for (index, key) in keys.iter().enumerate() {
        let Some(key) = key.as_str() else {
            continue;
        };
        let fields = &tree["editors"][mode][key];
        if fields["enabled"] == false || tree["enabled"].get(index).is_some_and(|v| v == false) {
            continue;
        }
        match saved_modifier(key, fields, recipe) {
            Ok(change) => recipe.modifiers.push(change),
            Err(_) => recipe
                .warnings
                .push(format!("Review skipped modifier {}. Use the generated mesh to include its effect.", key.chars().take(48).collect::<String>())),
        }
    }
}

/// Convert saved sibling pages and parked instances independently. Each page
/// retains its own inputs. In particular, do not borrow the active family
/// settings for an inactive family with the same mode name.
pub fn project(bytes: &[u8]) -> Result<(Recipe, Vec<(String, Recipe)>)> {
    let mut active = read(bytes)?;
    let state: Value = serde_json::from_slice(bytes.strip_prefix(b"\xef\xbb\xbf").unwrap_or(bytes)).map_err(|e| bad(&e.to_string()))?;
    let mut siblings = Vec::new();
    let mut count = 0;
    if state["sub_tab_id"] != "Weave" && state["weave"]["fields"].is_array() {
        match weave(&state["weave"]) {
            Ok(recipe) => {
                siblings.push(("Weave".to_owned(), recipe));
                count += 1;
            }
            Err(err) => active.warnings.push(format!("Skipped Weave ({err})")),
        }
    }
    for (tab, key) in [("tpms", "tpms_features"), ("lattice", "truss_features"), ("porous", "porous_features")] {
        let tree = &state[key];
        let pages = tree["features"].as_object().into_iter().flatten().map(|(mode, keys)| (mode.as_str(), &tree["pages"][mode], keys, false));
        let extra = tree["pages"]
            .as_object()
            .into_iter()
            .flatten()
            .filter(|(mode, page)| tree["features"].get(*mode).is_none() && page["inputs"].is_object())
            .map(|(mode, page)| (mode.as_str(), page, &page["keys"], false));
        let instances = tree["instances"].as_array().into_iter().flatten().map(|entry| {
            let page = &entry["state"];
            (page["mode"].as_str().unwrap_or("Normal"), page, &page["keys"], true)
        });
        for (mode, page, keys, instance) in pages.chain(extra).chain(instances) {
            let current = state["main_tab_id"] == tab || (tab == "lattice" && state["main_tab_id"] == "truss");
            if !instance && ((current && state["sub_tab_id"] == mode) || mode == "Weave") {
                continue;
            }
            if count >= 64 {
                active.warnings.push("Only the first 64 additional branches were considered.".into());
                return Ok((active, siblings));
            }
            count += 1;
            let label = format!("{tab} {} {count}", mode.chars().take(48).collect::<String>());
            if mode.len() > 128 || (page["inputs"].is_null() && tab != "porous" && !current) {
                active.warnings.push(format!("{label} needs its own active page or a generated mesh."));
                continue;
            }
            let inputs = if page["inputs"].is_null() { &state["inputs"] } else { &page["inputs"] };
            let mut settings = json!({"inputs":inputs});
            for key in [
                "gradient_mode",
                "gradient_coord_system",
                "hybrid_regions",
                "hybrid_merge_regions",
                "fusion_sequential_states",
                "thickness_control_mode",
            ] {
                settings[key] = page.get(key).filter(|v| !v.is_null()).unwrap_or(&state[key]).clone();
            }
            match periodic(&settings, tab, mode) {
                Ok(mut branch) if branch.size.iter().all(|x| (0.001..=1e6).contains(x)) => {
                    let (morphology, phase) =
                        if instance { (&page["morphology"][0], &page["morphology"][1]) } else { (&tree["morphology"], &tree["phase"]) };
                    let editors = if instance { &page["editors"] } else { &tree["editors"][mode] };
                    adapt_options(
                        &mut branch,
                        &json!({"features":{(mode):keys},"editors":{(mode):editors},"enabled":page["enabled"],"morphology":morphology,"phase":phase}),
                        mode,
                    );
                    siblings.push((label, branch));
                }
                _ => active.warnings.push(format!("{label} has unsupported parameters. Open its generated NPZ separately.")),
            }
        }
    }
    Ok((active, siblings))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn decode(value: Value) -> Result<Recipe> {
        read(&serde_json::to_vec(&value).unwrap())
    }

    #[test]
    fn voxel_gitterburg_reads_editor_order_and_disabled_modifiers() {
        let r = decode(json!({"version":5,"main_tab_id":"tpms","sub_tab_id":"Normal",
        "inputs":{"Normal_lx":6,"Normal_ly":6,"Normal_lz":6,"Normal_cell":3,"Normal_type":"Gyroid","Normal_field_thickness":0.7},
        "tpms_features":{"features":{"Normal":["Anisotropic","Shift","Graded"]},"editors":{"Normal":{
            "Anisotropic":{"cell_x":1,"cell_y":2,"cell_z":3},"Shift":{"shift_axis":"X","shift_angle":30},"Graded":{"enabled":false}
        }}}}))
        .unwrap();
        assert_eq!(r.modifiers.len(), 2);
        assert_eq!(r.modifiers[0]["wire_width"], 2.);
        assert_eq!(r.modifiers[1], json!({"pattern":"Cell shear","axis":"X","angle":"30 deg"}));
    }

    #[test]
    fn voxel_gitterburg_graded_gradient_and_porous() {
        let graded = decode(json!({"version":5,"main_tab_id":"tpms","sub_tab_id":"Graded",
            "inputs":{"Graded_bound":"Spherical","Graded_radius":"10","Graded_type":"Gyroid",
            "gr_xs":"1","gr_ys":"1","gr_zs":"2","gr_xe":"2","gr_ye":"2","gr_ze":"3","gr_dens":"30"}}))
        .unwrap();
        assert!(matches!(graded.carrier, Carrier::Sphere));
        assert_eq!(graded.size, [20.; 3]);
        assert_eq!(graded.modifiers[0]["gap"], 3.);
        assert!(graded.params["thickness"].as_f64().unwrap() > 0.);
        let mut gradient = json!({"version":5,"main_tab_id":"lattice","sub_tab_id":"Gradient",
            "inputs":{"Gradient_bound":"Cylindrical","Gradient_radius":3,"Gradient_lz":15,"Gradient_type":"BCC",
            "g_cell":4,"g_z_en":true,"g_z_s":20,"g_z_e":40}});
        let axial = decode(gradient.clone()).unwrap();
        assert_eq!(axial.params["axis"], "Z");
        assert_eq!(axial.params["density"], 20.);
        assert_eq!(axial.params["density_end"], 40.);
        gradient["gradient_mode"] = json!("cell_pitch");
        gradient["inputs"]["g_cp_dens"] = json!(30);
        assert_eq!(decode(gradient).unwrap().modifiers[0]["gap"], 0.375);
        let pore = decode(json!({"version":5,"main_tab_id":"porous","sub_tab_id":"Gaussian Random Field",
            "inputs":{"Gaussian Random Field_lx":10,"Gaussian Random Field_ly":10,"Gaussian Random Field_lz":10,
            "Gaussian Random Field_random_seed":123,"Gaussian Random Field_correlation_length":1.7,"Gaussian Random Field_dens":37}}))
        .unwrap();
        assert_eq!(pore.params["controls"], json!([123, 60, 37, 170, 24, 32768]));
    }

    #[test]
    fn voxel_gitterburg_network_and_junction_controls() {
        for name in ["Diamond Truss", "Kelvin Cell", "Tetrahedral Truss"] {
            assert_eq!(pattern_for("truss", name).unwrap(), name);
        }
        let r = decode(json!({"version":5,"main_tab_id":"lattice","sub_tab_id":"Normal",
            "inputs":{"Normal_lx":8,"Normal_ly":8,"Normal_lz":8,"Normal_cell":4,"Normal_type":"BCC",
            "Normal_dens":30,"Normal_field_thickness":0.1,"Normal_node_junction_shape":"Octahedron","Normal_node_sphere_diameter_mm":"1.2"}}))
        .unwrap();
        assert_eq!(r.params["section"], "Octahedron");
        assert_eq!(r.params["wire_width"], 1.2);
        assert_eq!(r.params["density"], 30.);
        let weave = decode(json!({"version":5,"main_tab_id":"weave","sub_tab_id":"Weave",
            "weave":{"fields":[10,3,10,10,12,16,10,6,1],"solid":{"section":"Circle","width":0.6},
                "weaving":{"Wrap":{"lift":8}},"wrap":{"upper":250,"symmetric":false,"twist":-10},
                "density":{"Wrap":{"mode":"Adaptive","bands":[[10,40,1.5,2.2,90,180,true],[0,20,1,1,0,360,false]]}}}}))
        .unwrap();
        assert_eq!(weave.params["level"], 8.);
        assert_eq!(weave.modifiers[0]["level"], 2);
        assert_eq!(weave.modifiers[1]["controls"], json!([10, 40, 150, 220, 90, 180]));
        assert_eq!(weave.modifiers[2]["controls"], json!([4000, 2500, 1700, 0]));
    }

    #[test]
    fn voxel_gitterburg_material_branches_and_settings() {
        let decode_page = |mode: &str, mut inputs: Value| {
            for axis in ["x", "y", "z"] {
                inputs[format!("{mode}_l{axis}")] = json!(8);
            }
            decode(json!({"version":5,"main_tab_id":"tpms","sub_tab_id":mode,"inputs":inputs})).unwrap()
        };
        let graded = decode_page(
            "Gradient",
            json!({"Gradient_type":"Gyroid","g_cell":4,"g_z_en":true,"g_z_s":20,"g_z_e":40,"g_x_en":true,"g_x_s":30,"g_x_e":50,"g_helical_en":true,"g_helical_turns":1.5}),
        );
        assert_eq!(graded.modifiers[0]["controls"], json!([0, 3000, 5000]));
        assert_eq!(graded.modifiers[1]["angle"], "540 deg");
        let shell =
            decode_page("Weierstrass Parametric", json!({"Weierstrass Parametric_surface":"Catenoid","Weierstrass Parametric_repeat_count_y":2}));
        assert_eq!(shell.modifiers[0]["controls"], json!([1, 1, 2, 1, 48]));
        let custom = decode_page("Equation", json!({"Equation_custom_eq":"X**2 + Y - Z"}));
        assert_eq!(custom.modifiers[0]["equation"], "x^2 + y - z");
        assert_eq!(custom.params["phase"], "Negative");
        let rbf = decode_page("Equation", json!({"Equation_type":"RBF"}));
        assert_eq!(rbf.modifiers[0]["pattern"], "RBF field");
        assert_eq!(shell.params["thickness"], 0.24);
        let morph = decode_page(
            "Gyroid-Diamond Morphing",
            json!({"morph_material_1":"Gyroid","morph_material_2":"BCC","morph_material_3":"S. Diamond","morph_third_ratio":12.5,"morph_blend_mode":"Fixed blend"}),
        );
        assert_eq!(morph.modifiers[1]["controls"], json!([4, 1250]));
        let fusion=decode(json!({"version":5,"main_tab_id":"fusion","sub_tab_id":"Stacked","inputs":{"Stacked_lx":8,"Stacked_ly":8,"Stacked_lz":8},
           "fusion_sequential_states":{"Stacked":{"regions":[{"tpms":"Gyroid","density":25,"cell":4},{"tpms":"S. Diamond","density":35,"cell":3},{"tpms":"BCC","density":40,"cell":2}],
           "merge_regions":[{"method":"Nothing","boundary_position":0.25},{"method":"Raised Cosine Transition","boundary_position":0.75}]}}})).unwrap();
        assert_eq!(fusion.modifiers[1]["pitch"], 2.);
        assert_eq!(fusion.modifiers[1]["controls"], json!([2]));
        let rd=decode(json!({"version":5,"main_tab_id":"porous","sub_tab_id":"Reaction-Diffusion",
            "inputs":{"Reaction-Diffusion_lx":8,"Reaction-Diffusion_ly":8,"Reaction-Diffusion_lz":8,"Reaction-Diffusion_du":0.17,"Reaction-Diffusion_dens":40,"Reaction-Diffusion_grid_size":96}})).unwrap();
        assert_eq!(rd.params["controls"][6], 1700);
        assert_eq!(rd.params["controls"][4], 96);
    }

    #[test]
    fn voxel_gitterburg_hybrid_regions_checked_before_replay() {
        let mut state = json!({"version":5,"main_tab_id":"tpms","sub_tab_id":"Hybrid",
            "inputs":{"Hybrid_lx":8,"Hybrid_ly":8,"Hybrid_lz":12,"hy_cell":4,"hy_axis":"X"},
            "hybrid_regions":[{"tpms":"Gyroid","density":30},{"tpms":"S. Diamond","density":32}],
            "hybrid_merge_regions":[{"method":"Hermite Interpolation / Smoothstep"}]});
        let recipe = decode(state.clone()).unwrap();
        assert_eq!(recipe.params["density"], 30.);
        assert_eq!(recipe.modifiers[0]["blend"], "S. Diamond");
        assert_eq!(recipe.modifiers[0]["pattern"], "Material region");
        assert_eq!(recipe.modifiers[0]["controls"], json!([1]));
        state["hybrid_merge_regions"][0]["interphase_enabled"] = json!(true);
        assert!(decode(state.clone()).is_err());
        state["hybrid_regions"] = json!([]);
        assert!(decode(state).is_err());
    }
}
