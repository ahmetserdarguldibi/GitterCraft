//! Structure controls are ordinary dialog drafts until the user confirms.
use super::*;

const ENDS: &[&str] = &["Open", "Rings", "Radial", "Grid", "Plate"];
const MODES: &[&str] = &["Tangent", "Cylinder", "Sphere", "Triplanar", "Volume", "Radial"];
const EDITS: &[&str] = &["Original", "Reverse", "Remove ↗", "Remove ↖", "Remove both", "Link"];
#[derive(Clone, Debug)]
pub(crate) struct Draft {
    pub(super) points: Vec<[u16; 2]>,
    pub(super) values: [String; 6],
    options: [usize; 2],
    pub(super) tool: String,
    pub(super) pore_name: String,
    pub(super) radius: String,
    pub(super) hardness: String,
    physics: String,
    formula: String,
}

impl Default for Draft {
    fn default() -> Self {
        Self {
            points: Vec::new(),
            values: Default::default(),
            options: [0, 0],
            tool: String::new(),
            pore_name: String::new(),
            radius: "10".into(),
            hardness: "60".into(),
            physics: String::new(),
            formula: "(x-0.5)^2+(y-0.5)^2+(z-0.5)^2-0.16".into(),
        }
    }
}

impl Draft {
    pub(super) fn restore(tool: &str, controls: &[u16], formula: &str) -> Self {
        let mut draft = Self::default();
        draft.select(tool);
        if tool == "Pore solver"
            && let Some(values) = controls.get(6..)
        {
            draft.physics = values.iter().map(u16::to_string).collect::<Vec<_>>().join(" ");
        }
        if tool == "Wrap angle"
            && let &[start, upper, twist, symmetric] = controls
        {
            draft.values[0] = (f64::from(start) / 10. - 360.).to_string();
            draft.values[1] = (f64::from(upper) / 10.).to_string();
            draft.values[2] = (f64::from(twist) / 10. - 180.).to_string();
            draft.values[3] = symmetric.to_string();
        } else if tool == "Pore solver" && controls.len() == 4 {
            draft.values[4] = "0".into();
        }
        if tool == "Wrap angle" {
            return draft;
        }
        if matches!(tool, "Paint mask" | "Erase mask" | "Guide X" | "Guide Y" | "Yarn sketch") {
            draft.points = controls.as_chunks::<2>().0.to_vec();
        } else {
            for (input, n) in draft.values.iter_mut().zip(controls) {
                *input = n.to_string();
            }
        }
        if let Some(&n) = controls.first() {
            draft.options[0] = usize::from(n);
        }
        if let Some(&n) = controls.get(3) {
            draft.options[1] = usize::from(n);
        }
        if tool == "Pore solver"
            && let Some(&n) = controls.get(5)
        {
            draft.values[5] = ((f64::from(n) - 32768.) / 1000.).to_string();
        }
        if matches!(tool, "Gradient axis" | "Helical gradient" | "Material region" | "Pole angles") {
            let range = match tool {
                "Material region" => 1..2,
                "Pole angles" => 0..2,
                _ => 1..4,
            };
            for index in range {
                if let (Some(value), Some(field)) = (controls.get(index), draft.values.get_mut(index)) {
                    *field = (f64::from(*value) / 100.).to_string();
                }
            }
        }
        if tool == "Crossing edit" {
            draft.options[0] = usize::from(controls.get(2).copied().unwrap_or_default());
        }
        if matches!(tool, "Custom field" | "Angular field") {
            draft.formula = formula.into();
        }
        draft
    }
    pub(super) fn select(&mut self, tool: &str) {
        if self.tool == tool {
            return;
        }
        self.tool = tool.into();
        self.options = [0; 2];
        let initial = match tool {
            "End layout" => {
                self.options = [1, 1];
                [1, 3, 0, 1, 3, 0]
            }
            "Implicit surface" | "Parametric surface" => [0, 1, 1, 1, 48, 0],
            "Material region" => [0, 50, 0, 0, 0, 0],
            "Gradient axis" | "Helical gradient" => [0, 20, 60, 0, 0, 0],
            "Angular field" => {
                self.formula = "sin(x)*cos(y)+sin(y)*cos(z)+sin(z)*cos(x)".into();
                [0; 6]
            }
            "Pore solver" => [42, 90, 30, 150, 24, 0],
            "Density band" => [30, 60, 200, 200, 0, 360],
            "Brick height" => [0, 0, 60, 0, 0, 0],
            "Strap band" => [50, 10, 0, 0, 0, 0],
            "Crossing edit" => {
                self.options[0] = 1;
                [0, 0, 1, 0, 0, 0]
            }
            _ => [0; 6],
        };
        self.values = initial.map(|n| n.to_string());
        self.points.clear();
    }
    pub(super) fn commands(&self, app: &SolveApp, tool: &str, data: &mut Value) -> Result<(), String> {
        let get = |i: usize| self.values.get(i).and_then(|s| s.trim().parse::<u16>().ok()).ok_or_else(|| tr!(app, "ui.studio.grid").to_string());
        let [a, b] = self.options;
        let hundredths = |index: usize| {
            self.values
                .get(index)
                .and_then(|s| s.trim().replace(',', ".").parse::<f64>().ok())
                .filter(|n| (0.0..=655.35).contains(n))
                .map(|n| (n * 100.).round() as u16)
                .ok_or_else(|| tr!(app, "ui.material.parameters").to_string())
        };
        let controls = match tool {
            "Implicit surface" | "Parametric surface" => json!([a, get(1)?, get(2)?, get(3)?, get(4)?]),
            "Material region" if a == 4 => json!([a, hundredths(1)?]),
            "Material region" => json!([a]),
            "Gradient axis" | "Helical gradient" => {
                let mut values = vec![if tool == "Helical gradient" { 2 } else { a }, usize::from(hundredths(1)?), usize::from(hundredths(2)?)];
                let mid = hundredths(3)?;
                if mid > 0 {
                    values.push(usize::from(mid));
                }
                json!(values)
            }
            "Pole angles" => json!([hundredths(0)?, hundredths(1)?]),
            "End layout" => json!([a, get(1)?, get(2)?, b, get(4)?, get(5)?]),
            "Pore solver" if get(4)? == 0 => json!([get(0)?, get(1)?, get(2)?, get(3)?]),
            "Pore solver" => {
                let level = self.values[5]
                    .trim()
                    .replace(',', ".")
                    .parse::<f64>()
                    .ok()
                    .filter(|v| (-32.768..=32.767).contains(v))
                    .ok_or_else(|| tr!(app, "ui.material.threshold").to_string())?;
                let mut values = vec![get(0)?, get(1)?, get(2)?, get(3)?, get(4)?, (32768. + (1000. * level).round()) as u16];
                if matches!(self.pore_name.as_str(), "" | "Reaction-Diffusion" | "Spinodal / Cahn-Hilliard") && !self.physics.trim().is_empty() {
                    let tail = self
                        .physics
                        .split_whitespace()
                        .take(7)
                        .map(str::parse::<u16>)
                        .collect::<Result<Vec<_>, _>>()
                        .map_err(|_| tr!(app, "ui.material.parameters").to_string())?;
                    if tail.len() != 6 {
                        return Err(tr!(app, "ui.material.parameters").to_string());
                    }
                    values.extend(tail);
                }
                json!(values)
            }
            "Density band" => json!([get(0)?, get(1)?, get(2)?, get(3)?, get(4)?, get(5)?]),
            "Pitch lift" if get(0)? > 0 => json!([get(0)?]),
            "Wrap angle" => {
                let angle = |text: &str, offset: f64| {
                    text.trim()
                        .replace(',', ".")
                        .parse::<f64>()
                        .ok()
                        .map(|deg| ((deg + offset) * 10.).round())
                        .filter(|n| (0.0..=7200.).contains(n))
                        .map(|v| v as u16)
                        .ok_or_else(|| tr!(app, "ui.angle").to_string())
                };
                let [start, upper, twist, _, _, _] = &self.values;
                let upper = angle(upper, 0.)?;
                if upper == 0 {
                    return Ok(());
                }
                json!([angle(start, 360.)?, upper, angle(twist, 180.)?, get(3)?])
            }
            "Projection" => json!([a]),
            "Brick height" => json!([get(0)?, get(1)?, get(2)?]),
            "Strap band" => json!([get(0)?, get(1)?]),
            "Crossing edit" => json!([get(0)?, get(1)?, a]),
            "Custom field" | "Angular field" => {
                data["equation"] = json!(self.formula);
                return Ok(());
            }
            "Paint mask" | "Erase mask" | "Guide X" | "Guide Y" | "Yarn sketch" => {
                if matches!(tool, "Paint mask" | "Erase mask") {
                    data["level"] = json!(self.radius);
                    data["gradient"] = json!(self.hardness);
                }
                json!(self.points.iter().flatten().copied().collect::<Vec<_>>())
            }
            _ => return Ok(()),
        };
        data["controls"] = controls;
        Ok(())
    }
}

pub(super) fn rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Form, tool: &str) -> bool {
    let d = &mut c.studio;
    if d.tool != tool && tool == "RBF field" {
        c.pitch = "1".into();
    }
    if d.tool != tool && c.level == "0" {
        c.level = match tool {
            "Pitch lift" => "9",
            "Waist" => "55",
            "Exponent" => "0.65",
            "RBF field" => "0.18",
            _ => "0",
        }
        .into();
    }
    d.select(tool);
    let [a, b, r, s, t, u] = &mut d.values;
    let [first, second] = &mut d.options;
    let mut enter = false;
    match tool {
        "Implicit surface" | "Parametric surface" => {
            render(host, [Field::choice("minimal_kind", tr!(app, "ui.structure.pattern"), first, &["Enneper", "Catenoid", "Helicoid"])]);
            enter |= render(
                host,
                [Field::expr("repeat_x", "Nₓ", b, "1"), Field::expr("repeat_y", "Nᵧ", r, "1"), Field::expr("repeat_z", "N (Z)", s, "1")],
            );
            if tool == "Parametric surface" {
                enter |= render(host, [Field::expr("uv_count", "N (u, v)", t, "48")]);
            }
        }
        "Gradient axis" | "Helical gradient" => {
            if tool == "Gradient axis" {
                render(host, [Field::choice("ramp_axis", tr!(app, "ui.structure.axis"), first, &["X", "Y", "Z"])]);
            }
            enter |= render(
                host,
                [
                    Field::expr("ramp_lo", tr!(app, "ui.structure.start"), b, "20"),
                    Field::expr("ramp_hi", tr!(app, "ui.structure.end"), r, "60"),
                    Field::expr("ramp_middle", "50% → %", s, "0"),
                ],
            );
        }
        "Material region" => {
            let methods = [
                tr!(app, "ui.structure.linear"),
                tr!(app, "ui.structure.smooth"),
                "½(1 − cos πt)",
                "A | B",
                "(1 − w) A + w B",
                "A ∪ B",
                "A ∩ B",
                "A ∖ B",
                "6t⁵ − 15t⁴ + 10t³",
            ];
            render(host, [Field::choice("region_method", tr!(app, "ui.structure.blend"), first, &methods)]);
            if *first == 4 {
                enter |= render(host, [Field::expr("region_weight", "w (%)", b, "50")]);
            }
        }
        "Pole angles" => enter |= render(host, [Field::expr("pole_0", "θ₀ (°)", a, ""), Field::expr("pole_1", "θ₁ (°)", b, "")]),
        "Wrap angle" => {
            enter |= render(
                host,
                [
                    Field::expr("wrap_start", "θ₀ (°)", a, ""),
                    Field::expr("wrap_upper", "θ₁ (°)", b, ""),
                    Field::expr("wrap_twist", "Δθ (°)", r, ""),
                    Field::expr("wrap_symmetry", tr!(app, "ui.material.symmetric"), s, ""),
                ],
            );
        }
        "Pitch lift" | "Waist" | "Exponent" | "Density mode" => {
            enter |= render(
                host,
                [Field::expr("yarn_control", if tool == "Density mode" { tr!(app, "ui.material.spacing") } else { tool }, &mut c.level, "")],
            );
            if tool == "Pitch lift" {
                enter |= render(host, [Field::expr("box_divisions", "W", a, "")]);
            }
        }
        "Density band" => {
            enter |= render(
                host,
                [
                    Field::expr("band_start", "Z₀ (%)", a, ""),
                    Field::expr("band_end", "Z₁ (%)", b, ""),
                    Field::expr("band_low", "ρ₀ (%)", r, ""),
                    Field::expr("band_high", "ρ₁ (%)", s, ""),
                    Field::expr("band_centre", "θ (°)", t, ""),
                    Field::expr("band_angle", "Δθ (°)", u, ""),
                ],
            );
        }
        "Pore solver" => {
            let model = d.pore_name.as_str();
            let generic = model.is_empty();
            let cells = model.contains("Voronoi");
            if generic || matches!(model, "Reaction-Diffusion" | "Spinodal / Cahn-Hilliard") {
                let hint = if model == "Reaction-Diffusion" { "1600 800 367 649 10000 300" } else { "1000 500 1000 50 1 4" };
                enter |= render(host, [Field::text("pore_physics", tr!(app, "ui.material.parameters"), &mut d.physics, hint)]);
            }
            enter |= render(
                host,
                [Field::expr("pore_size", tr!(app, "ui.material.resolution"), t, ""), Field::expr("pore_seed", tr!(app, "ui.studio.seed"), a, "")],
            );
            if generic || cells || matches!(model, "Reaction-Diffusion" | "Spinodal / Cahn-Hilliard" | "Stochastic Reconstruction") {
                let label = if cells { tr!(app, "ui.material.sites") } else { tr!(app, "ui.studio.steps") };
                enter |= render(host, [Field::expr("pore_steps", label, b, "")]);
            }
            if !matches!(model, "Gaussian Random Field" | "Stochastic Foam (Reflect)" | "Reaction-Diffusion") {
                enter |= render(host, [Field::expr("pore_fraction", tr!(app, "ui.studio.material"), r, "")]);
            }
            if generic
                || matches!(
                    model,
                    "Advanced Voronoi"
                        | "Centroidal Voronoi"
                        | "Gaussian Random Field"
                        | "Stochastic Foam (Reflect)"
                        | "Stochastic Foam"
                        | "Wang Tile"
                )
            {
                let label = if cells {
                    tr!(app, "ui.material.relax")
                } else if model == "Wang Tile" {
                    tr!(app, "ui.material.tile")
                } else {
                    "100 σ"
                };
                enter |= render(host, [Field::expr("pore_sigma", label, s, "")]);
            }
            if generic
                || matches!(
                    model,
                    "Advanced Voronoi"
                        | "Weighted Voronoi"
                        | "Gaussian Random Field"
                        | "Stochastic Foam (Reflect)"
                        | "Reaction-Diffusion"
                        | "Wang Tile"
                )
            {
                let label = if cells { tr!(app, "ui.material.weight") } else { tr!(app, "ui.material.threshold") };
                enter |= render(host, [Field::expr("pore_threshold", label, u, "")]);
            }
        }
        "End layout" => {
            render(host, [Field::choice("end_bottom", tr!(app, "ui.studio.bottom"), first, ENDS)]);
            enter |= render(host, [Field::expr("end_rows1", tr!(app, "ui.yarn.rings"), b, ""), Field::expr("end_hole1", "Ø (%)", r, "")]);
            render(host, [Field::choice("end_top", tr!(app, "ui.studio.top"), second, ENDS)]);
            enter |= render(host, [Field::expr("end_rows2", tr!(app, "ui.yarn.rings"), t, ""), Field::expr("end_hole2", "Ø (%)", u, "")]);
            if *first == 4 || *second == 4 {
                enter |= render(host, [Field::expr("structure_thickness", tr!(app, "ui.structure.thickness"), &mut c.thickness, "")]);
            }
        }
        "Projection" => {
            render(host, [Field::choice("surface_projection", tr!(app, "ui.studio.projection"), first, MODES)]);
        }
        "Brick height" | "Crossing edit" => {
            enter |= render(host, [Field::expr("cell_column", "i", a, ""), Field::expr("cell_row", "j", b, "")]);
            if tool == "Crossing edit" {
                render(host, [Field::choice("crossing_edit", tr!(app, "ui.studio.strand"), first, EDITS)]);
            } else {
                enter |= render(host, [Field::expr("brick_height", "Z (%)", r, "")]);
            }
        }
        "Strap band" => {
            enter |= render(
                host,
                [Field::expr("band_z", tr!(app, "ui.studio.position"), a, ""), Field::expr("band_width", tr!(app, "ui.studio.width"), b, "")],
            )
        }
        "Brick layout" => {
            enter |= render(
                host,
                [
                    Field::expr("structure_pitch", tr!(app, "ui.width"), &mut c.pitch, ""),
                    Field::expr("structure_thickness", tr!(app, "ui.height"), &mut c.thickness, ""),
                ],
            );
            enter |= render(host, [Field::expr("structure_gap", tr!(app, "ui.structure.gap"), &mut c.gap, "")]);
        }
        "Coating" => enter |= render(host, [Field::expr("structure_thickness", tr!(app, "ui.structure.thickness"), &mut c.thickness, "")]),
        "Custom field" | "Angular field" => enter |= render(host, [Field::text("material_formula", "f(x,y,z)", &mut d.formula, "")]),
        "Nested blend" | "Radial blend" | "Partition blend" | "Threshold blend" => {
            enter |= render(
                host,
                [Field::expr("mix_parameter", if tool == "Nested blend" { "N" } else { tr!(app, "ui.studio.position") }, &mut c.level, "")],
            );
        }
        "Paint mask" | "Erase mask" | "Guide X" | "Guide Y" | "Yarn sketch" => {
            let brush = matches!(tool, "Paint mask" | "Erase mask");
            if brush {
                enter |= render(
                    host,
                    [
                        Field::expr("brush_radius", tr!(app, "ui.studio.brush"), &mut d.radius, ""),
                        Field::expr("brush_hardness", tr!(app, "ui.studio.hardness"), &mut d.hardness, ""),
                    ],
                );
            }
            host.structure_pad(
                &mut d.points,
                if brush { d.radius.parse::<f32>().unwrap_or(0.).clamp(0., 100.) } else { 0. },
                tool.starts_with("Guide"),
            );
            let (mut undo, mut clear) = (false, false);
            render(
                host,
                [
                    Field::action("chart_undo", tr!(app, "ui.studio.undo"), !d.points.is_empty(), &mut undo),
                    Field::action("chart_clear", tr!(app, "ui.studio.clear"), !d.points.is_empty(), &mut clear),
                ],
            );
            if undo {
                d.points.pop();
            }
            if clear {
                d.points.clear();
            }
        }
        _ => {}
    }
    enter
}
