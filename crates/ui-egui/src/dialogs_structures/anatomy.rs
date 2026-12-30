//! One picker, batch operation and history entry per affected region.
use super::*;
use cad_geom::structures::anatomy::PATTERNS;

impl Form {
    pub(crate) fn is_atlas_import(&self) -> bool {
        self.family == "anatomy" && self.rig.is_some() && self.pattern == PATTERNS.len()
    }
}

pub(super) fn rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Form) -> bool {
    let modes = [
        tr!(app, "ui.anatomy.joint"),
        tr!(app, "ui.anatomy.soft"),
        tr!(app, "ui.anatomy.placement"),
        tr!(app, "ui.anatomy.layers"),
        tr!(app, "ui.anatomy.dermis"),
        tr!(app, "ui.anatomy.fat"),
        tr!(app, "ui.anatomy.core"),
        tr!(app, "ui.anatomy.atlas"),
        tr!(app, "ui.anatomy.chain"),
    ];
    if c.rig.is_some() && app.session.model.state().bodies.is_empty() {
        c.pattern = PATTERNS.len();
    } else {
        let choices = if c.rig.is_some() { &modes[..] } else { &modes[..7] };
        render(host, [Field::choice("anatomy_kind", tr!(app, "cmd.structure.anatomy"), &mut c.pattern, choices)]);
    }
    if c.is_atlas_import() {
        let [path, members] = &mut c.atlas;
        return render(
            host,
            [
                Field::text("anatomy_archive", tr!(app, "ui.anatomy.atlas"), path, "atlas.npz"),
                Field::text("anatomy_members", tr!(app, "ui.anatomy.members"), members, "0 1 2"),
            ],
        );
    }
    if c.pattern == PATTERNS.len() + 1
        && let Some(rig) = c.rig.as_mut()
    {
        return render(
            host,
            [
                Field::text("anatomy_rig", tr!(app, "ui.anatomy.chain"), rig, "JSON"),
                Field::expr("structure_end", tr!(app, "ui.anatomy.progress"), &mut c.end, ""),
            ],
        );
    }
    let Some(&tool) = PATTERNS.get(c.pattern) else {
        return false;
    };
    if matches!(tool, "Tissue set" | "Fat" | "Core" | "Dermis") {
        let mut enter = render(host, [Field::expr("structure_skin", tr!(app, "ui.anatomy.dermis"), &mut c.skin, "")]);
        if tool != "Dermis" {
            enter |= render(host, [Field::expr("structure_pitch", tr!(app, "ui.anatomy.fat"), &mut c.pitch, "")]);
        }
        return enter;
    }
    let mut enter = render(
        host,
        [
            Field::expr("texture_offset_u", "X", &mut c.offset_u, ""),
            Field::expr("texture_offset_v", "Y", &mut c.offset_v, ""),
            Field::expr("structure_gap", "Z", &mut c.gap, ""),
        ],
    );
    if tool == "Region placement" {
        return render(
            host,
            [
                Field::expr("structure_start", "ΔX (%)", &mut c.start, ""),
                Field::expr("structure_level", "ΔY (%)", &mut c.level, ""),
                Field::expr("structure_gradient", "ΔZ (%)", &mut c.gradient, ""),
            ],
        ) || enter;
    }
    enter |= render(
        host,
        [
            Field::choice("structure_axis", tr!(app, "ui.structure.axis"), &mut c.axis, &AXES[..6]),
            Field::expr("structure_angle", tr!(app, "ui.angle"), &mut c.angle, ""),
        ],
    );
    if tool == "Soft joint" {
        enter |= render(
            host,
            [
                Field::choice("anatomy_distal", tr!(app, "ui.anatomy.distal"), &mut c.profile, &AXES[..6]),
                Field::expr("structure_thickness", tr!(app, "ui.anatomy.half"), &mut c.thickness, ""),
            ],
        );
    }
    enter
}

type Batch = Vec<(String, Value)>;

fn imports(app: &SolveApp, [path, member_list]: &[String; 2]) -> Result<Batch, String> {
    let invalid = || tr!(app, "ui.anatomy.invalid").to_owned();
    let path = path.trim().trim_matches('"');
    if path.len() > 32767 || !path.to_ascii_lowercase().ends_with(".npz") || member_list.len() > 4096 {
        return Err(invalid());
    }
    let stem = std::path::Path::new(path).file_stem().and_then(|s| s.to_str()).ok_or_else(invalid)?;
    let mut out = Vec::new();
    let mut seen = std::collections::BTreeSet::new();
    let state = app.session.model.state();
    for id in member_list.split(|c: char| c == ',' || c.is_whitespace()).filter(|s| !s.is_empty()) {
        if id.len() > 64 || !id.chars().all(|c| c.is_ascii_alphanumeric() || matches!(c, '.' | '_' | '-')) {
            return Err(invalid());
        }
        let name = format!("{stem}-{id}");
        if !seen.insert(id) || state.body(&name).is_some() || app.session.doc.find_feature(&name).is_some() {
            continue;
        }
        if out.len() >= 32 {
            return Err(invalid());
        }
        out.push(("file.insert_mesh".into(), json!({"path":path,"atlas_member":id,"name":name,"origin":false})));
    }
    if out.is_empty() {
        return Err(invalid());
    }
    Ok(out)
}

pub(super) fn commands(app: &SolveApp, c: &Form, inputs: &[SelInput]) -> Result<Batch, String> {
    if c.is_atlas_import() {
        return imports(app, &c.atlas);
    }
    if c.pattern == PATTERNS.len() + 1
        && let Some(rig) = c.rig.as_ref()
    {
        return chain(app, rig, &c.end);
    }
    let Some(&tool) = PATTERNS.get(c.pattern) else {
        return Err(tr!(app, "cmd.structure.anatomy").into());
    };
    let mut out = Vec::new();
    let mut seen = std::collections::BTreeSet::new();
    for item in crate::selection::items(inputs, 0) {
        let Sel::Body { name } = item else {
            return Err(tr!(app, "error.structure.body").into());
        };
        if !seen.insert(name) {
            continue;
        }
        let mut data = json!({"body":name,"pattern":tool,"pitch":"4 mm","thickness":"1 mm"});
        if matches!(tool, "Joint" | "Soft joint" | "Region placement") {
            data["offset_u"] = json!(c.offset_u);
            data["offset_v"] = json!(c.offset_v);
            data["gap"] = json!(c.gap);
            if tool == "Region placement" {
                data["start"] = json!(c.start);
                data["level"] = json!(c.level);
                data["gradient"] = json!(c.gradient);
            } else {
                data["axis"] = json!(AXES.get(c.axis));
                data["angle"] = json!(c.angle);
                if tool == "Soft joint" {
                    data["profile"] = json!(AXES.get(c.profile));
                    data["thickness"] = json!(c.thickness);
                }
            }
        } else {
            data["skin"] = json!(c.skin);
            if tool != "Dermis" {
                data["pitch"] = json!(c.pitch);
            }
        }
        out.push((c.id.into(), data));
    }
    if out.is_empty() || (c.rig.is_none() && out.len() != 1) {
        return Err(tr!(app, "error.structure.body").into());
    }
    Ok(out)
}

#[derive(serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct Joint {
    name: String,
    parent: Option<String>,
    axis: String,
    pivot: [f64; 3],
    angle: String,
    #[serde(default)]
    bodies: Vec<String>,
    #[serde(default)]
    tissues: Vec<String>,
    moving_side: Option<String>,
    half_width: Option<f64>,
}

// The pivot and axis of every joint are in the same rest coordinates.
// Apply distal motion first, then the entire parent chain. The resulting
// entries are ordinary editable commands, including their angle expressions.
fn chain(app: &SolveApp, text: &str, progress: &str) -> Result<Batch, String> {
    let invalid = || tr!(app, "ui.anatomy.invalid_chain").to_owned();
    if text.len() > 65536 || progress.trim().is_empty() || progress.len() > 256 {
        return Err(invalid());
    }
    let joints: Vec<Joint> = serde_json::from_str(text).map_err(|_| invalid())?;
    if !(1..=192).contains(&joints.len()) {
        return Err(invalid());
    }
    let mut by_name = std::collections::BTreeMap::new();
    for joint in &joints {
        if joint.name.trim().is_empty()
            || joint.name.len() > 80
            || by_name.insert(joint.name.as_str(), joint).is_some()
            || !AXES[..6].contains(&joint.axis.as_str())
            || joint.angle.len() > 256
            || joint.angle.trim().is_empty()
            || !joint.pivot.iter().all(|p| p.is_finite())
        {
            return Err(invalid());
        }
    }
    let state = app.session.model.state();
    let mut bound = std::collections::BTreeSet::new();
    let mut result = Vec::new();
    for root in &joints {
        let mut lineage = vec![root];
        let mut current = root;
        while let Some(parent) = current.parent.as_deref() {
            if lineage.len() >= joints.len() {
                return Err(invalid());
            }
            current = *by_name.get(parent).ok_or_else(invalid)?;
            lineage.push(current);
        }
        for (name, soft) in root.bodies.iter().map(|s| (s, false)).chain(root.tissues.iter().map(|s| (s, true))) {
            if !bound.insert(name) || state.body(name).is_none_or(|b| b.voxel.is_none()) {
                return Err(invalid());
            }
            for (depth, joint) in lineage.iter().enumerate() {
                if result.len() >= 512 {
                    return Err(invalid());
                }
                let [x, y, z] = joint.pivot.map(|v| format!("{v} mm"));
                let label = app.session.doc.unique_name(&format!("{} {}", joint.name, name));
                let mut data = json!({
                    "name":label, "body":name, "pattern":"Joint","axis":joint.axis,
                    "offset_u":x,"offset_v":y,"gap":z,
                    "angle":format!("({}) * ({progress}) / 100",joint.angle),
                    "pitch":"4 mm","thickness":"1 mm"
                });
                if soft && depth == 0 {
                    let side = joint.moving_side.as_deref().filter(|s| AXES[..6].contains(s)).ok_or_else(invalid)?;
                    let band = joint.half_width.filter(|v| *v > 0.).ok_or_else(invalid)?;
                    data["pattern"] = json!("Soft joint");
                    data["profile"] = json!(side);
                    data["thickness"] = json!(format!("{band} mm"));
                }
                result.push(("structure.anatomy".into(), data));
            }
        }
    }
    if result.is_empty() {
        return Err(invalid());
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn anatomy_atlas_choices_deduplicate_without_loading_preview() {
        let mut h = crate::scenario::Harness::new();
        h.app.run("file.new", json!({"mode":"voxel"})).unwrap();
        let mut d = crate::dialogs::Dialog::for_command(&h.app, "structure.anatomy").unwrap();
        let Kind::Structure(c) = &mut d.kind else { panic!() };
        c.pattern = PATTERNS.len();
        c.atlas = ["atlas.npz".into(), "3 3,4".into()];
        let batch = commands(&h.app, c, &d.inputs).unwrap();
        assert_eq!(batch.len(), 2);
        assert_eq!(batch[0].0, "file.insert_mesh");
        assert_eq!(batch[1].1["atlas_member"], "4");
        c.atlas[1] = "../part".into();
        assert!(commands(&h.app, c, &d.inputs).is_err());
        assert!(!d.previews());
        assert!(crate::dialogs::preview_commands(&h.app, &d).unwrap().is_empty());
    }

    #[test]
    fn anatomy_tissue_feature_reopens_and_joint_group_keeps_one_pose_per_body() {
        let mut h = crate::scenario::Harness::new();
        h.app.run("file.new", json!({"mode":"voxel","voxel_spacing":0.5})).unwrap();
        h.app.run("solid.box", json!({"body_name":"Envelope","length":20,"width":20,"height":20})).unwrap();
        h.app.run("structure.anatomy", json!({"body":"Envelope","pattern":"Tissue set","pitch":4,"thickness":1,"skin":2})).unwrap();
        let model = h.app.session.model.state();
        assert_eq!(model.bodies.len(), 3);
        assert!(model.bodies.iter().all(|b| b.voxel.is_some()));
        let (Kind::Structure(form), inputs, _) = for_feature(&h.app, &h.app.session.doc.features[1].kind).unwrap() else { panic!() };
        let replay = commands(&h.app, &form, &inputs).unwrap();
        assert_eq!(replay[0].1["pattern"], "Tissue set");
        assert!(form.rig.is_none());
        assert!(!inputs[0].multi);
        let (Kind::Structure(mut form), mut inputs) = start(&h.app, "structure.anatomy").unwrap() else { panic!() };
        assert!(inputs[0].multi);
        form.pattern = 0;
        form.angle = "20 deg".into();
        inputs[0].items.push(Sel::Body { name: "Envelope".into() });
        inputs[0].items.extend(model.bodies.iter().map(|b| Sel::Body { name: b.name.clone() }));
        let actions = commands(&h.app, &form, &inputs).unwrap();
        assert_eq!(actions.len(), 3);
        for (id, params) in actions {
            assert_eq!(params["angle"], "20 deg");
            h.app.run(&id, params).unwrap();
        }
        assert_eq!(h.app.session.doc.features.len(), 5);
        h.app.run("edit.undo", json!({})).unwrap();
        assert_eq!(h.app.session.doc.features.len(), 4);
        h.app.run("edit.redo", json!({})).unwrap();
        assert_eq!(h.app.session.doc.features.len(), 5);
    }

    #[test]
    fn anatomy_chain_follows_parents_and_refuses_cycles() {
        let mut h = crate::scenario::Harness::new();
        h.app.run("file.new", json!({"mode":"voxel","voxel_spacing":0.5})).unwrap();
        h.app.run("solid.box", json!({"body_name":"Arm","length":4,"width":4,"height":4})).unwrap();
        let mut joints = json!([
            {"name":"Shoulder","axis":"X","pivot":[0.,0.,0.],"angle":"90 deg"},
            {"name":"Elbow","parent":"Shoulder","axis":"Z","pivot":[0.,0.,0.],"angle":"90 deg","bodies":["Arm"]}
        ]);
        let batch = chain(&h.app, &joints.to_string(), "100").unwrap();
        assert_eq!(batch.len(), 2);
        assert_eq!(batch[0].1["axis"], "Z");
        assert_eq!(batch[1].1["axis"], "X");
        for (id, params) in batch {
            h.app.run(&id, params).unwrap();
        }
        let state = h.app.session.model.state();
        let arm = state.body("Arm").unwrap().voxel.as_ref().unwrap();
        assert!(arm.sample([-2., -2., 2.]) > 0.);
        joints[0]["parent"] = json!("Elbow");
        assert!(chain(&h.app, &joints.to_string(), "50").is_err());
    }
}
