use cad_values::Vec3;
use serde_json::json;
use solidcraft_engine::{PickMode, Sel};

use crate::scenario::Harness;
use crate::viewport::Hit;

/// A 40 × 30 × 20 box `Base` with a 10 mm cube joined on top: its top face is the cube's feature's,
/// its bottom face the box's. Returns the two features' ids.
fn stacked(h: &mut Harness) -> (u64, u64) {
    h.app.run("solid.box", json!({"length": 40, "width": 30, "height": 20, "body_name": "Base"})).unwrap();
    h.app.run("solid.box", json!({"length": 10, "width": 10, "height": 10, "corner": [0, 0, 20], "operation": "join"})).unwrap();
    let ids: Vec<u64> = h.app.session.doc.features.iter().map(|f| f.id).collect();
    (ids[0], ids[1])
}

/// The face of `body` whose triangles lie highest (`top`) or lowest, as a hit.
fn face(h: &Harness, body: &str, top: bool) -> Hit {
    let st = crate::open_meshing::session_world(&h.app.session);
    let m = st.body(body).unwrap().mesh();
    let mut faces: std::collections::BTreeMap<u32, (Vec3, f64)> = Default::default();
    for (t, f) in m.triangles.iter().zip(&m.tri_face) {
        let [a, b, c] = m.tri(t).unwrap();
        let e = faces.entry(*f).or_insert((Vec3::ZERO, 0.0));
        e.0 += (a + b + c) / 3.0;
        e.1 += 1.0;
    }
    let (index, point) = faces
        .into_iter()
        .map(|(f, (sum, n))| (f as usize, sum / n))
        .max_by(|a, b| if top { a.1.z.total_cmp(&b.1.z) } else { b.1.z.total_cmp(&a.1.z) })
        .unwrap();
    Hit::Face { body: body.into(), index, point }
}

fn picks(h: &Harness, hit: &Hit) -> Option<Sel> {
    crate::viewport::candidate(&h.app, std::slice::from_ref(hit)).map(|(_, sel)| sel)
}

fn set_mode(h: &mut Harness, mode: PickMode) {
    h.call("engine.execute", json!({"command": "select.mode", "params": {"mode": mode}}));
    h.frames(1);
    assert_eq!(h.app.ui.pick_mode, mode);
}

#[test]
fn selection_strip_switches_and_clears_solid_presets() {
    use crate::select_other::AreaFilter;
    let mut h = Harness::new();
    h.app.home.open = false;
    h.frames(3);
    let first = crate::scenario::rect_of("selection_strip:point").unwrap();
    let last = crate::scenario::rect_of("selection_strip:body").unwrap();
    assert!((first.union(last).center().x - h.ctx.content_rect().center().x).abs() <= 1.0);
    assert!(first.top() >= crate::scenario::rect_of("toolbar_tab:MODEL").unwrap().bottom());
    h.step(&json!({"click": {"handle": "tab:SURFACE"}})).unwrap();
    assert_eq!(crate::scenario::rect_of("selection_strip:point"), Some(first));
    for (key, preset) in [("point", AreaFilter::Vertices), ("line", AreaFilter::Edges), ("surface", AreaFilter::Faces), ("body", AreaFilter::Bodies)]
    {
        let handle = format!("selection_strip:{key}");
        assert_eq!(crate::scenario::rect_of(&handle).unwrap().size(), egui::Vec2::splat(25.0));
        h.step(&json!({"click": {"handle": handle}})).unwrap();
        assert!(preset.active(&h.app), "{key}");
    }
    h.step(&json!({"click": {"handle": "selection_strip:body"}})).unwrap();
    assert!(AreaFilter::All.active(&h.app));
}

#[test]
fn selection_strip_clicks_on_a_box_respect_the_filter() {
    check_box_selection("cad");
}

#[test]
fn selection_strip_clicks_on_a_voxel_box_respect_the_filter() {
    check_box_selection("voxel");
}

fn check_box_selection(mode: &str) {
    let mut h = Harness::new();
    h.app.run("file.new", json!({"mode":mode})).unwrap();
    h.app.run("solid.box", json!({"length":20,"width":20,"height":20,"corner":[0,0,0]})).unwrap();
    h.app.set_origin_shown(false);
    h.call("ui.view", json!({"view":"top"}));
    h.call("ui.view", json!({"view":"fit"}));
    h.frames(3);
    for (kind, x, y, offset) in [("body", 10., 10., 0.), ("surface", 10., 10., 0.), ("line", 10., 0., 8.), ("point", 20., 0., 9.)] {
        h.step(&json!({"click":{"handle":format!("selection_strip:{kind}")}})).unwrap();
        h.frames(30);
        let proj = crate::viewport::projection(&h.app, h.app.viewport.rect.unwrap());
        let at = proj.to_screen(Vec3::new(x, y, 20.)).unwrap() + egui::vec2(0., offset);
        let click = json!({"x":at.x,"y":at.y});
        if kind == "surface" {
            assert!(h.app.session.selection.is_empty());
        }
        let hits = crate::viewport::pick(&h.app, &proj, at);
        let candidate = crate::viewport::candidate(&h.app, &hits);
        let result = h.call("ui.click", click);
        let selected = h.app.session.selection.as_slice();
        assert!(
            matches!(
                (kind, selected),
                ("body", [Sel::Body { .. }]) | ("surface", [Sel::Face { .. }]) | ("line", [Sel::Edge { .. }]) | ("point", [Sel::Vertex { .. }])
            ),
            "{mode} {kind} at {at:?}: {selected:?}, candidate {candidate:?}, viewport {:?}, nav {:?}, result {result}",
            h.app.viewport.rect,
            h.app.viewport.layout.as_ref().map(|l| l.navigation)
        );
    }
}

#[test]
fn texture_respects_body_and_surface_before_and_during_picking() {
    let mut h = Harness::new();
    h.app.run("file.new", json!({"mode":"voxel"})).unwrap();
    h.app.run("solid.box", json!({"length":10,"width":10,"height":10,"body_name":"Block"})).unwrap();
    let point = Vec3::new(5., 5., 10.);
    let hit = Hit::Face { body: "Block".into(), index: 0, point };
    let hits = std::slice::from_ref(&hit);
    for (mode, expected) in
        [(PickMode::Bodies, Sel::Body { name: "Block".into() }), (PickMode::Faces, Sel::Face { body: "Block".into(), index: 0, point })]
    {
        h.app.ui.pick_mode = mode;
        h.app.session.selection = vec![expected.clone()];
        let d = crate::dialogs::Dialog::for_command(&h.app, "structure.texture").unwrap();
        assert_eq!(d.inputs[0].items, [expected.clone()]);
        h.app.session.selection.clear();
        h.app.dialog = crate::dialogs::Dialog::for_command(&h.app, "structure.texture");
        assert!(h.app.dialog.is_some());
        assert_eq!(crate::viewport::candidate(&h.app, hits).unwrap().1, expected);
        assert_eq!(crate::viewport::candidates(&h.app, hits)[0].1, expected);
        h.app.dialog = None;
    }
}

#[test]
fn voxel_structure_body_mode_uses_only_an_unambiguous_target() {
    let mut h = Harness::new();
    h.app.run("file.new", json!({"mode":"voxel"})).unwrap();
    h.app.run("solid.box", json!({"length":10,"width":10,"height":10,"body_name":"Block"})).unwrap();
    h.app.ui.pick_mode = PickMode::Bodies;
    for id in ["structure.texture", "structure.network"] {
        let (_, inputs) = crate::dialogs_structures::start(&h.app, id).unwrap();
        assert_eq!(inputs[0].items, [Sel::Body { name: "Block".into() }]);
    }
    h.app.run("solid.box", json!({"corner":[20,0,0],"length":10,"width":10,"height":10,"operation":"new"})).unwrap();
    for id in ["structure.texture", "structure.network"] {
        let (_, inputs) = crate::dialogs_structures::start(&h.app, id).unwrap();
        assert!(inputs[0].items.is_empty());
    }
}

#[test]
fn voxel_extrusion_face_drives_texture() {
    for (tool, before) in [("structure.texture", true), ("structure.texture", false)] {
        let mut h = Harness::new();
        h.app.home.show(0);
        h.app.ui.pick_mode = PickMode::Bodies;
        h.app.ui.visual_style = 1;
        h.frames(3);
        h.step(&json!({"click":{"handle":"home:voxel"}})).unwrap();
        h.frames(3);
        h.app.run("sketch.create", json!({"plane":"XY"})).unwrap();
        h.app.run("sketch.rectangle.two_point", json!({"p0":[-6,-6],"p1":[6,6]})).unwrap();
        h.app.run("sketch.finish", json!({})).unwrap();
        h.app.run("solid.extrude", json!({"distance":10,"body_name":"Block"})).unwrap();
        h.frames(4);
        for (kind, point) in [("point", Vec3::new(6., -6., 10.)), ("line", Vec3::new(6., -6., 5.))] {
            h.step(&json!({"click":{"handle":format!("selection_strip:{kind}")}})).unwrap();
            h.frames(3);
            let proj = crate::viewport::projection(&h.app, h.app.viewport.rect.unwrap());
            let at = proj.to_screen(point).unwrap();
            h.call("ui.move", json!({"x":at.x,"y":at.y}));
            h.frames(2);
            assert!(
                matches!((kind, &h.app.viewport.hover), ("point", Some(Hit::Vertex { .. })) | ("line", Some(Hit::Edge { .. }))),
                "{kind}: {:?}",
                h.app.viewport.hover
            );
            h.call("ui.click", json!({"x":at.x,"y":at.y}));
            assert!(
                matches!((kind, h.app.session.selection.as_slice()), ("point", [Sel::Vertex { .. }]) | ("line", [Sel::Edge { .. }])),
                "{kind}: {:?}",
                h.app.session.selection
            );
        }
        h.step(&json!({"click":{"handle":"selection_strip:surface"}})).unwrap();
        if !before {
            h.app.start(tool);
        }
        h.frames(24);
        let proj = crate::viewport::projection(&h.app, h.app.viewport.rect.unwrap());
        let at = proj.to_screen(Vec3::new(0., -6., 5.)).unwrap();
        h.call("ui.move", json!({"x":at.x,"y":at.y}));
        h.frames(2);
        assert!(matches!(h.app.viewport.hover, Some(Hit::Face { .. })), "{:?}", h.app.viewport.hover);
        let feedback = crate::viewport::build_highlight(&h.app);
        assert!(!feedback.tris.is_empty() || feedback.blocks.iter().any(|block| !block.bytes.vertices.is_empty()), "missing voxel face fill");
        h.call("ui.click", json!({"x":at.x,"y":at.y}));
        if before {
            assert!(matches!(h.app.session.selection.as_slice(), [Sel::Face { .. }]), "{:?}", h.app.session.selection);
            h.app.start(tool);
        }
        let d = h.app.dialog.as_ref().unwrap();
        let crate::dialogs::Kind::Structure(form) = &d.kind else { panic!() };
        let batch = crate::dialogs_structures::commands(&h.app, form, &d.inputs).unwrap();
        assert_eq!(batch[0].1["axis"], "Auto");
        assert!(batch[0].1["face"].is_array());
        crate::dialogs::confirm(&mut h.app);
        h.settle();
        assert_eq!(h.app.session.doc.features.len(), 3, "{tool}: {:?}", h.app.status);
        let state = h.app.session.model.state();
        let body = state.body("Block").unwrap();
        let (points, _) = body.body.triangle_mesh().unwrap();
        assert!(points.iter().any(|p| p.y < -6.1), "{tool}");
        assert!(points.iter().all(|p| p.y <= 6.01), "{tool}");
    }
}

#[test]
fn voxel_extrusion_strip_picks_and_toggles_each_kind() {
    let mut h = Harness::new();
    h.app.run("file.new", json!({"mode":"voxel"})).unwrap();
    h.app.run("sketch.create", json!({"plane":"XY"})).unwrap();
    h.app.run("sketch.rectangle.two_point", json!({"p0":[0,0],"p1":[21.3,19.7]})).unwrap();
    h.app.run("sketch.finish", json!({})).unwrap();
    h.app.run("solid.extrude", json!({"distance":10.3,"body_name":"Block"})).unwrap();
    h.app.run("solid.box", json!({"corner":[32,0,0],"length":10,"width":10,"height":10,"operation":"new"})).unwrap();
    h.app.set_origin_shown(false);
    h.call("ui.view", json!({"view":"fit"}));
    h.frames(4);
    let v = Vec3::new;
    for (kind, a, b) in [
        ("point", v(21.3, 0., 10.3), v(0., 0., 10.3)),
        ("line", v(10., 0., 10.3), v(21.3, 10., 10.3)),
        ("surface", v(10., 10., 10.3), v(10., 0., 5.)),
        ("body", v(10., 10., 10.3), v(37., 5., 10.)),
    ] {
        h.step(&json!({"click":{"handle":format!("selection_strip:{kind}")}})).unwrap();
        for (point, count) in [(a, 1), (b, 2), (a, 1)] {
            h.frames(24);
            let proj = crate::viewport::projection(&h.app, h.app.viewport.rect.unwrap());
            let at = proj.to_screen(point).unwrap() + egui::vec2(-4., 3.);
            h.call("ui.click", json!({"x":at.x,"y":at.y}));
            let selected = &h.app.session.selection;
            assert_eq!(selected.len(), count, "{kind} at {at:?} {point:?}: {selected:?}, hits {:?}", crate::viewport::pick(&h.app, &proj, at));
            assert!(
                selected.iter().all(|s| matches!(
                    (kind, s),
                    ("point", Sel::Vertex { .. }) | ("line", Sel::Edge { .. }) | ("surface", Sel::Face { .. }) | ("body", Sel::Body { .. })
                )),
                "{kind}: {selected:?}"
            );
        }
    }
}

#[test]
fn solid_presets_limit_hits_and_restore_all() {
    use crate::select_other::AreaFilter;
    let mut h = Harness::new();
    h.app.home.open = false;
    h.frames(2);
    let hits = [
        Hit::Face { body: "Base".into(), index: 0, point: Vec3::ZERO },
        Hit::Edge { body: "Base".into(), index: 0, mid: Vec3::ZERO, point: Vec3::ZERO },
        Hit::Vertex { body: "Base".into(), point: Vec3::ZERO },
    ];
    for (key, preset, expected) in [
        ("body", AreaFilter::Bodies, [true, false, false]),
        ("surface", AreaFilter::Faces, [true, false, false]),
        ("line", AreaFilter::Edges, [false, true, false]),
        ("point", AreaFilter::Vertices, [false, false, true]),
        ("all", AreaFilter::All, [true; 3]),
    ] {
        h.step(&json!({"click": {"handle": "nav:slot:selection_mode"}})).unwrap();
        h.step(&json!({"click": {"handle": format!("nav:selection:preset:{key}")}})).unwrap();
        assert!(preset.active(&h.app));
        assert_eq!(hits.each_ref().map(|hit| crate::selection_mode::allowed(&h.app, hit)), expected);
        assert_eq!(h.app.ui.pick_mode == PickMode::Bodies, preset == AreaFilter::Bodies);
    }
}

/// Each mode turns a click on a face into its own kind of object (#4255); without components a
/// body is its own part and component, and the sketch mode picks no faces at all.
#[test]
fn each_mode_picks_its_object_from_a_face() {
    let mut h = Harness::new();
    let (block, cube) = stacked(&mut h);
    let (top, bottom) = (face(&h, "Base", true), face(&h, "Base", false));
    let Hit::Face { index, .. } = top else { panic!("a face") };
    set_mode(&mut h, PickMode::Faces);
    assert!(matches!(picks(&h, &top), Some(Sel::Face { index: i, .. }) if i == index));
    let body = Some(Sel::Body { name: "Base".into() });
    set_mode(&mut h, PickMode::Bodies);
    assert_eq!(picks(&h, &top), body);
    set_mode(&mut h, PickMode::Features);
    assert_eq!(picks(&h, &top), Some(Sel::Feature { id: cube }));
    assert_eq!(picks(&h, &bottom), Some(Sel::Feature { id: block }));
    for mode in [PickMode::Parts, PickMode::Components] {
        set_mode(&mut h, mode);
        assert_eq!(picks(&h, &top), body, "{mode:?}");
    }
    set_mode(&mut h, PickMode::Sketch);
    assert_eq!(picks(&h, &top), None);
}

/// Parts picks the innermost placement holding the body, Components the top-level one; a body of
/// the top-level design is still its own.
#[test]
fn parts_and_components_pick_the_placements_holding_the_body() {
    let mut h = Harness::new();
    h.app.run("component.create", json!({"name": "Frame"})).unwrap();
    h.app.run("component.create", json!({"name": "Bracket", "parent": "Frame"})).unwrap();
    h.app.run("solid.box", json!({"length": 20, "width": 20, "height": 5, "body_name": "Plate"})).unwrap();
    h.app.run("component.activate", json!({"component": 0})).unwrap();
    h.app.run("solid.box", json!({"length": 10, "width": 10, "height": 10, "corner": [50, 0, 0], "body_name": "Loose"})).unwrap();
    let occurrences = &h.app.session.doc.occurrences;
    let frame = occurrences.iter().find(|o| o.parent == 0).unwrap().id;
    let bracket = occurrences.iter().find(|o| o.parent != 0).unwrap().id;
    let plate = h.app.session.occurrence_bodies(&[frame, bracket], false).unwrap().remove(0);
    let (placed, loose) = (face(&h, &plate, true), face(&h, "Loose", true));
    set_mode(&mut h, PickMode::Parts);
    assert_eq!(picks(&h, &placed), Some(Sel::Occurrence { path: vec![frame, bracket] }));
    assert_eq!(picks(&h, &loose), Some(Sel::Body { name: "Loose".into() }));
    set_mode(&mut h, PickMode::Components);
    assert_eq!(picks(&h, &placed), Some(Sel::Occurrence { path: vec![frame] }));
    assert_eq!(picks(&h, &loose), Some(Sel::Body { name: "Loose".into() }));
}

/// The Parts mode and Render's Ctrl-drop share one walk (#6426 had its own): each copy of a
/// repeated, nested placement is its own part, and a body of the top-level design is its own.
#[test]
fn every_copy_of_a_repeated_nested_placement_is_its_own_part() {
    let mut h = Harness::new();
    let frame = h.app.run("component.create", json!({"name": "Frame"})).unwrap()["component"].as_u64().unwrap();
    h.app.run("component.create", json!({"name": "Bracket", "parent": "Frame"})).unwrap();
    h.app.run("solid.box", json!({"length": 20, "width": 20, "height": 5, "body_name": "Plate"})).unwrap();
    h.app.run("component.activate", json!({"component": "root"})).unwrap();
    h.app.run("occurrence.copy", json!({"component": "Bracket", "parent": "Frame", "translate": [30, 0, 0]})).unwrap();
    h.app.run("occurrence.copy", json!({"component": frame, "translate": [0, 50, 0]})).unwrap();
    h.app.run("solid.box", json!({"length": 10, "width": 10, "height": 10, "corner": [-50, 0, 0], "body_name": "Loose"})).unwrap();
    crate::browser::prepare_body_paths(&mut h.app);
    let bodies: Vec<String> = crate::open_meshing::session_world(&h.app.session).bodies.iter().map(|b| b.name.clone()).collect();
    let parts: Vec<Sel> = bodies.iter().map(|b| crate::selection_mode::part_of(&h.app, b)).collect();
    let paths: std::collections::BTreeSet<Vec<u64>> =
        parts.iter().filter_map(|p| if let Sel::Occurrence { path } = p { Some(path.clone()) } else { None }).collect();
    assert_eq!(paths.len(), 4, "two Brackets in each of two Frames: {paths:?}");
    assert!(paths.iter().all(|p| p.len() == 2), "{paths:?}");
    assert!(parts.contains(&Sel::Body { name: "Loose".into() }));
}

/// The selection filter narrows the mode: "Faces" off still lets a whole-object mode pick through
/// a face (as "Select bodies" did), edges and vertices belong to Faces & edges alone, and the
/// sketch kinds apply in every mode.
#[test]
fn the_filter_narrows_the_mode() {
    let mut h = Harness::new();
    stacked(&mut h);
    let top = face(&h, "Base", true);
    let edge = Hit::Edge { body: "Base".into(), index: 0, mid: Vec3::ZERO, point: Vec3::ZERO };
    let curve = Hit::SketchCurve { sketch: 1, id: "c1".into(), straight: true, point: Vec3::ZERO, ink_frame: None };
    let allowed = |h: &Harness, hit: &Hit| crate::selection_mode::allowed(&h.app, hit);
    h.app.ui.pick_off = vec!["faces".into()];
    set_mode(&mut h, PickMode::Faces);
    assert!(!allowed(&h, &top) && allowed(&h, &edge));
    for mode in [PickMode::Bodies, PickMode::Features, PickMode::Parts, PickMode::Components] {
        set_mode(&mut h, mode);
        assert!(allowed(&h, &top) && !allowed(&h, &edge), "{mode:?}");
    }
    h.app.ui.pick_off = vec!["edges".into()];
    set_mode(&mut h, PickMode::Faces);
    assert!(allowed(&h, &top) && !allowed(&h, &edge));
    set_mode(&mut h, PickMode::Sketch);
    assert!(!allowed(&h, &top) && !allowed(&h, &edge) && allowed(&h, &curve));
    // Sketch geometry is a sketch's own: no plane, axis or construction point.
    let plane = Hit::Plane { name: "XY".into(), point: Vec3::ZERO, feature: None };
    for construction in
        [plane.clone(), Hit::Axis { name: "Z".into(), feature: None }, Hit::ConstructionPoint { name: "Point1".into(), feature: None }]
    {
        assert!(!allowed(&h, &construction), "{construction:?}");
    }
    set_mode(&mut h, PickMode::Faces);
    assert!(allowed(&h, &plane), "every other mode picks a plane");
    set_mode(&mut h, PickMode::Sketch);
    h.app.ui.pick_off = vec!["sketch_curves".into()];
    assert!(!allowed(&h, &curve));
}

/// `select.mode`, `ui.set` (`pickMode`, and the older `pickBodies`) and `ui.inspect` reach the one
/// setting, which is saved with the preferences; an older "select bodies" opens as Bodies.
#[test]
fn the_mode_through_commands_ui_set_and_saved_preferences() {
    let mut h = Harness::new();
    set_mode(&mut h, PickMode::Features);
    assert_eq!(h.call("ui.inspect", json!({}))["result"]["ui"]["pickMode"], "features");
    assert!(h.app.run("select.mode", json!({"mode": "edges"})).is_err());
    assert_eq!(h.app.ui.pick_mode, PickMode::Features);
    h.call("ui.set", json!({"pickMode": "parts"}));
    assert_eq!(h.app.ui.pick_mode, PickMode::Parts);
    h.call("ui.set", json!({"pickBodies": true}));
    assert_eq!(h.app.ui.pick_mode, PickMode::Bodies);
    h.call("ui.set", json!({"pickBodies": false}));
    assert_eq!(h.app.ui.pick_mode, PickMode::Faces);
    // The older flags are each about one mode: true picks it, components before bodies; false goes back to Faces &
    // edges only from its own mode; a `pickMode` beside them wins.
    for (set, from, to) in [
        (json!({"pickComponents": true}), PickMode::Faces, PickMode::Parts),
        (json!({"pickComponents": true, "pickBodies": true}), PickMode::Faces, PickMode::Parts),
        (json!({"pickComponents": false}), PickMode::Parts, PickMode::Faces),
        (json!({"pickComponents": false}), PickMode::Bodies, PickMode::Bodies),
        (json!({"pickBodies": false}), PickMode::Parts, PickMode::Parts),
        (json!({"pickComponents": true, "pickMode": "features"}), PickMode::Faces, PickMode::Features),
    ] {
        set_mode(&mut h, from);
        h.call("ui.set", set.clone());
        assert_eq!(h.app.ui.pick_mode, to, "{set} from {from:?}");
    }
    // An older flag that isn't true or false is refused, as any `ui.set` value of the wrong kind is,
    // and changes nothing.
    set_mode(&mut h, PickMode::Features);
    for set in [json!({"pickBodies": "true"}), json!({"pickComponents": 1}), json!({"pickBodies": null, "tab": "MODEL"})] {
        let reply = h.call("ui.set", set.clone());
        assert_eq!(reply["ok"], false, "{set}: {reply}");
        assert_eq!(h.app.ui.pick_mode, PickMode::Features, "{set}");
    }
    let reopened = |prefs: &str| {
        let mut app = crate::SolveApp::new(Default::default(), Default::default());
        app.load_prefs(prefs);
        app.ui.pick_mode
    };
    for mode in PickMode::ALL {
        h.app.ui.pick_mode = mode;
        assert_eq!(reopened(&h.app.prefs()), mode);
    }
    assert_eq!(reopened(r#"{"pick_bodies": true}"#), PickMode::Bodies);
    assert_eq!(reopened(r#"{"pick_bodies": false}"#), PickMode::Faces);
    assert_eq!(reopened(r#"{"pick_mode": "dim", "pick_bodies": true}"#), PickMode::Faces);
}

/// The navigation bar's selection-mode slot (#6585): a menu row runs `select.mode`, and the slot
/// shows the mode's icon, a small button like its neighbours (owner, 12-09). The menu lists the five modes that pick from the model, then
/// sketch geometry.
#[test]
fn the_bar_slot_switches_the_mode_and_shows_it() {
    let mut h = Harness::new();
    h.frames(2);
    let slot = crate::navigation_bar::find("selection_mode").unwrap();
    for mode in [PickMode::Components, PickMode::Sketch, PickMode::Faces] {
        let log = h.app.session.log.len();
        h.step(&json!({"click": {"handle": "nav:slot:selection_mode"}})).unwrap();
        let rows: Vec<f32> = PickMode::ALL
            .iter()
            .map(|m| crate::scenario::handle_at(&format!("nav:selection:{}", crate::selection_mode::id(*m))).unwrap().y)
            .collect();
        assert!(rows.is_sorted(), "the menu lists the modes in order: {rows:?}");
        h.step(&json!({"click": {"handle": format!("nav:selection:{}", crate::selection_mode::id(mode))}})).unwrap();
        assert_eq!(h.app.ui.pick_mode, mode);
        let label = solidcraft_engine::find_command("select.mode").unwrap().label;
        let echo = solidcraft_ui_text::Locale::for_language(&h.app.preferences.language).format("ui.command_done", &[("command", label)]);
        assert!(h.app.session.log.iter().skip(log).any(|line| line == &echo), "{mode:?}: select.mode was not run");
        let icon = crate::navigation_slots::selection_mode_icons().find(|(m, _)| *m == mode).unwrap().1;
        assert_eq!(slot.current_icon(crate::navigation_slots::value(&h.app.ui, slot)), icon);
        // Icon only by default: the button's text is the slot's name, which its tooltip shows with the mode's.
        assert_eq!(crate::navigation_bar_view::slot_text(&h.app, slot), h.app.tr_by_id(slot.label));
    }
    // Render picks through its own filter, and an open sketch its own geometry: the slot leaves
    // the bar in both.
    let on_bar = |h: &mut Harness| {
        h.frames(2);
        crate::scenario::handle_at("nav:slot:selection_mode").is_some()
    };
    assert!(on_bar(&mut h));
    crate::render_workspace::enter(&mut h.app, true).unwrap();
    assert!(!on_bar(&mut h));
    crate::render_workspace::enter(&mut h.app, false).unwrap();
    assert!(on_bar(&mut h));
    h.app.run("sketch.create", json!({"plane": "XY"})).unwrap();
    assert!(!on_bar(&mut h));
}

/// The pointer lights what a click would pick: the hovered face's feature, its body; nothing
/// whole while a dialog is open.
#[test]
fn hover_lights_what_a_click_would_pick() {
    let mut h = Harness::new();
    let (_, cube) = stacked(&mut h);
    let top = face(&h, "Base", true);
    set_mode(&mut h, PickMode::Features);
    let shown = |h: &Harness, sel: Sel| crate::viewport::displayed_selection(&h.app, &sel);
    let lit = crate::selection_mode::hovered(&h.app, Some(&top));
    assert!(!lit.is_empty() && lit.iter().all(|s| matches!(s, Sel::Face { .. })), "{lit:?}");
    assert_eq!(lit, shown(&h, Sel::Feature { id: cube }));
    set_mode(&mut h, PickMode::Bodies);
    assert_eq!(crate::selection_mode::hovered(&h.app, Some(&top)), shown(&h, Sel::Body { name: "Base".into() }));
    set_mode(&mut h, PickMode::Faces);
    assert!(crate::selection_mode::hovered(&h.app, Some(&top)).is_empty());
    set_mode(&mut h, PickMode::Bodies);
    h.step(&json!({"start": "solid.fillet"})).unwrap();
    h.frames(1);
    assert!(h.app.dialog.is_some());
    assert!(crate::selection_mode::hovered(&h.app, Some(&top)).is_empty());
}

/// A real click on the model selects the mode's object; Select Other offers a body behind a face
/// only in Faces & edges (a whole-object mode already turns the face into one).
#[test]
fn a_click_and_select_other_follow_the_mode() {
    let mut h = Harness::new();
    let (block, _) = stacked(&mut h);
    h.call("ui.view", json!({"view": "front"}));
    h.call("ui.view", json!({"view": "fit"}));
    h.frames(2);
    // Low on the front face: the block's own face, below the cube.
    let r = h.app.viewport.rect.unwrap();
    let p = egui::pos2(r.center().x, r.center().y + r.height() * 0.15);
    // Body rows: Faces & edges adds one behind the face; Bodies' own pick is one; Features has none.
    let body_rows = |h: &Harness| {
        let proj = crate::viewport::projection(&h.app, h.app.viewport.rect.unwrap());
        crate::select_other::rows(&h.app, &proj, p).iter().filter(|row| matches!(row.sel, Sel::Body { .. })).count()
    };
    for (mode, want, rows) in [
        (PickMode::Faces, None, 1),
        (PickMode::Bodies, Some(Sel::Body { name: "Base".into() }), 1),
        (PickMode::Features, Some(Sel::Feature { id: block }), 0),
    ] {
        set_mode(&mut h, mode);
        h.app.session.selection.clear();
        // A click of its own, past the double-click window: a double-click on a face opens the
        // editor of its feature.
        h.frames(30);
        h.call("ui.click", json!({"x": p.x, "y": p.y}));
        let picked = h.app.session.selection.first().cloned();
        match &want {
            None => assert!(matches!(picked, Some(Sel::Face { .. })), "{mode:?}: {picked:?}"),
            Some(w) => assert_eq!(picked.as_ref(), Some(w), "{mode:?}"),
        }
        assert_eq!(body_rows(&h), rows, "{mode:?}");
    }
}

#[test]
fn pick_filters_count_toggle_and_reset_without_changing_the_mode() {
    let mut app = crate::SolveApp::new(Default::default(), Default::default());
    assert_eq!((app.ui.pick_mode, super::filters_off(&app)), (PickMode::Faces, 0), "faces, edges and vertices are all pickable by default");
    super::toggle_filter(&mut app, "vertices");
    super::toggle_filter(&mut app, "dimensions");
    assert_eq!(super::filters_off(&app), 2);
    super::toggle_filter(&mut app, "vertices");
    assert_eq!(super::filters_off(&app), 1);
    super::set(&mut app, PickMode::Bodies);
    assert_eq!(super::filters_off(&app), 1, "a mode keeps the filters it narrows by");
    app.ui.lasso_select = true;
    super::reset_filters(&mut app);
    assert_eq!((super::filters_off(&app), app.ui.lasso_select, app.ui.pick_mode), (0, false, PickMode::Bodies));
}

/// Pick only in this sketch (#29459): off, every pick is as before; on, a pick in the edited sketch
/// keeps only its own curves, points and profiles and an origin axis that is its own x or y. Tools
/// that reach into the model and dialogs other than the sketch's own still pick everything.
#[test]
fn pick_only_in_this_sketch_keeps_picks_to_the_edited_sketch() {
    use crate::sketch_pick_scope::{applies, keep_inside};
    use cad_values::Vec2;
    let mut h = Harness::new();
    stacked(&mut h);
    let other = h.app.run("sketch.create", json!({"plane": "XZ"})).unwrap()["sketch"].as_u64().unwrap();
    h.app.run("sketch.line", json!({"points": [[0, 0], [10, 10]]})).unwrap();
    h.app.run("sketch.finish", json!({})).unwrap();
    let own = h.app.run("sketch.create", json!({"plane": "XY"})).unwrap()["sketch"].as_u64().unwrap();
    h.frames(1);
    assert_eq!(crate::sketch_view::active_sketch(&h.app), Some(own));
    let curve = |sketch| Hit::SketchCurve { sketch, id: "l1".into(), straight: true, point: Vec3::ZERO, ink_frame: None };
    let axis = |name: &str| Hit::Axis { name: name.into(), feature: None };
    let top = face(&h, "Base", true);
    let all = vec![
        curve(own),
        Hit::SketchPoint { sketch: own, id: "origin".into(), at: Vec2::ZERO },
        Hit::Profile { sketch: own, index: 0 },
        axis("X"),
        axis("Z"),
        Hit::Axis { name: "X".into(), feature: Some(1) },
        curve(other),
        top.clone(),
        Hit::Edge { body: "Base".into(), index: 0, mid: Vec3::ZERO, point: Vec3::ZERO },
        Hit::Vertex { body: "Base".into(), point: Vec3::ZERO },
        Hit::Plane { name: "XZ".into(), point: Vec3::ZERO, feature: None },
    ];
    assert_eq!(keep_inside(&h.app, None, all.clone()), all, "off by default");
    h.app.preferences.sketch_picks_inside_only = true;
    assert_eq!(keep_inside(&h.app, None, all.clone()), all[..4].to_vec());

    // A real pick over the box's top face finds the face only with the option off.
    h.call("ui.view", json!({"view": "fit"}));
    h.frames(2);
    let at = h.at(&json!({"world": [30, 20, 20]})).unwrap();
    let proj = crate::viewport::projection(&h.app, h.app.viewport.rect.unwrap());
    let pos = egui::pos2(at[0] as f32, at[1] as f32);
    assert!(!crate::viewport::pick(&h.app, &proj, pos).iter().any(|hit| matches!(hit, Hit::Face { .. })));
    h.app.preferences.sketch_picks_inside_only = false;
    assert!(crate::viewport::pick(&h.app, &proj, pos).iter().any(|hit| matches!(hit, Hit::Face { .. })));
    h.app.preferences.sketch_picks_inside_only = true;

    // Drawing tools stay inside; tools and dialogs that take model geometry reach it.
    h.app.start("sketch.line");
    h.frames(1);
    assert!(applies(&h.app, h.app.tool.as_ref()));
    h.app.start("sketch.include_3d");
    h.frames(1);
    assert!(!applies(&h.app, h.app.tool.as_ref()));
    h.app.tool = None;
    h.app.start("sketch.project");
    h.frames(1);
    assert!(h.app.dialog.is_some());
    assert!(!applies(&h.app, None));
    h.app.dialog = None;

    // In a sketch on the box's top face the model's X axis isn't the sketch's own.
    h.app.run("sketch.finish", json!({})).unwrap();
    h.app.run("sketch.create", json!({"plane": {"face": [30, 20, 20]}, "project_edges": false})).unwrap();
    h.frames(1);
    assert_eq!(keep_inside(&h.app, None, vec![axis("X"), top]), Vec::<Hit>::new());
}

/// Pick only in this sketch (#29459): Include 3D Geometry still picks another sketch's point when
/// its click is handled (the tool is then out of `app.tool`), and an idle click takes the edited
/// sketch's own point even where another sketch's point lies nearer.
#[test]
fn pick_only_in_this_sketch_lets_include_3d_reach_out_and_keeps_the_own_point() {
    let mut h = Harness::new();
    let src = h.app.run("sketch.create", json!({"plane": "XY"})).unwrap()["sketch"].as_u64().unwrap();
    let theirs = h.app.run("sketch.point", json!({"point": [25, 15]})).unwrap()["point"].as_str().unwrap().to_string();
    h.app.run("sketch.finish", json!({})).unwrap();
    let dst = h.app.run("sketch.create", json!({"plane": "XY", "offset": 60})).unwrap()["sketch"].as_u64().unwrap();
    h.app.preferences.sketch_picks_inside_only = true;
    h.app.cam.yaw = 0.6;
    h.app.cam.pitch = 0.5;
    h.app.cam.target = Vec3::new(25.0, 15.0, 30.0);
    h.app.cam.distance = 180.0;
    h.app.start("sketch.include_3d");
    h.frames(2);
    let at = h.at(&json!({"world": [25, 15, 0]})).unwrap();
    h.call("ui.click", json!({"x": at[0], "y": at[1]}));
    h.frames(2);
    let wires = |h: &Harness| crate::open_meshing::session_world(&h.app.session).sketch(dst).unwrap().sketch.wires.len();
    assert_eq!(wires(&h), 1, "Include 3D Geometry takes the other sketch's point with the option on");
    h.app.tool = None;

    // Another sketch's point nearer the pointer than the edited sketch's own one.
    h.app.run("sketch.finish", json!({})).unwrap();
    let own_sketch = h.app.run("sketch.create", json!({"plane": "XY"})).unwrap()["sketch"].as_u64().unwrap();
    let own = h.app.run("sketch.point", json!({"point": [25.8, 15]})).unwrap()["point"].as_str().unwrap().to_string();
    h.frames(2);
    let proj = crate::viewport::projection(&h.app, h.app.viewport.rect.unwrap());
    let screen = |p: Vec3| proj.to_screen(p).unwrap();
    let (s_theirs, s_own) = (screen(Vec3::new(25.0, 15.0, 0.0)), screen(Vec3::new(25.8, 15.0, 0.0)));
    let apart = s_theirs.distance(s_own);
    assert!((3.0..6.0).contains(&apart), "the two points are {apart} px apart");
    let pos = s_theirs + (s_theirs - s_own).normalized() * 1.0;
    let first = |h: &Harness| {
        crate::viewport::pick(&h.app, &proj, pos).into_iter().find_map(|hit| match hit {
            Hit::SketchPoint { sketch, id, .. } => Some((sketch, id)),
            _ => None,
        })
    };
    h.app.preferences.sketch_picks_inside_only = false;
    assert_eq!(first(&h), Some((src, theirs)), "off: the nearer point of the other sketch");
    h.app.preferences.sketch_picks_inside_only = true;
    assert_eq!(first(&h), Some((own_sketch, own)), "on: the sketch's own point");
}

/// Pick only in this sketch (#29459): a click inside the edited sketch's profile takes it, though
/// another sketch's smaller profile there would otherwise win.
#[test]
fn pick_only_in_this_sketch_takes_its_own_profile_under_a_smaller_one() {
    let mut h = Harness::new();
    let other = h.app.run("sketch.create", json!({"plane": "XY"})).unwrap()["sketch"].as_u64().unwrap();
    h.app.run("sketch.circle.center", json!({"center": [25, 15], "radius": 3})).unwrap();
    h.app.run("sketch.finish", json!({})).unwrap();
    let own = h.app.run("sketch.create", json!({"plane": "XY"})).unwrap()["sketch"].as_u64().unwrap();
    h.app.run("sketch.circle.center", json!({"center": [25, 15], "radius": 10})).unwrap();
    h.call("ui.view", json!({"view": "fit"}));
    h.frames(2);
    let at = h.at(&json!({"world": [26.5, 15, 0]})).unwrap();
    let proj = crate::viewport::projection(&h.app, h.app.viewport.rect.unwrap());
    let profile = |h: &Harness| {
        crate::viewport::pick(&h.app, &proj, egui::pos2(at[0] as f32, at[1] as f32)).into_iter().find_map(|hit| match hit {
            Hit::Profile { sketch, .. } => Some(sketch),
            _ => None,
        })
    };
    assert_eq!(profile(&h), Some(other), "off: the smaller profile of the other sketch");
    h.app.preferences.sketch_picks_inside_only = true;
    assert_eq!(profile(&h), Some(own), "on: the sketch's own profile");
}
