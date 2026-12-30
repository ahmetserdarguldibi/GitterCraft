use super::*;
use crate::scenario::Harness;

/// Two drawn cylinders 60 mm apart.
fn drawn() -> Harness {
    let mut h = Harness::new();
    for (x, name) in [(0, "Motor"), (60, "Wheel")] {
        h.app
            .run("solid.cylinder", json!({"diameter": 10, "height": 40, "base": [x, 0, 0], "axis": [0, 0, 1], "operation": "new", "body_name": name}))
            .unwrap();
    }
    h.app.run("select.set", json!({"items": []})).unwrap();
    h.frames(3);
    h
}

/// Picks the round face at `at` into the open form, as a click does, and presses OK.
fn assign(h: &mut Harness, at: [f64; 3], name: &str) {
    h.step(&json!({"click": {"handle": "button:gear.shaft.assign"}})).unwrap();
    h.frames(2);
    let face = crate::dialogs::face_sel(&h.app.session, cad_values::Vec3::new(at[0], at[1], at[2])).expect("a face there");
    let d = h.app.dialog.as_mut().expect("the form is open");
    d.inputs[0].items = vec![face];
    let Kind::GearTrain(Train::Assign { name: typed }) = &mut d.kind else { panic!("wrong form") };
    *typed = name.into();
    h.frames(2);
    h.step(&json!({"key": "Enter"})).unwrap();
    h.frames(3);
    assert!(h.app.dialog.is_none(), "{:?}", h.app.dialog.as_ref().and_then(|d| d.error.clone()));
}

#[test]
fn machine_elements_names_drawn_cylinders_and_connects_them() {
    let mut h = drawn();
    h.step(&json!({"click": {"handle": "tab:GEAR"}})).unwrap();
    h.frames(2);
    assert_eq!(h.app.ui.tab, "GEAR");
    assign(&mut h, [0.0, 5.0, 20.0], "");
    assign(&mut h, [60.0, 5.0, 20.0], "Wheel shaft");
    assert_eq!(shaft_names(&h.app.session), ["Shaft 1", "Wheel shaft"]);
    assert_eq!(h.app.ui.tab, "GEAR", "the tab stays");

    h.step(&json!({"click": {"handle": "button:gear.pair.create"}})).unwrap();
    h.frames(3);
    let Some(Kind::GearTrain(Train::Connect(c))) = h.app.dialog.as_ref().map(|d| d.kind.clone()) else { panic!("no form") };
    let found = c.found.expect("looked for").2.unwrap();
    assert_eq!((found[0].module, found[0].teeth), (2.0, [20, 40]));
    assert!(found.len() > 1, "there is a choice");
    h.step(&json!({"key": "Enter"})).unwrap();
    h.frames(3);
    assert!(h.app.dialog.is_none(), "{:?}", h.app.dialog.as_ref().and_then(|d| d.error.clone()));
    assert_eq!(h.app.session.doc.gears.len(), 2);
    h.app.run("edit.undo", json!({})).unwrap();
    assert!(h.app.session.doc.gears.is_empty(), "one undo step");
}

#[test]
fn a_flat_face_is_no_shaft_and_one_shaft_is_not_enough() {
    let mut h = drawn();
    h.app.start(ASSIGN);
    let flat = crate::dialogs::face_sel(&h.app.session, cad_values::Vec3::new(0.0, 0.0, 40.0)).unwrap();
    let d = h.app.dialog.clone().unwrap();
    let mut inputs = d.inputs.clone();
    inputs[0].items = vec![flat];
    let Kind::GearTrain(train) = &d.kind else { panic!("wrong form") };
    assert!(commands(&h.app, train, &inputs).is_err());
    h.app.dialog = None;
    h.app.start(CONNECT);
    h.frames(2);
    let d = h.app.dialog.clone().unwrap();
    let Kind::GearTrain(train) = &d.kind else { panic!("wrong form") };
    assert!(commands(&h.app, train, &[]).is_err());
}

#[test]
fn the_tab_reads_in_turkish() {
    // The harness installs the catalogs.
    let _app = Harness::new();
    let _turkish = solidcraft_ui_text::scope("tr");
    assert_eq!(crate::workspace::tab_name("GEAR"), "Makine Elemanları");
}

#[test]
fn kraftburg_studio_discards_stale_alternatives() {
    let mut h = Harness::new();
    h.app.start("gear.project");
    h.frames(2);
    let t = Studio::active(&mut h.app).unwrap();
    let query = t.query();
    t.request = Some(query.clone());
    t.complete(Ok(Arc::new(kraftburg::alternatives(&query).unwrap())));
    assert!(t.params().is_ok());
    t.output = 600.;
    assert!(t.params().is_err());
}
