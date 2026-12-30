//! `gear.shaft.*` and `gear.pair.*`: drawn cylinders named as shafts, and gears between them.

use serde_json::{Value, json};

use crate::Session;

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

fn refusal(s: &mut Session, id: &str, p: Value) -> String {
    match s.execute(id, &p) {
        Ok(v) => panic!("{id} {p} was not refused: {v}"),
        Err(e) => e.to_string(),
    }
}

/// Two drawn cylinders along Z, `distance` apart, the second one's position a parameter.
fn two_shafts(distance: f64) -> Session {
    let mut s = crate::session();
    run(&mut s, "parameters.add", json!({"name": "apart", "expression": format!("{distance} mm")}));
    run(&mut s, "solid.cylinder", json!({"diameter": 10, "height": 60, "base": [0, 0, 0], "axis": [0, 0, 1], "operation": "new"}));
    run(&mut s, "solid.cylinder", json!({"diameter": 12, "height": 60, "base": ["apart", 0, 10], "axis": [0, 0, 1], "operation": "new"}));
    run(&mut s, "gear.shaft.assign", json!({"circle": [0, 5, 30]}));
    run(&mut s, "gear.shaft.assign", json!({"circle": [distance, 6, 30], "name": "Wheel"}));
    s
}

fn pair(rpm: f64, helical: bool) -> Value {
    json!({"input": "Shaft 1", "output": "Wheel", "input_rpm": 1500, "output_rpm": rpm, "helical": helical})
}

fn gear_bodies(s: &Session, gears: &Value) -> Vec<String> {
    let ids: Vec<u64> = gears.as_array().unwrap().iter().filter_map(Value::as_u64).collect();
    s.model.state().bodies.iter().filter(|b| ids.contains(&s.doc.model_body_component(b))).map(|b| b.name.clone()).collect()
}

#[test]
fn a_drawn_cylinder_becomes_a_shaft_that_follows_the_design() {
    let mut s = two_shafts(60.0);
    let shafts = run(&mut s, "gear.train.list", json!({}))["shafts"].clone();
    assert_eq!((&shafts[0]["name"], &shafts[1]["name"]), (&json!("Shaft 1"), &json!("Wheel")));
    assert!((shafts[0]["diameter"].as_f64().unwrap() - 10.0).abs() < 1e-9 && (shafts[1]["length"].as_f64().unwrap() - 60.0).abs() < 1e-9);
    assert!(refusal(&mut s, "gear.shaft.assign", json!({"circle": [0, 5, 20]})).contains("already Shaft 1"));
    // A flat end is no shaft.
    refusal(&mut s, "gear.shaft.assign", json!({"circle": [500, 500, 500]}));
    run(&mut s, "gear.shaft.remove", json!({"shaft": "Wheel"}));
    assert_eq!(run(&mut s, "gear.train.list", json!({}))["shafts"].as_array().unwrap().len(), 1);
    run(&mut s, "edit.undo", json!({}));
    assert_eq!(run(&mut s, "gear.train.list", json!({}))["shafts"].as_array().unwrap().len(), 2);
}

/// How much of the two gears is in the same place, in mm³.
fn clash(s: &mut Session, bodies: &[String]) -> f64 {
    let found = run(s, "inspect.interference", json!({"bodies": bodies}));
    assert!(found["unchecked"].as_array().is_none_or(Vec::is_empty), "{found}");
    found["interferences"].as_array().unwrap().iter().map(|p| p["volume_mm3"].as_f64().unwrap()).sum()
}

#[test]
fn the_gears_mesh_without_running_into_each_other() {
    for (distance, helical) in [(60.0, false), (61.3, false), (61.3, true)] {
        let mut s = two_shafts(distance);
        let mut asked = pair(750.0, helical);
        asked["face_width"] = json!(6);
        let made = run(&mut s, "gear.pair.create", asked);
        assert!((made["output_rpm"].as_f64().unwrap() / 750.0 - 1.0).abs() <= 0.03, "{made}");
        let bodies = gear_bodies(&s, &made["gears"]);
        assert_eq!(bodies.len(), 2);
        let volume = clash(&mut s, &bodies);
        assert!(volume < 0.05, "{distance} {helical}: {volume}");
        // The input turns, the output the other way by the ratio.
        let joints = run(&mut s, "joint.list", json!({}))["joints"].clone();
        run(&mut s, "joint.drive", json!({"joint": joints[0]["id"], "value": 97}));
        let turned = run(&mut s, "joint.list", json!({}))["joints"].clone();
        let teeth = [made["teeth"][0].as_f64().unwrap(), made["teeth"][1].as_f64().unwrap()];
        let output = turned[1]["values"][0]["value"].as_f64().or_else(|| turned[1]["values"][0].as_f64()).unwrap();
        assert!((output + 97.0 * teeth[0] / teeth[1]).abs() < 1e-6, "{turned}");
        let volume = clash(&mut s, &bodies);
        assert!(volume < 0.05, "turned, {distance} {helical}: {volume}");
        // Uncoupled and half a tooth on, the same check does see them collide.
        run(&mut s, "joint.delete", json!({"link": 0}));
        run(&mut s, "joint.drive", json!({"joint": joints[0]["id"], "value": 97.0 + 180.0 / teeth[0]}));
        let volume = clash(&mut s, &bodies);
        assert!(volume > 1.0, "half a tooth off, {distance} {helical}: {volume}");
    }
}

#[test]
fn moved_shafts_get_new_gears_and_undo_takes_each_step_back() {
    let mut s = two_shafts(60.0);
    let made = run(&mut s, "gear.pair.create", pair(750.0, false));
    assert_eq!((&made["module"], &made["teeth"], &made["outdated"]), (&json!(2.0), &json!([20, 40]), &json!(false)));
    assert_eq!(run(&mut s, "gear.pair.update", json!({}))["updated"], json!([]));
    assert!(refusal(&mut s, "gear.shaft.remove", json!({"shaft": "Wheel"})).contains("carries gears"));
    run(&mut s, "parameters.change", json!({"name": "apart", "expression": "90 mm"}));
    let listed = run(&mut s, "gear.train.list", json!({}));
    assert_eq!(listed["pairs"][0]["outdated"], json!(true), "{listed}");
    let updated = run(&mut s, "gear.pair.update", json!({}))["updated"].clone();
    assert_eq!((&updated[0]["module"], &updated[0]["teeth"]), (&json!(2.0), &json!([30, 60])));
    let listed = run(&mut s, "gear.train.list", json!({}));
    assert_eq!(listed["pairs"].as_array().unwrap().len(), 1);
    assert_eq!(listed["pairs"][0]["outdated"], json!(false));
    assert_eq!(s.doc.gears.len(), 2, "the old gears are gone");
    assert_eq!(s.doc.assembly.links.len(), 1);
    run(&mut s, "edit.undo", json!({}));
    assert_eq!(run(&mut s, "gear.train.list", json!({}))["pairs"][0]["teeth"], json!([20, 40]));
}

#[test]
fn shafts_and_pairs_are_kept_in_the_file_format() {
    let mut s = two_shafts(60.0);
    run(&mut s, "gear.pair.create", pair(750.0, false));
    let before = run(&mut s, "gear.train.list", json!({}));
    let dir = std::env::temp_dir().join(format!("gear-train-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("train.solidcraft");
    run(&mut s, "file.save", json!({"path": path}));
    let mut again = crate::session();
    run(&mut again, "doc.open", json!({"path": path}));
    assert_eq!(run(&mut again, "gear.train.list", json!({})), before);
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn hopeless_pairs_are_refused_and_change_nothing() {
    let mut s = two_shafts(60.0);
    let before = s.doc.clone();
    for p in [
        json!({"input": "Shaft 1", "output": "Shaft 1", "input_rpm": 1, "output_rpm": 1}),
        json!({"input": "Shaft 1", "output": "Nobody", "input_rpm": 1, "output_rpm": 1}),
        json!({"input": "Shaft 1", "output": "Wheel", "input_rpm": 0, "output_rpm": 1}),
        json!({"input": "Shaft 1", "output": "Wheel", "input_rpm": 1000, "output_rpm": 1}),
        json!({"input": "Shaft 1", "output": "Wheel", "input_rpm": 1, "output_rpm": 1, "option": 99}),
        json!({"input": "Shaft 1", "output": "Wheel", "input_rpm": 1, "output_rpm": 1, "face_width": 55}),
    ] {
        refusal(&mut s, "gear.pair.create", p);
    }
    run(&mut s, "solid.cylinder", json!({"diameter": 10, "height": 60, "base": [0, 80, 0], "axis": [1, 0, 0], "operation": "new"}));
    run(&mut s, "gear.shaft.assign", json!({"circle": [30, 80, 5], "name": "Cross"}));
    assert!(
        refusal(&mut s, "gear.pair.create", json!({"input": "Shaft 1", "output": "Cross", "input_rpm": 1, "output_rpm": 1})).contains("not parallel")
    );
    assert_eq!(s.doc.gears, before.gears);
}

#[test]
fn kraftburg_rates_the_pairs_at_the_selected_load() {
    let mut s = two_shafts(60.);
    let mut request = pair(750., false);
    request["power_w"] = json!(100.);
    let options = run(&mut s, "gear.pair.options", request.clone());
    let safety = &options["options"][0]["safety"];
    assert!(safety[0].as_f64().unwrap() > 0. && safety[1].as_f64().unwrap() > 0.);
    request["power_w"] = json!(200.);
    let next = run(&mut s, "gear.pair.options", request);
    let same = next["options"]
        .as_array()
        .unwrap()
        .iter()
        .find(|g| g["teeth"] == options["options"][0]["teeth"] && g["module"] == options["options"][0]["module"])
        .unwrap();
    assert!((same["safety"][2].as_f64().unwrap() / safety[2].as_f64().unwrap() - 2.).abs() < 1e-8);
}
