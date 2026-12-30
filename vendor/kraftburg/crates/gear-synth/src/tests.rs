use super::*;
use std::collections::HashMap;

fn verify(s: &DesignSpec, c: &Candidate) {
    let m = &c.mechanism;
    let mut speeds = HashMap::new();
    for (i, input) in s.inputs.iter().enumerate() {
        let shaft = m.shafts.iter().find(|v| v.role == ShaftRole::Input(i)).unwrap();
        assert_eq!(shaft.name, input.name);
        assert_eq!(shaft.pinned, input.position.is_some());
        if let Some(p) = input.position {
            assert_eq!(shaft.position, p);
        }
        speeds.insert(shaft.id, (i, input.rpm));
    }
    let module = m.gears[0].geometry.module;
    for pair in &m.meshes {
        let a = m.gear(pair.driver).unwrap();
        let b = m.gear(pair.driven).unwrap();
        assert_eq!(a.layer, b.layer);
        let d = m.gear_position(a.id).unwrap().distance(m.gear_position(b.id).unwrap());
        assert!((d - center_distance(&a.geometry, &b.geometry).unwrap()).abs() <= module * 0.001);
        let (i, rpm) = speeds[&a.shaft];
        let r = f64::from(a.geometry.teeth) / f64::from(b.geometry.teeth);
        assert!(r.max(1. / r) <= s.max_stage_ratio + 1e-12);
        speeds.insert(b.shaft, (i, -rpm * r));
    }
    if let Some(forced) = s.module {
        assert_eq!(module, forced);
    }
    for (i, out) in s.outputs.iter().enumerate() {
        let shaft = m.shafts.iter().find(|v| v.role == ShaftRole::Output(i)).unwrap();
        assert_eq!(shaft.name, out.name);
        assert_eq!(shaft.pinned, out.position.is_some());
        if let Some(p) = out.position {
            assert_eq!(shaft.position, p);
        }
        let (input, rpm) = speeds[&shaft.id];
        assert_eq!(input, out.input);
        let error = rpm.abs() / out.rpm - 1.;
        assert!(error.abs() <= s.ratio_tolerance + 1e-12);
        assert!((error - c.ratio_errors[i]).abs() < 1e-12);
        if out.direction != Direction::Any {
            assert_eq!(rpm > 0., out.direction == Direction::SameAsInput);
        }
    }
    for (i, a) in m.shafts.iter().enumerate() {
        assert!(m.shafts[..i].iter().all(|b| a.position != b.position));
    }
    for (i, g) in m.gears.iter().enumerate() {
        assert!(!g.geometry.is_undercut());
        assert_eq!(g.geometry.module, module);
        assert_eq!(g.face_width, 10. * module);
        assert!((s.min_teeth..=s.max_teeth).contains(&g.geometry.teeth));
        let p = m.gear_position(g.id).unwrap();
        for h in &m.gears[..i] {
            if h.layer == g.layer
                && !m.meshes.iter().any(|pair| [pair.driver, pair.driven].contains(&g.id) && [pair.driver, pair.driven].contains(&h.id))
            {
                assert!(p.distance(m.gear_position(h.id).unwrap()) >= g.geometry.tip_radius() + h.geometry.tip_radius());
            }
        }
        for shaft in &m.shafts {
            let mut layers = m.gears.iter().filter(|h| h.shaft == shaft.id).map(|h| h.layer);
            if shaft.id != g.shaft && layers.clone().any(|l| l <= g.layer) && layers.any(|l| l >= g.layer) {
                assert!(p.distance(shaft.position) >= g.geometry.tip_radius() + m.shaft_radius(shaft.id));
            }
        }
    }
}

fn run(s: &DesignSpec) -> Mechanism {
    let candidates = synthesize(s, 4).unwrap();
    for c in &candidates {
        verify(s, c);
    }
    for pair in candidates.windows(2) {
        assert!(pair[0].mechanism.gears.len() <= pair[1].mechanism.gears.len());
        assert_ne!(pair[0].mechanism, pair[1].mechanism);
    }
    candidates[0].mechanism.clone()
}

#[test]
fn speeds_and_parity() {
    let mut s = DesignSpec::default();
    assert_eq!(run(&s).gears.len(), 2);
    s.outputs[0].direction = Direction::SameAsInput;
    s.ratio_tolerance = 0.;
    s.outputs[0].rpm = 1500.;
    assert_eq!(run(&s).gears.len(), 3);
    s.outputs[0].direction = Direction::OppositeToInput;
    s.outputs[0].rpm = 25.;
    assert_eq!(run(&s).gears.len(), 6);
    s.outputs[0].rpm = 4500.;
    assert_eq!(run(&s).gears.len(), 2);
}

#[test]
fn branches() {
    let mut s = DesignSpec::default();
    s.inputs[0].power_w = Some(500.);
    for speed in [730., 125.] {
        let mut out = s.outputs[0].clone();
        out.rpm = speed;
        out.name = speed.to_string();
        s.outputs.push(out);
        run(&s);
    }
    s.inputs.push(s.inputs[0].clone());
    s.inputs[1].clockwise = false;
    s.outputs[1].input = 1;
    assert_eq!(run(&s), run(&s));
}

#[test]
fn fixed_centres() {
    let mut s = DesignSpec { module: Some(1.), ..Default::default() };
    s.outputs[0].drive = Drive::Spur;
    s.inputs[0].position = Some(Point::new(10., 10.));
    s.outputs[0].position = Some(Point::new(10., 64.3));
    assert!(run(&s).gears.iter().any(|g| g.geometry.profile_shift.abs() > 0.01));
    s.outputs[0].position = Some(Point::new(-190., 10.));
    s.outputs[0].direction = Direction::OppositeToInput;
    run(&s);
    s.outputs[0].position = Some(Point::new(35., 10.));
    s.outputs[0].direction = Direction::SameAsInput;
    run(&s);
}

#[test]
fn impossible_and_invalid() {
    let mut s = DesignSpec::default();
    s.outputs[0].rpm = 0.01;
    assert!(matches!(synthesize(&s, 3), Err(SynthError::NoSolution { .. })));
    for rpm in [0., -1., f64::NAN, f64::INFINITY] {
        s.outputs[0].rpm = rpm;
        assert!(matches!(synthesize(&s, 3), Err(SynthError::InvalidSpec(_))));
    }
    s.outputs[0].rpm = 300.;
    s.outputs[0].input = 2;
    assert!(matches!(synthesize(&s, 3), Err(SynthError::InvalidSpec(_))));
    s.outputs[0].input = 0;
    s.min_teeth = 101;
    assert!(matches!(synthesize(&s, 3), Err(SynthError::InvalidSpec(_))));
    s.min_teeth = 18;
    s.inputs[0].position = Some(Point::default());
    s.outputs[0].position = s.inputs[0].position;
    assert!(matches!(synthesize(&s, 3), Err(SynthError::InvalidSpec(_))));
}

#[test]
fn four_stages_and_origin_reserved() {
    let mut s = DesignSpec { ratio_tolerance: 0., ..Default::default() };
    s.outputs[0].drive = Drive::Spur;
    s.outputs[0].rpm = 1500. / 625.;
    assert_eq!(run(&s).gears.len(), 8);
    s.outputs[0].position = Some(Point::default());
    s.outputs[0].rpm = 500.;
    run(&s);
}

#[test]
fn three_pinned_branches() {
    let mut s = DesignSpec { module: Some(1.), ..Default::default() };
    s.inputs[0].position = Some(Point::default());
    s.outputs[0].position = Some(Point::new(54., 0.));
    for (speed, p) in [(375., Point::new(-120., 60.)), (75., Point::new(20., 80.))] {
        let mut out = s.outputs[0].clone();
        out.rpm = speed;
        out.position = Some(p);
        s.outputs.push(out);
    }
    run(&s);
}
