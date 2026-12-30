//! Additional catalogue selections. All dimensions in mm. See README for model scope.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Element {
    Key { width: f64, height: f64, length: f64 },
    Clip { nominal: f64, free: f64, radial: f64, thickness: f64 },
    Disc { outer: f64, inner: f64, thickness: f64, height: f64 },
    Die { hole: f64, rod: f64, length: f64 },
    Sleeve { bore: f64, outer: f64, length: f64 },
    Flange { bore: f64, hub: f64, outer: f64, length: f64, flange: f64 },
    Chain { pitch: f64, roller: f64, span: f64, pin: f64, depth: f64, plate: f64 },
    Belt { datum: f64, outside: f64, width: f64, depth: f64 },
    Bearing { bore: f64, outer: f64, width: f64 },
}

pub fn rows(family: &str) -> Vec<(String, Element)> {
    use Element::*;
    let mut rows = Vec::new();
    match family {
        "key_a" | "key_b" => {
            for (width, height, min, max) in [
                (2., 2., 6., 20.),
                (3., 3., 6., 36.),
                (4., 4., 8., 45.),
                (5., 5., 10., 56.),
                (6., 6., 14., 70.),
                (8., 7., 18., 90.),
                (10., 8., 22., 110.),
                (12., 8., 28., 140.),
                (14., 9., 36., 160.),
                (16., 10., 45., 180.),
                (18., 11., 50., 200.),
                (20., 12., 56., 220.),
                (22., 14., 63., 250.),
                (25., 14., 70., 280.),
                (28., 16., 80., 320.),
            ] {
                for length in [
                    6., 8., 10., 12., 14., 16., 18., 20., 22., 25., 28., 32., 36., 40., 45., 50., 56., 63., 70., 80., 90., 100., 110., 125., 140.,
                    160., 180., 200., 220., 250., 280., 320.,
                ] {
                    if length >= min && length <= max {
                        rows.push((format!("{width}x{height}x{length}"), Key { width, height, length }));
                    }
                }
            }
        }
        "circlip_external" | "circlip_internal" => {
            for (nominal, free, radial, thickness) in if family == "circlip_external" {
                [
                    (15., 13.8, 2.2, 1.),
                    (16., 14.7, 2.2, 1.),
                    (20., 18.5, 2.6, 1.2),
                    (25., 23.2, 3., 1.2),
                    (30., 27.9, 3.5, 1.5),
                    (35., 32.2, 3.9, 1.5),
                    (40., 36.5, 4.4, 1.75),
                    (45., 41.5, 4.7, 1.75),
                    (50., 45.8, 5.1, 2.),
                ]
            } else {
                [
                    (15., 16.2, 2., 1.),
                    (16., 17.3, 2., 1.),
                    (20., 21.5, 2.3, 1.),
                    (25., 26.9, 2.7, 1.2),
                    (30., 32.1, 3., 1.2),
                    (35., 37.8, 3.4, 1.5),
                    (40., 43.5, 3.9, 1.75),
                    (45., 48.5, 4.3, 1.75),
                    (50., 54.2, 4.6, 2.),
                ]
            } {
                rows.push((format!("{nominal}"), Clip { nominal, free, radial, thickness }));
            }
        }
        "disc_spring_a" | "disc_spring_b" | "disc_spring_c" => {
            for (outer, inner, a, b, c) in [
                (8., 4.2, (0.4, 0.6), (0.3, 0.55), (0.2, 0.45)),
                (10., 5.2, (0.5, 0.75), (0.4, 0.7), (0.25, 0.55)),
                (12.5, 6.2, (0.7, 1.), (0.5, 0.85), (0.35, 0.8)),
                (16., 8.2, (0.9, 1.25), (0.6, 1.05), (0.4, 0.9)),
                (18., 9.2, (1., 1.4), (0.7, 1.2), (0.45, 1.05)),
                (20., 10.2, (1.1, 1.55), (0.8, 1.35), (0.5, 1.15)),
                (22.5, 11.2, (1.25, 1.75), (0.8, 1.45), (0.6, 1.4)),
                (25., 12.2, (1.5, 2.05), (0.9, 1.6), (0.7, 1.6)),
                (28., 14.2, (1.5, 2.15), (1., 1.8), (0.8, 1.8)),
                (31.5, 16.3, (1.75, 2.45), (1.25, 2.15), (0.8, 1.85)),
                (35.5, 18.3, (2., 2.8), (1.25, 2.25), (0.9, 2.05)),
                (40., 20.4, (2.25, 3.15), (1.5, 2.65), (1., 2.3)),
            ] {
                let (thickness, height) = match family {
                    "disc_spring_a" => a,
                    "disc_spring_b" => b,
                    _ => c,
                };
                rows.push((format!("{outer}x{inner}x{thickness}"), Disc { outer, inner, thickness, height }));
            }
        }
        "die_spring" => {
            for (hole, rod) in [(10., 5.), (12.5, 6.3), (16., 8.)] {
                for length in [25., 32., 38., 44., 51., 64., 76.] {
                    rows.push((format!("{hole}x{length}"), Die { hole, rod, length }));
                }
            }
        }
        "clamp_coupling" => {
            for (bore, outer, length) in [
                (20., 85., 100.),
                (25., 100., 130.),
                (30., 100., 130.),
                (35., 110., 160.),
                (40., 110., 160.),
                (45., 120., 190.),
                (50., 130., 190.),
                (55., 150., 220.),
                (60., 150., 220.),
            ] {
                rows.push((format!("{bore}"), Sleeve { bore, outer, length }));
            }
        }
        "flange_coupling" => {
            for (bore, hub, outer, length, flange) in [
                (25., 58., 125., 101., 16.),
                (30., 58., 125., 101., 16.),
                (35., 72., 140., 121., 16.),
                (40., 72., 140., 121., 16.),
                (45., 95., 160., 141., 18.),
                (50., 95., 160., 141., 18.),
                (55., 110., 180., 171., 18.),
                (60., 110., 180., 171., 18.),
                (70., 130., 200., 201., 23.),
                (80., 145., 224., 221., 23.),
            ] {
                rows.push((format!("{bore}"), Flange { bore, hub, outer, length, flange }));
            }
        }
        "roller_chain_a" | "roller_chain_b" => {
            let links: &[(&str, f64, f64, f64, f64, f64, f64)] = if family == "roller_chain_b" {
                &[
                    ("06B-1", 9.525, 6.35, 5.72, 3.28, 8.2, 1.3),
                    ("08B-1", 12.7, 8.51, 7.75, 4.45, 11.8, 1.6),
                    ("10B-1", 15.875, 10.16, 9.65, 5.08, 14.7, 1.7),
                    ("12B-1", 19.05, 12.07, 11.68, 5.72, 16., 1.85),
                    ("16B-1", 25.4, 15.88, 17.02, 8.28, 21., 4.15),
                    ("20B-1", 31.75, 19.05, 19.56, 10.19, 26.4, 4.5),
                ]
            } else {
                &[
                    ("08A-1", 12.7, 7.95, 7.85, 3.96, 12., 1.5),
                    ("10A-1", 15.875, 10.16, 9.4, 5.08, 15.09, 2.03),
                    ("12A-1", 19.05, 11.91, 12.57, 5.94, 18., 2.42),
                    ("16A-1", 25.4, 15.88, 15.75, 7.92, 24., 3.25),
                ]
            };
            for &(id, pitch, roller, span, pin, depth, plate) in links {
                rows.push((id.into(), Chain { pitch, roller, span, pin, depth, plate }));
            }
        }
        "belt_spz" | "belt_spa" | "belt_spb" | "belt_spc" => {
            let (section, width, depth, extra, min) = match family {
                "belt_spz" => ("SPZ", 9.7, 8., 13., 630.),
                "belt_spa" => ("SPA", 12.7, 10., 18., 800.),
                "belt_spb" => ("SPB", 16.3, 13., 22., 1250.),
                _ => ("SPC", 22., 18., 30., 2000.),
            };
            for datum in [630., 710., 800., 900., 1000., 1120., 1250., 1400., 1600., 1800., 2000., 2240., 2500., 2800., 3150., 3550., 4000.] {
                if datum >= min {
                    rows.push((format!("{section} {datum}"), Belt { datum, outside: datum + extra, width, depth }));
                }
            }
        }
        "angular_bearing" | "cylindrical_bearing" | "self_aligning_bearing" | "spherical_bearing" | "tapered_bearing" | "thrust_bearing" => {
            for (suffix, bore, outer, w, t, sw, td, tw) in [
                ("04", 20., 47., 14., 15.25, 18., 35., 10.),
                ("05", 25., 52., 15., 16.25, 18., 42., 11.),
                ("06", 30., 62., 16., 17.25, 20., 47., 11.),
                ("07", 35., 72., 17., 18.25, 23., 52., 12.),
                ("08", 40., 80., 18., 19.75, 23., 60., 13.),
                ("09", 45., 85., 19., 20.75, 23., 65., 14.),
                ("10", 50., 90., 20., 21.75, 23., 70., 14.),
                ("11", 55., 100., 21., 22.75, 25., 78., 16.),
                ("12", 60., 110., 22., 23.75, 28., 85., 17.),
            ] {
                let (prefix, outer, width) = match family {
                    "angular_bearing" => ("72", outer, w),
                    "cylindrical_bearing" => ("NU2", outer, w),
                    "self_aligning_bearing" => ("12", outer, w),
                    "spherical_bearing" => ("222", outer, sw),
                    "tapered_bearing" => ("302", outer, t),
                    _ => ("511", td, tw),
                };
                rows.push((format!("{prefix}{suffix}"), Bearing { bore, outer, width }));
            }
        }
        _ => {}
    }
    rows
}
