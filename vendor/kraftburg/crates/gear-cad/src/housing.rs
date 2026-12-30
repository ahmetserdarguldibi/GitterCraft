//! A rectangular open frame and two interchangeable end plates.
//! Bounds and shaft centers are in the mechanism's local coordinates.
use crate::{
    Body, Part, Placement, V3,
    body::{Contour, Segment, circle},
};
use gear_core::Turn;

fn rectangle([x, y, _]: V3, [u, v, _]: V3, z: f64) -> Contour {
    let p = [[x, y, z], [u, y, z], [u, v, z], [x, v, z]];
    (0..4).map(|i| Segment::line(p[i], p[(i + 1) % 4])).collect()
}

fn hexagon(radius: f64, z: f64) -> Contour {
    let points: [V3; 6] = std::array::from_fn(|i| {
        let (s, c) = (i as f64 * std::f64::consts::FRAC_PI_3).sin_cos();
        [radius * c, radius * s, z]
    });
    (0..6).map(|i| Segment::line(points[i], points[(i + 1) % 6])).collect()
}

// Illustrative proportions relative to the clearance hole, not standard
// fastener sizes or a representation of the thread fit. The bolt's local
// z=0 plane seats the head. The nut starts at the far face of the cover.
const HEX_RADIUS: f64 = 0.82;
fn fasteners(d: f64, grip: f64) -> Result<[Body; 2], &'static str> {
    let height = 0.75 * d;
    let mut bolt = Body::default();
    let low = bolt.contour(&hexagon(HEX_RADIUS * d, -0.6 * d));
    let seat = bolt.contour(&hexagon(HEX_RADIUS * d, 0.));
    let base = bolt.contour(&circle([0.; 2], 0.45 * d, 0.));
    let tip = bolt.contour(&circle([0.; 2], 0.45 * d, grip + height + 0.2 * d));
    bolt.wall(&low, &seat, true);
    bolt.cap(&low, &[], false);
    bolt.cap(&seat, &[&base], true);
    bolt.wall(&base, &tip, true);
    bolt.cap(&tip, &[], true);

    let mut nut = Body::default();
    let lower = nut.contour(&hexagon(HEX_RADIUS * d, 0.));
    let upper = nut.contour(&hexagon(HEX_RADIUS * d, height));
    let bore = nut.contour(&circle([0.; 2], 0.47 * d, 0.));
    let exit = nut.contour(&circle([0.; 2], 0.47 * d, height));
    nut.wall(&lower, &upper, true);
    nut.wall(&bore, &exit, false);
    nut.cap(&lower, &[&bore], false);
    nut.cap(&upper, &[&exit], true);
    for body in [&bolt, &nut] {
        let v = body.volume();
        if !body.is_closed() || !v.is_finite() || v <= 0. {
            return Err("Bağlantı elemanı katısı oluşturulamadı.");
        }
    }
    Ok([bolt, nut])
}

fn extrude(lo: V3, hi: V3, h: f64, holes: impl Fn(f64) -> Vec<Contour>) -> Result<Body, &'static str> {
    let mut body = Body::default();
    let bottom = body.contour(&rectangle(lo, hi, 0.));
    let top = body.contour(&rectangle(lo, hi, h));
    body.wall(&bottom, &top, true);
    let mut lower = Vec::new();
    let mut upper = Vec::new();
    for (low, high) in holes(0.).into_iter().zip(holes(h)) {
        let a = body.contour(&low);
        let b = body.contour(&high);
        body.wall(&a, &b, false);
        lower.push(a);
        upper.push(b);
    }
    body.cap(&bottom, &lower.iter().collect::<Vec<_>>(), false);
    body.cap(&top, &upper.iter().collect::<Vec<_>>(), true);
    let v = body.volume();
    if !body.is_closed() || !v.is_finite() || v <= 0. {
        return Err("Kapalı gövde katısı oluşturulamadı.");
    }
    Ok(body)
}

/// Outer bounds include the two covers. Holes contain (x, y, clearance radius).
pub fn parts(lo: V3, hi: V3, wall: f64, holes: &[V3], turn: Turn) -> Result<Vec<Part>, &'static str> {
    drilled_parts(lo, hi, wall, holes, turn, 0.)
}

/// Positive bolt_diameter specifies the clearance hole diameter. Includes
/// four smooth through bolts and four unthreaded nuts on the corner axes.
pub fn drilled_parts(lo: V3, hi: V3, wall: f64, holes: &[V3], turn: Turn, bolt_diameter: f64) -> Result<Vec<Part>, &'static str> {
    equipped_parts(lo, hi, wall, holes, turn, Hardware { bolt_diameter, ..Hardware::default() })
}

#[derive(Default, Clone, Copy)]
pub struct Hardware {
    pub bolt_diameter: f64,
    /// Two flush, full-length cylindrical dowels. Zero omits them.
    pub pin_diameter: f64,
    /// Diametral clearance of the matching bores, in mm.
    pub pin_clearance: f64,
    /// Optional external socket cylinder, applied to one corner at a time.
    pub socket_diameter: f64,
}

pub fn equipped_parts(lo: V3, hi: V3, wall: f64, holes: &[V3], turn: Turn, hardware: Hardware) -> Result<Vec<Part>, &'static str> {
    let Hardware { bolt_diameter, pin_diameter, pin_clearance, socket_diameter } = hardware;
    if !wall.is_finite() || wall <= 0. || holes.is_empty() || (0..3).any(|i| !(hi[i] - lo[i]).is_finite() || hi[i] - lo[i] <= 2. * wall) {
        return Err("Gövde ölçüleri geçersiz.");
    }
    let a = lo.map(|n| n + wall);
    let b = hi.map(|n| n - wall);
    for (index, &[x, y, r]) in holes.iter().enumerate() {
        if ![x, y, r].into_iter().all(f64::is_finite) || r <= 0. || x - r <= a[0] || x + r >= b[0] || y - r <= a[1] || y + r >= b[1] {
            return Err("Mil geçişi gövde duvarına taşıyor.");
        }
        if holes[..index].iter().any(|&[u, v, s]| (x - u).hypot(y - v) <= r + s) {
            return Err("Kapak üzerindeki mil geçişleri çakışıyor.");
        }
    }
    let pose = |z| Placement { axes: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]].map(|v| turn.apply(v)), origin: turn.apply([0., 0., z]) };
    if !bolt_diameter.is_finite() || bolt_diameter < 0. || bolt_diameter >= wall {
        return Err("Bağlantı çapı duvar kalınlığından küçük olmalı.");
    }
    if ![socket_diameter, pin_diameter, pin_clearance].into_iter().all(|x| x.is_finite() && x >= 0.) {
        return Err("Pim ve lokma ölçüleri geçersiz.");
    }
    let head = HEX_RADIUS * bolt_diameter;
    if socket_diameter > 0. && (bolt_diameter == 0. || socket_diameter <= 2. * head) {
        return Err("Lokma dış çapı için bağlantı seçin ve başın köşegeninden büyük çap girin.");
    }
    let access = head.max(socket_diameter / 2.);
    let mut bolts: Vec<V3> = Vec::new();
    if bolt_diameter > 0. {
        for x in [lo[0] + wall / 2., hi[0] - wall / 2.] {
            for y in [lo[1] + wall / 2., hi[1] - wall / 2.] {
                // Screen the larger envelope outside both cover surfaces.
                let radius = HEX_RADIUS * bolt_diameter;
                if holes.iter().any(|&[u, v, r]| (u - x).hypot(v - y) <= r + radius)
                    || bolts.iter().any(|&[u, v, _]| (u - x).hypot(v - y) <= 2. * radius)
                {
                    return Err("Cıvata başı veya somun için yeterli boşluk yok.");
                }
                if holes.iter().any(|&[u, v, r]| (u - x).hypot(v - y) <= access + r)
                    || bolts.iter().any(|&[u, v, _]| (u - x).hypot(v - y) <= access + head)
                {
                    return Err("Lokma zarfı komşu bağlantıya veya mil geçişine taşıyor.");
                }
                bolts.push([x, y, bolt_diameter / 2.]);
            }
        }
    }
    let mut pins = Vec::new();
    if pin_diameter > 0. {
        let bore = (pin_diameter + pin_clearance) / 2.;
        if bore >= wall / 2. {
            return Err("Pim deliği çapı duvar kalınlığından küçük olmalı.");
        }
        let long = usize::from(hi[1] - lo[1] > hi[0] - lo[0]);
        let side = 1 - long;
        for edge in [lo[side] + wall / 2., hi[side] - wall / 2.] {
            let mut axis = [0., 0., bore];
            axis[long] = lo[long] + (hi[long] - lo[long]) / 2.;
            axis[side] = edge;
            let [x, y, _] = axis;
            if bolts.iter().any(|&[u, v, _]| (x - u).hypot(y - v) <= access + bore) {
                return Err("Pim deliği bağlantı veya lokma zarfına taşıyor.");
            }
            pins.push(axis);
        }
    }
    let frame = extrude(lo, hi, b[2] - a[2], |z| {
        let mut contours = vec![rectangle(a, b, z)];
        contours.extend(bolts.iter().chain(&pins).map(|&[x, y, r]| circle([x, y], r, z)));
        contours
    })?;
    let cover = extrude(lo, hi, wall, |z| holes.iter().chain(&bolts).chain(&pins).map(|&[x, y, r]| circle([x, y], r, z)).collect())?;
    let mut parts = vec![
        Part { name: "Gövde".into(), body: frame, places: vec![pose(a[2])] },
        Part { name: "Kapak".into(), body: cover, places: vec![pose(lo[2]), pose(b[2])] },
    ];
    if !bolts.is_empty() {
        let [bolt, nut] = fasteners(bolt_diameter, hi[2] - lo[2])?;
        for (name, body, z) in [("Cıvata", bolt, lo[2]), ("Somun", nut, hi[2])] {
            let places = bolts.iter().map(|&[x, y, _]| Placement { origin: turn.apply([x, y, z]), ..pose(z) }).collect();
            parts.push(Part { name: name.into(), body, places });
        }
    }
    if !pins.is_empty() {
        let mut pin = Body::default();
        let bottom = pin.contour(&circle([0.; 2], pin_diameter / 2., 0.));
        let top = pin.contour(&circle([0.; 2], pin_diameter / 2., hi[2] - lo[2]));
        pin.wall(&bottom, &top, true);
        pin.cap(&bottom, &[], false);
        pin.cap(&top, &[], true);
        if !pin.is_closed() || !pin.volume().is_finite() || pin.volume() <= 0. {
            return Err("Pim katısı oluşturulamadı.");
        }
        parts.push(Part {
            name: "Konumlama pimi".into(),
            body: pin,
            places: pins.iter().map(|&[x, y, _]| Placement { origin: turn.apply([x, y, lo[2]]), ..pose(lo[2]) }).collect(),
        });
    }
    Ok(parts)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;
    #[test]
    fn housing_pins_pass_both_covers_and_frame() {
        let make = |pin_diameter| {
            equipped_parts(
                [0., 0., -4.],
                [40., 70., 16.],
                5.,
                &[[20., 20., 2.]],
                Turn::default(),
                Hardware { bolt_diameter: 3., pin_diameter, pin_clearance: 0.1, socket_diameter: 10. },
            )
        };
        let plain = make(0.).unwrap();
        let parts = make(3.).unwrap();
        let pins = &parts[4];
        assert_eq!(pins.places.len(), 2);
        assert_eq!(pins.places[0].origin, [2.5, 35., -4.]);
        assert_eq!(pins.places[1].origin, [37.5, 35., -4.]);
        assert!(parts.iter().all(|p| p.body.is_closed()));
        assert!((pins.body.volume() - PI * 2.25 * 20.).abs() < 0.05);
        for (i, h) in [(0, 10.), (1, 5.)] {
            let removed = plain[i].body.volume() - parts[i].body.volume();
            assert!((removed - 2. * PI * 1.55f64.powi(2) * h).abs() < 0.06);
        }
        assert!(make(4.95).is_err());
    }
    #[test]
    fn housing_socket_clearance_includes_shaft_and_neighbour() {
        let make = |socket_diameter| {
            equipped_parts(
                [0.; 3],
                [40., 50., 20.],
                5.,
                &[[10., 10., 3.]],
                Turn::default(),
                Hardware { bolt_diameter: 3., socket_diameter, ..Hardware::default() },
            )
        };
        assert!(make(12.).is_ok());
        assert!(make(16.).is_err());
        assert!(make(4.).is_err());
        assert!(make(f64::NAN).is_err());
        assert!(
            equipped_parts(
                [0.; 3],
                [12., 40., 20.],
                5.,
                &[[6., 20., 0.5]],
                Turn::default(),
                Hardware { bolt_diameter: 3., socket_diameter: 10., ..Hardware::default() }
            )
            .is_err()
        );
    }
    #[test]
    fn housing_closed_volume_and_placement() {
        let parts = parts([-30., -20., -3.], [30., 20., 17.], 2., &[[-10., 0., 4.], [12., 0., 5.]], Turn::default()).unwrap();
        assert!(parts.iter().all(|p| p.body.is_closed()));
        assert!((parts[0].body.volume() - (60. * 40. - 56. * 36.) * 16.).abs() < 1e-7);
        // Arcs are sampled at two-degree intervals for volume integration.
        assert!((parts[1].body.volume() - (60. * 40. - 41. * PI) * 2.).abs() < 0.06);
        assert_eq!(parts[1].places[0].origin[2], -3.);
        assert_eq!(parts[1].places[1].origin[2], 15.);
        assert_eq!(crate::step::assembly("Test", &parts).matches("NEXT_ASSEMBLY_USAGE_OCCURRENCE").count(), 3);
    }
    #[test]
    fn housing_rejects_wall_and_shaft_overlap() {
        let go = |holes: &[V3]| parts([0.; 3], [30.; 3], 2., holes, Turn::default());
        assert!(go(&[[5., 7., 3.]]).is_err());
        assert!(go(&[[10., 10., 4.], [17., 10., 4.]]).is_err());
        assert!(go(&[[10., 10., f64::NAN]]).is_err());
    }
}

#[test]
fn four_matching_fastener_holes() {
    let make = |dia| drilled_parts([0.; 3], [80., 50., 30.], 6., &[[20., 20., 5.]], Turn::default(), dia);
    let uncut = make(0.).unwrap();
    let cut = make(4.).unwrap();
    let volume = |p: &[Part]| p.iter().map(|part| part.body.volume() * part.places.len() as f64).sum::<f64>();
    use std::f64::consts::PI;
    assert_eq!(uncut.len(), 2);
    assert_eq!(cut.len(), 4);
    assert!((volume(&uncut) - volume(&cut[..2]) - 16. * PI * 30.).abs() < 0.5);
    let hex = 1.5 * 3f64.sqrt() * 3.28f64.powi(2);
    let bolt_volume = hex * 2.4 + PI * 1.8f64.powi(2) * 33.8;
    let nut_volume = (hex - PI * 1.88f64.powi(2)) * 3.;
    assert!((cut[2].body.volume() - bolt_volume).abs() < 0.1);
    assert!((cut[3].body.volume() - nut_volume).abs() < 0.01);
    assert!(cut.iter().all(|p| p.body.is_closed()));
    assert_eq!(cut[2].places.len(), 4);
    assert_eq!(cut[3].places.len(), 4);
    for (bolt, nut) in cut[2].places.iter().zip(&cut[3].places) {
        let [x, y, z] = bolt.origin;
        assert!([3., 77.].contains(&x) && [3., 47.].contains(&y));
        assert_eq!(z, 0.);
        assert_eq!(nut.origin, [x, y, 30.]);
    }
    assert_eq!(crate::step::assembly("Fasteners", &cut).matches("NEXT_ASSEMBLY_USAGE_OCCURRENCE").count(), 11);
    assert!(make(6.).is_err());
}

#[test]
fn fastener_heads_need_more_space_than_clearance_holes() {
    // A narrow frame leaves less space than the adjacent head diameters.
    assert!(drilled_parts([0.; 3], [13., 50., 30.], 6., &[[6.5, 25., 0.2]], Turn::default(), 5.).is_err());
}
