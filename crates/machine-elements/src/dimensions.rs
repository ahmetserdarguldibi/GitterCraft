//! Millimetres unless the table explicitly uses inches.

/// ISO 4762: (size, head diameter dk, head height k, socket s, socket depth t).
pub const SHCS: [(&str, f64, f64, f64, f64); 14] = [
    ("M2", 3.8, 2.0, 1.5, 1.0),
    ("M2.5", 4.5, 2.5, 2.0, 1.1),
    ("M3", 5.5, 3.0, 2.5, 1.3),
    ("M4", 7.0, 4.0, 3.0, 2.0),
    ("M5", 8.5, 5.0, 4.0, 2.5),
    ("M6", 10.0, 6.0, 5.0, 3.0),
    ("M8", 13.0, 8.0, 6.0, 4.0),
    ("M10", 16.0, 10.0, 8.0, 5.0),
    ("M12", 18.0, 12.0, 10.0, 6.0),
    ("M14", 21.0, 14.0, 12.0, 7.0),
    ("M16", 24.0, 16.0, 14.0, 8.0),
    ("M20", 30.0, 20.0, 17.0, 10.0),
    ("M24", 36.0, 24.0, 19.0, 12.0),
    ("M30", 45.0, 30.0, 22.0, 15.5),
];

/// ISO 7380-1: (size, head diameter dk, head height k, socket s, socket depth t, the last being
/// the key engagement depth, which is 0.59 to 0.63 k in the standard's sizes). The standard runs
/// M3 to M16.
///
/// M2 and M2.5 are not in it, in the 2022 edition either, and no other standard we found has
/// them; they are here because they are sold everywhere as "ISO 7380" screws (`off_standard`
/// marks them). Their rows are suppliers' figures, which the PR that added them lists by source:
/// the tables agree on dk, k and s (one lists the M2 head as 3.5 to 3.8 and one its socket as
/// 1.27), and t is from the one table that gives it for both. The M14 some suppliers list is
/// still left out.
pub const BHCS: [(&str, f64, f64, f64, f64); 10] = [
    ("M2", 3.5, 1.3, 1.3, 0.8),
    ("M2.5", 4.5, 1.5, 1.5, 1.0),
    ("M3", 5.7, 1.65, 2.0, 1.04),
    ("M4", 7.6, 2.2, 2.5, 1.3),
    ("M5", 9.5, 2.75, 3.0, 1.56),
    ("M6", 10.5, 3.3, 4.0, 2.08),
    ("M8", 14.0, 4.4, 5.0, 2.6),
    ("M10", 17.5, 5.5, 6.0, 3.12),
    ("M12", 21.0, 6.6, 8.0, 4.16),
    ("M16", 28.0, 8.8, 10.0, 5.2),
];

/// A button head's cylindrical flank, as a fraction of the head height k, and the flat top it
/// keeps around its socket, as a fraction of the socket's across-flats s. The flat clears the
/// socket's corners (0.577 s) at every size.
///
/// ISO 7380-1 draws neither, and a real button head has no flat at all: its crown curves on and
/// the socket's corners break through it. The flat is ours, so that the socket is a plain cut on
/// a plane. It costs us the standard's crown radius r1, which the head's own dk and k then fix:
/// the result is inside r1's tolerance at six of the eight sizes, 0.08 under it at M3 and 0.12
/// over it at M12. No one pair of fractions is inside it at all eight, and taking r1 as given
/// instead leaves no flat clear of the socket below M10, so dk, k, s and t are what we keep exact.
pub const BUTTON_FLANK: f64 = 0.15;
pub const BUTTON_FLAT: f64 = 0.7;

/// ISO 10642: (size, theoretical head diameter dk, head height k, socket s, key engagement t).
/// dk is the diameter of the 90° cone where it meets the top plane, so k = (dk − d) / 2 at every
/// size; the standard's real rim is rounded and a little smaller (dk max 5.81 at M3), which the
/// sharp cone does not draw. t is the standard's minimum engagement depth: the 2013 edition has it
/// larger at M4, M5, M8 and M10 (1.5, 1.9, 3 and 3.6), and these are the newer edition's. M14 is
/// the standard's non-preferred size. The standard runs M2 to M20 since its 2019 edition, which
/// added M2 and M2.5; one of the tables we compared lists those two, and its dk and k fit the cone.
pub const CSK: &[(&str, f64, f64, f64, f64)] = &[
    ("M2", 4.7, 1.35, 1.3, 0.75),
    ("M2.5", 5.88, 1.69, 1.5, 1.0),
    ("M3", 6.72, 1.86, 2.0, 1.1),
    ("M4", 8.96, 2.48, 2.5, 1.4),
    ("M5", 11.2, 3.1, 3.0, 1.75),
    ("M6", 13.44, 3.72, 4.0, 2.2),
    ("M8", 17.92, 4.96, 5.0, 2.9),
    ("M10", 22.4, 6.2, 6.0, 3.5),
    ("M12", 26.88, 7.44, 8.0, 4.3),
    ("M14", 30.8, 8.4, 10.0, 4.5),
    ("M16", 33.6, 8.8, 10.0, 4.8),
    ("M20", 40.32, 10.16, 12.0, 5.6),
];

/// ISO 4014/4017 hex head: (size, across flats s, head height k).
pub const HEX_BOLT: [(&str, f64, f64); 14] = [
    ("M2", 4.0, 1.4),
    ("M2.5", 5.0, 1.7),
    ("M3", 5.5, 2.0),
    ("M4", 7.0, 2.8),
    ("M5", 8.0, 3.5),
    ("M6", 10.0, 4.0),
    ("M8", 13.0, 5.3),
    ("M10", 16.0, 6.4),
    ("M12", 18.0, 7.5),
    ("M14", 21.0, 8.8),
    ("M16", 24.0, 10.0),
    ("M20", 30.0, 12.5),
    ("M24", 36.0, 15.0),
    ("M30", 46.0, 18.7),
];

/// ISO 4032: (size, across flats s, height m).
pub const HEX_NUT: [(&str, f64, f64); 14] = [
    ("M2", 4.0, 1.6),
    ("M2.5", 5.0, 2.0),
    ("M3", 5.5, 2.4),
    ("M4", 7.0, 3.2),
    ("M5", 8.0, 4.7),
    ("M6", 10.0, 5.2),
    ("M8", 13.0, 6.8),
    ("M10", 16.0, 8.4),
    ("M12", 18.0, 10.8),
    ("M14", 21.0, 12.8),
    ("M16", 24.0, 14.8),
    ("M20", 30.0, 18.0),
    ("M24", 36.0, 21.5),
    ("M30", 46.0, 25.6),
];

/// ISO 7089: (size, inner d1, outer d2, thickness h).
pub const WASHER: [(&str, f64, f64, f64); 14] = [
    ("M2", 2.2, 5.0, 0.3),
    ("M2.5", 2.7, 6.0, 0.5),
    ("M3", 3.2, 7.0, 0.5),
    ("M4", 4.3, 9.0, 0.8),
    ("M5", 5.3, 10.0, 1.0),
    ("M6", 6.4, 12.0, 1.6),
    ("M8", 8.4, 16.0, 1.6),
    ("M10", 10.5, 20.0, 2.0),
    ("M12", 13.0, 24.0, 2.5),
    ("M14", 15.0, 28.0, 2.5),
    ("M16", 17.0, 30.0, 3.0),
    ("M20", 21.0, 37.0, 3.0),
    ("M24", 25.0, 44.0, 4.0),
    ("M30", 31.0, 56.0, 4.0),
];

/// ISO 7092 (DIN 433) narrow plain washers, small series: (size, inner d1, outer d2, thickness h).
pub const NARROW_WASHER: &[(&str, f64, f64, f64)] = &[
    ("M1.6", 1.7, 3.5, 0.3),
    ("M2", 2.2, 4.5, 0.3),
    ("M2.5", 2.7, 5.0, 0.5),
    ("M3", 3.2, 6.0, 0.5),
    ("M4", 4.3, 8.0, 0.5),
    ("M5", 5.3, 9.0, 1.0),
    ("M6", 6.4, 11.0, 1.6),
    ("M8", 8.4, 15.0, 1.6),
    ("M10", 10.5, 18.0, 1.6),
    ("M12", 13.0, 20.0, 2.0),
    ("M14", 15.0, 24.0, 2.5),
    ("M16", 17.0, 28.0, 2.5),
    ("M20", 21.0, 34.0, 3.0),
    ("M24", 25.0, 39.0, 4.0),
    ("M30", 31.0, 50.0, 4.0),
    ("M36", 37.0, 60.0, 5.0),
];

/// ISO 4026: (size, socket s, socket depth t). The standard starts at M1.6.
pub const SET_SCREW: [(&str, f64, f64); 9] = [
    ("M2", 0.9, 0.8),
    ("M2.5", 1.3, 1.2),
    ("M3", 1.5, 1.2),
    ("M4", 2.0, 1.5),
    ("M5", 2.5, 2.0),
    ("M6", 3.0, 2.0),
    ("M8", 4.0, 3.0),
    ("M10", 5.0, 4.0),
    ("M12", 6.0, 4.8),
];

/// DIN 127 spring washers: (size, inner diameter, outer diameter, section width, section
/// thickness, free height). One coil of a rectangular section, so the free height is what it stands.
pub const SPRING_WASHER: &[(&str, f64, f64, f64, f64, f64)] = &[
    ("M3", 3.1, 6.2, 1.3, 0.8, 1.6),
    ("M4", 4.1, 7.6, 1.5, 0.9, 1.8),
    ("M5", 5.1, 9.2, 1.8, 1.2, 2.4),
    ("M6", 6.1, 11.8, 2.5, 1.6, 3.2),
    ("M8", 8.1, 14.8, 3.0, 2.0, 4.0),
    ("M10", 10.2, 18.1, 3.5, 2.2, 4.4),
    ("M12", 12.2, 21.1, 4.0, 2.5, 5.0),
    ("M14", 14.2, 24.1, 4.5, 3.0, 6.0),
    ("M16", 16.2, 27.4, 5.0, 3.5, 7.0),
    ("M18", 18.2, 29.4, 5.0, 3.5, 7.0),
    ("M20", 20.2, 33.6, 6.0, 4.0, 8.0),
    ("M22", 22.5, 35.9, 6.0, 4.0, 8.0),
    ("M24", 24.5, 40.0, 7.0, 5.0, 10.0),
];

/// The share of a spring washer's turn its ends leave open.
pub const SPRING_WASHER_GAP: f64 = 7.0;

/// ISO 7379 shoulder screws. The part is named by the ground shoulder under its head.
#[derive(Clone, Copy)]
pub struct Shoulder {
    pub shoulder: f64,
    pub thread: f64,
    pub thread_length: f64,
    pub head_diameter: f64,
    pub head_height: f64,
    pub socket: f64,
    pub socket_depth: f64,
    pub thread_chamfer: f64,
    pub thread_relief_dia: f64,
    pub thread_relief_width: f64,
    pub head_relief_dia: f64,
    pub head_relief_width: f64,
    pub head_chamfer: f64,
}

pub const SHOULDER: &[Shoulder] = &[
    Shoulder {
        shoulder: 4.0,
        thread: 3.0,
        thread_length: 7.0,
        head_diameter: 7.0,
        head_height: 3.0,
        socket: 2.0,
        socket_depth: 1.6,
        thread_chamfer: 0.31,
        thread_relief_dia: 2.5,
        thread_relief_width: 0.5,
        head_relief_dia: 3.5,
        head_relief_width: 0.5,
        head_chamfer: 0.4,
    },
    Shoulder {
        shoulder: 5.0,
        thread: 4.0,
        thread_length: 8.0,
        head_diameter: 9.0,
        head_height: 4.0,
        socket: 2.5,
        socket_depth: 2.0,
        thread_chamfer: 0.43,
        thread_relief_dia: 3.3,
        thread_relief_width: 0.7,
        head_relief_dia: 4.3,
        head_relief_width: 0.7,
        head_chamfer: 0.5,
    },
    Shoulder {
        shoulder: 6.0,
        thread: 5.0,
        thread_length: 9.5,
        head_diameter: 10.0,
        head_height: 4.5,
        socket: 3.0,
        socket_depth: 2.4,
        thread_chamfer: 0.49,
        thread_relief_dia: 4.2,
        thread_relief_width: 0.8,
        head_relief_dia: 5.2,
        head_relief_width: 0.8,
        head_chamfer: 0.6,
    },
    Shoulder {
        shoulder: 8.0,
        thread: 6.0,
        thread_length: 11.0,
        head_diameter: 13.0,
        head_height: 5.5,
        socket: 4.0,
        socket_depth: 3.3,
        thread_chamfer: 0.61,
        thread_relief_dia: 5.0,
        thread_relief_width: 1.0,
        head_relief_dia: 7.0,
        head_relief_width: 1.0,
        head_chamfer: 0.8,
    },
    Shoulder {
        shoulder: 10.0,
        thread: 8.0,
        thread_length: 13.0,
        head_diameter: 16.0,
        head_height: 7.0,
        socket: 5.0,
        socket_depth: 4.2,
        thread_chamfer: 0.77,
        thread_relief_dia: 6.75,
        thread_relief_width: 1.25,
        head_relief_dia: 8.75,
        head_relief_width: 1.25,
        head_chamfer: 1.0,
    },
    Shoulder {
        shoulder: 12.0,
        thread: 10.0,
        thread_length: 16.0,
        head_diameter: 18.0,
        head_height: 9.0,
        socket: 6.0,
        socket_depth: 4.9,
        thread_chamfer: 0.92,
        thread_relief_dia: 8.5,
        thread_relief_width: 1.5,
        head_relief_dia: 10.5,
        head_relief_width: 1.5,
        head_chamfer: 1.2,
    },
    Shoulder {
        shoulder: 16.0,
        thread: 12.0,
        thread_length: 18.0,
        head_diameter: 24.0,
        head_height: 11.0,
        socket: 8.0,
        socket_depth: 6.6,
        thread_chamfer: 1.07,
        thread_relief_dia: 10.25,
        thread_relief_width: 1.75,
        head_relief_dia: 14.25,
        head_relief_width: 1.75,
        head_chamfer: 1.6,
    },
    Shoulder {
        shoulder: 20.0,
        thread: 16.0,
        thread_length: 22.0,
        head_diameter: 30.0,
        head_height: 14.0,
        socket: 10.0,
        socket_depth: 8.8,
        thread_chamfer: 1.23,
        thread_relief_dia: 14.0,
        thread_relief_width: 2.0,
        head_relief_dia: 18.0,
        head_relief_width: 2.0,
        head_chamfer: 2.0,
    },
    Shoulder {
        shoulder: 24.0,
        thread: 20.0,
        thread_length: 27.0,
        head_diameter: 36.0,
        head_height: 16.0,
        socket: 12.0,
        socket_depth: 10.0,
        thread_chamfer: 1.53,
        thread_relief_dia: 17.5,
        thread_relief_width: 2.5,
        head_relief_dia: 21.5,
        head_relief_width: 2.5,
        head_chamfer: 2.4,
    },
];

/// The lengths a shoulder screw is sold in (mm), the union of the sizes' ladders.
pub const SHOULDER_LENGTHS: [f64; 22] =
    [4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0, 60.0, 65.0, 70.0, 80.0, 90.0, 100.0, 120.0];

/// ISO 4027: (size, socket s, socket depth t, the flat the cone ends in). The standard starts at
/// M1.6.
pub const SET_SCREW_CONE: &[(&str, f64, f64, f64)] = &[
    ("M1.6", 0.7, 0.7, 0.4),
    ("M2", 0.9, 0.8, 0.5),
    ("M2.5", 1.3, 1.2, 0.65),
    ("M3", 1.5, 1.2, 0.75),
    ("M4", 2.0, 1.5, 1.0),
    ("M5", 2.5, 2.0, 1.25),
    ("M6", 3.0, 2.0, 1.5),
    ("M8", 4.0, 3.0, 2.0),
    ("M10", 5.0, 4.0, 2.5),
    ("M12", 6.0, 4.8, 3.0),
    ("M16", 8.0, 6.4, 4.0),
    ("M20", 10.0, 8.0, 5.0),
    ("M24", 12.0, 10.0, 6.0),
];

/// ISO 4028: (size, socket s, socket depth t, dog diameter, dog length).
pub const SET_SCREW_DOG: &[(&str, f64, f64, f64, f64)] = &[
    ("M1.6", 0.7, 0.7, 0.8, 0.5),
    ("M2", 0.9, 0.8, 1.0, 0.6),
    ("M2.5", 1.3, 1.2, 1.5, 0.8),
    ("M3", 1.5, 1.2, 2.0, 0.9),
    ("M4", 2.0, 1.5, 2.5, 1.1),
    ("M5", 2.5, 2.0, 3.5, 1.4),
    ("M6", 3.0, 2.0, 4.0, 1.6),
    ("M8", 4.0, 3.0, 5.5, 2.1),
    ("M10", 5.0, 4.0, 7.0, 2.6),
    ("M12", 6.0, 4.8, 8.5, 3.1),
    ("M16", 8.0, 6.4, 12.0, 4.2),
    ("M20", 10.0, 8.0, 15.0, 5.2),
    ("M24", 12.0, 10.0, 18.0, 6.2),
];

/// ISO 8734: the diameters, and each size's `max_round_length` — how far the rim of a rounded end
/// sits back from the tip.
pub const DOWEL: [(f64, f64); 9] =
    [(2.0, 0.27), (3.0, 0.4), (4.0, 0.54), (5.0, 0.67), (6.0, 0.8), (8.0, 1.07), (10.0, 1.34), (12.0, 1.61), (16.0, 2.14)];

/// How deep the recess between a bearing's land and its shoulder is, in mm.
pub const BEARING_RECESS: f64 = 0.2;

/// Bearings, ISO 15's envelope of the rings: (designation, bore, outside diameter, width, the
/// chamfer on each face, and how wide the land around the bore and the outside is).
pub const BEARINGS: [(&str, f64, f64, f64, f64, f64, f64); 13] = [
    ("625", 5.0, 16.0, 5.0, 0.3, 0.3, 1.39),
    ("626", 6.0, 19.0, 6.0, 0.3, 0.3, 1.25),
    ("608", 8.0, 22.0, 7.0, 0.3, 0.3, 1.4),
    ("6000", 10.0, 26.0, 8.0, 0.3, 0.3, 1.7),
    ("6001", 12.0, 28.0, 8.0, 0.3, 0.3, 1.64),
    ("6002", 15.0, 32.0, 9.0, 0.3, 0.3, 1.9),
    ("6003", 17.0, 35.0, 10.0, 0.3, 0.3, 1.9),
    ("6004", 20.0, 42.0, 12.0, 0.6, 0.6, 2.41),
    ("6200", 10.0, 30.0, 9.0, 0.6, 0.6, 2.64),
    ("6201", 12.0, 32.0, 10.0, 0.6, 0.6, 2.33),
    ("6202", 15.0, 35.0, 11.0, 0.6, 0.6, 2.25),
    ("6203", 17.0, 40.0, 12.0, 0.6, 0.6, 2.51),
    ("6204", 20.0, 47.0, 14.0, 1.0, 1.0, 3.21),
];

/// GOST 7798-70 hex head bolts and GOST 5915-70 hex nuts, both product grade B, with the coarse
/// thread of GOST 24705 (ISO 261's coarse pitches: the thread is the thread service's ISO metric
/// coarse size of the same name, [`metric`]): (size, width across flats S, bolt head height k, nut
/// height m). The two standards share S; the bolts start at M6, so the smaller sizes have no k.
/// M3.5, M14, M18, M22 and M27 are the sizes both standards put in brackets (not recommended).
///
/// S is the main table's. Each standard's appendix 2 also allows the widths older hardware has:
/// 17, 19, 22 and 32 for M10, M12, M14 and M22. Those are not built here.
pub const GOST_HEX: &[(&str, f64, Option<f64>, f64)] = &[
    ("M1.6", 3.2, None, 1.3),
    ("M2", 4.0, None, 1.6),
    ("M2.5", 5.0, None, 2.0),
    ("M3", 5.5, None, 2.4),
    ("M3.5", 6.0, None, 2.8),
    ("M4", 7.0, None, 3.2),
    ("M5", 8.0, None, 4.7),
    ("M6", 10.0, Some(4.0), 5.2),
    ("M8", 13.0, Some(5.3), 6.8),
    ("M10", 16.0, Some(6.4), 8.4),
    ("M12", 18.0, Some(7.5), 10.8),
    ("M14", 21.0, Some(8.8), 12.8),
    ("M16", 24.0, Some(10.0), 14.8),
    ("M18", 27.0, Some(12.0), 16.4),
    ("M20", 30.0, Some(12.5), 18.0),
    ("M22", 34.0, Some(14.0), 19.8),
    ("M24", 36.0, Some(15.0), 21.5),
    ("M27", 41.0, Some(17.0), 23.6),
    ("M30", 46.0, Some(18.7), 25.6),
    ("M36", 55.0, Some(22.5), 31.0),
    ("M42", 65.0, Some(26.0), 34.0),
    ("M48", 75.0, Some(30.0), 38.0),
];

/// GOST 5916-70 thin hex nuts, product grade B, with the coarse thread of GOST 24705 ([`metric`]):
/// (size, width across flats S, height m). M1, M1.4, M3.5, M14, M18, M22 and M27 are the sizes the
/// standard puts in brackets. S is the main table's, as for the nuts above.
pub const GOST_THIN_NUT: &[(&str, f64, f64)] = &[
    ("M1", 3.2, 0.8),
    ("M1.4", 3.2, 0.8),
    ("M1.6", 3.2, 1.0),
    ("M2", 4.0, 1.2),
    ("M2.5", 5.0, 1.6),
    ("M3", 5.5, 1.8),
    ("M3.5", 6.0, 2.0),
    ("M4", 7.0, 2.2),
    ("M5", 8.0, 2.7),
    ("M6", 10.0, 3.2),
    ("M8", 13.0, 4.0),
    ("M10", 16.0, 5.0),
    ("M12", 18.0, 6.0),
    ("M14", 21.0, 7.0),
    ("M16", 24.0, 8.0),
    ("M18", 27.0, 9.0),
    ("M20", 30.0, 10.0),
    ("M22", 34.0, 11.0),
    ("M24", 36.0, 12.0),
    ("M27", 41.0, 13.5),
    ("M30", 46.0, 15.0),
    ("M36", 55.0, 18.0),
    ("M42", 65.0, 21.0),
    ("M48", 75.0, 24.0),
];

/// GOST 11738-84 socket head cap screws, product grade A: (size, head diameter D, head height k,
/// socket S, socket depth t, the last being the standard's minimum). The standard gives no pitch
/// of its own: the thread is GOST 24705's, here with the coarse pitch ([`metric`]). M14, M18, M22,
/// M27 and M33 are the sizes it puts in brackets.
pub const GOST_SHCS: &[(&str, f64, f64, f64, f64)] = &[
    ("M3", 5.5, 3.0, 2.5, 1.3),
    ("M4", 7.0, 4.0, 3.0, 2.0),
    ("M5", 8.5, 5.0, 4.0, 2.5),
    ("M6", 10.0, 6.0, 5.0, 3.0),
    ("M8", 13.0, 8.0, 6.0, 4.0),
    ("M10", 16.0, 10.0, 8.0, 5.0),
    ("M12", 18.0, 12.0, 10.0, 6.0),
    ("M14", 21.0, 14.0, 12.0, 7.0),
    ("M16", 24.0, 16.0, 14.0, 8.0),
    ("M18", 27.0, 18.0, 14.0, 9.0),
    ("M20", 30.0, 20.0, 17.0, 10.0),
    ("M22", 33.0, 22.0, 17.0, 11.0),
    ("M24", 36.0, 24.0, 19.0, 12.0),
    ("M27", 40.0, 27.0, 19.0, 13.5),
    ("M30", 45.0, 30.0, 22.0, 15.5),
    ("M33", 50.0, 33.0, 24.0, 17.5),
    ("M36", 54.0, 36.0, 27.0, 19.0),
];

/// GOST 11074-93 hex socket set screws with a flat point, with the coarse thread of GOST 24705
/// ([`metric`]): (size, socket S, socket depth t). t is the standard's minimum key engagement for
/// the shorter screws of each size (the longer ones have a deeper socket), as in the ISO 4026
/// table above.
pub const GOST_SET_SCREW: &[(&str, f64, f64)] = &[
    ("M1.6", 0.7, 0.7),
    ("M2", 0.9, 0.8),
    ("M2.5", 1.3, 1.2),
    ("M3", 1.5, 1.2),
    ("M4", 2.0, 1.5),
    ("M5", 2.5, 2.0),
    ("M6", 3.0, 2.0),
    ("M8", 4.0, 3.0),
    ("M10", 5.0, 4.0),
    ("M12", 6.0, 4.8),
    ("M16", 8.0, 6.4),
    ("M20", 10.0, 8.0),
    ("M24", 12.0, 10.0),
];

/// GOST 11371-78 plain washers, version 1 (no chamfer), product grade A: (size, the thread
/// diameter it is for; inner d1, outer d2, thickness s). Grade C has the same d2 and s and a
/// wider hole.
pub const GOST_WASHER: &[(&str, f64, f64, f64)] = &[
    ("M1", 1.1, 3.5, 0.3),
    ("M1.2", 1.3, 4.0, 0.3),
    ("M1.4", 1.5, 4.0, 0.3),
    ("M1.6", 1.7, 4.0, 0.3),
    ("M2", 2.2, 5.0, 0.3),
    ("M2.5", 2.7, 6.0, 0.5),
    ("M3", 3.2, 7.0, 0.5),
    ("M3.5", 3.7, 8.0, 0.5),
    ("M4", 4.3, 9.0, 0.8),
    ("M5", 5.3, 10.0, 1.0),
    ("M6", 6.4, 12.0, 1.6),
    ("M8", 8.4, 16.0, 1.6),
    ("M10", 10.5, 20.0, 2.0),
    ("M12", 13.0, 24.0, 2.5),
    ("M14", 15.0, 28.0, 2.5),
    ("M16", 17.0, 30.0, 3.0),
    ("M18", 19.0, 34.0, 3.0),
    ("M20", 21.0, 37.0, 3.0),
    ("M22", 23.0, 39.0, 3.0),
    ("M24", 25.0, 44.0, 4.0),
    ("M27", 28.0, 50.0, 4.0),
    ("M30", 31.0, 56.0, 4.0),
    ("M33", 34.0, 60.0, 5.0),
    ("M36", 37.0, 66.0, 5.0),
    ("M39", 40.0, 72.0, 6.0),
    ("M42", 43.0, 78.0, 7.0),
    ("M48", 50.0, 92.0, 8.0),
];

/// GOST 6958-78 large plain washers, product grade A: (size, inner d1, outer d2, thickness s).
/// The standard's M42 and M48 washers exist in grade C only, so they are not here.
pub const GOST_LARGE_WASHER: &[(&str, f64, f64, f64)] = &[
    ("M1", 1.1, 4.0, 0.3),
    ("M1.2", 1.3, 4.0, 0.3),
    ("M1.6", 1.7, 5.0, 0.3),
    ("M2", 2.2, 6.0, 0.5),
    ("M2.5", 2.7, 8.0, 0.5),
    ("M3", 3.2, 9.0, 0.8),
    ("M3.5", 3.7, 11.0, 0.8),
    ("M4", 4.3, 12.0, 1.0),
    ("M5", 5.3, 15.0, 1.2),
    ("M6", 6.4, 18.0, 1.6),
    ("M8", 8.4, 24.0, 2.0),
    ("M10", 10.5, 30.0, 2.5),
    ("M12", 13.0, 37.0, 3.0),
    ("M14", 15.0, 44.0, 3.0),
    ("M16", 17.0, 50.0, 3.0),
    ("M18", 19.0, 56.0, 4.0),
    ("M20", 21.0, 60.0, 4.0),
    ("M22", 23.0, 66.0, 5.0),
    ("M24", 25.0, 72.0, 5.0),
    ("M27", 28.0, 85.0, 6.0),
    ("M30", 31.0, 92.0, 6.0),
    ("M36", 37.0, 110.0, 8.0),
];

/// GOST 3128-70 unhardened parallel pins: the diameters, and each size's `max_round_length`. The
/// standard also allows 1.6 for 1.5 and 32 for 30, in brackets.
pub const GOST_PIN: &[(f64, f64)] = &[
    (0.6, 0.08),
    (0.8, 0.1),
    (1.0, 0.12),
    (1.2, 0.16),
    (1.5, 0.2),
    (2.0, 0.25),
    (2.5, 0.3),
    (3.0, 0.4),
    (4.0, 0.5),
    (5.0, 0.63),
    (6.0, 0.8),
    (8.0, 1.0),
    (10.0, 1.2),
    (12.0, 1.6),
    (16.0, 2.0),
    (20.0, 2.5),
    (25.0, 3.0),
    (30.0, 4.0),
    (40.0, 5.0),
    (50.0, 6.3),
];

/// GOST 7798-70 bolt lengths (mm), without the ones the standard puts in brackets.
pub const GOST_BOLT_LENGTHS: [f64; 35] = [
    8.0, 10.0, 12.0, 14.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0, 60.0, 65.0, 70.0, 75.0, 80.0, 90.0, 100.0, 110.0, 120.0, 130.0,
    140.0, 150.0, 160.0, 170.0, 180.0, 190.0, 200.0, 220.0, 240.0, 260.0, 280.0, 300.0,
];

/// GOST 11738-84 screw lengths (mm).
pub const GOST_SCREW_LENGTHS: [f64; 32] = [
    5.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0, 60.0, 65.0, 70.0, 75.0, 80.0, 90.0, 100.0, 110.0, 120.0,
    130.0, 140.0, 150.0, 160.0, 170.0, 180.0, 190.0, 200.0,
];

/// GOST 11074-93 set screw lengths (mm).
pub const GOST_SET_SCREW_LENGTHS: [f64; 23] =
    [2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0, 60.0, 70.0, 80.0, 90.0, 100.0];

/// GOST 3128-70 pin lengths (mm), without the 36 the standard puts in brackets.
pub const GOST_PIN_LENGTHS: [f64; 43] = [
    2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 24.0, 25.0, 26.0, 28.0, 30.0, 32.0, 35.0, 40.0, 45.0, 50.0, 55.0,
    60.0, 65.0, 70.0, 75.0, 80.0, 85.0, 90.0, 95.0, 100.0, 110.0, 120.0, 140.0, 160.0, 180.0, 200.0, 220.0, 250.0, 280.0,
];

/// The first of a family's standard lengths at or above `at_least`, else its longest.
pub fn first_length(lengths: &[f64], at_least: f64) -> f64 {
    lengths.iter().copied().find(|l| *l >= at_least).or(lengths.last().copied()).unwrap_or(at_least)
}

/// Standard lengths for screws, bolts and pins (mm).
pub const LENGTHS: [f64; 23] =
    [3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0, 60.0, 65.0, 70.0, 80.0, 90.0, 100.0, 120.0];

/// Millimetres per inch.
pub const INCH: f64 = 25.4;

/// ASME B18.2.1 hex cap screw, in inches: (nominal size, width across flats F, head height H).
/// 9/16 is not tabled here: the inch parts keep the nine sizes they had, so the UNC and UNF series'
/// 9/16-12 UNC and 9/16-18 UNF are refused as parts. Each row's threads are those series' sizes of
/// its nominal size ([`unified_threads`]).
pub const INCH_HEX_CAP: [(&str, f64, f64); 9] = [
    ("1/4", 0.4375, 0.156),
    ("5/16", 0.5, 0.203),
    ("3/8", 0.5625, 0.234),
    ("7/16", 0.625, 0.281),
    ("1/2", 0.75, 0.312),
    ("5/8", 0.9375, 0.391),
    ("3/4", 1.125, 0.469),
    ("7/8", 1.3125, 0.547),
    ("1", 1.5, 0.609),
];

/// ASME B18.2.2 hex nut, in inches: (nominal size, width across flats F, thickness H).
pub const INCH_HEX_NUT: [(&str, f64, f64); 9] = [
    ("1/4", 0.4375, 0.219),
    ("5/16", 0.5, 0.266),
    ("3/8", 0.5625, 0.328),
    ("7/16", 0.6875, 0.375),
    ("1/2", 0.75, 0.438),
    ("5/8", 0.9375, 0.547),
    ("3/4", 1.125, 0.641),
    ("7/8", 1.3125, 0.75),
    ("1", 1.5, 0.859),
];

/// ANSI B18.22.1 Type A plain washers, in inches: (nominal size, inside diameter, outside
/// diameter, thickness). SAE is the standard's narrow (N) series, USS its wide (W) one.
pub const WASHER_SAE: [(&str, f64, f64, f64); 9] = [
    ("1/4", 0.281, 0.625, 0.065),
    ("5/16", 0.344, 0.688, 0.065),
    ("3/8", 0.406, 0.812, 0.065),
    ("7/16", 0.469, 0.922, 0.065),
    ("1/2", 0.531, 1.062, 0.095),
    ("5/8", 0.656, 1.312, 0.095),
    ("3/4", 0.812, 1.469, 0.134),
    ("7/8", 0.938, 1.75, 0.134),
    ("1", 1.062, 2.0, 0.134),
];
pub const WASHER_USS: [(&str, f64, f64, f64); 9] = [
    ("1/4", 0.312, 0.734, 0.065),
    ("5/16", 0.375, 0.875, 0.083),
    ("3/8", 0.438, 1.0, 0.083),
    ("7/16", 0.5, 1.25, 0.083),
    ("1/2", 0.562, 1.375, 0.109),
    ("5/8", 0.688, 1.75, 0.134),
    ("3/4", 0.812, 2.0, 0.148),
    ("7/8", 0.938, 2.25, 0.165),
    ("1", 1.062, 2.5, 0.165),
];

/// Standard lengths for inch cap screws (inches).
pub const INCH_LENGTHS: [f64; 19] = [0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5, 2.75, 3.0, 3.5, 4.0, 4.5, 5.0, 5.5, 6.0, 7.0, 8.0];

pub fn inch_lengths() -> Vec<f64> {
    INCH_LENGTHS.iter().map(|l| l * INCH).collect()
}

/// The first standard length at or above 2.5 d. Both sides are inches turned into mm, so the
/// comparison allows for rounding: a 1/2 screw's 2.5 d is exactly 1-1/4.
pub fn default_inch_length(d: f64) -> f64 {
    inch_lengths().into_iter().find(|l| *l >= 2.5 * d - 1e-9).unwrap_or(8.0 * INCH)
}

pub fn is_inch(family: &str) -> bool {
    matches!(family, "hex_cap_screw_inch" | "hex_nut_inch" | "washer_sae" | "washer_uss")
}
