//! UI-independent machine element catalogue. The host builds the geometry.
#![forbid(unsafe_code)]

pub mod dimensions;
pub mod elements;

/// Component metadata. Missing on legacy designs, whose geometry is Standard.
pub const DETAIL_KEY: &str = "com.solidcraft.machine_detail";
pub const DETAIL_LEVELS: [&str; 3] = ["simplified", "standard", "detailed"];

pub fn detail_index(value: Option<&str>) -> usize {
    DETAIL_LEVELS.iter().position(|v| Some(*v) == value).unwrap_or(1)
}

/// NSK open single-row bearings, number and diameter of balls in mm.
pub fn deep_groove_balls(size: &str) -> Option<(usize, f64)> {
    Some(match size {
        "625" => (7, 2.778),
        "626" => (6, 3.5),
        "608" => (7, 3.969),
        "6000" => (7, 4.762),
        "6001" | "6200" => (8, 4.762),
        "6002" => (9, 4.762),
        "6003" => (10, 4.762),
        "6004" => (9, 6.35),
        "6201" => (7, 5.953),
        "6202" => (8, 5.953),
        "6203" => (8, 6.747),
        "6204" => (8, 7.938),
        _ => return None,
    })
}

/// Parametric gear families, independent of size and material.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GearKind {
    Spur,
    Helical,
    Herringbone,
    Ring,
}

/// A family: (id, name, standard).
pub const FAMILIES: &[(&str, &str, &str)] = &[
    ("socket_head_cap_screw", "Socket head cap screw", "ISO 4762"),
    ("button_head_cap_screw", "Button head cap screw", "ISO 7380-1"),
    ("countersunk_socket_screw", "Countersunk socket screw", "ISO 10642"),
    ("hex_bolt", "Hex head bolt / screw", "ISO 4014 / ISO 4017"),
    ("hex_nut", "Hex nut", "ISO 4032"),
    ("washer", "Plain washer", "ISO 7089"),
    ("washer_narrow", "Plain washer, narrow series", "ISO 7092 / DIN 433"),
    ("spring_washer", "Spring washer", "DIN 127"),
    ("set_screw", "Hex socket set screw, flat point", "ISO 4026"),
    ("set_screw_cone", "Hex socket set screw, cone point", "ISO 4027"),
    ("set_screw_dog", "Hex socket set screw, dog point", "ISO 4028"),
    ("shoulder_screw", "Shoulder screw", "ISO 7379 (similar to)"),
    ("dowel_pin", "Parallel pin (dowel)", "ISO 8734"),
    ("bearing", "Deep groove ball bearing (envelope)", "ISO 15 (6000/6200/600 series)"),
    ("key_a", "Round-ended parallel key", "DIN 6885-1 A"),
    ("key_b", "Square-ended parallel key", "DIN 6885-1 B"),
    ("circlip_external", "External circlip (simplified)", "DIN 471"),
    ("circlip_internal", "Internal circlip (simplified)", "DIN 472"),
    ("disc_spring_a", "Disc spring A", "DIN 2093 A"),
    ("disc_spring_b", "Disc spring B", "DIN 2093 B"),
    ("disc_spring_c", "Disc spring C", "DIN 2093 C"),
    ("die_spring", "Light die spring (space envelope)", "ISO 10243"),
    ("clamp_coupling", "Clamp coupling (envelope)", "DIN 115 A"),
    ("flange_coupling", "Flange coupling (envelope)", "DIN 116 A"),
    ("roller_chain_b", "Roller chain B (inner link)", "ISO 606"),
    ("roller_chain_a", "Roller chain A (inner link)", "ISO 606 / ASME B29.1"),
    ("belt_spz", "Narrow V-belt SPZ", "ISO 4184 / DIN 7753"),
    ("belt_spa", "Narrow V-belt SPA", "ISO 4184 / DIN 7753"),
    ("belt_spb", "Narrow V-belt SPB", "ISO 4184 / DIN 7753"),
    ("belt_spc", "Narrow V-belt SPC", "ISO 4184 / DIN 7753"),
    ("angular_bearing", "Angular contact ball bearing (envelope)", "ISO 15"),
    ("cylindrical_bearing", "Cylindrical roller bearing (envelope)", "ISO 15"),
    ("self_aligning_bearing", "Self-aligning ball bearing (envelope)", "ISO 15"),
    ("spherical_bearing", "Spherical roller bearing (envelope)", "ISO 15"),
    ("tapered_bearing", "Tapered roller bearing (envelope)", "ISO 355"),
    ("thrust_bearing", "Thrust ball bearing (envelope)", "ISO 104"),
    ("hex_bolt_gost", "Hex head bolt", "GOST 7798-70"),
    ("socket_head_cap_screw_gost", "Socket head cap screw", "GOST 11738-84"),
    ("set_screw_gost", "Hex socket set screw, flat point", "GOST 11074-93"),
    ("hex_nut_gost", "Hex nut", "GOST 5915-70"),
    ("hex_nut_thin_gost", "Thin hex nut", "GOST 5916-70"),
    ("washer_gost", "Plain washer, product grade A", "GOST 11371-78"),
    ("washer_large_gost", "Large plain washer, product grade A", "GOST 6958-78"),
    ("dowel_pin_gost", "Parallel pin, unhardened", "GOST 3128-70"),
    ("hex_cap_screw_inch", "Hex cap screw (inch)", "ASME B18.2.1"),
    ("hex_nut_inch", "Hex nut (inch)", "ASME B18.2.2"),
    ("washer_sae", "Plain washer, SAE (narrow)", "ANSI B18.22.1 Type A"),
    ("washer_uss", "Plain washer, USS (wide)", "ANSI B18.22.1 Type A"),
];

/// The ids other than a family's own that `parts.insert` and `parts.library` take for it: the
/// standards' names and a common one, as (alias, family).
const FAMILY_ALIASES: &[(&str, &str)] =
    &[("din_433", "washer_narrow"), ("iso_7092", "washer_narrow"), ("narrow_washer", "washer_narrow"), ("din_127", "spring_washer")];

/// A family's id, from the id or the alias it was asked for by (any case).
pub fn canonical_family(id: &str) -> String {
    let wanted = id.trim().to_ascii_lowercase();
    if let Some((_, family)) = FAMILY_ALIASES.iter().find(|a| a.0 == wanted) {
        return family.to_string();
    }
    if let Some((family, _, _)) = FAMILIES.iter().find(|f| f.0 == wanted) {
        return family.to_string();
    }
    id.to_string()
}

/// Standards bodies represented in the catalogue, including secondary designations.
pub const BODIES: &[&str] = &["ISO", "DIN", "GOST", "ASME", "ANSI"];

pub fn matches_body(standard: &str, body: &str) -> bool {
    standard.split('/').any(|part| part.split_whitespace().next() == Some(body))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn all_deep_groove_bearings_have_rolling_elements() {
        for (size, bore, outer, width, ..) in super::dimensions::BEARINGS {
            let (count, diameter) = super::deep_groove_balls(size).unwrap();
            assert!(count >= 3 && diameter < width && diameter < (outer - bore) / 2.);
        }
        assert_eq!(super::detail_index(None), 1);
        assert_eq!(super::detail_index(Some("detailed")), 2);
        assert_eq!(super::detail_index(Some("simplified")), 0);
    }

    #[test]
    fn machine_element_sizes_have_unique_addresses() {
        let mut counts = (0, 0);
        for &(family, _, _) in FAMILIES {
            let rows = elements::rows(family);
            if rows.is_empty() {
                continue;
            }
            counts.0 += 1;
            counts.1 += rows.len();
            let mut ids = std::collections::BTreeSet::new();
            for (size, _) in rows {
                assert!(ids.insert(size.clone()), "{family} {size}");
            }
        }
        assert_eq!(counts.0, 22);
        println!("{} families, {} size selections", counts.0, counts.1);
        assert!(counts.1 > 500);
        assert!(elements::rows("unknown").is_empty());
    }

    #[test]
    fn family_ids_are_unique_and_aliases_resolve() {
        let ids: std::collections::BTreeSet<_> = FAMILIES.iter().map(|f| f.0).collect();
        assert_eq!(ids.len(), FAMILIES.len());
        for (alias, family) in FAMILY_ALIASES {
            assert!(ids.contains(family));
            assert_eq!(canonical_family(alias), *family);
        }
        assert_eq!(canonical_family(" HEX_NUT "), "hex_nut");
    }

    #[test]
    fn dimensions_keep_metric_and_inch_units_distinct() {
        use dimensions::*;
        let bearing = BEARINGS.iter().find(|row| row.0 == "608").unwrap();
        assert_eq!((bearing.1, bearing.2, bearing.3), (8.0, 22.0, 7.0));
        assert_eq!(first_length(&LENGTHS, 11.0), 12.0);
        assert_eq!(inch_lengths().first(), Some(&12.7));
        assert_eq!(default_inch_length(12.7), 31.75);
    }

    #[test]
    fn all_designations_are_reachable() {
        for (_, _, standard) in FAMILIES {
            for part in standard.split(" / ") {
                assert!(BODIES.iter().any(|body| matches_body(part, body)), "{part}");
            }
        }
        let washer = FAMILIES.iter().find(|f| f.0 == canonical_family("DIN_433")).unwrap();
        assert!(matches_body(washer.2, "ISO") && matches_body(washer.2, "DIN"));
        assert!(!matches_body(washer.2, "ASME"));
    }
}
