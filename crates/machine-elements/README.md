# Machine Elements

A dependency-free Rust catalogue for CAD hosts. GitterCraft uses the same family IDs and tables for the parts gallery and the engine. The host owns geometry, threads, placement, undo, localisation and document storage.

## Using the catalogue

Add a path dependency on this directory. The crate needs Rust 2024 and has no workspace dependencies.

```rust
use machine_elements::{FAMILIES, canonical_family, matches_body};

let id = canonical_family("din_433");
let washer = FAMILIES.iter().find(|row| row.0 == id).unwrap();
assert!(matches_body(washer.2, "DIN"));
assert!(matches_body(washer.2, "ISO"));
```

- `FAMILIES` lists the stable ID, English name and designation of each of the 48 standard part families. The same family can appear under multiple standards bodies.
- `dimensions` exports the original size and length tables. Check the column descriptions and units before use. Inch tables use inches, and `inch_lengths()` returns millimetres.
- `GearKind` identifies the four parametric gear presets. They have no assigned standard in this catalogue.

The designations identify the source families. They do not certify compliance. Preserve qualifications such as the bearing envelope and the ISO 7379 approximation when displaying or exporting results.

## Geometry levels

The optional `detail` parameter applies to `parts.insert`, `parts.resize`, `gear.insert`, `gear.edit` and `pulley.insert`. For example, `{"family":"bearing","size":"608","detail":"detailed"}` inserts a bearing with seven balls. Edits inherit the component setting in `com.solidcraft.machine_detail`. Omitting it on insert or opening an older design selects Standard. A change to Standard clears the setting.

- `simplified` uses installation envelopes, smooth gear blanks and smooth shanks. Holes and seating dimensions are retained where possible.
- `standard` uses the catalogue models below. The thread switch controls physical threads at this level.
- `detailed` generates internal parts as separate solids in the same component. They move together. Insertion and resize previews use the standard part to avoid recomputing every pocket or thread while editing. Some single-piece parts, including keys and flat washers, already use the same profile at Standard.

Detailed internal geometry has the following limits.

| Group | Inputs and assumptions |
| --- | --- |
| Bearings | The 13 deep groove entries use ball counts and diameters from NSK open bearings ([miniature](https://www.nsk.com/eu-en/engineering/products/bearings/ball-bearings/deep-groove-ball-bearings/extra-small-ball-bearings-and-miniature-ball-bearings-metric-series/608-esm-md.html), [single row](https://www.nsk.com/eu-en/engineering/products/bearings/ball-bearings/deep-groove-ball-bearings/single-row-deep-groove-ball-bearings/6204-apn.html)). [ISO 15](https://www.iso.org/standard/69977.html) supplies boundary dimensions. Pitch circles, race profiles, contact geometry, cage pockets and rolling elements for the other series are nominal approximations. |
| Spring and retaining ring | The winding uses a rectangular section with estimated pitch and turns within the [ISO 10243](https://www.iso.org/standard/75679.html) installation space. Clip lugs and eye locations are schematic. |
| Transmission | Split couplings include nominal fasteners. The roller chain covers one link with plates, bushings, rollers and pins. The three V-belt layers approximate the belt section around the datum line. No individual cords, preload, fits, keyways or fastener threads inside couplings are specified. |
| Fasteners, gears and pulleys | Modeled thread cuts use the existing turn limit. Gear flanks use at least 24 samples, with the input accuracy retained for subsequent edits. Flanged pulleys separate the two flanges from the toothed core. |

Use supplier drawings to verify internal dimensions, tolerances, materials and contact surfaces before manufacturing or analysis.

## Standard catalogue coverage

In the Machine Elements tab, open Parts. Choose a unit system, a standards body and a category. Search for a designation and size together, for example `DIN 6885 8x7x40`, `ISO 606 08B-1`, `SPZ 1000` or `30205`. Select a card to open the size and placement dialog. The supported combinations appear in the Size list. Use Change Part Size to replace a selection later.

The 22 newer families add 612 size selections. Use `elements::rows(family)` for their typed dimensions in millimetres. In the host, `parts.library` exposes both the original families and these rows. Pass the entire size string to `parts.insert` or `parts.resize`. For these families the size already includes any length, so omit the separate length parameter.

| Family IDs | Data and representation |
| --- | --- |
| `key_a`, `key_b` | [DIN 6885 key sections](https://eshop.boellhoff.de/out/media/pdf/DIN_6885_Stahl___en.pdf). Round or square ends, selected stock lengths. No chamfers. |
| `circlip_external`, `circlip_internal` | [DIN 471](https://www.seeger-orbis.com/fileadmin/assets/pdf_datenblaetter/datenblatt_seeger-ringe_471.pdf) and [DIN 472](https://www.seeger-orbis.com/fileadmin/assets/pdf_datenblaetter/datenblatt_seeger-ringe_472.pdf). Free ring diameter, nominal thickness and maximum radial width. The constant section and 20° opening are illustrative. No lugs, holes or installation deformation. |
| `disc_spring_a`, `disc_spring_b`, `disc_spring_c` | [DIN 2093 A/B/C](https://discspringsindia.com/disc_spring_std_din_index.html) and [Schnorr reference](https://www.pge.ro/sites/default/files/pdf_produse/Schnorr-Disk-Spring-Diagram-Handbook.pdf). Conical section at free height without edge radii. |
| `die_spring` | [ISO 10243 light series](https://cdn.standards.iteh.ai/samples/50759/723b518b5ac14057a667c0b5651e8d8d/ISO-10243-2010.pdf). Annular installation space between guide rod and housing hole at free length. No winding or force model. |
| `clamp_coupling`, `flange_coupling` | [DIN 115 and 116 form A](https://assets.ctfassets.net/qp8rp917jhxs/35x52KbjGoE0cM6GgYOaAC/764af06bcbc824e4a04632d9b3349bda/desch_kuorikytkin_din_115_ja_116.pdf). One mounting envelope. The flange uses the hub and flange steps, without bolts, slots or split. |
| `roller_chain_a`, `roller_chain_b` | [ISO 606 chain dimensions](https://agm.org/wp-content/uploads/2022/10/Iris-Chains-industrial-catalogue.pdf). One rigid inner link with obround plates, rollers and nominal pin holes. No running clearance, separate bushings, outer plates or chain path. |
| `belt_spz`, `belt_spa`, `belt_spb`, `belt_spc` | [ISO 4184 and DIN 7753](https://www.mitsuboshi.com/dcms_media/other/V-belt_Design_Manual_RMA.pdf). Size includes datum length. A 40° section revolves around the free circular loop using outside length. No pulley routing or tension. |
| `angular_bearing`, `cylindrical_bearing`, `self_aligning_bearing`, `spherical_bearing`, `tapered_bearing`, `thrust_bearing` | ISO 15, 355 and 104 boundary sizes for 72, NU2, 12, 222, 302 and 511 series, suffixes 04–12. [Radial](https://pti.eu/pdf/lejer/sphericalroller/22200.pdf), [self-aligning](https://www.fbj-bearings.com/pdf_bearings_table/selfaligningballbearing1200series.pdf), [tapered](https://calibr.pro/tables/tapered-roller-bearing-chart/) and [thrust](https://www.nsk.com/engineering/51104-tb-sd.html) references. Each model represents the bore, outside diameter and total width without rolling elements. |

The envelopes support layout and preliminary clearance checks. Their volume, mass and contact faces do not represent manufactured assemblies. The host uses its usual default material unless overridden. Select the actual material separately for mass calculations. Confirm the purchased part, stock length, fit and operating limits against the relevant manufacturer drawing.

## Extending the library

Keep IDs stable for saved documents. Add each new family with its source, edition, units, supported sizes and limitations. Test its aliases, secondary designations and boundary sizes. Add the host-specific modelling recipe and verify placement and resizing before exposing a new family in the gallery.
