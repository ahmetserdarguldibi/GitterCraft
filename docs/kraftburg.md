# Kraftburg in GitterCraft

## Design a single gear

In Gear → Create choose Spur, Helical, Herringbone or Ring. Enable **Kraftburg · normal module and angle** to use the same involute generator as Kraftburg. Use a clearance factor of 0.25. For example, 18 teeth with a normal module of 2 mm at a 20° helix have a pitch diameter of 36 / cos(20°) mm. The legacy setting treats the module and pressure angle as transverse values. Changing the switch reinterprets both numbers. Existing gears retain their convention.

Use Edit Gear on the resulting component. The CAD sketch interpolates the sampled tooth curves. The Kraftburg desktop viewer and CAD exporter can use different sampling and backlash allowances, so compare the reference diameters and input values when exchanging models.

## Connect two existing shafts

Assign each cylindrical face as a shaft. In Connect Shafts set input and desired output speed. A positive motor power in watts enables Kraftburg preliminary strength checks with the selected material. The search checks up to 25 geometric fits, prioritizes those meeting the bending and contact margins, and offers up to five. An option may fall short. Check SF, SH and tangential force before applying. Zero power retains the original geometric search. Update Gears uses the saved request after a shaft changes.

## Design a reducer

In Gear → Kraftburg enter positive input and output speeds and power. The rack output is in mm/s. Set the distance or normal module to zero to leave it free. Select Calculate alternatives and compare tooth counts, signed output speed and preliminary ratings. Changing a design input invalidates the previous results. Select an alternative and confirm.

For external cylindrical trains, Housing filters the candidates by local X, Y and Z dimensions in mm. A zero limit leaves that dimension free. The nominal box includes 2 mm clearance and 3 mm walls. The shaft ends can protrude. Add covers and frame inserts a separate STEP housing with 0.2 mm radial clearance at the shaft holes. Generated parallel-axis trains use CAD gears, cylindrical shafts where applicable, revolute joints and gear links. The shaft end extension is one shaft radius.

Bevel, worm, planetary and rack drives use Kraftburg CAD solids through in-memory STEP. This also applies to custom hubs, webs, hole patterns and shifted rings. These parts have an import feature. Their saved source project can be exported again. Direct CAD edits to imported solids do not change their source project.

## Exchange projects

- Open a .kraftburg file and confirm for an independent import. For a parametric train, enable Link to source to retain the selected path and Kraftburg IDs. To refresh, open the same file again and enable both Link to source and Update existing link. The component IDs are retained. A changed shaft assignment, mesh topology or gear count requires a separate import. No background file reads occur.
- Save selected gear or train sends the selected gear's train to a .kraftburg file, or the latest project if nothing is selected. For a standalone gear use a concentric bore, standard clearance and zero backlash. Helical export needs normal dimensions. The round trip carries gear parameters and the source layout. Changes made only to CAD occurrence transforms, auxiliary features, housing or joints are outside this exchange.
- STEP-based assemblies have no per-gear link. Projects containing attached CAD files, separately mounted shafts or independent train frames must be simplified in Kraftburg first. The reader limits inputs to 2 MB, 32 gears, 32 shafts, 64 meshes and 128 duty steps. Design metadata also limits the combined compact project records to 64 KiB.

## Interpretation

SF and SH are the lowest preliminary bending and contact safety factors across the loaded gears. The stress figures are peak values in MPa. Power loss and efficiency use the project stage efficiencies. A default efficiency of one implies no modelled loss. Life in hours needs a duty history and sourced fatigue curves for all applicable gears. Missing results show a dash. ISO and AGMA D04 worksheet stresses require appropriate external spur gears and sourced factors from the project. The checks do not establish standards compliance.

## Commands

- `gear.insert` and `gear.edit` accept the optional boolean kraftburg.
- `gear.pair.options` and `gear.pair.create` accept power_w and material (steel, pom, brass, plastic).
- `gear.design` returns alternatives with project JSON text and report. Example input follows.

    {"input_rpm":1500,"output_rpm":750,"power_w":120,"material":"steel","drive":"spur","module":2,"max_mm":[300,200,0]}

- `gear.project` takes project text with optional link and update, or assembly and housing for generated trains.
- `gear.export` returns project text and report, optionally for a component. The engine never opens a file dialog.

## Source ownership

The standalone Kraftburg workspace owns gear-geometry, gear-core, gear-analysis, gear-synth, gear-cad and gear-bridge. GitterCraft uses a vendored snapshot without a dependency on the Kraftburg executable or UI.

Compile `scripts/sync-kraftburg.rs` with Rust 2024. From the GitterCraft root, run `sync-kraftburg <Kraftburg directory> --check` to compare the sources. Omit `--check` to copy changes. Review obsolete files separately and run the engine and UI gear tests after synchronization. The existing Python scripting interface can call the same commands.

Legacy .rustgear files, the rustgear command parameter and old project metadata remain readable.
