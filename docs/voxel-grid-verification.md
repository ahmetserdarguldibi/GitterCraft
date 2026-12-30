# Voxel/Grid verification

## Mesh and export checks, 2026-12-21

The new Voxel/Grid tab opened in Auto without another question. An offscreen
test clicked the Mesh ribbon button, checked all four presets, accepted a
manual value of 0,075 mm and rejected zero. Eleven engine tests, five UI tests
and one device test passed. Three file and tab scenarios passed after
selecting CAD in the new design chooser. The geometry library passed 325 tests with one
ignored.

The same 10 mm diameter sphere was rebuilt and exported repeatedly.
Each binary STL had the declared number of records. Restoring Auto
reproduced Medium on the sphere. A requested 0.000001 mm spacing exceeded
the budget and left the saved document state unchanged.

| Mesh choice | Sphere samples per axis | STL triangles | Gyroid samples per axis |
| --- | ---: | ---: | ---: |
| Coarse | 13 | 968 | 11 |
| Medium | 23 | 3,800 | 19 |
| Fine | 103 | 94,328 | 83 |
| Manual 0.075 mm | 137 | 169,064 | untested |
| Auto | 23 | 3,800 | 59 |

The Gyroid occupied an 8 mm cube with pitch 4 mm and wall 0.8 mm.
Sample counts include the border. All mesh choices in the table were
applied to an existing design by the same spacing command.

## GPU checks, 2026-12-21

A headless native test used the NVIDIA GeForce RTX 4080 SUPER for scalar
sampling. The device completed six dispatches for three 8 mm cubes with a
4 mm pitch, 0.5 mm sheet and 0.2 mm stock grid. The test compared every
signed sample against the CPU implementation. A 16 GiB memory input
allowed the complete slab to fit in one dispatch for each operation.

| Layer | Sign disagreements | Largest absolute sample difference (mm) | Triangles on each backend |
| --- | ---: | ---: | ---: |
| Gyroid | 0 | 0.000001014 | 263,160 |
| Schwarz Diamond | 0 | 0.000000902 | 314,104 |
| Schwarz Primitive | 0 | 0.000000799 | 204,872 |

GPU sampling is optional. The CPU resolves uncertain signs and refines
contour intersections. The default sheet acceleration covers full-height,
unrotated Z layers without skin, morph or grading. Small slabs, unsupported
devices, excessive buffer sizes and declined jobs use CPU sampling.

## Focused checks, 2026-12-20

The desktop library passed cargo check. The geometry library passed Clippy.
The lists, layers, mesh-decisions, app-geometry and ui-containers checks passed.

| Scope | Passed | Ignored |
| --- | ---: | ---: |
| Geometry library | 325 | 1 |
| Home screen and STEP options | 45 | 1 |
| Engine mode and structure tests | 9 | 0 |

The engine tests cover CAD rejection, grid history, extrusion, body-wide
fillets and chamfers, Boolean cuts, spacing, grid inspection, single-body
NRRD and dual STL output, mirror, pattern, closed shell, revolve, sweep,
loft, legacy layers and three STEP representations on a small Gyroid.
The dated full-suite marker was already present. These results cover only
the focused checks.

## Kernel specimens, 2026-12-20

These measurements cover the CPU scalar field and default surface extraction.
The harness used a 30 mm cube sampled at 0.5 mm, four workers, a simulated
4 GiB available-memory input, 5 mm pitch and 0.5 mm thickness. Each case
used the same original stock, a Z axis and one full-height layer. Wire
sections were solid and round, with one ply. The grid dimensions include
the exterior sampling border.

| Pattern | Samples per axis | Triangles | Generation time (s) |
| --- | ---: | ---: | ---: |
| Gyroid | 303 | 10,409,480 | 72.50 |
| Schwarz Diamond | 303 | 12,572,216 | 127.52 |
| Schwarz Primitive | 303 | 8,225,280 | 50.37 |
| BCC | 123 | 534,920 | 0.47 |
| Plain | 303 | 5,005,006 | 21.26 |
| Twill | 303 | 4,887,112 | 15.25 |

Two additional BCC cubes with 10 mm pitch and 1 mm struts yielded
310,568 triangles at 50 mm and 2,465,528 at 100 mm.

Every result passed the triangle area and opposite paired edge checks.
The timings exclude initial stock creation, viewport upload, history,
file export and external slicer checks. The memory input is a budget
estimate. It does not measure peak process memory.

## Volume accuracy

For a 10 mm cube, a sphere 10 mm in diameter and a cylinder 10 mm in
diameter and height, signed volumes were summed over the output triangles.
The reference volumes were 1000, 500π/3 and 250π mm³ respectively.

| Grid step in mm | Cube, mm³ | Sphere, mm³ | Cylinder, mm³ |
| --- | ---: | ---: | ---: |
| 0.5 | 999.755 | 520.469 | 781.031 |
| 0.25 | 999.904 | 522.823 | 784.262 |
| 0.125 | 999.958 | 523.405 | 785.111 |

The table uses the default contour. At 0.125 mm the corresponding dual
contour volumes were 999.949, 523.301 and 785.082 mm³. Error decreased
with each refinement for both contours in these nine cases. This measures
total volume only. Thin walls and local deviations require separate checks.

## Daily suite, 2026-12-21

The full run of 121 test binaries failed. All ten failures added since
the previous run passed in focused reruns. Seven checks were updated for
the mode chooser, command schema and availability of structure tools.
Three passed unchanged in isolation (script deadline, GPU probe and form
undo). Earlier failures remain in rendering, STEP byte comparisons, MCP,
drawing corpus tooling, linked sources, plugin permissions and OpenUSD.

## Limits of the evidence

- No matching Gitterburg reference models were available for dimensional
  comparison. No claim of equivalent shape, throughput or surface quality.
- The checks do not certify absence of global self-intersections,
  minimum wall thickness, powder removal or printability.
- The scalar field remains resident. Slabs bound temporary work, while
  the final grid, surface and history still have to fit in memory.
- Sketch paths and profiles supply the scalar fields directly. CAD-only
  edge references and advanced rails remain unavailable.
  Individual edge fillets, asymmetric chamfers and opening a selected
  face with Shell are unavailable on a grid.
- Mesh STEP options can create large files. Test the chosen reader with
  a small specimen before exporting a large model.
