# Gitterburg to Voxel/Grid inventory

Snapshot on 2026-12-21, before this migration. The reference was the owner's
local Gitterburg-main directory, without a Git revision. The
[reference file index](gitterburg-reference-files.csv) lists 1,675 paths,
including 487 test files. It records root Python entry points and the
Python, Rust, C++ source and Markdown files under core, services, modules,
ui_components, rust, cpp, cad_workspace, mesh_module, tests and docs.
It excludes build, vendor, virtual environment and cache directories.
Counts establish scope only. The index includes dormant code and experiments.
No reference application or test suite was launched.

The comparison below uses the reference mode catalog, family catalogs,
module documentation and named algorithms. The receiving baseline is
[structure commands](../crates/engine/src/cmd/structures.rs),
[document evaluation](../crates/doc/src/eval_voxel.rs),
[structure geometry](../solidcore/crates/cad-geom/src/structures.rs),
[shared dialogs](../crates/ui-egui/src/dialogs_structures.rs) and
[prior measurements](voxel-grid-verification.md). Paths in backticks in the
first column below are relative to the reference unless identified as host
paths. Gaps describe the reviewed Voxel/Grid workflows at baseline. A
matching name or an existing CAD command is insufficient evidence of parity.

## Transfer status

The working implementation shares the host toolbar, viewport, feature tree
and document. See [opening projects and snapshots](voxel-import.md),
[yarn tools](voxel-yarn-networks.md), [fields and relief](voxel-catalog.md),
[editing and output](voxel-studio.md), [anatomy](voxel-anatomy.md),
[device tests](voxel-acceleration.md) and [compression](voxel-fem.md).

| Phase | Available in the host | Remaining scope |
| --- | --- | --- |
| P0 | Source inventory and family comparison | Exhaustive comparison against original project fixtures |
| P1 | Parametric tree, replay, native save and reopen, sampled Weave JSON, version 5 active page and supported variants, NPZ mesh stocks | All editor state, linked files and arbitrary saved modifier stacks |
| P2 | Thirteen layouts, sketch, per-crossing operations, section and lift, independent ends, cylindrical plates, wrap, openings, rails, loops and bands | Direct 3D strand picking, general scan projection, detailed strap and fastener design |
| P3 | 22 TPMS fields, trusses, editable beam data, custom periodic equations, nested cells, graded pitch and seeded pore solvers | Full graphical beam and equation editors, arbitrary solver resolution, Weierstrass construction |
| P4 | Mask painting and erasing, projection, brick and coating adjustments, gradients, blends, regional Booleans and saved alternatives | Direct painting on 3D geometry, arbitrary multiple-region transitions and interphase layers |
| P5 | 37 profiles, spline stations, chart guides, ordered deformations, FFD, atlas member import, regional scales, tissue layers and joint chains | Original external atlas and predefined skeleton, animated motion, anatomical validation |
| P6 | CPU and GPU selection, configurable chunks, grid and mesh exports including PLY and VTP, geometric layer inspection | Dedicated CUDA and OpenCL engines, out-of-core extraction, slicer toolpaths and original CAD production tools |
| P7 | RustFEM axial compression, projected stress map, VTK result package, TET4 VTU and local RustMech Design Pool handoff | General solver setup, 3D stress visualization, convergence studies and higher-order meshing |

## P1 to P7 feature map at baseline

| Reference entry point and behavior | Receiving baseline | Work to verify or implement |
| --- | --- | --- |
| P1 — mode_catalog.py, modules/README.md, services/workspace_objects.py. Families share selection, viewport, generation, lifecycle and project state. | Voxel/Grid and CAD documents, shared toolbar and selectable bodies. Structure features retain expressions and rebuild attached layers against the original stock. | Keep one host command for each operation, one undo history and a stable dependency chain. Test editing, suppression, reorder, cancel, reopen and failed replay. A Gitterburg project reader requires a separate schema map. |
| P2 — core/weave_surfaces.py, core/weave.py. Sphere, cylinder, cube, box, torus, cone, capsule, hyperboloid, superellipsoid, spline and wrap. Grid, Cross, Nodes, Woven, Twill, Basket, Chevron, Spiral R/L, Triangles, Custom, Reverse Woven, Adaptive Helix. | Plain, Twill, Basket, Satin, Braided, Helical and 3D sampled on stock in volume, surface or overlay mode. | Check indexed seam and pole sharing, diagonal crossing order, 4×4 custom repeats, separate circumferential and axial counts, changing layer density and transition spans. |
| P2 — core/weave_helical.py, weave_caps.py, weave_links.py, weave_wrap.py and weave_density.py. Adaptive curved crossings, surface closures, link checks, scanned or elliptic sleeves and spacing control. | Gap, ply count, fractional height interval, axis and angle controls. | Check curvature-driven subdivisions, cut windows, frame/strap placement, end rings, radial caps, plate holes, clearance and disconnected strands. |
| P2 — services/weave_solid.py, weave_report.py, core/weave_units.py, weave_volume.py. Solid and hollow strands, local thickness, reference and sectional volume, mass, porosity and micron display. | Round, ellipse and rectangle, wall and width, mesh interval, grid occupancy and chords. | Measure narrowest inside and outside dimensions on graduated paths. Check square sections, open bores, cap interaction and density relative to an independently closed reference volume. |
| P3 — modules/truss/catalog.py, modules/tpms/catalog.py. Normal, Gradient, Hybrid, Anisotropic, Graded, Shift, Hierarchic, Wall Layers, Gyroid-Diamond Morphing, Architecture Regions and Advanced. TPMS also has Core Layers and Custom Field. | Pattern, pitch, thickness, skin, gradient, clipping interval, orientation, level, phase and second lattice on one body. | Separate cell dimensions, grading and phase shift from material thickness. Check nested cell sizes, strut/node variants, custom fields, region priority and layer order. |
| P3 — services/tpms_kernel_catalog.py and rust/gitterburg_core/src/tpms.rs. 22 coded fields including distinct Diamond variants, high harmonics and nodal coefficients. | 22 evaluators with analytic derivatives. | Compare each implicit field at identical coordinates, level, units, phase, pitch and orientation, then compare its contours. Count equality alone leaves field normalization and the resulting thickness unverified. |
| P3 — services/lattice_kernel_catalog.py, core/research_lattice_graphs.py. Four classic lattices and nine research graphs. | BCC, FCC, Octet, Cubic, BCC-Z, FCC-Z, Diamond, Kelvin, Re-entrant and Chiral auxetic. | Verify Rhombic Dodecahedron, Tetrahedral, X-Braced Cubic, Pyramidal and Kagome-type. Compare periodic edge incidence and the distinction between custom graphs, finite beams and distance fields. |
| P3 — modules/porous/catalog.py, services/advanced_porous_generators.py. Stochastic Foam, Voronoi Cell, Advanced Voronoi, Gaussian Random Field, Reaction-Diffusion, Wang Tile, Stochastic Reconstruction and Spinodal / Cahn-Hilliard. | Voronoi, Open cell, Closed cell and Stochastic. | Check seeded reproducibility, actual iterative evolution, quantiles, boundary masks, resolution, tile continuity and connectivity. A procedural noise pattern cannot establish a solver match. |
| P4 — modules/texture/catalog.py and services/texture. Texture Studio and Pattern, 13 relief inputs, nine roughness inputs, equations, coating, architecture, masking, operation tree. Eight mappings including volume, triplanar, cubic, spherical and cylindrical. | Procedural relief and engraving, directional and radial projections, frozen 64×64 image or equation tiles, U/V translation. | Verify mask falloff, selected-surface remeshing, brick edits, material deposition, original versus committed mesh and persistent tile mapping. |
| P4 — services/gradient_coordinate_system_constants.py, gradient_spatial_profile.py, tpms_morph_field.py, docs/reentrant-morph.md. Cartesian, cylindrical, spherical and pointwise profiles, fixed and graded blends. | Linear, smooth and quadratic thickness curves, linear blend by regional fraction. | Verify independent field and thickness controls. Compare 0%, 50%, 100% fixed blends and graded transitions along each axis. |
| P4 — services/multiple_design_constants.py, fusion_mode_constants.py and merge_methods/. Multiple, Fusion and Nested. Linear, sigmoid, radial, periodic, IQ smooth minimum, threshold, R-function, union, intersection, difference and partition masks. | Sequential layers, one blend target and grid Booleans. | Check per-region order, nested overlap, contact preservation, spacing transfer and distinct merge kernels. Multiple also needs independent sample placement and saved variant parameters. |
| P4 — mode_catalog.py and services/weierstrass_surfaces.py. Advanced equations, parametric and implicit Weierstrass surfaces, repetition. | Two-variable texture height expression. | Check bounded 3D evaluation, domain failures, singularities, periodic assembly and closure. |
| P5 — core/weave_body_profiles.py, weave_shape.py, weave_sketch.py and weave_ffd.py. Profiles, axis, path guides, twist, bend, taper, bulge, pinch, wave, then interpolating FFD grid. | Stock dimensions, direction and rigid transformations. | Verify editable independent transverse axes, reversal and locks, linear/PCHIP/natural cubic/B-spline interpolation, modifier order, sketch tracking, surface brush and 2–7 nodes per FFD axis. |
| P5 — docs/anatomy-atlas.md and services/anatomy_*.py. Separate Z-Anatomy selection, 277 skeletal objects, 409 joint objects, rig, external regions and volume layers. | No atlas flow in the reviewed structure commands. | Keep this separate from stylized contours. Require asset provenance, attribution and redistribution review, region deduplication, joint transforms and mesh checks. No clinical accuracy claim. |
| P6 — core/acceleration_settings.py, services/streamed_*, disk_*, cuda_*, opencl_* and rust/gitterburg_core/src. Scalar fields, tile assembly, FFT, extraction, stitching, resource and cancellation policies. | CPU sampling, memory-aware slabs and optional device sampling for three restricted sheet cases. | Check cancellation, memory limits, seams, GPU sign agreement, fallback, CPU-only operation and user-selected chunking. Baseline timings in the verification report apply only to its specimens. |
| P6 — modules/cad/, cad_workspace/, docs/cad-production.md, docs/cad-sketch.md. Region Studio, Contacts, clipping, modifiers, sandwich and native production. | Existing host CAD and voxel stock, regions by layer, body transforms and Boolean cuts. | Keep host CAD intact. Distinguish Voxel/Grid mesh output from exact B-Rep. Test imported boundaries, dimensions, contact geometry, native snapshots and disconnected components. |
| P6 — README.md, docs/step-export.md and docs/mesh-diagnostics.md. STL, 3MF, OBJ, PLY, VTP and STEP. Committed snapshot, round-trip checks and mesh diagnosis. | Grid STL, NRRD and STEP specimens documented in the host verification report. | Check exported units, component count, holes, surface orientation, closure, area and volume. Check that cancellation preserves the destination. Verify each additional format separately. |
| P6 — modules/printing/catalog.py, services/fdm_*, services/gcode_*. FDM and SLA are non-generative inspectors. The reference catalog flags FDM as a placeholder despite separate model and G-code services. | No matching inspector in the reviewed structure commands. | Validate plate layout, layer quantization, toolpaths and slicer integration separately. Do not count service presence as a working inspector. |
| P7 — docs/weave.md, services/weave_fem.py, README.md and mesh_module/README.md. Network JSON, RustMech transfer, RustMesh handoff, HEX8 compression and TET4 exchange. | Grid sampling and inspection. | Verify connected elements, millimetre to metre conversion, material and load units, reactions, stress output, failure propagation and convergence. The separate mesh module also documents higher-order elements and imported geometry. |

## Dependencies and provenance

The reference uses Python 3.11+, PySide6, NumPy, SciPy, PyVista, VTK,
meshio and PyOpenCL. Its manifest also lists optional Numba and CuPy.
Native paths include gitterburg_core, gitterburg_accel, gitterburg_ffi and
Qt widgets. These are inventory entries, not dependencies added to the host.
Preserve the host's Rust, egui, SolidCore and device paths. Runtime external
solver support is a separate capability. The owner's authorization covers
their own work. Third-party kernels, libraries, slicers and atlas assets
remain outside that grant. No installer, application shell, telemetry,
updater, branding or release configuration is needed for a voxel feature.

## Reproducible checks

The following are proposed acceptance cases unless a measured result is
given. Run comparisons offscreen on copies, keep all products outside the
reference and record the effective spacing, bounds, mesh and field units.

1. Create a 12 mm cube, add a weave, change its section, undo, redo and
   reopen. Suppress an upstream operation and verify dependent edits survive.
   An invalid wall or oversized grid must leave the last valid result intact.
2. Compare a cylinder with 8 circumferential divisions and 4 axial layers.
   Count distinct seam vertices and follow both diagonal strands through two
   crossings. Compare caps open and closed. A 2 mm round wire with a 0.5 mm
   wall has a 1 mm bore. Check the full bore path after intersections.
3. At diameter 18 mm and height 24 mm the nominal cylinder volume is
   1,944π mm³. Compare material volume against that denominator. A grid
   bounding box gives a different denominator.
4. Test gradient endpoints and a midpoint on orthogonal axes. Use identical
   seeds and boundary conditions for stochastic cases. Inspect the whole
   sample field, connectivity and interface at a chunk boundary.
5. On an 80 mm span, use an XZ guide from (0, −40) via (18, 0) to (0, 40).
   The middle section shifts 18 mm along X while the endpoints stay fixed.
   Compare before and after reordering the profile and FFD operations.
6. Rebuild a small connected specimen at two spacings. Check the reaction
   balance and actual compression against the requested displacement.
   Verify six consistently oriented tetrahedra per occupied hexahedron.
   A disconnected specimen should fail before starting a solver.

### Measured profile transfer

[profiles.rs](../solidcore/crates/cad-geom/src/structures/profiles.rs)
contains all 37 stylized Weave presets in six groups and their 211 source
stations. The Rust tests checked exact section values and no overshoot on
each interval, plus invalid input handling. A separate comparison evaluated
each profile at 1,001 uniformly spaced axial positions using the reference
catalog's two-decimal percentage positions and SciPy 1.18.1 PchipInterpolator.
The largest absolute difference over 74,074 transverse multipliers was
6.661338147750939 × 10⁻¹⁶. This measures the preset curves only. It does
not certify a deformed mesh, anatomy atlas or analysis result.
