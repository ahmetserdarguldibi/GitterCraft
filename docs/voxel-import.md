# Opening Gitterburg geometry in Voxel/Grid

Use **Open** for a Gitterburg project or generated mesh. Each opens as a new,
unsaved Voxel/Grid design. Save the converted result under a new design name.
The import does not launch Gitterburg or change the source file.

## Assemble a grid with a CAD part

1. In **Voxel/Grid**, create independent bodies with **New Body**. Select them
   and choose **Assemble → Create Components from Bodies**.
2. Use **Insert Design** to add a CAD part. Use **Break Link** on the inserted
   component if the saved assembly needs to work without the original file.
3. Position the components. Choose **As-Built Joint** to keep their current
   placement and specify a rigid or movable connection. The CAD solid keeps
   its exact geometry while the parts are assembled.
4. To produce one grid, finish Assemble and choose **Combine → Join**. Select
   a target and the tools. Use **Keep Tools** to retain the tool bodies.
   The result uses the target's coordinates and the document grid spacing.
   Small details may disappear at coarse spacing. Use closed solids and
   position them before Combine. Leave clearance and placement rules empty.

In **Hybrid**, create the CAD solid and the voxel structure in the same
design. When a Combine input is a grid, the result is a separate grid.
Both source bodies remain available. Hide them to inspect the result.

## Editable project features

Open a version 5 `.ald.json` file through the JSON filter. The command
`doc.open` identifies the full suffix. It builds the active geometry page
in a separate design before replacing the working design. The reader
also considers up to 64 sibling pages and parked instances from saved
TPMS, truss and porous trees. A compatible branch becomes an independent
hidden body at its original origin. Toggle visibility in the tree and
select a single body for export. Stored Weave settings and pages with their own inputs can also be recovered. Each skipped branch produces a warning. Its response
includes conversion warnings. The tree contains a component, a box, cylinder or sphere named
Core as the carrier, a generator and any mapped adjustments. Editing a
feature regenerates the result in GitterCraft.

| Active page | Mapping | What to check |
| --- | --- | --- |
| Weave | Shape, dimensions, layout, counts including box W, solid section, wall, repeat tile, pitch-based crossing lift, density mode and active bands. Wrap transfers start, lower and upper sweeps, symmetry and twist. Eligible saved adjustments become end layouts, spline sections, guide axes, adaptive rings, end and side patterns, ranged deformations, wrap rails, rim, clearance, window and strap loops. | Crossings, cap pattern, guide interpolation, seam, local edits and the carrier envelope can differ. Scanned wraps, arbitrary manual edits and local thickness curves may need sampled paths or a mesh. |
| TPMS or Lattice | Normal, Anisotropic, Shift, Hierarchic and Graded use named host patterns. Graded interprets start and end pitches as mm. | Shift shears both transverse coordinates along the selected axis. Verify units, orientation, nested pitch ratio, sheet or strut morphology and wall thickness. An explicit thickness control selects physical thickness. A single field with saved density uses the percentile of the selected stock. If both values exist without a control flag, density wins. A thickness-only file keeps its thickness. Trusses accept a junction shape and diameter. |
| Gradient | One or more independently calibrated axes, Z helices and graded pitch. | Review transformed coordinates and any smoothing of the helix. |
| Hybrid and Fusion | A primary periodic field followed by region features. Regions retain pitch, percentage, position and supported transition profiles. | Check nested layouts, thickness-controlled regions and method-specific parameters. A solid interphase or a porous primary needs a generated snapshot. |
| Morph | Two or three named fields with axial transitions or fixed weights. | Check modulation, amplitude, the selected variant and phase target. |
| Weierstrass | Enneper, Catenoid and Helicoid as analytic or sampled parametric shells. | The imported full thickness is twice the saved distance threshold. Verify sampling, repetition and edits to the analytic formula. |
| Equation | Angular or Gaussian RBF field. Surface morphology requests an open level set. | Verify periodicity, scalar syntax and trigonometric units. Unsupported expressions fail conversion. |
| Porous | Seeded Voronoi cells, weighted or relaxed diagrams, stochastic foam, random fields, reaction-diffusion, Wang, reconstruction and spinodal pages use [finite material grids](voxel-porous.md). | Topology, density, seed positions and size can differ. The solver accepts a 16-bit seed, grids from 8 to 128 samples on the longest side and whole material percentages. Verify custom coefficients and connectivity after resampling. |

Saved Shift, Anisotropic, Graded and compatible Hierarchic edits become
tree modifiers in their recorded order. Disabled edits are skipped.
Solid TPMS phase A maps to Negative, phase B to Positive. Check the
[material controls](voxel-materials.md) when changing grid spacing.
Surface-only TPMS pages can create open sheets. Suppress Zero surface before applying solid volume operations.

The reader accepts up to 4 MiB of JSON. Unsupported pages, UI layout, appearance,
history, external references, unsupported equations and arbitrary local edits
stay in the original project. It does not follow saved file paths. Use
a generated snapshot for unsupported pages or where the generated geometry
is more important than editable generator settings.

## Generated geometry

Open a generated `.npz` snapshot or use **Insert Mesh** inside a Voxel/Grid
design. For example, the command `file.insert_mesh` accepts

```json
{"path":"model.npz","name":"Sleeve"}
```

A snapshot creates a mesh import feature. Its facets supply the stock for
subsequent structures. The voxelizer requires closed mesh geometry. Check
thin walls, holes and connected components at the selected grid spacing.
The snapshot stores geometry in millimetres. It does not restore generator
history, per-vertex fields, colours or embedded CAD data.

The reader handles the standard `vertices.npy` and `faces.npy` pair and the
chunked variant described by `metadata.npy` and `mesh_chunk_count`. It
rebases local zero-based indices before combining chunks. The optional
`atlas_member` argument selects a single point and face pair from a user's
own archive. For example, the following selects `pArm.l.npy` and
`fArm.l.npy`. A numbered pair such as `p0.npy` and `f0.npy` uses `"0"`.

```json
{"path":"skin.npz","atlas_member":"Arm.l","name":"Left arm"}
```

Only numeric N×3 point and triangle arrays are decoded. Little-endian 32-
and 64-bit floats and integer indices work in C or Fortran order. The
reader checks finite coordinates, indices and byte counts. It never
unpickles objects or extracts archives to disk. Limits include 4 million
points, 8 million faces, 4,096 mesh chunks, 16,384 archive entries, 256 MiB
of selected array data and a 512 MiB archive. The host's file and memory
budgets can impose lower limits.
