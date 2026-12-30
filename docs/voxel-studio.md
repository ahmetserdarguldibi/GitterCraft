# Editing Gitterburg structures in Voxel/Grid

Start a Voxel/Grid design or [open an existing model](voxel-import.md).
In an empty design choose **Lattice → TPMS**, **Truss**, **Porous** or
**Weaven → Weave**, or **Texture → Relief**. Set the
three lengths, pitch and thickness. The generator creates one editable
voxel feature. It needs no sketch, CAD solid or separate box command.
The first result is named Core.

**Make from** offers two ways to put a structure where you want it.

- **Convert a solid** turns a body into the structure. Draw a box, cylinder,
  sphere, extrusion or another solid in the Voxel/Grid design, then pick it.
  The structure keeps its shape, place and rotation.
- **New object** makes a separate block. Choose its **Reference point**
  (lowest corner, center, bottom center or top center) and type the
  coordinates of that point in **Position X**, **Y** and **Z**, or drag the
  arrows in the view. Changing the reference point leaves the block in
  place. Reopen the feature to move it again.

Independent grids can overlap. Hide the earlier body to inspect the new one.
Designs in CAD mode have no structure tools. Choose Voxel/Grid for sampled
constructors or [Hybrid](book/src/guide/features.md#cad-voxelgrid-and-hybrid-designs)
to retain exact CAD bodies alongside the grids.

For example, execute these commands in order to make a Hybrid design with
a solid, its Gyroid infill and a separate complementary volume.

| Command | Parameters |
| --- | --- |
| `file.new` | `{"mode":"hybrid","voxel_spacing":0.25}` |
| `solid.box` | `{"length":6,"width":6,"height":6,"body_name":"Stock"}` |
| `structure.tpms` | `{"body":"Stock","pattern":"Gyroid","pitch":3,"thickness":0.7,"body_name":"Core"}` |
| `solid.combine` | `{"target":"Stock","tools":["Core"],"operation":"cut","body_name":"Result"}` |

For automation provide `domain_x`, `domain_y` and `domain_z` instead of
`body` and `face` to the structure command. For example, call
`structure.tpms` in a Voxel/Grid document with the following arguments.

```json
{"domain_x":"8 mm","domain_y":"8 mm","domain_z":"8 mm","pattern":"Gyroid","pitch":"4 mm","thickness":"1 mm"}
```

Add `position_x`, `position_y`, `position_z` and `anchor` (`Center`, `Bottom`,
`Top`, or omit it for the lowest corner) to place the block. Omitted
coordinates are zero.

The Texture, Lattice and Weaven tabs use the same **Modify** command
(`structure.tune`). Select the body containing the structure to change.
Each confirmation adds a feature in the existing tree. Reopen the feature
to edit it, or use Undo and Redo. An adjustment needs a compatible generator
before it in the tree. To change a parameter shared by all adjustments,
edit the generator.

While you change a TPMS, truss, porous or weave structure, the view first
shows a coarse draft. The full resolution replaces it once the values stand
still, and a new value stops the computation before it. **OK** always builds
at full resolution. Structures too thin for a coarse grid show no draft.

## Weaven

Create a network first. A cylinder with 12 columns, 6 rows and a round
section is a useful first example. The [network guide](voxel-yarn-networks.md)
explains the other carriers, stock wrap, sections and deformations.

- **Yarn sketch** adds a strand to the unwrapped chart. Click or drag from
  the first to the last point. The horizontal axis spans the wrap and the
  vertical axis spans the height. Undo removes the last draft point.
- **Guide X** and **Guide Y** place the carrier axis. The centre line
  represents zero displacement. Use distinct heights for each guide.
  Replacing the guide on one axis keeps the other axis intact.
- **Crossing edit** addresses a zero-based column and row. Options are
  original order, reverse, remove either diagonal, remove both or link.
  Confirm again to adjust another crossing. A design accepts 256 edits.
- **End layout** controls the bottom and top separately. Each end accepts
  open, rings, radial, grid or plate. Set 1–12 rings and a central bore up
  to 95% of diameter. The finite-thickness plate requires a cylinder.
- **Strap band** adds a bridge to a partial wrap. Set the axial centre
  and width as percentages. Keep the band inside the sleeve. The band
  uses sampled strands. Its geometry has no fastening or mechanical model.

For example, add a bottom plate with 25% bore and three top rings using
`structure.tune` on a cylindrical network.

```json
{"body":"Core","pattern":"End layout","controls":[4,1,25,1,3,0],"pitch":4,"thickness":0.8}
```

## Texture

Choose **Paint mask** to limit the existing texture to a stroke. **Erase
mask** removes coverage. The first erase starts with a fully covered
texture. Radius and hardness are percentages. Each chart accepts 96 points,
stored as pairs in thousandths of the span, and each layer accepts 32
strokes. A single point makes a dab. The chart operates in the selected
texture coordinates. It does not pick individual triangles in the viewport.

```json
{"body":"Core","pattern":"Paint mask","controls":[200,500,800,500],"level":15,"gradient":60,"pitch":4,"thickness":1}
```

**Projection** selects tangent, cylinder, sphere, triplanar, volume or
radial mapping. Review seams on the actual body. **Brick layout** sets
width, height and joint gap. Follow with **Brick height** for each of up
to 256 local edits, specifying column, row and height percentage.
**Coating** takes a positive thickness in document length units.

## Lattice

Choose two patterns on the generator before adding a blend modifier.
Nested blend uses a secondary pitch ratio from 1 to 8. Partition,
threshold, radial and R-function blends provide additional transitions.
Cell shear offsets both transverse coordinates by the axial coordinate
times the tangent of the angle. Choose X, Y or Z and an angle strictly
between -89 and 89 degrees. Phase shift remains a constant translation.
Graded pitch takes start and end periods in X, Y and Z. Use strictly
positive lengths. The phase integrates reciprocal pitch so a changing
period does not introduce a cell boundary jump.

**Custom field** takes a dimensionless expression up to 256 bytes long.
Use lowercase x, y and z in the unit cell. The host expression evaluator
samples a periodic 24 × 24 × 24 tile. The field and its derivatives use
trilinear interpolation. Check continuity at opposite edges. For example,
apply this modifier to an existing TPMS sheet.

```json
{"body":"Core","pattern":"Custom field","equation":"(x-0.5)^2+(y-0.5)^2+(z-0.5)^2-0.16","pitch":3,"thickness":0.7}
```

**Pore solver** takes seed, iteration count, material percentage and
Gaussian sigma in hundredths of a sample. For example, `[42,90,30,150]`
selects seed 42, 90 steps, a 30% material target and sigma 1.5. The
[porous presets](voxel-catalog.md) use periodic 16³ tiles. Iteration count
applies to reaction-diffusion, reconstruction and spinodal integration.
Gaussian filtering uses the sigma control.

## Inspect and exchange

- **Lattice → Grid computing** sets automatic selection, CPU or GPU and
  a 1–64 MiB work chunk for subsequent evaluations. `voxel.compute`
  with empty arguments reads the settings and device counters.
  See [device coverage](voxel-acceleration.md) for CPU fallbacks.
- **Lattice → Print inspection** measures horizontal slices in the
  local frame of one grid body. `voxel.print` returns layer counts,
  occupied volume, peak and contact area, unsupported area and isolated
  samples. Both FDM and SLA use the same geometric test. Material with no
  direct vertical support from the preceding slice is flagged. There is no
  bridging, exposure, resin drainage, support generation or G-code model.
- **Export** writes a single selected grid surface as binary PLY or
  XML VTK PolyData (VTP), with indexed triangles and local millimetre
  coordinates. VTU writes volume elements. Use the native design to keep
  the tree. Select the desired body explicitly in a multi-variant design.
- **Weaven → RustFEM** runs [compression](voxel-fem.md).
  **Weaven → RustMech** publishes the selected body to the local Design
  Pool on confirmation. The package contains `geometry.stl` and
  `manifest.json` with the unit, triangle source, name and SHA-256 checksum.
  Set `RUSTMECH_DESIGN_POOL` to select an absolute directory. The default
  is `Gitterburg-RustMech/DesignPool` under local application data.
- [Anatomy](voxel-anatomy.md) explains user-supplied atlas members,
  tissue layers and joint controls.

## Checks on 21 December 2026

Six cache-free design files were reopened and rebuilt using the host
engine. All scalar samples matched the pre-save arrays across eight bodies.
The designs exercised a plate and crossing edit, a transverse guide with
a sketch, painted and erased relief, a custom equation, three tissue
layers and Gaussian pore controls. A 4 mm block exported as PLY and VTP
produced identical coordinates and index order for 150 points and 296
triangles. Each of 444 undirected edges occurred once in each direction.

A seventh example opened a synthetic version 5 project with a twisted
Weave, a sheared Gyroid and a BCC truss. The resulting eight features
preserved all three scalar arrays and the visibility of the two hidden
alternatives on native save and reopen. The visible body was exported
to a temporary Design Pool. The 145,264-triangle STL matched the SHA-256
digest in the manifest. The receiving application was not launched.

The same compression specimen as in the [solver guide](voxel-fem.md)
returned 15.6692188725 N. Its VTK node stresses projected to 25 occupied
XY bins, each 1 MPa. Swapping node order or truncating the VTK input
prevented display of the projection.

See the [coverage inventory](gitterburg-inventory.md) for differences
from the original program. Check dimensions, resolution, connectivity
and thin details before manufacturing or analysis.
