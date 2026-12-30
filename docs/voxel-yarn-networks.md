# Weave in Voxel/Grid

In **Weaven → Weave**, choose a pattern, carrier and cell counts. In
a blank design the three lengths create an editable envelope named Core.
With an existing body, its local bounding box sets the carrier dimensions.
Choose **Stock wrap** to trace the outer radial sections of the original
voxel body. Other carriers use a parametric envelope.

New weaves open in **Lines**. Inspect the yarn paths, then press **Thickness**
to set the diameter and preview the solid. Switch back to **Lines** to adjust
the pattern without losing the diameter. **OK** in the second stage creates
one editable feature. Editing that feature opens **Thickness** directly.

The new dialog starts with a 12 mm cube, 12 cells around and 6 along, 1 mm
round yarns and end rings. Closed end rings connect adjacent diagonal runs.
Open ends can leave several separate strands. A zero crossing lift chooses
1.45 times the local radius. A positive lift gives each of the two yarns
that distance from the surface at the centre of the crossing. A wall of
zero makes a solid yarn. Check the sampled bore when using small walls.
Rectangular sections with equal dimensions give square yarns.

Each network is an ordinary editable Structure feature. **Modify structure**
adds another feature to the selected body. It revises the most recent
structure on that body during replay. Inserting or suppressing a structure
can therefore change which layer a modifier sees. Modifiers need the preceding
structure to be available. Most specific settings replace their previous
value. Shape modifiers accumulate from top to bottom in the tree.
A later change to the carrier or density regenerates the underlying paths
before applying the accumulated shape modifiers.

## Gitterburg spacing and crossings

In the network generator select **Gitterburg (%)**, or choose **Modify structure → Pitch lift** on an existing network to reproduce
the Gitterburg crossing convention. The value is 1–40 percent of the
shortest of the four cell chords. Start with 9 for a regular carrier, or
6 for a sleeve. For example, a 4 mm cell chord and 9 percent lift put the
two centrelines 0.72 mm apart at the crossing. Thicker yarns can fuse.
**Crossing lift** restores the earlier millimetre setting.

Pitch lift also selects the corresponding strand geometry. Cylinder and
sphere crossings pass through the projected cell centre with opposite
offsets. Adaptive Helix keeps that pair together as it refines both paths
from 13 to 25 or 49 points. Polar fans share a pole. A box uses separate
Cartesian faces with an optional third cell count in the modifier controls.
Sections follow the path tangent. Each shared end extends by half a grid
interval, limited by the smaller section radius. Free ends stay flat.

Single-layer voxel networks use Marching Cubes on the sampled union, with
a shared saddle decision on ambiguous faces. Regional and advanced cuts
retain tetrahedral extraction. Round yarns use field gradients across
triangle boundaries. Unpainted opaque networks use a blue preview with a
camera-relative highlight. Assigned colours and finishes take precedence.

For a standalone **Gitterburg (%)** network the sampling lattice starts
at the minimum path coordinates minus the section half-diagonal and
2.5 intervals (or the larger joint radius plus 2.5 intervals). Extra
stock padding adds whole intervals. The reference contour resolves two
opposite material corners using a slice along X. This preserves the
reference grid's small enclosed voids as well as its connected passages.
Check the topology again after changing spacing. Matching topology at one
spacing does not imply equal volumes or resolution-independent contacts.

**Waist** sets the throat of a hyperboloid to 5–100 percent of its end
diameter. **Exponent** sets the power of a superellipsoid from 0.2 to 2.
For a sleeve, the optional four integer **Wrap angle** controls store
the start angle plus 360 degrees, upper sweep and twist plus 180 degrees
in tenths of a degree, followed by 1 for symmetric alignment or 0 for twist.

**Density mode** uses 0 for uniform spacing, 1 for arc length and 2
for adaptive spacing. Adaptive spacing adds rows near changes of slope
while keeping the row count fixed. Up to 16 **Density band** modifiers
can vary the weights by sector. The six integers specify lower and upper
height percentages, starting and ending weight percentages, sector centre
and angular width in degrees. For example, `0 50 200 200 0 360` doubles the
weight in the lower half around the entire circumference. On a uniform
cylinder the middle row then sits at 37.5 percent of the height.

## Local spacing and end faces

Use **Modify structure** for each of the following entries. The values are
space-separated integers in the existing controls field.

- **Density curve** takes an axis, interpolation method and 2–101 pairs of
  position and relative weight. Axis indices from 0 to 6 select X, Y, Z,
  radial, azimuth, latitude and tube position. Method indices from 0 to 3
  select linear, PCHIP, natural cubic and interpolating B-spline. Positions
  run from 0 to 10000 in hundredths of a percent with at least 100 between
  stations. A weight of 100 means 1×. Azimuth and tube curves must match
  at the seam. For example, `2 0 0 100 10000 300` triples the weight at the top.
- **Ring counts** takes one count per level, including both ends.
  `8 6 7 9 8` fits four rows and eight columns. Both rims retain the
  column count. A box uses the third division count for its height.
  Unequal neighbouring rows connect to their nearest stations in both
  directions. An adaptive ALD project computes counts from enabled curves
  and full-circle bands during import. Subsequent edits can adjust them.
- **Pole angles** takes lower and upper cut angles in hundredths of a
  degree. `3000 0` opens the lower 30 degrees of a sphere.
- **Cylinder layers** takes the wall flag and number of radial layers.
  `1 3` creates three shells with radial ties and a shared central spine.
  To retain just the ends, first configure the faces and then use `0 0`.
- **Cap pattern** takes an end (0 bottom or 1 top), mode and two local
  counts. Use zero for both counts to share the default layout. On a
  circular cap the gap parameter is the bore diameter in mm. For example,
  `1 5 12 4` puts Twill on the top face with 12 columns and 4 levels.
  A box uses X and Y counts and a transition strip at each edge.
- **Box sides** takes four mode numbers in order −X, +X, −Y, +Y.
  Use 255 to inherit the body mode on a side. Mode 0 opens a face and
  mode 1 adds radial spokes to a circular cap. Modes 2 through 14 select
  Woven, Grid, Cross, Twill, Basket, Chevron, Spiral R, Spiral L, Triangles,
  Custom, Reverse Woven, Adaptive Helix and Nodes.

For **Bend**, **Twist**, **Taper**, **Pinch**, **Bulge** and **Wave**, start and
end specify a percentage interval along the original height. The generator
splits paths inside local ranges before applying the ordered deformation
stack. This preserves a wave narrower than a single cell.

The tests cover selected paths, density values, section frames, volume
ties, cap layouts and end conditions. The ALD reader rounds density data
to hundredths and section angles to tenths of a degree. Manual edits, scan-based wraps and voxel triangulation can still differ.
Use the sampled path import below to retain evaluated paths.

## A sleeve example

1. In a blank Voxel/Grid design choose **Weave**, **Adaptive Helix**
   and **Forearm**. Set the three lengths to 12 mm, 12 mm and 12 mm, the
   counts to 12 and 6, the diameter to 0.64 mm and the end closures to Rings.
2. Pick Core and use **Modify structure → Density**. Enter a bias between
   −95% and 95%. A positive bias packs rows toward the lower end.
3. Use another modifier for **Twist** or **Bend**. Use **Wrap angle** for
   a partial sleeve. Radial caps require a complete turn.
4. Double-click the earlier feature to edit it. Use the existing timeline,
   undo, redo and suppression controls. Inspect the result at a finer grid
   interval before export. The first example is a stylized external contour,
   with no anatomical or clinical accuracy guarantee.

## Bring in existing Gitterburg paths

In Gitterburg export the sampled Weave network as JSON. In **Weave**
choose **Gitterburg.Weave/1** and paste the contents of `weave.json`.
The document stores the text, never a path to the original file. For
automation pass the same string as `weave_json` on `structure.network`.
The shared command still takes `pitch` and `thickness`. Use 6 and 1 as
placeholders. Section dimensions come from the JSON. Use **Modify
structure** for later thickness, section, sampling and shape edits.

The carrier centre is the origin of the imported coordinates, in mm.
Set the three lengths to the original envelope dimensions. The one-based
indices reference sampled points, including intermediate points on curved
connections. This is a fixed path graph. Changing the carrier dimensions
does not rescale the imported millimetres. A sample input is

```json
{"schema":"Gitterburg.Weave/1","units":"mm","index_base":1,"nodes":[[-2,0,-1],[0,0,1],[2,0,-1]],"elements":[[1,2],[2,3]],"section":{"section":"Circle","width":1.1,"depth":1.5,"top":100,"joint":0,"hollow":false,"wall":0.5},"design":{}}
```

Input limits are 4 MiB, 100,000 points and 200,000 nonzero segments.
Circle, ellipse, square, rectangle and hollow walls are supported. Use
a top scale of 10–400%. **Joint diameter** adds spheres at path ends
(on imported graphs, every segment endpoint) and uses CPU evaluation. Orientation of nonround
sections follows the host radial frame. The graph importer applies thickness curves, tip ratios and width limits.
It does not replay the full editor history or solver settings.
Use [Open](voxel-import.md) for Gitterburg NPZ snapshots.

## Fitted sleeves

**Stock wrap** takes 65 sections along Z with 128 equally spaced rays in
each section. It searches from the outside for the first material, then
refines the crossing by bisection and interpolates adjoining samples across
the seam. End samples sit half a voxel inside the stock. Use a continuous
stock with a complete outer contour around the centre of its XY bounds.
Missing sections fail explicitly. This method cannot reproduce undercuts,
internal cavities or disconnected parts. The stock must be at least two
grid intervals high and the XY diagonal at most 2048 intervals.
**Clearance** offsets the centreline along the carrier direction in mm.
It does not measure minimum distance to the skin.

To reproduce the open sleeve specimen use a 12 × 12 × 18 mm envelope,
Forearm, Adaptive Helix, 12 × 10 cells, 0.68 mm yarn and Rings. Add each
of the following through **Modify structure**, in order.

1. **Wrap angle** of 300° leaves a 60° gap. Add **Side rails** along both
   free edges.
2. **Oval window** with `50 50 28 40` places a central opening. The four
   percentages give circumferential centre, axial centre, width and height.
   **Rectangular window** takes the same inputs. Openings remove whole
   cells and retain a frame on the boundary. Up to 32 windows can coexist.
3. **Strap loops** with N = 2, length 4 mm and height 1.8 mm puts two
   pairs of loops on the edges. Length snaps to whole rows and the number
   is limited to one pair per two rows, with a minimum of one. The first
   and last columns remain solidly framed at the loops. This tool makes
   attachment points. It does not generate flexible straps.

In `structure.tune`, window percentages are the `controls` array.
Loop count, length and height use `level`, `pitch` and `thickness`.
Clearance uses `offset_u`. **Nodes** in the pattern list produces isolated
markers at grid vertices for layout inspection. It omits strands and caps.
Use a connected pattern for compression.

## Parameters and limits

- The carriers include eight geometric envelopes, Stock wrap and 37 stylized profiles.
  A sphere on unequal stock axes becomes an ellipsoid. The torus uses an
  elliptical section constrained by the envelope. A closed torus requires
  three or more longitudinal cells, open ends, no base twist and no gradient.
- The 4×4 custom repeat takes 16 binary digits. The rightmost digit is
  column zero of row zero. The next digit to its left is column one.
  The row advances every four digits. The 16-bit command input is called
  `tile`. One chooses the rising diagonal as the upper path.
- **Spline profile** accepts space-separated triples of whole percentages,
  Z position, X diameter and Y diameter. Use 3–64 stations ordered from
  0 to 100, with diameters from 1 to 200. For example,
  `0 100 100 50 65 65 100 100 100` narrows both diameters in the middle.
  The extended format begins with 65535 and the interpolation method
  from Density curve, then 2–101 sets of four numbers. Each set gives
  height, X and Y scale in hundredths of a percent and angle in tenths
  of a degree plus 7200. This format preserves the original carrier.
  For a natural cubic sweep guide, enter 65534 and axis 0 (X) or 1 (Y)
  followed by triples of height in hundredths of a percent, whole mm
  after adding 10000 to the offset, and the fraction in ten-thousandths
  of a mm. For example, `65534 0 0 10000 0 10000 10010 0` sweeps along
  a 10 mm X displacement and tilts each section to the tangent.
- **FFD** moves the middle plane of a 2 × 2 × 3 cage along Y. **FFD node**
  takes three grid sizes (2–7) then three zero-based node indices. Enter
  `3 3 3 1 1 1` to move the centre of a 3 × 3 × 3 grid by the XYZ offsets.
  Each node edit acts as a separate deformation of the previous result.
- **Links** bridges the two yarns at each lifted crossing. **End rings**
  connects the boundary stations. **Radial caps** also adds spokes.
- **Anisotropic pitch** sets local U, V and W periods. **Phase shift**
  displaces the pattern along those directions. **Cylindrical gradient**
  and **Spherical gradient** measure normalized distance from the stock
  axis or centre. Blends require a second pattern. Fixed uses a percentage,
  Periodic uses 1–100 cycles and Sigmoid uses steepness from 0.1 to 100.
  Smooth uses a quintic interpolation. Smooth junction takes a radius for
  a union, intersection or subtraction.
- For automation, use `structure.network` and `structure.tune` with the
  shared structure contract. Supply body, pattern, pitch and thickness.
  Network cell counts control path spacing. The base pitch is reserved.
  The grid mesh, STL and VTU are sampled results. The yarn index is rebuilt
  from the stored parameters. It is not an exact swept B-rep.

## Coverage

See [the baseline inventory](gitterburg-inventory.md), [additional material
fields](voxel-catalog.md) and [RustFEM](voxel-fem.md). The [editing guide](voxel-studio.md)
covers chart strokes, crossings, guides, masks, end layouts and bands.
[Project import](voxel-import.md) lists the settings supported by the
converter. The voxel result needs its own connectivity and manufacturing
checks.

## Focused checks on 2026-12-21

The 44 focused geometry tests included a closed, consistently oriented
surface check for each of the 13 network patterns and an imported graph, a hollow crossing check,
spline and FFD node evaluation, a hybrid field check, periodic material
fields, the contour catalog and the deformation stack.

A separate run used the production scalar grid and contour code to generate
three 12 × 12 × 12 mm envelopes and one open 12 × 12 × 18 mm sleeve with automatic sampling and end rings.
An OBJ reader checked the actual triangle indices, orientation and connected
components. All four examples had one connected watertight surface.

| Carrier | Pattern | Cells | Diameter (mm) | Triangles | Mesh volume (mm³) |
| --- | --- | --- | ---: | ---: | ---: |
| Cylinder | Woven | 12 × 6 | 1 | 358372 | 439.7182 |
| Forearm | Adaptive Helix | 12 × 6 | 0.64 | 487292 | 150.4626 |
| Hyperboloid | Twill | 16 × 8 | 0.64 | 648052 | 204.4569 |
| Open forearm sleeve | Adaptive Helix | 12 × 10 | 0.68 | 637840 | 239.5234 |

For all four specimens an independent engine test created a voxel
box and a network, saved a native `.sc` file without any model cache, read
it and replayed its feature tree. Each stored design reproduced the full
array of signed samples exactly. The fourth document contains the stock,
network, wrap angle, rails, window and strap loop features. The command
tests also rejected an invalid one-based graph index and an unsupported
unit, preserving the last working model.

The volume figures describe the sampled meshes. They are not reference
targets or a guarantee for different dimensions, strand clearances or
grid intervals. Finer sampling can expose disconnected strands and small
cavities. No print or clinical test was performed.

For the stylized profile catalog, 1001 axial positions per profile were
compared against an independent PCHIP evaluation using the reference
stations. The maximum absolute difference across 74,074 radius factors
was below 7 × 10⁻¹⁶. A separate 2000-point check applied taper, twist,
wave, bend, bulge, pinch and then a 4 × 5 × 6 FFD grid to a 15 × 18 × 21 mm
envelope. The maximum component error against the owner's reference was
below 1.1 × 10⁻¹⁴ mm. This checks the transformations themselves, not
the complete interactive workflow.

## Variable yarn thickness

In **Weaven → Modify structure**, choose **Thickness curve**. Pick Z for
height, R for distance from the centre or θ for angle. Select a preset to
fill in nine editable samples. A curve starts with axis (2, 3 or 4) and
method (0 linear, 1 PCHIP, 2 cubic spline, 3 B-spline). The remaining pairs
give position in hundredths of a percent and width in percent. For example,
`2 1 0 100 5000 50 10000 100` halves the width at mid-height. Angular
curves must have matching end weights. Curves on different axes multiply.

**Tip ratios** takes bottom and top percentages from 10 to 400. Their
effect fades towards the centre. **Thickness limits** clamps the resulting
width between two lengths, preserving the section aspect ratio. Values are evaluated at path samples.
ALD import rounds the tip percentages and curve weights to whole percent.

## Volume and material by height

Choose **Weaven → Inspect → Weave volume** and select a parametric Weave
body. The report uses the last Weave carrier on that body. It measures
all material in the resulting grid, including end fittings and any other
material joined to the body. A sampled JSON graph alone has no carrier.

The reference closes open ends and sector edges virtually. A torus keeps
its central hole and cut poles stop at their specified latitudes. Windows,
strand clearances and holes in plates affect material, not the nominal
envelope. Numerical integration follows the carrier profile, guides and
deformations. Folded or self-intersecting carriers can give unreliable
signed volumes. Check convergence of the material estimate with a finer grid.

Hover over the graph for world Z in mm and the occupied area divided by the
reference area at that level. Gaps have no reference area. Values can exceed
100%. If the total exceeds 100%, the panel shows a warning instead of porosity.
The read-only command `voxel.weave_report` takes `body`. Its output includes
`reference_mm3`, `material_mm3`, `material_percent`, `porosity_percent`,
`sections_z_reference_material` (mm, mm², mm²) and `profile_z_percent`.
