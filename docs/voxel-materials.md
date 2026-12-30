# Producing Gitterburg materials in Voxel/Grid

Use a new Voxel/Grid design. Choose a solid stock or enter dimensions in a
generator. The tree retains the generator and its later adjustments. Change
the source feature to regenerate the body. Save the editable design as .sc.

| Generator | Example |
| --- | --- |
| TPMS | Gyroid, pitch 3 mm, Sheet, Material 30%, end 0 on a 6 mm cube. For a solid network choose Negative for phase A or Positive for phase B. |
| [Truss](voxel-truss.md) | BCC, pitch 3 mm, Material 25%. Select Sphere and set the junction diameter to 1.2 mm. |
| [Porous](voxel-porous.md) | Gaussian Random Field, Gitterburg, seed 42, grid 24, threshold 0, 100 σ equal to 150. |
| [Weave](voxel-yarn-networks.md) | Cylinder, Twill, 12 columns and 6 rows, Gitterburg (%) with lift 9. For an ellipse, try width 0.9 mm and depth 0.65 mm. |

## Generate a mesh larger than available RAM

On the desktop, use the `file.export` command with the following parameters.
It builds a new box-shaped domain directly from the recipe. No design body
is required or created. Use a new local output path to keep earlier files.

```json
{
  "path": "gyroid.ply",
  "format": "voxel-ply",
  "options": {
    "pattern": "Gyroid",
    "size": [96, 96, 48],
    "origin": [0, 0, 0],
    "pitch": 4,
    "thickness": 1,
    "spacing": 0.25
  }
}
```

Lengths are in millimetres. Change the pattern to `BCC` for a lattice or
`Plain` for a woven overlay. Plain accepts an optional `plies` count from
1 to 8. Omit origin to start at zero. The requested spacing stays fixed.

The binary PLY file contains double-precision coordinates and ordered
triangle indices. The writer verifies temporary slabs, triangle areas and
opposite edge incidences before replacing the destination. Reserve space
for both temporary records and the new output, in addition to any old file.
Scratch records use the operating system's temporary directory. A local
destination is required. The scalar grid, active slabs and connectivity
labels still require RAM. PLY vertex IDs must fit signed 32-bit integers.
Opening the completed file in a viewer can require more RAM than producing it.

## Density and thickness

The default thickness setting preserves existing designs. Material (%) selects
a target strictly between 0 and 100. End 0 holds the target constant.
An end percentage calibrates a second threshold and interpolates the two
levels along the selected axis. Neither endpoint specifies a wall thickness.
Switch back to thickness to set the offset level, thickness gradient or blend.

For each single field the generator collects values at grid points inside
the original stock and the active interval. It selects the sample at
one-based rank ceil(n × percentage / 100). The sheet uses absolute field
values. Phase A keeps low signed values. Phase B keeps high signed values
with the complementary percentile. Truss fields use beam distance. The
threshold applies before the skin, nodes and subsequent Boolean operations.
Equal-valued samples can join the same rank. Grid occupancy and the
integrated volume of the triangle surface can differ.

The commands accept density and density_end as unitless percentages.
A zero density retains physical thickness. The required thickness input
is retained for switching back to that mode. The full-stock calibration
runs on CPU once per layer and shares its threshold across slabs.

## Editing a material in the feature tree

Select the body and use **Modify structure**. Each change is an ordinary
`structure.tune` feature. Reopen the feature to edit its parameters.
The dialog provides named surfaces, axis and transition selectors. Use the
numeric codes below for command controls. In the dialog enter ordinary
percentages and select a transition from the list. A zero middle percentage
keeps linear interpolation between the two endpoint thresholds.

| Modifier | Inputs and effect |
| --- | --- |
| Volume match | One full-length field, constant Material %, no skin. Corrects the integrated volume of the interpolated field. |
| Zero surface | An uncapped TPMS level set without solid volume. Edit or suppress the modifier to return to the volume. |
| Angular field | A periodic scalar expression with x, y, z in radians, sampled at 24 sites per axis. Custom field retains its original normalized coordinates. |
| RBF field | Seven Gaussian kernels, with σ as the width in radians and a scalar level. Use a phase for a solid or add Zero surface for an open sheet. |
| Implicit surface | Use thickness control and enter `kind nx ny nz samples`. Kinds 0, 1 and 2 select Enneper, Catenoid and Helicoid. Pitch sets the scale. The analytic field uses a first-order distance estimate. |
| Parametric surface | The same five inputs plus lower and upper parameter limits. The distance is measured to the nearest sampled point across all repeated copies. Use 8–512 samples per parameter and at most two million points in total. |
| Gradient axis | Use Material %. Enter axis 0, 1 or 2 for X, Y or Z, then start, end and an optional middle percentage, each × 100. For example `0 2000 6000` grades X from 20% to 60%. Add one feature per axis. The contour thresholds are averaged. |
| Helical gradient | Use `2 2000 6000` and 540° for a 1.5-turn Z gradient. |
| Material region | Set the next pattern, its pitch and percentage, start and end along the generator axis and an optional translation in mm. Up to 15 regions can follow the base. |

Region method 0 is linear, 1 smoothstep, 2 raised cosine, 3 a sharp
partition, 4 a constant weight, 5 union, 6 intersection, 7 difference
and 8 quintic smoothstep. Enter `4 3500` for 35% of the new field and
65% of the existing field. This weight does not determine the final
volume fraction. Each incoming field is calibrated over the entire
carrier before blending. The base must use Material %.

Volume match integrates the positive part of the linear field over six
tetrahedra per grid cell. It varies amplitudes inside the stock while
preserving the signs at grid nodes. A resolution that cannot reach the
target generates an error. This modifier uses additional temporary memory.
The table below describes the original sampling without this adjustment.
With Volume match enabled and a 0.125 mm interval, all 79 cases measured
29.99598–29.99656% relative to the nominal cube. The solver targets the
sampled carrier, whose integrated volume differs slightly from 64 mm³.

## Verification scope

The field tests cover 22 patterns and three 30% reference thresholds per
pattern on a 17 × 11 × 10 asymmetric sample set. They compare against
scalar evaluations of the owner's original formulas. All 22 also generated
triangle surfaces on a 4 mm cube with 0.125 mm spacing, within one percentage
point of 30% grid occupancy. A sphere checks the stock mask separately
for all three Gyroid variants at 32%. These checks cover the stated samples.
The two programs can choose different lattice origins, resolutions and surface
triangulation. See [project import](voxel-import.md) for blend, gradient,
surface-only and external-asset limitations.

## Sampling and export

The following sweep used a single 4 mm cell in a 4 mm cube, automatic
skin disabled, no nodes and a 30% target. Each row spans all 22 TPMS fields
in Sheet and both solid phases, or all 13 reference trusses. The occupancy
counts positive samples inside the stock. The surface fraction comes from
signed tetrahedral volumes of the exported triangle coordinates divided
by the nominal cube volume of 64 mm³.

| Family | Grid interval | Grid occupancy | Triangle surface volume fraction |
| --- | ---: | ---: | ---: |
| TPMS (66 cases) | 0.125 mm | 29.9886–30.0164% | 26.24–32.24% |
| TPMS (66 cases) | 0.0625 mm | 29.9980–30.0020% | 28.38–31.30% |
| Truss (13 cases) | 0.125 mm | 30.0109–30.3531% | 25.17–31.56% |
| Truss (13 cases) | 0.0625 mm | 30.0013–30.1739% | 27.83–30.52% |

For production, refine the grid and check the enclosed volume until the
change is within the tolerance of the intended part. A correct grid count
alone does not establish a matching exported volume or connectivity.
