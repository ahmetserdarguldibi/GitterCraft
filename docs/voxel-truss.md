# Truss materials in Voxel/Grid

Use the Truss feature to set the pattern, pitch and strut diameter. For a
reinforced lattice, choose **Sphere**, **Rounded Cube** or **Octahedron**
and enter the overall junction size in millimetres. **None** or a zero
size leaves the original beams alone. A 2 mm sphere has a 1 mm radius.
A 2 mm rounded cube has a 0.3 mm corner radius. A 2 mm octahedron spans
2 mm between opposite tips.

The feature first sizes the struts, then adds the junctions and clips
the result to the stock. With relative density enabled, the entered
percentage applies to the struts. Larger nodes can raise the final solid
fraction. Reduce the grid spacing to resolve narrow struts and small
junctions.

## Patterns and periodic junctions

| Gitterburg pattern | Distinct junctions per cell |
| --- | ---: |
| BCC, BCC-Z, Pyramidal Lattice | 2 |
| FCC, FCC-Z, Tetrahedral Truss | 4 |
| Octet Truss, X-Braced Cubic | 5 |
| Cubic | 1 |
| Diamond Truss | 14 |
| Kelvin Cell | 120 |
| Rhombic Dodecahedron | 11 |
| Kagome-type Lattice | 2 |
| Beam graph | Unique endpoints and intersections of the sketch |

Use **Diamond Truss**, **Kelvin Cell** and **Octet Truss** to match the
Gitterburg graphs. The shorter names Diamond, Kelvin and Octet retain
their earlier geometry. The 13 named patterns support junctions at
constant and anisotropic pitch, including a strut density gradient.

GitterCraft extends those junctions to [Beam graph](voxel-catalog.md#truss),
graded pitch and blends. Two beams create a shared node where their
segments intersect in 3D. A projected crossing at different heights
leaves the beams separate. Endpoints on opposite faces coincide under
periodic repetition. With no sketch, the three orthogonal default beams
have a centre node and three distinct face nodes.

Graded pitch places junctions at the integrated lattice phases. Distances
to both adjacent repeats are measured in millimetres, so the junction
size stays constant as the cell expands. In a blend, the two sets of
junctions use the same blend function as the struts. A target without
a junction graph contributes no reinforcement.

The local Z axis carries the extra posts of BCC-Z and FCC-Z. Selecting a
different layer axis rotates those posts with the cell. Anisotropic pitch
scales the cell axes independently. A junction retains its physical size
on each axis.

## Numerical conventions

The host measures distances in periods. The corresponding phase distance
in the source lattice equations is that distance times 2π. In a cubic
cell, the host multiplies distance by pitch and subtracts it from the
strut radius, so positive values represent solid material.

Diamond Truss and Kelvin Cell select neighbouring nodes in the periodic
metric and use the original endpoints for projection. They shift a finite
beam by the integer nearest to the query minus its midpoint, resolving
exact half-period ties to even. Nodes include interior crossings of these
finite beams. The sampler wraps each distinct node into one cell.

The Voxel/Grid relative-density control uses the actual stock mask.
For conversion of saved density to a fixed diameter, the truss helper
uses the beam preview convention of 64 samples along each cell axis,
excluding the repeated endpoint. The rank is the ceiling of sample count
times requested fraction. A clipped stock can yield a different diameter
from one periodic preview cell.

## Verification

Run `cargo test --manifest-path solidcore/Cargo.toml -p cad-geom --lib structures::truss`.
The reference checks use explicit finite beams from the Gitterburg
catalogue. Each pattern has 4,096 regularly spaced points and 256 additional
off-grid queries. The tests check the mean centreline distance, solid
sample count at radius 0.117 periods and number of periodic junctions.
Integration tests also generate a voxel field and triangles for each
pattern and check that density calibration precedes reinforcement.
Additional checks cover edited sketches, increasing and decreasing
graded pitch, and a blend between BCC-Z and FCC.
