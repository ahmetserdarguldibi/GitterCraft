# Grid computing

In a desktop Voxel/Grid design choose **Lattice > Modify > Grid computing**.
The setting is shared by open designs for this session. It applies to
subsequent grid evaluations. Changing it does not edit a feature, change
the grid spacing, or force a replay of an already evaluated body.

| Choice | Behavior |
| --- | --- |
| Auto | Submit eligible fields with at least 32,768 samples. |
| CPU | Use the host evaluator for all fields. |
| GPU | Also attempt eligible small grids on the registered device. |

The chunk control limits the size of one output buffer to 1-64 MiB. The
default is 4 MiB. The worker also honors the device limits for storage,
dispatch dimensions and workgroups. A yarn traversal is capped at 131,072
samples per dispatch. A large output can require multiple dispatches,
including a split in the middle of a row. There are separate storage and
readback buffers. The chunk value is not a limit on total RAM or VRAM.

Automation can call `voxel.compute` with `{"backend":"GPU","chunk_mib":2}`.
The empty object reads the current settings, `available`, `gpu_slabs` and
`fallback_slabs`. Available indicates that the desktop device has been
registered. The counters count successful and declined device submissions
since application startup. One model can submit both its stock and its
material fields. CPU-only fields and samples rechecked on the host do not
increment the declined count.

## Evaluation paths

The renderer supplies its native wgpu device and queue. Use the existing
graphics backend selector or its startup override to select a supported
adapter. The compute control does not load CUDA, CuPy or OpenCL.

* Blocks, balls, rings, frustums, retained grids and grid Boolean operands
  use the same device sampling path. A device refusal, busy worker, timeout,
  unsupported packet or nonfinite readback returns the slab to the CPU.
* Single full-height unblended TPMS, truss and porous layers support the six
  directed axes, angle and thickness grading. TPMS also supports level and
  positive/negative phase. The CPU equations produce the per-axis Fourier
  factors and coefficients used by the shader. It evaluates analytic
  derivatives, then takes up to six tangent-plane projection steps.
  Singular and ambiguous samples request the CPU calculation.
* Relative density uses one pair of percentile thresholds measured on
  the host over the selected stock. Every slab receives that same pair.
  The device interpolates them along the directed grading axis. A TPMS
  sheet compares the absolute nodal field with the threshold. The positive
  and negative phases use opposite sides of the signed field. Trusses
  compare the distance to their centre lines with the calibrated radius.
* Periodic beam graphs upload their actual endpoint percentages. Distances
  include the eight candidate images around each segment midpoint.
  Diamond Truss and Kelvin Cell use their own segment tables and the
  nearest periodic image of the midpoint. The host resolves image ties.
* The host runs the porous solver with the saved seed and settings.
  Periodic tiles wrap at the seams. Finite volumes use the actual grid
  shape and transform from the solver, interpolate between neighbouring
  samples and clamp at the volume boundary. The two conventions remain
  distinct even when both grids have 16 samples per axis.
* A single yarn network uploads the host's segment tree including its forward
  jumps, variable endpoint radii and local side directions. The shader covers
  round, rectangular and elliptical sections with optional bores. A node
  marker has zero length and is sampled at its endpoint. Transported
  sections also send the two terminal planes for each path. Shared ends
  retain their overlap, while free ends clip the exterior and open the
  bore. The worker hands queries exceeding 512 node visits back to the
  host. Independent end
  layouts with additional plate geometry are evaluated on the CPU.
* Mixed layers, skins, reinforced junctions, custom scalar equations,
  unsupported modifiers, relief and contour extraction stay on CPU. An eligible
  device field uses single precision and the host rechecks samples near
  the material boundary in double precision. Close results can still give
  different mesh coordinates. Use CPU for a reference calculation.

## Focused checks on 2026-12-23

Offscreen comparisons on a GeForce RTX 4080 SUPER required accepted
device submissions for both the stock and its material. The following
109 cases on each backend had zero disagreements in sample sign. The
table gives the largest absolute difference in the retained field in mm.

| Field | Cases | Vulkan | DirectX 12 |
| --- | ---: | ---: | ---: |
| Density-controlled TPMS | 66 | 0.000008613 | 0.000008613 |
| Density-controlled truss | 19 | 0.000000760 | 0.000000758 |
| Finite porous volume | 11 | 0.000000654 | 0.000000783 |
| Yarn paths and node markers | 13 | 0.000000686 | 0.000000686 |

The 4.1 by 4.3 by 4.7 mm stock used a 0.25 mm grid. The density cases
used a smooth 29% to 48% ramp along -Y, pitch 3.23 mm and angle 0.3 radians.
Each TPMS ran as a sheet and in both signed phases. Pore cases used seed
42, resolution 16 and 30% material where applicable. Yarn cases used an
8 by 4 cylinder, pitch lift 9, 0.65 mm thickness, rectangular Basket and
hollow elliptical Twill. The 12 transported patterns used terminal planes.
Nodes used endpoint sampling.

A separate run of 69 conventional cases on each backend also agreed in
sample sign. Six simulated failures with a declined stock job and a nonfinite
material result reproduced the CPU reference at every retained sample.
These checks compare CPU and GPU evaluation in GitterCraft. They do not
establish equivalence to an external generator or identical triangulations.

## Focused checks on 2026-12-21

An offscreen test on an NVIDIA GeForce RTX 4080 SUPER compared retained
samples after CPU and GPU evaluation. Each device run required accepted
dispatches for both the stock and the added material. Each backend covered
22 TPMS, 16 truss, 14 porous and 13 generated yarn patterns.

| Backend | Cases | Sample sign disagreements | Largest absolute difference in mm | Largest yarn difference in mm |
| --- | ---: | ---: | ---: | ---: |
| Vulkan | 65 | 0 | 0.00005735 | 0.000000611 |
| DirectX 12 | 65 | 0 | 0.00005813 | 0.000000611 |

The stock was 4.1 by 4.3 by 4.7 mm. The periodic fields used pitch 3.23 mm,
angle 0.3 radians, axis -Y, thickness 0.685 mm and a 35% gradient. Most
grids used 0.25 mm spacing. Octet Truss, X-Braced Cubic, Advanced Voronoi,
S. Diamond Surface and PMY used 0.19 mm after the host contourer rejected
the coarser cases. The original run used the positive phase for S. Diamond Surface and PMY.
The grid contourer now retries an intersecting saddle using the retained
field and a common tetrahedral diagonal for the complete body. Both
double-sided sheets passed a separate offscreen comparison at 0.19 mm,
with a 35% gradient, on Vulkan and DirectX 12. Every sampled sign matched
the CPU. The largest scalar difference was below 0.00000251 mm.
The Gaussian field used controls `[7,20,45,130]`. The beam graph used
`[0,0,0,100,100,100,100,0,0,0,100,100]`.

Yarn cases used 8 by 4 cells around a cylinder, rings, 0.59 mm thickness
and 12% gradient. Basket used a 0.71 mm wide rectangular section and Twill
a 0.74 mm wide ellipse with a 0.15 mm wall. These are field comparison
specimens, with no claim of mechanical suitability or printability.
The retained test `voxel_dispatch_matches_periodic_fields_and_yarns` covers
representative pattern families, a chunk boundary and a declined worker
that partially writes its output. Set `SOLIDCRAFT_REQUIRE_GPU=1` to require
a GPU in the test environment.
