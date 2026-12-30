# Finite porous volumes

Choose a porous pattern and select **Gitterburg** in the generator. Reopen that feature in the tree to edit it. A separate **Pore solver** adjustment can override the generator. Resolution
sets the longest edge of the material grid in samples. The other two counts
follow the stock dimensions, with at least eight samples on each axis.
Wang Tile uses equal sample counts on all axes. A finer Voxel/Grid spacing
can resolve more of the generated field without changing its random seed.

For example, start with a block, select Gaussian Random Field and set resolution
24, seed 42, threshold 0 and **100 σ** to 150. For a second realization, change
only the seed. Raise the threshold to retain less solid. The material percentage
does not control this pattern.

| Pattern | Resolution | Iterations | Controls used in addition to the seed |
| --- | ---: | ---: | --- |
| Voronoi Cell | 32 | — | Number of random sites, typically 24. Selects the smallest gaps between the two nearest distances. |
| Advanced Voronoi | 32 | 2 | Number of sites, weight scale (0.35) and relaxation × 100 (200). Pitch scales both coordinates and extents before applying weights. |
| Weighted Voronoi | 32 | — | Power distance gap with a random weight per site. |
| Centroidal Voronoi | 32 | 2 | Centroid relaxation with ordinary nearest-site labels. |
| Stochastic Foam | 32 | — | Reflected Gaussian smoothing, 100 σ typically 160. Material percentage sets the band around the mean. |
| Gaussian Random Field | 24 | — | Threshold and 100 × correlation length, typically 150. Wraps at opposite faces. |
| Stochastic Foam (Reflect) | 24 | — | Threshold and 100 × smoothing sigma, e.g. 160. Reflects noise at faces. |
| Reaction-Diffusion | 32 | 90 | Threshold on normalized V − 0.35 U. |
| Spinodal / Cahn-Hilliard | 28 | 200 | Material percentage sets initial phase mean and final solid fraction. |
| Stochastic Reconstruction | 24 | 60 | Material percentage equals 100 minus target porosity. The numerical pitch sets the target pore diameter in grid intervals, typically 3. |
| Wang Tile | 24 | — | **Tile side × 100** stores 100 × tile side, e.g. 600. Threshold stores porosity bias, typically 0. Material percentage sets the base solid fraction. |

Use resolution 8–128 and seed 0–65535. For Wang Tile, divide resolution by
tile side to obtain the tile count. At least two whole tiles of three or more
samples must fit along each axis. Voronoi diagrams accept 2–500 sites and up to 16 relaxation passes. A work limit guards large combinations of site count, grid size and passes. For evolving fields the iteration range is 1–500, with a minimum
of six effective steps for spinodal and four for reconstruction. The four-value
solver settings in older documents still describe a repeating 16³ cell.

The finite grid is generated on the CPU. Its signed samples are interpolated
before stock clipping and tetrahedral contour extraction. With no grading,
changing thickness alone leaves the material threshold unchanged. Stock masks
restrict the quantiles for Voronoi, Stochastic Foam, spinodal and Wang Tile. For an existing voxel body
the mask follows the sampled stock, including any rounded edges. Clipping,
grading, skin and final voxel spacing can change the resulting solid fraction.

## Solver coefficients

The **Pore solver** feature stores seed, iteration count, material percentage,
smoothing × 100, resolution and threshold × 1000 + 32768. Two generators
accept six additional integers. Existing six-value features retain their
original coefficients and leave connectivity unchanged.

| Generator | Additional values, in order | Default values in physical units |
| --- | --- | --- |
| Reaction-Diffusion | U diffusion, V diffusion, feed, kill, time step, initial noise, each × 10000 | 0.16, 0.08, 0.0367, 0.0649, 1, 0.03 |
| Spinodal / Cahn-Hilliard | Mobility, epsilon, time step and initial noise, each × 1000, followed by connectivity and build direction | 1, 0.5, 1, 0.05 |

For a spinodal field, connectivity 0 keeps all islands. **Bridge Islands**
(1) connects each island to its nearest point on the anchor component,
then widens the bridges by one face neighbour. **Remove Islands** (2)
keeps only the anchor. The anchor is the largest face-connected component
touching the build plate, or the largest component if the plate is empty.
Directions 0–5 correspond to X+, X−, Y+, Y−, Z+, Z−. A positive direction
starts at the lower coordinate. For example, the six extra values
`1000 500 1000 50 1 4` request the default equations and bridges from Z+.

Connectivity runs on the material grid after thresholding. Check the
final part separately because a stock cutout or coarse output grid can
interrupt a bridge. The spectral solver uses a radix-2 Fourier transform
on power-of-two axes of at least 32 samples and a direct Hartley transform
on the other axes.

## Verification

The `structures::porosity` tests check PCG64 draws, Gaussian boundaries,
seeded material masks, stock-relative density and native Voxel/Grid contours.
Independent NumPy and SciPy calculations supply the expected solid counts
and sample-order digests for cubic and rectangular fields, including
adjusted reaction kinetics, a 128 × 8 × 8 spinodal grid and both
connectivity methods. These
checks cover the material grid before surface extraction. They do not establish
triangle-for-triangle equality with an exported mesh.
