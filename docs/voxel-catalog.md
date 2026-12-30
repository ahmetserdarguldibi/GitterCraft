# Structure patterns for Voxel/Grid

Use the existing Truss, Porous and Relief dialogs. The pattern names below
also work as the `pattern` input of `structure.truss`, `structure.porous`
and `structure.texture`. Pitch sets the coordinate scale. Keep the sample
spacing small enough to resolve the narrowest details. Existing names keep
their original meanings for saved designs.

## Truss

| Pattern | Construction |
| --- | --- |
| Octet Truss | Union of BCC and FCC beams. The earlier Octet remains available. |
| Rhombic Dodecahedron | Face centres joined to their four neighbouring quarter-cell vertices |
| X-Braced Cubic | Cube edges, face crosses and body diagonals |
| Pyramidal Lattice | Cube edges and centre-to-corner struts |
| Kagome-type Lattice | Stacked face crosses with centre and corner posts |

Diamond Truss and Kelvin Cell use the Gitterburg periodic neighbour graphs
and project onto finite segments using the nearest periodic midpoint.
Diamond and Kelvin retain their earlier definitions. Tetrahedral Truss
uses the face-centre-to-corner FCC graph.
For a custom unit cell choose **Beam graph**. Enter six whole percentages
per beam, XYZ of the start followed by XYZ of the end, separated by spaces.
For example, `0 0 0 100 100 100 0 100 100 100 0 0` gives two body diagonals.
Use 0 to 100 for each coordinate with different endpoints, up to 32 beams.
The empty graph defaults to three orthogonal beams through the centre.
The closest finite segment distance includes adjacent periodic copies.
Thickness and pitch remain in the ordinary length fields. The same list of
integers is the `controls` array of `structure.truss`. A graph may be the
primary pattern of a blend. Use a built-in pattern as the secondary one.

## Porous

For [Gitterburg material grids](voxel-porous.md), choose **Gitterburg**
in the porous generator. Seeded diagrams use the physical extents, and
evolving volumes use the selected grid size. The descriptions below apply
to the earlier periodic settings, still used by existing documents.

### Periodic presets

Voronoi Cell uses the gap between the two closest jittered sites. Centroidal
Voronoi places sites on a body-centred cubic lattice. Weighted Voronoi adds
a corner weight of 1/8 in squared pitch units. Both evaluate perpendicular
distance to cell faces.

Advanced Voronoi uses the gap between the two smallest power distances of
periodic sites. Its preset stores eight sites in a cube two pitches wide.
To reproduce the table, draw an 8 × 3 array of float32 numbers with NumPy
`default_rng(42)`, scale by two, then draw eight uniform weights between
zero and 0.35 and cast to float32. Run two Lloyd iterations on the centres
of 32³ equal cubes. Assign each centre to the nearest site by squared
periodic distance minus weight. Move each site by the mean of its assigned
minimum-image displacement vectors, wrap into the cube and round to float32.

Stochastic Foam smooths a signed noise field with a compact Gaussian kernel
in pitch coordinates. Its pore layout stays fixed when changing mesh spacing.
Stochastic Foam (Reflect) filters a 16³ noise tile with half-sample reflected
boundaries before repeating the tile. The Gaussian filter follows Gitterburg's
finite-array boundary rule. Rust uses its own random stream, so matching
seed values need not produce matching pores.
These presets use fixed generators. Gitterburg's finite-volume seed controls,
adjustable relaxation and voxel-based Gaussian filter can give different
porosity and connectivity. Check the generated mesh before using it for analysis.

### Periodic porous generators

Five generators calculate a 16³ field before sampling. Each tile repeats
every two pitches, occupies 32 KiB after preparation and interpolates across
all three seams. The fixed seed is 42. At thickness equal to a quarter of
the pitch, the level is the field mean for Gaussian and Reaction-Diffusion
and the 70th percentile for the other three. Increasing thickness adds
material. Clipping to the body and interpolation can change the final volume
fraction.

| Pattern | Generation |
| --- | --- |
| Gaussian Random Field | Separable Gaussian smoothing of normal samples with a 1.5-sample standard deviation |
| Reaction-Diffusion | 90 Gray–Scott steps using a six-neighbour Laplacian, feed 0.0367 and kill 0.0649 |
| Wang Tile | 4³ blocks with shared binary labels on opposite faces, followed by smoothing |
| Stochastic Reconstruction | 60 accept-if-improved batches of voxel flips targeting 70% porosity and a mean void diameter proxy of three samples |
| Spinodal / Cahn-Hilliard | 200 stabilized spectral steps with mobility 1, interface coefficient 0.5, time step 1 and initial phase mean −0.4 |

These presets use a local random stream and periodic boundaries. Wang
tiles are constructed from shared faces directly. The spinodal solver
uses an orthonormal real Hartley basis for the even Fourier multipliers.
[Pore solver](voxel-studio.md) changes the seed, iteration count, target
fraction and sigma where applicable. The tile resolution stays at 16 cubed. Identical noise realizations, pore connectivity
and volume fractions across applications are not guaranteed.

## Relief

| Group | Additional patterns |
| --- | --- |
| Architectural | Brick Relief, Barrel Tiles |
| Geometric | Striped Wave, Hexagonal Wave, Rounded Dots, Cross Knurl, Rounded Grid, Faceted Diamonds, Concentric Rings |
| Material | Perlin Noise, Fur-like, Wood Grain, Carbon Fiber, Pebbles, Stone Grain, Leather Grain, Hammered Metal, Loom Weave |

Barrel Tiles maps the roof tile profile onto a staggered grid with two tiles
per horizontal pitch. It has no editable mortar width. Perlin-based patterns
use the seed-42 permutation so saved designs require no Python runtime.

## Numerical comparison

The Rust tests named `gitterburg_reference_*` compare four samples for each
of 22 TPMS and 13 truss functions, four heights each for five procedural
textures, six 4 × 4 yarn crossing masks and four standardized foam values
using the same input noise. The independent `standalone_voxel_catalog`
test samples an 8 mm cube at 0.4 mm spacing and checks both material and
void, finite samples and a nonempty surface for every listed generator.
The indexed yarn networks have separate carrier and import tests.

An isolated check compared the five additional truss fields and 18 relief
fields against Gitterburg's NumPy functions. It used 128 points per pattern
from a 3 × 128 uniform sample in [−1, 2) generated by `default_rng(712)`.
Truss coordinates and outputs were converted between radians and pitches.
Relief used the first two coordinates at unit scale, with local tile
coordinates for Barrel Tiles. Maximum absolute discrepancies in these 2,944
comparisons were below 2 × 10⁻¹⁶ pitch for trusses and 7.2 × 10⁻¹⁵ for
normalized heights. These checks cover scalar values. They do not establish
full mesh, editing or manufacturing equivalence.

An independent 16³ array check used identical input noise in Rust and
Python. The periodic Gaussian output differed from SciPy's wrap-mode
Gaussian filter by at most 1.7 × 10⁻¹⁶. For an initial phase of 0.05 times
that noise minus 0.4, the 200-step spinodal output differed from a NumPy
complex FFT evaluation of the same update by less than 4 × 10⁻¹². The
comparison isolated the solver from initialization and thresholding.
