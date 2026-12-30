# Anatomy in Voxel/Grid

Choose **Weaven → Anatomy** in a Voxel/Grid document. The normal picker,
feature tree and edit history handle the regions and poses. The tool works
with closed voxel bodies. To experiment without an atlas, create a 20 mm
box called Envelope and apply Tissue layers with a spacing of 0.5 mm.

## Atlas input

The desktop Atlas NPZ option takes a local path to a user-supplied archive.
On a blank document the tool offers that input first. Use **Member IDs**
for one or more names separated by commas or spaces, such as `0 1 2` for
a numbered collection or `Arm.l Arm.r` for a regional one. Each name
identifies a pair of arrays. For example, ID `0` reads positions `p0` in
millimetres and zero-based triangle indices `f0`. A member must describe
a closed mesh suited to voxelization. Some external surface archives
contain open boundaries and require repair first.

Confirm to import up to 32 new members at a time. A preview does not read
the file. Repeated IDs in the request and existing bodies or features
with the same archive stem and ID are skipped. Renaming a feature and its
body changes this name-based check. Each import preserves the coordinates
in the file. The command equivalent is `file.insert_mesh` with a path and
an `atlas_member` string. The [import guide](voxel-import.md) describes the
archive reader. Keep third-party content and its attribution with the
source data. No atlas or pre-authored patient rig ships with this tool.

## Regions and thickness

- **Move and scale region** adjusts the selected region around its centre,
  then translates it by X, Y and Z. Enter relative changes in percent.
  For example +50 increases the corresponding length by half.
- **Tissue layers** keeps the inner core under the original body name and
  adds separate Fat and Dermis bodies. Reopen the feature to change the
  adjacent boundaries together. The single-layer options instead replace
  the selected region with the chosen depth interval.
- For each sample, the algorithm finds the nearest interpolated zero
  crossing on a grid edge. It computes Euclidean distance to these
  crossings along all three axes using separable squared distances.
  Every layer uses the same distance field.
- Enter 1–4 mm for dermis and 1–10 mm for fat. Use at least two grid
  intervals across each shell. The envelope needs space for a core.
  The core is residual material. It does not represent segmented muscles.
  Extracting a set requires memory for the distance arrays and three
  resulting grids. Individual tissue features require less output memory.

## Motion

Select rigid regions together and choose **Rigid joint**. Enter a common
XYZ pivot and a signed coordinate axis. Set the angle or use a named
angle parameter. The selected regions receive independent structure
features with the same angle expression. For **Soft joint**, also choose
the moving side in the original pose, perpendicular to the joint axis.
Within the transition band around the angle bisector the rotation varies
smoothly from zero to the prescribed angle. The half-width must span at
least one grid interval. Use less than half a turn for a soft joint.

For a hierarchy, choose **Joint chain** and paste the following kind of
JSON. Replace Arm and Hand with the names of voxel bodies in the document.
The coordinates below are arbitrary examples in millimetres.

```json
[
  {"name":"Upper","bodies":["Arm"],"axis":"X","pivot":[0,0,20],"angle":"15 deg"},
  {"name":"Lower","parent":"Upper","bodies":["Hand"],"axis":"Z","pivot":[0,0,10],"angle":"20 deg"}
]
```

Use `tissues` for bodies attached through a soft joint and specify
`moving_side` and `half_width` on that joint. For example the first
joint could include `"tissues":["Sleeve"],"moving_side":"-Z","half_width":5`.
Each body attaches to one joint. Descendant bodies follow ancestor
rotations as rigid regions. Parents may appear in any order. Cycles and
ambiguous attachments are rejected. Input is limited to 64 KiB, 192
joints and 512 generated operations.

**Pose (%)** scales all angles. Set 0 for the rest pose or 100 for the
entered angles. To keep every movement linked, enter a unitless design
parameter here. Confirm creates editable joint features in child-to-parent
order so all pivots can be given in the rest frame. The feature tree
retains these steps and expressions. Keep the JSON separately to reuse
the chain on another design. To change a pose, edit the shared parameter
or existing steps. Reapplying a chain adds another set of movements.

The individual command is `structure.anatomy`. For example

```json
{"body":"Arm","pattern":"Soft joint","axis":"X","profile":"-Z","angle":"25 deg","offset_u":"0 mm","offset_v":"0 mm","gap":"20 mm","thickness":"5 mm","pitch":"4 mm"}
```

The fields offset_u, offset_v and gap give the pivot or regional
translation. For Region placement the start, level and gradient values
give XYZ scale changes. For Tissue set, Dermis, Fat or Core the skin
and pitch fields control dermis and fat depth. For Soft joint the
thickness gives the transition half-width. The shared command schema
requires both pitch and thickness even if one has no effect.

## Verification and limits

Synthetic kernel checks cover a rigid pivot and its inverse, fixed and
moving sides of a soft bend, three independent regional scales, mutually
exclusive tissue samples, rotating all three layers and refusal of
insufficient memory. A ball test compares the distance transform against
an exhaustive nearest-crossing search at sampled grid sites.

No clinical or biomechanical validation was performed. The tool uses
geometric interpolation. Repeated poses resample the grid and can alter
volume, close narrow gaps or create overlap. Inspect the result before
analysis or manufacturing. The imported archive supplies geometry. This
workflow requires user-defined attachments and does not infer anatomical
landmarks, enforce clinical angle limits, load the reference rig or
provide the original interactive skeleton map.
