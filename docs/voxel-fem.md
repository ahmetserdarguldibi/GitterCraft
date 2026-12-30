# Voxel/Grid compression and TET4 exchange

In a desktop Voxel/Grid design, open **Weaven → RustFEM**, select a grid body and enter Young’s modulus in GPa, Poisson’s ratio and compression strain in percent. Confirm to run the test on the desktop worker. The status line and Messages show the reaction force in newtons. Changing a field or previewing the operation does not launch RustFEM. The analysis is read-only and adds no geometry or history node.

The equivalent command is `voxel.compression` with arguments such as

```json
{"body":"Block","young_gpa":1,"poisson":0,"strain_percent":0.1}
```

Set `RUSTMECH_RUSTFEM_EXEC` to the absolute path of the installed solver to select a specific build. Otherwise the integration checks absolute PATH entries for `rustfem` and then the newest available release executable under `~/.local/share/RustMech/rustfem-build`. No executable is stored in the design.

## Analysis assumptions

The current grid supplies both the mesh spacing and the coordinate frame. Every cell whose trilinear centre lies in material becomes one HEX8 element. Shared corners use one node. The grid can contain up to 50 million samples and 800,000 occupied cells, which must form a single face-connected region. The analysis uses a clamped, single-step linear compression along local Z. Require a positive modulus, Poisson’s ratio strictly between −1 and 0.5, and a positive strain no greater than 1%. The command checks the solve status, axial travel and equal and opposite reactions within 0.1%. The report includes `reaction_n`, `travel_mm`, `max_von_mises_mpa`, `nodes` and `elements`. The native process times out after five minutes.

The grid discretization can change printable dimensions, close narrow gaps and omit thin wires. Refine spacing and check convergence before using the result. This calculation does not establish strength, failure load or clinical suitability. Leave the results directory empty to discard solver files. To keep them, choose an existing absolute directory with `results_folder`. A successful solve publishes a new RustFEM subdirectory containing `active.txt`, `results.json`, `results.vtk` and `summary.json`. The report returns this subdirectory. Reopen RustFEM in the same document revision to see the previous solve's XY map. Colour shows peak nodal von Mises stress through Z, binned to at most 48 by 48 pixels. Hover to read a value. The map requires matching VTK point coordinates and node order. The solver's peak element value can differ from projected nodal peaks. The map is transient and clears on document edits. Inspect the full 3D VTK fields in a compatible external viewer.

## Exchange

Use **Export → TET4 (VTU)** or `file.export` with a `.vtu` path and one grid body. Coordinates are in the body’s frame in millimetres. Six linear tetrahedra per occupied cell share a consistent diagonal on every common face. The VTU file carries volume geometry and connectivity only.

## Focused validation

An isolated native test used a 4 mm block sampled with 1 mm nominal spacing. The grid’s small boundary insets give an effective side of 4 × (4 / 4.042) mm. With 1 GPa modulus, zero Poisson’s ratio and 0.1% strain, the predicted axial stress is 1 N/mm². RustFEM returned 15.6692188725 N for a predicted 15.6692188723 N. The exchange contained 125 nodes and 384 positively oriented tetrahedra with 192 exterior triangles. A disconnected pair of blocks was refused.
