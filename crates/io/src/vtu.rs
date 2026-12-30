//! Volume mesh interchange in millimetres for RustMech and VTK.
use cad_geom::structures::fem::Mesh;
use std::fmt::Write;

/// A linear tetrahedron is VTK cell type 10. Offsets count connectivity entries.
pub fn tet4(mesh: &Mesh) -> Result<Vec<u8>, &'static str> {
    let mut xml = String::new();
    let nodes = mesh.nodes.len();
    let cells = mesh.hexes.len().checked_mul(6).ok_or("Too many TET4 cells")?;
    if cells > 4_800_000 || nodes > 6_400_000 {
        return Err("Reduce the grid resolution for TET4 exchange");
    }
    // Three f64s in exponent notation per node, four 7-digit node indices
    // plus an offset and a type per tetrahedron.
    xml.try_reserve_exact(1024 + nodes * 80 + cells * 48).map_err(|_| "Not enough memory for TET4 exchange")?;
    let error = "Could not serialize the TET4 mesh";
    writeln!(
        xml,
        r#"<?xml version="1.0"?>
<VTKFile type="UnstructuredGrid" version="0.1" byte_order="LittleEndian">
<UnstructuredGrid><Piece NumberOfPoints="{nodes}" NumberOfCells="{cells}">
<Points><DataArray type="Float64" NumberOfComponents="3" format="ascii">"#
    )
    .map_err(|_| error)?;
    for [x, y, z] in &mesh.nodes {
        writeln!(xml, "{x:e} {y:e} {z:e}").map_err(|_| error)?;
    }
    xml.push_str(
        r#"</DataArray></Points>
<Cells><DataArray type="Int32" Name="connectivity" format="ascii">
"#,
    );
    for [a, b, c, d] in mesh.tets() {
        writeln!(xml, "{a} {b} {c} {d}").map_err(|_| error)?;
    }
    xml.push_str(
        r#"</DataArray><DataArray type="Int32" Name="offsets" format="ascii">
"#,
    );
    for i in 1..=cells {
        write!(xml, "{} ", 4 * i).map_err(|_| error)?;
    }
    xml.push_str(
        r#"</DataArray><DataArray type="UInt8" Name="types" format="ascii">
"#,
    );
    for _ in 0..cells {
        xml.push_str("10 ");
    }
    xml.push_str("</DataArray></Cells></Piece></UnstructuredGrid></VTKFile>\n");
    Ok(xml.into_bytes())
}
