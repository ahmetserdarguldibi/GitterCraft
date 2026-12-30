//! Indexed, body-local grid surfaces. Coordinates are in millimetres.
#[cfg(not(target_arch = "wasm32"))]
pub mod disk;
use cad_values::Vec3;
use std::io::Write;

pub fn encode(vertices: &[Vec3], triangles: &[[u32; 3]], vtp: bool, available: Option<u64>) -> Result<Vec<u8>, &'static str> {
    let (n, m) = (vertices.len(), triangles.len());
    if n == 0 || m == 0 || n > 16_000_000 || m > 32_000_000 {
        return Err("Choose a nonempty, coarser grid surface");
    }
    let size = 1024 + if vtp { 80 * n + 40 * m } else { 24 * n + 13 * m };
    let memory = "Insufficient memory for this grid surface";
    if size as u64 > available.unwrap_or(1 << 30) / 2 {
        return Err(memory);
    }
    let mut out = Vec::new();
    out.try_reserve_exact(size).map_err(|_| memory)?;
    let fail = "Could not write grid surface";
    if vtp {
        writeln!(
            out,
            r#"<?xml version="1.0"?>
<VTKFile type="PolyData" version="0.1" byte_order="LittleEndian">
<PolyData><Piece NumberOfPoints="{n}" NumberOfVerts="0" NumberOfLines="0" NumberOfStrips="0" NumberOfPolys="{m}">
<Points><DataArray type="Float64" NumberOfComponents="3" format="ascii">"#
        )
        .map_err(|_| fail)?;
    } else {
        writeln!(out, "ply\nformat binary_little_endian 1.0\ncomment units mm\nelement vertex {n}\nproperty double x\nproperty double y\nproperty double z\nelement face {m}\nproperty list uchar int vertex_indices\nend_header").map_err(|_| fail)?;
    }
    let check = |i: usize| {
        if i % 16384 == 0 && solidcraft_doc::progress::cancelled() {
            return Err("Surface export cancelled");
        }
        Ok(())
    };
    for (i, p) in vertices.iter().enumerate() {
        check(i)?;
        let (x, y, z) = (p.x, p.y, p.z);
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return Err("Invalid grid point");
        }
        if vtp {
            writeln!(out, "{x:e} {y:e} {z:e}").map_err(|_| fail)?;
        } else {
            for v in [x, y, z] {
                out.extend_from_slice(&v.to_le_bytes());
            }
        }
    }
    if vtp {
        out.extend_from_slice(
            br#"</DataArray></Points>
<Polys><DataArray type="Int32" Name="connectivity" format="ascii">
"#,
        );
    }
    for (i, &[a, b, c]) in triangles.iter().enumerate() {
        check(i)?;
        if a.max(b).max(c) as usize >= n || a == b || b == c || c == a {
            return Err("Invalid grid triangle");
        }
        if vtp {
            writeln!(out, "{a} {b} {c}").map_err(|_| fail)?;
        } else {
            out.push(3);
            for v in [a, b, c] {
                out.extend_from_slice(&v.to_le_bytes());
            }
        }
    }
    if vtp {
        out.extend_from_slice(
            br#"</DataArray><DataArray type="Int32" Name="offsets" format="ascii">
"#,
        );
        for i in 1..=m {
            check(i)?;
            writeln!(out, "{}", i * 3).map_err(|_| fail)?;
        }
        out.extend_from_slice(b"</DataArray></Polys></Piece></PolyData></VTKFile>\n");
    }
    Ok(out)
}
