//! Binary STL in millimetres.

use crate::{Body, Part, Placement};

fn write(triangles: impl Iterator<Item = [crate::V3; 3]>) -> Vec<u8> {
    let mut data = vec![0; 84];
    let header = b"Kraftburg, in mm";
    data[..header.len()].copy_from_slice(header);
    let mut count = 0_u32;
    for t in triangles {
        let [a, b, c] = t.map(|p| p.map(|v| v as f32));
        // Corners that fall together in single precision leave no area.
        if a == b || b == c || a == c {
            continue;
        }
        let edge = |p: crate::V3| std::array::from_fn(|i| p[i] - t[0][i]);
        let n = crate::body::cross(edge(t[1]), edge(t[2]));
        let length = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        let normal = n.map(|v| if length > 0.0 { (v / length) as f32 } else { 0.0 });
        for p in [normal, a, b, c] {
            for v in p {
                data.extend(v.to_le_bytes());
            }
        }
        data.extend([0, 0]);
        count += 1;
    }
    data[80..84].copy_from_slice(&count.to_le_bytes());
    data
}

pub fn body(body: &Body) -> Vec<u8> {
    write(body.triangles().copied())
}

/// All parts in their places.
pub fn assembly(parts: &[Part]) -> Vec<u8> {
    let placed = |place: &Placement, t: &[crate::V3; 3]| t.map(|p| place.apply(p));
    write(parts.iter().flat_map(|part| part.places.iter().flat_map(move |place| part.body.triangles().map(move |t| placed(place, t)))))
}
