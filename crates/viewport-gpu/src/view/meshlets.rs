//! Display-only meshlets. Ranges refer to the original triangle stream so
//! clipping, transparent draw order and selection IDs cannot drift.
use std::ops::Range;

#[derive(Clone, Debug)]
pub(super) struct Cluster {
    pub vertices: Range<u32>,
    pub bounds: [[f32; 3]; 2],
}
pub(super) const LIMIT: u32 = 3 * 256;

// Emit nothing on malformed input. The owning body then stays visible.
pub(super) fn partition(range: Range<u32>, mut position: impl FnMut(u32) -> Option<[f32; 3]>) -> Vec<Cluster> {
    let mut out = Vec::new();
    let len = range.end.saturating_sub(range.start);
    // Batch consecutive 256-triangle meshlets for a bounded CPU cull.
    // Large generated grids are already in layer order.
    let group = len.div_ceil(128 * LIMIT).max(1) * LIMIT;
    if len < 3 * 4096 || !len.is_multiple_of(3) || out.try_reserve_exact(len.div_ceil(group) as usize).is_err() {
        return out;
    }
    let mut start = range.start;
    while start < range.end {
        let end = start.saturating_add(group).min(range.end);
        let mut lo = [f32::INFINITY; 3];
        let mut hi = [f32::NEG_INFINITY; 3];
        for i in start..end {
            let Some(p) = position(i) else { return Vec::new() };
            for axis in 0..3 {
                if !p[axis].is_finite() {
                    return Vec::new();
                }
                lo[axis] = lo[axis].min(p[axis]);
                hi[axis] = hi[axis].max(p[axis]);
            }
        }
        out.push(Cluster { vertices: start..end, bounds: [lo, hi] });
        start = end;
    }
    out
}

#[test]
fn contiguous_meshlets_cover_the_tail_and_fail_open() {
    let r = 12..(12 + 4097 * 3);
    let c = partition(r.clone(), |i| Some([i as f32, 0., 1.]));
    assert_eq!(c.len(), 17);
    assert!(c.iter().flat_map(|c| c.vertices.clone()).eq(r.clone()));
    assert_eq!(c[16].bounds[1][0], (r.end - 1) as f32);
    assert!(partition(r, |_| Some([f32::NAN; 3])).is_empty());
}
