//! An indexed surface in consecutive Z slabs. Only the preceding slab
//! can supply an old vertex. Validate edges once the next slab is known.
use super::{Builder, Volume, fragments, generate};
use crate::{
    Aabb3,
    structures::{Layer, MEMORY, stop},
};
use cad_values::Vec3;

type Error = &'static str;
type Slab = (Vec<Vec3>, Vec<[u32; 3]>);

/// Host-owned sequential scratch records. Start empty, retain exact f64
/// positions and global indices, and verify every read before returning it.
pub trait SurfaceStore {
    /// Discard an abandoned contour before a linear retry.
    fn reset(&mut self) -> Result<(), Error>;
    /// Store one complete slab, including empty slabs.
    fn append(&mut self, vertices: &[Vec3], faces: &[[u32; 3]]) -> Result<(), Error>;
    /// Number of committed records.
    fn count(&self) -> usize;
    /// Replay one record in its original order.
    fn read(&mut self, index: usize) -> Result<Slab, Error>;
}

/// Generate a fixed-resolution box directly into scratch storage. The
/// optional remap removes complete disconnected fragments in original order.
/// A removed point has ID u32::MAX. Discard the store on any error.
pub fn generate_to_store(
    low: Vec3,
    size: Vec3,
    layer: &Layer,
    step: f64,
    available: Option<u64>,
    store: &mut dyn SurfaceStore,
) -> Result<Option<Vec<u32>>, Error> {
    if !matches!(layer.family.as_str(), "tpms" | "truss" | "weaven")
        || layer.face.is_some()
        || layer.design.studio.advanced.volume
        || layer.design.studio.density != 0.
        || layer.placement == "Surface"
        || !(1e-6..=1e6).contains(&step)
        || [size.x, size.y, size.z]
            .into_iter()
            .any(|x| !(1e-6..=1e6).contains(&x))
        || [low.x, low.y, low.z]
            .into_iter()
            .any(|x| !(-1e6..=1e6).contains(&x))
    {
        return Err("Invalid disk mesh domain or unsupported layer");
    }
    layer.validate()?;
    store.reset()?;
    let bounds = Aabb3 {
        min: low,
        max: low + size,
    };
    let shape = super::Primitive::Block { low, size };
    let field = |p| shape.depth(p);
    let mut builder = Builder {
        stock_only: false,
        field: Some(&field),
        step,
        fixed: true,
        unit_lipschitz: false,
        job: None,
        grid: Volume {
            bounds,
            ..Default::default()
        },
    };
    let budget = usize::try_from(available.unwrap_or(1 << 30)).unwrap_or(usize::MAX) / 2;
    generate(
        bounds,
        std::slice::from_ref(layer),
        budget,
        |_, _| None,
        Some(&mut builder),
        Some(store),
    )?;
    let grid = &mut builder.grid;
    let clean = layer.family != "weaven";
    let mut parents = Vec::new();
    if clean {
        for k in 0..store.count() {
            stop::point()?;
            let (points, faces) = store.read(k)?;
            let n = parents.len().checked_add(points.len()).ok_or(MEMORY)?;
            if n > budget / 8 {
                return Err(MEMORY);
            }
            parents.try_reserve(points.len()).map_err(|_| MEMORY)?;
            parents.extend(parents.len() as u32..n as u32);
            for [a, b, c] in faces {
                for v in [b, c] {
                    let x = fragments::root(&mut parents, a);
                    let y = fragments::root(&mut parents, v);
                    *parents.get_mut(x.max(y) as usize).ok_or(MEMORY)? = x.min(y);
                }
            }
        }
    }
    let mut pieces = fragments::Pieces::new();
    let mut prev = Vec::new();
    let mut base = 0usize;
    let mut pending = Vec::new();
    for k in 0..store.count() {
        stop::point()?;
        let (points, faces) = store.read(k)?;
        let mut closed = std::mem::take(&mut pending);
        let reserve = faces.len().checked_mul(3).ok_or(MEMORY)?;
        closed.try_reserve_exact(reserve).map_err(|_| MEMORY)?;
        pending.try_reserve_exact(reserve).map_err(|_| MEMORY)?;
        let point = |i: u32| {
            let id = i as usize;
            if id < base {
                prev.get(id.checked_sub(base - prev.len()).ok_or(MEMORY)?)
            } else {
                points.get(id - base)
            }
            .copied()
            .ok_or("Missing disk mesh vertex")
        };
        for [a, b, c] in faces {
            let tri = [point(a)?, point(b)?, point(c)?];
            super::check_area(tri)?;
            if clean {
                fragments::add(&mut pieces, fragments::root(&mut parents, a), tri);
            }
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let lo = u.min(v);
                let code = (u64::from(u.max(v)) << 33) | (u64::from(lo) << 1) | u64::from(u < v);
                if (lo as usize) < base {
                    closed.push(code)
                } else {
                    pending.push(code)
                }
            }
        }
        super::validate_band(closed)?;
        base = base.checked_add(points.len()).ok_or(MEMORY)?;
        prev = points;
    }
    super::validate_band(pending)?;
    fragments::candidates(&mut pieces, layer.pitch, grid);
    if pieces.is_empty() {
        return Ok(None);
    }
    let mut seeds = fragments::Seeds::new();
    for i in 0..parents.len() {
        let id = fragments::root(&mut parents, i as u32);
        if let Some(p) = parents.get_mut(i) {
            *p = id;
        }
    }
    let mut ids = parents.iter();
    for k in 0..store.count() {
        stop::point()?;
        for p in store.read(k)?.0 {
            fragments::seed(&mut seeds, &pieces, grid, *ids.next().ok_or(MEMORY)?, p);
        }
    }
    let gone = fragments::remove(grid, &pieces, seeds, parents.len())?;
    let mut next = 0;
    for id in &mut parents {
        if *gone.get(*id as usize).ok_or(MEMORY)? {
            *id = u32::MAX;
        } else {
            *id = next;
            next += 1;
        }
    }
    Ok(Some(parents))
}
