//! Independent contour layers. The host may retain validated records in
//! anonymous scratch storage between evaluations. A miss always rebuilds.
use super::{Grid, Mesh, Vec3};
use std::sync::{Arc, OnceLock};

/// A private, process-local, integrity checked scratch store. Keys are hints:
/// equal input and refinement bits are required before reusing a layer.
pub trait Storage: Send + Sync {
    /// A distinct append-only stream for this build.
    fn stream(&self) -> Option<Box<dyn Stream>> {
        None
    }
    /// Return exactly the bytes saved with this key, or None on any error.
    fn load(&self, key: usize, limit: usize) -> Option<Vec<u8>>;
    /// Failure to cache a layer must not affect generation.
    fn save(&self, key: usize, bytes: &[u8]);
}

/// Already joined slabs. The host owns temporary files and checks each
/// record before returning it. The kernel owns coordinates and numbering.
pub trait Stream: Send + Sync {
    /// Append both slices atomically or leave earlier records readable.
    fn append(&mut self, points: &[Vec3], faces: &[[u32; 3]]) -> bool;
    /// Restore exactly the preceding slices in order.
    fn restore(&mut self, points: &mut [Vec3], faces: &mut [[u32; 3]]) -> bool;
}

pub(super) fn stream() -> Option<Box<dyn Stream>> {
    STORE.get()?.stream()
}
static STORE: OnceLock<Arc<dyn Storage>> = OnceLock::new();
/// Register once for this process. Web and headless callers may omit it.
pub fn install(storage: Arc<dyn Storage>) {
    let _ = STORE.set(storage);
}

const MAX: usize = 16 << 20;

// Do not charge a one-off generation for a disk cache. The second build
// on the same lattice populates the cache for subsequent regional edits.
// Dimensions only decide admission. They never establish a hit.
pub(super) fn repeated(n: [usize; 3]) -> bool {
    static LAST: std::sync::Mutex<Option<[usize; 3]>> = std::sync::Mutex::new(None);
    STORE.get().is_some() && LAST.lock().is_ok_and(|mut last| last.replace(n) == Some(n))
}

fn restore(
    mut bytes: &[u8],
    grid: &Grid,
    k: usize,
    budget: usize,
    refine: &impl Fn(usize, usize, f64) -> f64,
) -> Option<Mesh> {
    fn word(b: &mut &[u8]) -> Option<u64> {
        let (w, tail) = b.split_at_checked(8)?;
        *b = tail;
        Some(u64::from_le_bytes(w.try_into().ok()?))
    }
    let [nx, ny, _] = grid.n;
    let plane = nx.checked_mul(ny)?;
    let offset = grid.first.checked_mul(plane)?;
    let begin = (grid.first + k).checked_mul(plane)?;
    let end = begin.checked_add(2 * plane)?;
    let index = |b: &mut &[u8]| usize::try_from(word(b)?).ok();
    let count = index(&mut bytes)?;
    if count > bytes.len() / 32 {
        return None;
    }
    for _ in 0..count {
        let i = index(&mut bytes)?;
        let j = index(&mut bytes)?;
        if !(begin..end).contains(&i) || !(begin..end).contains(&j) {
            return None;
        }
        let t = f64::from_bits(word(&mut bytes)?);
        if refine(i - offset, j - offset, t).to_bits() != word(&mut bytes)? {
            return None;
        }
    }
    let nv = index(&mut bytes)?;
    let nf = index(&mut bytes)?;
    let ne = index(&mut bytes)?;
    if nv.checked_add(nf)?.checked_mul(96)? > budget
        || ne > nv
        || nv.checked_add(nf)?.checked_add(ne)?.checked_mul(24)? != bytes.len()
    {
        return None;
    }
    let mut m = Mesh {
        budget,
        ..Default::default()
    };
    m.vertices.try_reserve_exact(nv).ok()?;
    m.faces.try_reserve_exact(nf).ok()?;
    m.edges.try_reserve(ne).ok()?;
    for _ in 0..nv {
        let mut f = || {
            word(&mut bytes)
                .map(f64::from_bits)
                .filter(|v| v.is_finite())
        };
        m.vertices.push(Vec3::new(f()?, f()?, f()?));
    }
    let id = |b: &mut &[u8]| u32::try_from(index(b)?).ok().filter(|&i| (i as usize) < nv);
    for _ in 0..nf {
        m.faces
            .push([id(&mut bytes)?, id(&mut bytes)?, id(&mut bytes)?]);
    }
    for _ in 0..ne {
        let a = index(&mut bytes)?;
        let b = index(&mut bytes)?;
        if !(begin..end).contains(&a) || !(begin..end).contains(&b) {
            return None;
        }
        m.edges.insert((a, b), id(&mut bytes)?);
    }
    Some(m)
}

pub(super) fn layer<T: Copy + Into<f64>>(
    grid: &Grid,
    k: usize,
    values: &[T],
    mesh: &mut Mesh,
    kind: u64,
    refine: &impl Fn(usize, usize, f64) -> f64,
    build: impl FnOnce(&mut Mesh, &dyn Fn(usize, usize, f64) -> f64) -> Result<(), &'static str>,
) -> Result<(), &'static str> {
    let Some(storage) = STORE.get().filter(|_| mesh.reuse) else {
        return build(mesh, refine);
    };
    cached(storage.as_ref(), grid, k, values, mesh, kind, refine, build)
}

#[allow(clippy::too_many_arguments)]
fn cached<T: Copy + Into<f64>>(
    store: &dyn Storage,
    grid: &Grid,
    k: usize,
    values: &[T],
    mesh: &mut Mesh,
    kind: u64,
    refine: &impl Fn(usize, usize, f64) -> f64,
    build: impl FnOnce(&mut Mesh, &dyn Fn(usize, usize, f64) -> f64) -> Result<(), &'static str>,
) -> Result<(), &'static str> {
    let [nx, ny, _] = grid.n;
    let plane = nx * ny;
    let limit = MAX.min(mesh.budget / 128);
    if !mesh.vertices.is_empty()
        || !mesh.edges.is_empty()
        || !mesh.faces.is_empty()
        || plane < 4096
        || plane > limit / 32
    {
        return build(mesh, refine);
    }
    let Some(samples) = values.get(k * plane..(k + 2) * plane) else {
        return build(mesh, refine);
    };
    let key = grid.first + k;
    let mut bytes = Vec::new();
    if bytes.try_reserve_exact(16 * plane + 128).is_err() {
        return build(mesh, refine);
    }
    let header = [
        kind,
        nx as u64,
        ny as u64,
        key as u64,
        grid.full_z as u64,
        grid.step.to_bits(),
    ];
    bytes.extend(
        header
            .into_iter()
            .chain(grid.origin.map(f64::to_bits))
            .chain(grid.spacing.map(f64::to_bits))
            .flat_map(u64::to_le_bytes),
    );
    bytes.extend(samples.iter().flat_map(|&v| v.into().to_le_bytes()));
    if let Some(previous) = store.load(key, limit)
        && let Some(rest) = previous.strip_prefix(bytes.as_slice())
        && let Some(part) = restore(rest, grid, k, mesh.budget, refine)
    {
        *mesh = part;
        return Ok(());
    }
    let trace = std::cell::RefCell::new(Some(Vec::<[u64; 4]>::new()));
    let offset = grid.first * plane;
    build(mesh, &|i, j, t| {
        let x = refine(i, j, t);
        let mut slot = trace.borrow_mut();
        if let Some(list) = slot.as_mut() {
            if list.len() >= limit / 32 || list.try_reserve(1).is_err() {
                *slot = None
            } else {
                list.push([
                    (offset + i) as u64,
                    (offset + j) as u64,
                    t.to_bits(),
                    x.to_bits(),
                ]);
            }
        }
        x
    })?;
    let Some(trace) = trace.into_inner() else {
        return Ok(());
    };
    if !mesh.crossed.is_empty() {
        return Ok(());
    }
    let extra =
        32 + trace.len() * 32 + (mesh.vertices.len() + mesh.faces.len() + mesh.edges.len()) * 24;
    if bytes.len() + extra > limit || bytes.try_reserve_exact(extra).is_err() {
        return Ok(());
    }
    let mut put = |x: u64| bytes.extend_from_slice(&x.to_le_bytes());
    put(trace.len() as u64);
    for x in trace.into_iter().flatten() {
        put(x)
    }
    for n in [mesh.vertices.len(), mesh.faces.len(), mesh.edges.len()] {
        put(n as u64)
    }
    for v in &mesh.vertices {
        for x in [v.x, v.y, v.z] {
            put(x.to_bits())
        }
    }
    for &x in mesh.faces.iter().flatten() {
        put(u64::from(x))
    }
    for (&(a, b), &id) in &mesh.edges {
        put(a as u64);
        put(b as u64);
        put(u64::from(id))
    }
    store.save(key, &bytes);
    Ok(())
}

#[test]
fn only_unchanged_planes_and_exact_edge_roots_are_reused() {
    use std::sync::Mutex;
    struct Memory(Mutex<[Option<Vec<u8>>; 2]>);
    impl Storage for Memory {
        fn load(&self, k: usize, _: usize) -> Option<Vec<u8>> {
            self.0.lock().unwrap()[k].clone()
        }
        fn save(&self, k: usize, b: &[u8]) {
            self.0.lock().unwrap()[k] = Some(b.to_vec())
        }
    }
    let store = Memory(Mutex::new([None, None]));
    let grid = Grid {
        n: [64, 64, 3],
        full_z: 3,
        first: 0,
        step: 1.,
        origin: [0.; 3],
        spacing: [1.; 3],
    };
    let run = |values: &[f64], root: f64| {
        let mut built = Vec::new();
        for k in 0..2 {
            let mut part = Mesh {
                budget: 1 << 30,
                ..Default::default()
            };
            cached(
                &store,
                &grid,
                k,
                values,
                &mut part,
                2,
                &|_, _, _| root,
                |m, f| {
                    built.push(k);
                    let i = k * 4096;
                    m.vertices.push(Vec3::new(f(i, i + 1, 0.5), 0., 0.));
                    m.edges.insert((i, i + 1), 0);
                    Ok(())
                },
            )
            .unwrap();
            assert_eq!(part.vertices[0].x.to_bits(), root.to_bits());
        }
        built
    };
    let mut values = vec![0.; 4096 * 3];
    assert_eq!(run(&values, 0.5), [0, 1]);
    assert!(run(&values, 0.5).is_empty());
    values[0] = 1.;
    assert_eq!(run(&values, 0.5), [0]);
    values[4096] = 1.;
    assert_eq!(run(&values, 0.5), [0, 1]);
    assert_eq!(run(&values, 0.51), [0, 1]);
}
