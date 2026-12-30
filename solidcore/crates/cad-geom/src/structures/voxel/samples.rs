//! Lossless narrow band. A page stores one bit per saturated sample sign,
//! another for exceptions, and the original bits of every exception.
use std::sync::OnceLock;

#[derive(Default, Debug)]
pub(in crate::structures) struct Samples {
    dense: OnceLock<Vec<f32>>,
    pages: Vec<(usize, u64, u64)>,
    band: Vec<f32>,
    limit: f32,
    len: usize,
}

impl From<Vec<f32>> for Samples {
    fn from(v: Vec<f32>) -> Self {
        Self {
            len: v.len(),
            dense: OnceLock::from(v),
            ..Self::default()
        }
    }
}

impl Samples {
    // A grid whose dense representation would exceed the budget can be
    // built page by page. Adjacent slabs share a plane. The caller commits
    // the shared plane only when the upper slab has been evaluated.
    pub(in crate::structures) fn append_packed(
        &mut self,
        input: &[f64],
        step: f32,
        budget: usize,
    ) -> Result<(), &'static str> {
        use crate::structures::MEMORY;
        let pages = self
            .len
            .checked_add(input.len())
            .ok_or(MEMORY)?
            .div_ceil(64);
        let extra = input
            .iter()
            .filter(|&&v| (v as f32).abs().to_bits() != step.to_bits())
            .count();
        let size = pages
            .checked_mul(24)
            .and_then(|n| n.checked_add(self.band.len().checked_add(extra)?.checked_mul(4)?))
            .ok_or(MEMORY)?;
        if size > budget || self.dense.get().is_some() {
            return Err(MEMORY);
        }
        self.pages
            .try_reserve_exact(pages - self.pages.len())
            .map_err(|_| MEMORY)?;
        self.band.try_reserve_exact(extra).map_err(|_| MEMORY)?;
        self.limit = step;
        for &x in input {
            let bit = 1u64 << (self.len % 64);
            if bit == 1 {
                self.pages.push((self.band.len(), 0, 0));
            }
            let (_, positive, mask) = self.pages.last_mut().ok_or(MEMORY)?;
            let value = x as f32;
            if value.abs().to_bits() != step.to_bits() {
                *mask |= bit;
                self.band.push(value);
            } else if value > 0. {
                *positive |= bit;
            }
            self.len += 1;
        }
        Ok(())
    }

    pub(in crate::structures) fn flip(&mut self, i: usize) {
        if i >= self.len {
            return;
        }
        if let Some(v) = self.dense.get_mut() {
            if let Some(x) = v.get_mut(i) {
                *x = -*x;
            }
        } else if let Some((base, positive, mask)) = self.pages.get_mut(i / 64) {
            let bit = 1u64 << (i % 64);
            if *mask & bit == 0 {
                *positive ^= bit;
            } else if let Some(x) = self
                .band
                .get_mut(*base + (*mask & (bit - 1)).count_ones() as usize)
            {
                *x = -*x;
            }
        }
    }
    pub(super) fn pack(&mut self, step: f32) {
        let Some(data) = self.dense.get() else { return };
        if data.len() < 65536 || !step.is_finite() || step <= 0. {
            return;
        }
        let n = data.len().div_ceil(64);
        let exceptions = data
            .iter()
            .filter(|v| v.abs().to_bits() != step.to_bits())
            .count();
        if exceptions + n * 6 > data.len() * 3 / 4 {
            return;
        }
        let mut pages = Vec::new();
        let mut band = Vec::new();
        if pages.try_reserve_exact(n).is_err() || band.try_reserve_exact(exceptions).is_err() {
            return;
        }
        for chunk in data.chunks(64) {
            let start = band.len();
            let (mut positive, mut mask) = (0, 0);
            for (i, &s) in chunk.iter().enumerate() {
                if s.abs().to_bits() != step.to_bits() {
                    mask |= 1u64 << i;
                    band.push(s);
                } else if s > 0. {
                    positive |= 1u64 << i;
                }
            }
            pages.push((start, positive, mask));
        }
        *self = Self {
            dense: OnceLock::new(),
            pages,
            band,
            limit: step,
            len: data.len(),
        };
    }
    pub(in crate::structures) fn value(&self, i: usize) -> Option<f32> {
        if let Some(v) = self.dense.get() {
            return v.get(i).copied();
        }
        if i >= self.len {
            return None;
        }
        let &(base, positive, mask) = self.pages.get(i / 64)?;
        let bit = 1u64 << (i % 64);
        if mask & bit != 0 {
            self.band
                .get(base + (mask & (bit - 1)).count_ones() as usize)
                .copied()
        } else {
            Some(if positive & bit != 0 {
                self.limit
            } else {
                -self.limit
            })
        }
    }
    pub(super) fn values(&self) -> impl Iterator<Item = f32> + '_ {
        (0..self.len).filter_map(|i| self.value(i))
    }
    pub(in crate::structures) fn len(&self) -> usize {
        self.len
    }
}
impl std::ops::Deref for Samples {
    type Target = [f32];
    fn deref(&self) -> &[f32] {
        self.dense
            .get_or_init(|| self.values().collect())
            .as_slice()
    }
}
impl std::ops::DerefMut for Samples {
    fn deref_mut(&mut self) -> &mut [f32] {
        if self.dense.get().is_none() {
            *self = self.values().collect::<Vec<_>>().into();
        }
        self.dense.get_mut().map_or(&mut [], Vec::as_mut_slice)
    }
}
impl<'a> IntoIterator for &'a Samples {
    type Item = &'a f32;
    type IntoIter = std::slice::Iter<'a, f32>;
    fn into_iter(self) -> Self::IntoIter {
        self.iter()
    }
}

#[test]
fn packed_band_preserves_bits_and_edits() {
    let mut v = vec![-0.25; 65539];
    for i in (0..v.len()).step_by(3) {
        v[i] = 0.25;
    }
    for i in (0..v.len()).step_by(17) {
        v[i] = i as f32 * 0.00001;
    }
    v[63] = -0.;
    v[64] = 0.;
    v[65] = f32::from_bits(1);
    let mut data = Samples::from(v.clone());
    data.pack(0.25);
    assert!(data.dense.get().is_none());
    assert!(
        data.values()
            .map(f32::to_bits)
            .eq(v.iter().map(|s| s.to_bits()))
    );
    assert_eq!(data.value(v.len()), None);
    data[65] = 1.;
    assert_eq!(data.value(65), Some(1.));
    let mut streamed = Samples::default();
    for c in v.chunks(103) {
        streamed
            .append_packed(
                &c.iter().copied().map(f64::from).collect::<Vec<_>>(),
                0.25,
                1 << 20,
            )
            .unwrap();
    }
    for i in [63, 64, 65, 102, 103, 65538] {
        streamed.flip(i);
        v[i] = -v[i];
    }
    assert!(
        streamed
            .values()
            .map(f32::to_bits)
            .eq(v.iter().map(|v| v.to_bits()))
    );
    assert!(streamed.dense.get().is_none());
}
