//! Seeded PCG XSL RR 128/64. A field consumes draws in x, y, z array order.
//! Single-precision samples use both halves of each output, low word first.

use crate::det::{exp, ln, ln_1p, sqrt};

pub(super) struct Stream {
    state: u128,
    inc: u128,
    spare: Option<u32>,
    strips: [Strip; 256],
}

#[derive(Default, Clone, Copy)]
struct Strip {
    x: f64,
    pdf: f64,
}

const R: f64 = 3.654152885361009;
const AREA: f64 = 0.004928673233974655;

// Equal-area strips for the one-sided standard normal, including the tail.
fn strips() -> [Strip; 256] {
    let mut result = [Strip::default(); 256];
    let mut edge = Strip {
        x: R,
        pdf: exp(-0.5 * R * R),
    };
    result[255] = edge;
    result[0] = Strip {
        x: AREA / edge.pdf,
        pdf: 1.,
    };
    for slot in result.iter_mut().skip(1).take(254).rev() {
        let pdf = edge.pdf + AREA / edge.x;
        edge = Strip {
            x: sqrt(-2. * ln(pdf)),
            pdf,
        };
        *slot = edge;
    }
    result
}

// SeedSequence for one integer seed. All operations are in Z/(2^32).
fn expand(seed: u32) -> [u128; 2] {
    let mut key = 0x43b0d7e5_u32;
    let mut hash = |input: u32| {
        let mixed = input ^ key;
        key = key.wrapping_mul(0x931e8875);
        let value = mixed.wrapping_mul(key);
        value ^ (value >> 16)
    };
    let mut pool = [seed, 0, 0, 0].map(&mut hash);
    for i in 0..4 {
        let word = pool.get(i).copied().unwrap_or_default();
        for (j, slot) in pool.iter_mut().enumerate() {
            if i != j {
                let v = slot
                    .wrapping_mul(0xca01f9dd)
                    .wrapping_sub(hash(word).wrapping_mul(0x4973f715));
                *slot = v ^ (v >> 16);
            }
        }
    }
    let mut out_key = 0x8b51f9dd_u32;
    std::array::from_fn(|_| {
        let [a, b, c, d] = pool.map(|value| {
            let v = value ^ out_key;
            out_key = out_key.wrapping_mul(0x58f38ded);
            let w = v.wrapping_mul(out_key);
            u128::from(w ^ (w >> 16))
        });
        (b << 96) | (a << 64) | (d << 32) | c
    })
}

impl Stream {
    pub(super) fn new(seed: u16) -> Self {
        let [origin, sequence] = expand(u32::from(seed));
        let inc = (sequence << 1) | 1;
        let mut rng = Self {
            state: inc.wrapping_add(origin),
            inc,
            spare: None,
            strips: strips(),
        };
        rng.raw();
        rng
    }

    fn raw(&mut self) -> u64 {
        self.state = self
            .state
            .wrapping_mul(47026247687942121848144207491837523525)
            .wrapping_add(self.inc);
        let bits = (self.state ^ (self.state >> 64)) as u64;
        bits.rotate_right((self.state >> 122) as u32)
    }

    fn word(&mut self) -> u32 {
        if let Some(next) = self.spare.take() {
            return next;
        }
        let v = self.raw();
        self.spare = Some((v >> 32) as u32);
        v as u32
    }

    pub(super) fn index(&mut self, count: usize) -> usize {
        let n = count as u32;
        if n < 2 {
            return 0;
        }
        let limit = n.wrapping_neg() % n;
        loop {
            let v = u64::from(self.word()) * u64::from(n);
            if v as u32 >= limit {
                return (v >> 32) as usize;
            }
        }
    }

    pub(super) fn uniform(&mut self) -> f64 {
        (self.raw() >> 11) as f64 / 9007199254740992.
    }

    pub(super) fn single(&mut self) -> f32 {
        (self.word() >> 8) as f32 / 16777216.
    }

    pub(super) fn normal(&mut self, single: bool) -> f64 {
        loop {
            let bits = if single {
                u64::from(self.word())
            } else {
                self.raw()
            };
            let idx = usize::from(bits as u8);
            let outer = self.strips.get(idx).copied().unwrap_or_default();
            let mantissa = (bits >> 9) & 0x000f_ffff_ffff_ffff;
            let x = if single {
                f64::from(mantissa as f32 * (outer.x as f32 / 8388608.))
            } else {
                mantissa as f64 * (outer.x / 4503599627370496.)
            };
            let signed = if bits & 256 == 0 { x } else { -x };
            let inner = self
                .strips
                .get((idx + 255) % 256)
                .copied()
                .unwrap_or_default();
            if idx != 1 && x < inner.x {
                return signed;
            }
            let mut draw = || {
                if single {
                    f64::from(self.single())
                } else {
                    self.uniform()
                }
            };
            if idx == 0 {
                loop {
                    let offset = -ln_1p(-draw()) / R;
                    if -2. * ln_1p(-draw()) > offset * offset {
                        let tail = R + offset;
                        return if mantissa & 256 == 0 { tail } else { -tail };
                    }
                }
            }
            if outer.pdf + draw() * (inner.pdf - outer.pdf) < exp(-0.5 * x * x) {
                return signed;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numpy_seed_42() {
        // Independent Generator(PCG64(42)) draws, including rejection sampling.
        let mut rng = Stream::new(42);
        assert_eq!(rng.raw(), 14276969152011380360);
        assert_eq!(rng.raw(), 8095878257575067585);
        for (single, first, last, next) in [
            (true, 0.14190717, 0.8124847, 772208845715033621),
            (false, 0.30471708, -0.1828499, 14415176946695839765),
        ] {
            let mut rng = Stream::new(42);
            assert!((rng.normal(single) - first).abs() < 1e-7);
            for _ in 1..9999 {
                rng.normal(single);
            }
            assert!((rng.normal(single) - last).abs() < 1e-7);
            assert_eq!(rng.raw(), next);
        }
    }
}
