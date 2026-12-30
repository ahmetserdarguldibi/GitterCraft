//! Unweighted acoustic level and dominant frequency analysis for calibrated pressure samples.
//!
//! Removes DC offset before computing unweighted RMS SPL (dB re 20 µPa), peak absolute
//! acoustic pressure, and the dominant non-DC spectral component via an exact O(N log N)
//! DFT (radix-2 FFT with Bluestein chirp-Z for arbitrary lengths).

use std::f64::consts::{PI, TAU};

/// Standard acoustic reference pressure in air (20 µPa).
pub const REF_PRESSURE_PA: f64 = 20.0e-6;

/// Maximum accepted sample block length to keep memory and transform time bounded.
pub const MAX_SAMPLES: usize = 65_536;

fn cmul((ar, ai): (f64, f64), (br, bi): (f64, f64)) -> (f64, f64) {
    (ar * br - ai * bi, ar * bi + ai * br)
}

fn fft_radix2(buf: &mut [(f64, f64)], inverse: bool) {
    let n = buf.len();
    debug_assert!(n.is_power_of_two());

    let mut j = 0usize;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if i < j {
            buf.swap(i, j);
        }
    }

    let sign = if inverse { 1.0 } else { -1.0 };
    let mut len = 2usize;
    while len <= n {
        let half = len / 2;
        let step = sign * TAU / (len as f64);
        for start in (0..n).step_by(len) {
            for k in 0..half {
                let angle = step * (k as f64);
                let w = (angle.cos(), angle.sin());
                let u = buf[start + k];
                let t = cmul(w, buf[start + k + half]);
                buf[start + k] = (u.0 + t.0, u.1 + t.1);
                buf[start + k + half] = (u.0 - t.0, u.1 - t.1);
            }
        }
        len <<= 1;
    }

    if inverse {
        let scale = 1.0 / (n as f64);
        for (re, im) in buf.iter_mut() {
            *re *= scale;
            *im *= scale;
        }
    }
}

fn dft_real(samples: &[f64]) -> Vec<(f64, f64)> {
    let n = samples.len();
    if n.is_power_of_two() {
        let mut buf: Vec<(f64, f64)> = samples.iter().map(|&x| (x, 0.0)).collect();
        fft_radix2(&mut buf, false);
        return buf;
    }

    // Bluestein's algorithm for exact O(N log N) DFT on arbitrary lengths.
    let m = (2 * n - 1).next_power_of_two();
    let two_n = 2 * (n as u64);
    let mut chirp = Vec::with_capacity(n);
    for k in 0..n {
        let phase_idx = ((k as u64) * (k as u64)) % two_n;
        let angle = -PI * (phase_idx as f64) / (n as f64);
        chirp.push((angle.cos(), angle.sin()));
    }

    let mut a = vec![(0.0, 0.0); m];
    for i in 0..n {
        a[i] = (samples[i] * chirp[i].0, samples[i] * chirp[i].1);
    }

    let mut b = vec![(0.0, 0.0); m];
    b[0] = (1.0, 0.0);
    for k in 1..n {
        let conj = (chirp[k].0, -chirp[k].1);
        b[k] = conj;
        b[m - k] = conj;
    }

    fft_radix2(&mut a, false);
    fft_radix2(&mut b, false);
    for i in 0..m {
        a[i] = cmul(a[i], b[i]);
    }
    fft_radix2(&mut a, true);

    (0..n).map(|k| cmul(a[k], chirp[k])).collect()
}

/// Computes `(spl_db, dominant_hz, peak_pa)` from calibrated pressure samples in Pa.
///
/// - `spl_db`: unweighted RMS sound pressure level in dB re 20 µPa after DC removal.
/// - `dominant_hz`: dominant non-DC frequency in Hz (bins `1..=N/2`).
/// - `peak_pa`: peak absolute acoustic pressure in Pa after DC removal.
///
/// Returns `None` if `samples_pa` has fewer than 2 or more than [`MAX_SAMPLES`] entries,
/// if `sample_hz` is non-positive or non-finite, if any sample is non-finite, or if the
/// DC-removed signal has zero AC energy.
pub fn levels(samples_pa: &[f64], sample_hz: f64) -> Option<(f64, f64, f64)> {
    let n = samples_pa.len();
    if !(2..=MAX_SAMPLES).contains(&n) || !sample_hz.is_finite() || sample_hz <= 0.0 {
        return None;
    }

    if samples_pa.iter().all(|&p| p == samples_pa[0]) {
        return None;
    }
    let mut sum = 0.0;
    for &x in samples_pa {
        if !x.is_finite() {
            return None;
        }
        sum += x;
    }
    let mean = sum / (n as f64);
    if !mean.is_finite() {
        return None;
    }

    let mut centered = Vec::with_capacity(n);
    let mut sum_sq = 0.0;
    let mut peak_pa = 0.0_f64;
    for &x in samples_pa {
        let y = x - mean;
        if !y.is_finite() {
            return None;
        }
        centered.push(y);
        sum_sq += y * y;
        peak_pa = peak_pa.max(y.abs());
    }

    if !sum_sq.is_finite() || sum_sq <= 0.0 || !peak_pa.is_finite() || peak_pa <= 0.0 {
        return None;
    }

    let rms_pa = (sum_sq / (n as f64)).sqrt();
    let spl_db = 20.0 * (rms_pa / REF_PRESSURE_PA).log10();

    let spectrum = dft_real(&centered);
    let mut best_k = 0usize;
    let mut best_mag2 = 0.0_f64;
    for (k, &(re, im)) in spectrum.iter().enumerate().take(n / 2 + 1).skip(1) {
        let mag2 = re * re + im * im;
        if !mag2.is_finite() {
            return None;
        }
        if mag2 > best_mag2 {
            best_mag2 = mag2;
            best_k = k;
        }
    }

    if best_k == 0 || best_mag2 <= 0.0 {
        return None;
    }

    let dominant_hz = (best_k as f64) * sample_hz / (n as f64);
    if !spl_db.is_finite() || !dominant_hz.is_finite() {
        return None;
    }

    Some((spl_db, dominant_hz, peak_pa))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(actual: f64, expected: f64, tol: f64) {
        assert!((actual - expected).abs() <= tol, "actual={actual}, expected={expected}, diff={}", (actual - expected).abs());
    }

    #[test]
    fn sine_wave_with_dc_offset_power_of_two() {
        let sample_hz = 1024.0;
        let n = 1024usize;
        let freq_hz = 100.0;
        let amp = 2.0_f64.sqrt(); // RMS = 1.0 Pa
        let dc = 5.0;

        let samples: Vec<f64> = (0..n).map(|i| dc + amp * (TAU * freq_hz * (i as f64) / sample_hz).sin()).collect();

        let (spl_db, dominant_hz, peak_pa) = levels(&samples, sample_hz).unwrap();
        let expected_spl = 20.0 * (1.0 / REF_PRESSURE_PA).log10();

        near(spl_db, expected_spl, 1e-9);
        near(dominant_hz, freq_hz, 1e-12);
        near(peak_pa, amp, 1e-3);
    }

    #[test]
    fn non_power_of_two_uses_exact_spectrum() {
        let sample_hz = 1000.0;
        let n = 500usize;
        let f1 = 120.0;
        let f2 = 250.0;
        let a1 = 1.0;
        let a2 = 0.3;
        let dc = -1.25;

        let samples: Vec<f64> = (0..n)
            .map(|i| {
                let t = (i as f64) / sample_hz;
                dc + a1 * (TAU * f1 * t).sin() + a2 * (TAU * f2 * t).sin()
            })
            .collect();

        let (spl_db, dominant_hz, peak_pa) = levels(&samples, sample_hz).unwrap();
        let expected_rms = ((a1 * a1 + a2 * a2) / 2.0).sqrt();
        let expected_spl = 20.0 * (expected_rms / REF_PRESSURE_PA).log10();

        near(spl_db, expected_spl, 1e-9);
        near(dominant_hz, f1, 1e-12);
        assert!(peak_pa > 1.0 && peak_pa <= a1 + a2 + 1e-12);
    }

    #[test]
    fn handles_two_sample_nyquist_signal() {
        let (spl_db, dominant_hz, peak_pa) = levels(&[1.0, -1.0], 200.0).unwrap();
        near(spl_db, 20.0 * (1.0 / REF_PRESSURE_PA).log10(), 1e-12);
        near(dominant_hz, 100.0, 1e-12);
        near(peak_pa, 1.0, 1e-12);
    }

    #[test]
    fn rejects_invalid_bounded_and_dc_only_inputs() {
        assert_eq!(levels(&[], 1000.0), None);
        assert_eq!(levels(&[1.0], 1000.0), None);
        assert_eq!(levels(&[0.0; 16], 1000.0), None);
        assert_eq!(levels(&[3.5; 16], 1000.0), None);

        assert_eq!(levels(&[1.0, -1.0], 0.0), None);
        assert_eq!(levels(&[1.0, -1.0], -1000.0), None);
        assert_eq!(levels(&[1.0, -1.0], f64::NAN), None);
        assert_eq!(levels(&[1.0, -1.0], f64::INFINITY), None);

        assert_eq!(levels(&[1.0, f64::NAN, -1.0, 0.0], 1000.0), None);
        assert_eq!(levels(&[1.0, f64::INFINITY, -1.0, 0.0], 1000.0), None);
        assert_eq!(levels(&[1.0, f64::NEG_INFINITY, -1.0, 0.0], 1000.0), None);

        let too_large = vec![1.0; MAX_SAMPLES + 1];
        assert_eq!(levels(&too_large, 1000.0), None);
    }
}
