// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Shared numbers of the three measurement modes: dB helpers, windows, an FFT
//! box, Welch spectra, root-raised-cosine taps, filters with the delay taken
//! out, cubic interpolation, band extraction and a small deterministic PRNG.
//! Port of the helpers in core/src/wb/wb_dsp.cpp and wb_demod.cpp.

use onair_core::Complex32;
use onair_dsp::{Mixer, Resampler};
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

/// Linear power of a dB value.
pub fn lin(db: f64) -> f64 {
    10f64.powf(db / 10.0)
}

/// dB of a linear power, floored at -300 dB.
pub fn db(p: f64) -> f64 {
    10.0 * p.max(1e-30).log10()
}

/// The `q` quantile (0 ..= 1) of `v` (reordered). 0 for an empty slice.
pub fn percentile(v: &mut [f32], q: f64) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    let k = ((q.clamp(0.0, 1.0) * (v.len() - 1) as f64) as usize).min(v.len() - 1);
    let (_, x, _) = v.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
    *x
}

/// True when both parts are finite.
pub fn finite(c: Complex32) -> bool {
    c.re.is_finite() && c.im.is_finite()
}

/// Analysis windows (periodic, for spectra).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Win {
    Rect,
    Hann,
    Hamming,
    Blackman,
    BlackmanHarris,
    FlatTop,
    Kaiser8,
}

impl Win {
    pub const ALL: [Win; 7] = [
        Win::Rect,
        Win::Hann,
        Win::Hamming,
        Win::Blackman,
        Win::BlackmanHarris,
        Win::FlatTop,
        Win::Kaiser8,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Win::Rect => "Rectangular",
            Win::Hann => "Hann",
            Win::Hamming => "Hamming",
            Win::Blackman => "Blackman",
            Win::BlackmanHarris => "Blackman-Harris",
            Win::FlatTop => "Flat top",
            Win::Kaiser8 => "Kaiser 8",
        }
    }

    pub fn from_name(s: &str) -> Option<Win> {
        Win::ALL.into_iter().find(|w| w.name() == s)
    }

    /// `n` coefficients.
    pub fn make(self, n: usize) -> Vec<f32> {
        let nn = n as f64;
        (0..n)
            .map(|i| {
                let x = 2.0 * PI * i as f64 / nn;
                let v = match self {
                    Win::Rect => 1.0,
                    Win::Hann => 0.5 - 0.5 * x.cos(),
                    Win::Hamming => 0.54 - 0.46 * x.cos(),
                    Win::Blackman => 0.42 - 0.5 * x.cos() + 0.08 * (2.0 * x).cos(),
                    Win::BlackmanHarris => {
                        0.35875 - 0.48829 * x.cos() + 0.14128 * (2.0 * x).cos()
                            - 0.01168 * (3.0 * x).cos()
                    }
                    Win::FlatTop => {
                        0.21557895 - 0.41663158 * x.cos() + 0.277263158 * (2.0 * x).cos()
                            - 0.083578947 * (3.0 * x).cos()
                            + 0.006947368 * (4.0 * x).cos()
                    }
                    Win::Kaiser8 => {
                        let r = 2.0 * i as f64 / nn - 1.0;
                        bessel_i0(8.0 * (1.0 - r * r).max(0.0).sqrt()) / bessel_i0(8.0)
                    }
                };
                v as f32
            })
            .collect()
    }
}

fn bessel_i0(x: f64) -> f64 {
    let mut sum = 1.0;
    let mut term = 1.0;
    let h = x / 2.0;
    for k in 1..60 {
        term *= h / k as f64;
        let t2 = term * term;
        sum += t2;
        if t2 < sum * 1e-14 {
            break;
        }
    }
    sum
}

/// Sum of the window and its equivalent noise bandwidth in bins.
pub fn window_sums(w: &[f32]) -> (f64, f64) {
    let s: f64 = w.iter().map(|&v| v as f64).sum();
    let s2: f64 = w.iter().map(|&v| (v as f64) * (v as f64)).sum();
    let enbw = if s > 0.0 {
        w.len() as f64 * s2 / (s * s)
    } else {
        1.0
    };
    (s, enbw)
}

/// A forward FFT of one size with its scratch.
pub struct FftBox {
    fft: Arc<dyn Fft<f32>>,
    scratch: Vec<Complex32>,
}

impl FftBox {
    pub fn new(n: usize) -> FftBox {
        let fft = FftPlanner::new().plan_fft_forward(n.max(1));
        let scratch = vec![Complex32::default(); fft.get_inplace_scratch_len()];
        FftBox { fft, scratch }
    }

    /// In place; `buf.len()` must be the size (other lengths are left alone).
    pub fn run(&mut self, buf: &mut [Complex32]) {
        if buf.len() == self.fft.len() {
            self.fft.process_with_scratch(buf, &mut self.scratch);
        }
    }
}

/// Averaged power spectrum (Welch) of a complex signal: dBFS per bin, DC in the
/// middle (index n / 2). A tone of amplitude 1 reads 0 dB. `overlap` 0 ..= 0.95.
/// Empty when `x` is shorter than one segment. Also returns the ENBW in bins.
pub fn welch(x: &[Complex32], n: usize, win: Win, overlap: f64) -> (Vec<f32>, f64) {
    let n = n.max(8);
    let w = win.make(n);
    let (sw, enbw) = window_sums(&w);
    if x.len() < n || sw <= 0.0 {
        return (Vec::new(), enbw);
    }
    let step = ((n as f64 * (1.0 - overlap.clamp(0.0, 0.95))) as usize).max(1);
    // at most 512 segments, spread over the input
    let segs = (x.len() - n) / step + 1;
    let stride = segs.div_ceil(512).max(1) * step;
    let mut fft = FftBox::new(n);
    let mut acc = vec![0f64; n];
    let mut buf = vec![Complex32::default(); n];
    let mut cnt = 0usize;
    let mut p = 0;
    while p + n <= x.len() {
        for i in 0..n {
            let v = x[p + i];
            buf[i] = if finite(v) {
                v * w[i]
            } else {
                Complex32::default()
            };
        }
        fft.run(&mut buf);
        for (a, b) in acc.iter_mut().zip(&buf) {
            *a += b.norm_sqr() as f64;
        }
        cnt += 1;
        p += stride;
    }
    let k = 1.0 / (cnt as f64 * sw * sw);
    let out = (0..n)
        .map(|i| db(acc[(i + n / 2) % n] * k) as f32)
        .collect();
    (out, enbw)
}

/// Root-raised-cosine taps, `span` symbols at `sps` samples a symbol, unit energy.
pub fn rrc_taps(alpha: f64, sps: f64, span: usize) -> Vec<f32> {
    let n = (((span as f64 * sps) as usize).max(3)) | 1;
    let c = (n - 1) as f64 / 2.0;
    let mut h: Vec<f64> = (0..n)
        .map(|i| {
            let t = (i as f64 - c) / sps;
            if t.abs() < 1e-9 {
                1.0 - alpha + 4.0 * alpha / PI
            } else if alpha > 0.0 && (t.abs() - 1.0 / (4.0 * alpha)).abs() < 1e-6 {
                alpha / 2f64.sqrt()
                    * ((1.0 + 2.0 / PI) * (PI / (4.0 * alpha)).sin()
                        + (1.0 - 2.0 / PI) * (PI / (4.0 * alpha)).cos())
            } else {
                let num = (PI * t * (1.0 - alpha)).sin()
                    + 4.0 * alpha * t * (PI * t * (1.0 + alpha)).cos();
                let den = PI * t * (1.0 - (4.0 * alpha * t) * (4.0 * alpha * t));
                num / den
            }
        })
        .collect();
    let e = h.iter().map(|v| v * v).sum::<f64>().sqrt().max(1e-30);
    h.iter_mut().for_each(|v| *v /= e);
    h.into_iter().map(|v| v as f32).collect()
}

/// Moving average over `sps` samples (rounded).
pub fn boxcar(sps: f64) -> Vec<f32> {
    let n = (sps.round() as usize).max(1);
    vec![1.0 / n as f32; n]
}

/// FIR filter of a complex signal, the same length, group delay taken out.
pub fn filter_c(x: &[Complex32], h: &[f32]) -> Vec<Complex32> {
    let n = x.len();
    let nt = h.len();
    if nt == 0 {
        return x.to_vec();
    }
    let d = (nt - 1) / 2;
    (0..n)
        .map(|i| {
            // y[i] = sum_k h[k] x[i + d - k]
            let mut a = Complex32::default();
            let lo = (i + d + 1).saturating_sub(n);
            let hi = (i + d).min(nt - 1);
            for k in lo..=hi {
                a += x[i + d - k] * h[k];
            }
            a
        })
        .collect()
}

/// FIR filter of a real signal, the same length, group delay taken out.
pub fn filter_r(x: &[f32], h: &[f32]) -> Vec<f32> {
    let n = x.len();
    let nt = h.len();
    if nt == 0 {
        return x.to_vec();
    }
    let d = (nt - 1) / 2;
    (0..n)
        .map(|i| {
            let lo = (i + d + 1).saturating_sub(n);
            let hi = (i + d).min(nt - 1);
            let mut a = 0f32;
            for k in lo..=hi {
                a += x[i + d - k] * h[k];
            }
            a
        })
        .collect()
}

/// Cubic (4-point Lagrange) interpolation of `z` at fractional index `t`, clamped at the ends.
pub fn interp(z: &[Complex32], t: f64) -> Complex32 {
    let n = z.len() as i64;
    if n == 0 || !t.is_finite() {
        return Complex32::default();
    }
    let i = t.floor() as i64;
    let mu = (t - i as f64) as f32;
    let g = |k: i64| z[k.clamp(0, n - 1) as usize];
    let c0 = -mu * (mu - 1.0) * (mu - 2.0) / 6.0;
    let c1 = (mu + 1.0) * (mu - 1.0) * (mu - 2.0) / 2.0;
    let c2 = -(mu + 1.0) * mu * (mu - 2.0) / 2.0;
    let c3 = (mu + 1.0) * mu * (mu - 1.0) / 6.0;
    g(i - 1) * c0 + g(i) * c1 + g(i + 1) * c2 + g(i + 2) * c3
}

/// The band at `centre` Hz of `x` (rate `rate`) brought to DC and resampled to
/// `out_rate` (its filter keeps about 90 % of the output Nyquist band).
pub fn extract_band(x: &[Complex32], rate: f64, centre: f64, out_rate: f64) -> Vec<Complex32> {
    let mut m = Mixer::new(rate, -centre);
    let mut y = Vec::new();
    m.process(x, &mut y);
    if out_rate >= rate * 0.999 {
        return y;
    }
    let mut r: Resampler = Resampler::with_passband(rate, out_rate, 0.9);
    let mut o = Vec::new();
    r.process(&y, &mut o);
    o
}

/// Wrapped phase step from `a` to `b`, radians.
pub fn phase_step(a: Complex32, b: Complex32) -> f32 {
    let p = b * a.conj();
    p.im.atan2(p.re)
}

/// Deterministic PRNG (xorshift64*) with Gaussian samples, for generators and tests.
#[derive(Clone, Debug)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }

    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    /// Uniform in [0, 1).
    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Standard normal (Box-Muller).
    pub fn gauss(&mut self) -> f64 {
        let u1 = self.uniform().max(1e-300);
        let u2 = self.uniform();
        (-2.0 * u1.ln()).sqrt() * (2.0 * PI * u2).cos()
    }

    /// Complex white noise of total power `p`.
    pub fn cnoise(&mut self, p: f64) -> Complex32 {
        let s = (p / 2.0).max(0.0).sqrt();
        Complex32::new((self.gauss() * s) as f32, (self.gauss() * s) as f32)
    }
}

/// Frequency as text: GHz, MHz, kHz or Hz with enough digits.
pub fn freq_text(hz: f64) -> String {
    let a = hz.abs();
    if a >= 1e9 {
        format!("{:.6} GHz", hz / 1e9)
    } else if a >= 1e6 {
        format!("{:.4} MHz", hz / 1e6)
    } else if a >= 1e3 {
        format!("{:.3} kHz", hz / 1e3)
    } else {
        format!("{hz:.0} Hz")
    }
}

/// Parse a float setting within limits.
pub fn parse_f64(value: &str, min: f64, max: f64) -> onair_core::Result<f64> {
    match value.trim().parse::<f64>() {
        Ok(v) if v.is_finite() && v >= min && v <= max => Ok(v),
        _ => Err(onair_core::Error::Format(format!(
            "\"{value}\": not a number in {min}..={max}"
        ))),
    }
}

/// Parse a bool setting.
pub fn parse_bool(value: &str) -> onair_core::Result<bool> {
    match value {
        "true" => Ok(true),
        "false" => Ok(false),
        _ => Err(onair_core::Error::Format(format!(
            "\"{value}\": not true or false"
        ))),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn welch_tone_level_and_bin() {
        let n = 1024;
        let f = 0.125;
        let x: Vec<Complex32> = (0..16384)
            .map(|i| {
                let p = 2.0 * PI * f * i as f64;
                Complex32::new(0.5 * p.cos() as f32, 0.5 * p.sin() as f32)
            })
            .collect();
        for w in Win::ALL {
            let (s, enbw) = welch(&x, n, w, 0.5);
            assert_eq!(s.len(), n);
            let k = n / 2 + (f * n as f64) as usize;
            let pk = s.iter().cloned().fold(f32::MIN, f32::max);
            assert_eq!(s[k], pk, "{}", w.name());
            assert!((pk + 6.02).abs() < 0.2, "{}: {pk}", w.name());
            assert!((1.0..4.0).contains(&enbw));
        }
    }

    #[test]
    fn percentile_and_interp() {
        let mut v = vec![5.0, 1.0, 3.0, f32::NAN, 2.0];
        let _ = percentile(&mut v, 0.5);
        assert_eq!(percentile(&mut [], 0.5), 0.0);
        let z: Vec<Complex32> = (0..10).map(|i| Complex32::new(i as f32, 0.0)).collect();
        assert!((interp(&z, 4.5).re - 4.5).abs() < 1e-5);
        assert_eq!(interp(&[], 1.0), Complex32::default());
        let h = rrc_taps(0.35, 8.0, 10);
        assert!((h.iter().map(|v| v * v).sum::<f32>() - 1.0).abs() < 1e-4);
    }
}
