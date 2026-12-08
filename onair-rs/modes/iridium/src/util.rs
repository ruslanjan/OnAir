// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small helpers shared by the modes of this crate: deterministic noise, input clean-up, an FFT wrapper, pulse shapes,
//! interpolation and text helpers.

use onair_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

/// Deterministic Gaussian noise (xorshift64* and Box-Muller), for the generators and the tests.
#[derive(Clone)]
pub struct Noise {
    s: u64,
    spare: Option<f64>,
}

impl Noise {
    pub fn new(seed: u64) -> Noise {
        Noise {
            s: seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1,
            spare: None,
        }
    }
    pub fn next_u64(&mut self) -> u64 {
        self.s ^= self.s >> 12;
        self.s ^= self.s << 25;
        self.s ^= self.s >> 27;
        self.s.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    pub fn next_u32(&mut self) -> u32 {
        (self.next_u64() >> 32) as u32
    }
    /// Uniform in (0, 1).
    pub fn uniform(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    pub fn gauss(&mut self) -> f64 {
        if let Some(v) = self.spare.take() {
            return v;
        }
        let u1 = self.uniform();
        let u2 = self.uniform();
        let r = (-2.0 * u1.ln()).sqrt();
        let a = 2.0 * PI * u2;
        self.spare = Some(r * a.sin());
        r * a.cos()
    }
    /// Add complex noise of standard deviation `sigma` per component.
    pub fn add_sigma(&mut self, out: &mut [Complex32], sigma: f64) {
        if sigma.is_nan() || sigma <= 0.0 {
            return;
        }
        for x in out.iter_mut() {
            x.re += (sigma * self.gauss()) as f32;
            x.im += (sigma * self.gauss()) as f32;
        }
    }
    /// Add complex noise of total variance `var` per sample.
    pub fn add(&mut self, out: &mut [Complex32], var: f64) {
        if var.is_nan() || var <= 0.0 {
            return;
        }
        self.add_sigma(out, (var / 2.0).sqrt());
    }
}

/// A finite, not absurdly large copy of a sample (NaN and infinity become 0).
#[inline]
pub fn clean(x: Complex32) -> Complex32 {
    if x.re.is_finite() && x.im.is_finite() && x.re.abs() < 1e6 && x.im.abs() < 1e6 {
        x
    } else {
        Complex32::new(0.0, 0.0)
    }
}

/// dB of a power, floored.
#[inline]
pub fn db(p: f64) -> f32 {
    (10.0 * p.max(1e-20).log10()) as f32
}

/// A forward FFT of a fixed size (in place).
#[derive(Clone)]
pub struct FftF {
    n: usize,
    plan: Arc<dyn Fft<f32>>,
    scratch: Vec<Complex32>,
}

impl FftF {
    pub fn new(n: usize) -> FftF {
        let n = n.max(1);
        let plan = FftPlanner::<f32>::new().plan_fft_forward(n);
        let scratch = vec![Complex32::default(); plan.get_inplace_scratch_len()];
        FftF { n, plan, scratch }
    }
    pub fn len(&self) -> usize {
        self.n
    }
    pub fn is_empty(&self) -> bool {
        self.n == 0
    }
    /// Transform `buf` (exactly `len()` samples) in place.
    pub fn forward(&mut self, buf: &mut [Complex32]) {
        if buf.len() == self.n {
            self.plan.process_with_scratch(buf, &mut self.scratch);
        }
    }
}

/// Root raised cosine pulse, symbol period 1.
pub fn rrc(t: f64, a: f64) -> f64 {
    let eps = 1e-8;
    if t.abs() < eps {
        return 1.0 - a + 4.0 * a / PI;
    }
    if a > 0.0 && (t.abs() - 1.0 / (4.0 * a)).abs() < eps {
        return a / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * a)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * a)).cos());
    }
    let num = (PI * t * (1.0 - a)).sin() + 4.0 * a * t * (PI * t * (1.0 + a)).cos();
    let den = PI * t * (1.0 - (4.0 * a * t) * (4.0 * a * t));
    num / den
}

/// Root raised cosine taps (unit energy), `sps` samples a symbol, `half_span` symbols each side.
pub fn rrc_taps(sps: f64, alpha: f64, half_span: i32) -> Vec<f32> {
    let half = (half_span as f64 * sps).ceil() as i64;
    let mut h = Vec::with_capacity((2 * half + 1) as usize);
    let mut e = 0.0;
    for i in -half..=half {
        let v = rrc(i as f64 / sps, alpha);
        h.push(v as f32);
        e += v * v;
    }
    let g = 1.0 / e.max(1e-30).sqrt();
    for v in h.iter_mut() {
        *v = (*v as f64 * g) as f32;
    }
    h
}

/// Windowed-sinc low-pass (Blackman), cutoff as a fraction of the sample rate, unit DC gain.
pub fn lowpass(len: usize, cutoff: f64) -> Vec<f32> {
    let len = len.max(1);
    let c = (len as f64 - 1.0) / 2.0;
    let mut h = vec![0f32; len];
    let mut sum = 0.0;
    let d = (len as f64 - 1.0).max(1.0);
    for (n, hv) in h.iter_mut().enumerate() {
        let t = n as f64 - c;
        let s = if t == 0.0 {
            2.0 * cutoff
        } else {
            (2.0 * PI * cutoff * t).sin() / (PI * t)
        };
        let w =
            0.42 - 0.5 * (2.0 * PI * n as f64 / d).cos() + 0.08 * (4.0 * PI * n as f64 / d).cos();
        *hv = (s * w) as f32;
        sum += s * w;
    }
    if sum.abs() > 1e-30 {
        for v in h.iter_mut() {
            *v = (*v as f64 / sum) as f32;
        }
    }
    h
}

/// Cubic Lagrange weights for a fraction `u` in [0, 1) between the second and third of four points.
#[inline]
pub fn lagrange4(u: f32) -> [f32; 4] {
    [
        -u * (u - 1.0) * (u - 2.0) / 6.0,
        (u + 1.0) * (u - 1.0) * (u - 2.0) / 2.0,
        -(u + 1.0) * u * (u - 2.0) / 2.0,
        (u + 1.0) * u * (u - 1.0) / 6.0,
    ]
}

/// Lower-case hex text of bytes.
pub fn hex(d: &[u8]) -> String {
    use std::fmt::Write;
    let mut s = String::with_capacity(d.len() * 2);
    for b in d {
        let _ = write!(s, "{b:02x}");
    }
    s
}

/// Bytes from hex text (stops at the first pair that is not hex).
pub fn unhex(h: &str) -> Vec<u8> {
    let b = h.as_bytes();
    let mut v = Vec::with_capacity(b.len() / 2);
    let nib = |c: u8| (c as char).to_digit(16);
    let mut i = 0;
    while i + 1 < b.len() {
        match (nib(b[i]), nib(b[i + 1])) {
            (Some(x), Some(y)) => v.push((x * 16 + y) as u8),
            _ => break,
        }
        i += 2;
    }
    v
}

/// Printable ASCII text of bytes (7 bits; others as '?'; newlines kept).
pub fn printable7(d: &[u8]) -> String {
    d.iter()
        .map(|&c| {
            let c = c & 0x7f;
            if (32..127).contains(&c) || c == b'\n' || c == b'\r' {
                c as char
            } else {
                '?'
            }
        })
        .collect()
}

/// Cut a string to at most `n` characters.
pub fn cut(s: &str, n: usize) -> String {
    s.chars().take(n).collect()
}

/// Seconds since 1970 now.
pub fn unix_now() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

/// "YYYY-MM-DD hh:mm:ss" (UTC) of a unix time.
pub fn utc_text(t: f64) -> String {
    if !t.is_finite() {
        return String::new();
    }
    let secs = t.floor() as i64;
    let days = secs.div_euclid(86400);
    let sod = secs.rem_euclid(86400);
    // civil from days (Howard Hinnant)
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = if m <= 2 { y + 1 } else { y };
    format!(
        "{y:04}-{m:02}-{d:02} {:02}:{:02}:{:02}",
        sod / 3600,
        sod / 60 % 60,
        sod % 60
    )
}

/// Feed `iq` to `f` in pieces of at most `n` samples.
#[cfg(test)]
pub fn chunks<F: FnMut(&[Complex32])>(iq: &[Complex32], n: usize, mut f: F) {
    for c in iq.chunks(n.max(1)) {
        f(c);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn helpers() {
        assert_eq!(utc_text(0.0), "1970-01-01 00:00:00");
        assert_eq!(utc_text(1_791_374_400.0), "2026-10-07 12:00:00");
        assert_eq!(unhex(&hex(&[1, 0xab, 0xff])), vec![1, 0xab, 0xff]);
        let h = rrc_taps(4.0, 0.4, 5);
        let e: f32 = h.iter().map(|v| v * v).sum();
        assert!((e - 1.0).abs() < 1e-4);
        let w = lagrange4(0.0);
        assert!((w[1] - 1.0).abs() < 1e-6 && w[0].abs() < 1e-6);
    }
}
