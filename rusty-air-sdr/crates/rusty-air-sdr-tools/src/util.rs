// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small helpers that the tools share: FFT, Welch spectrum, mixer,
//! channeliser, percentiles and a deterministic random generator.

use num_complex::Complex64;
use rusty_air_sdr_core::Complex32;
use std::cell::RefCell;
use std::f64::consts::PI;
use std::sync::Arc;

/// One complex sample.
pub type Cf = Complex32;

thread_local! {
    static PLANNER: RefCell<rustfft::FftPlanner<f64>> = RefCell::new(rustfft::FftPlanner::new());
}

/// FFT in place, any size. The inverse divides by the size.
pub fn fft(a: &mut [Complex64], inverse: bool) {
    let n = a.len();
    if n < 2 {
        return;
    }
    let plan: Arc<dyn rustfft::Fft<f64>> = PLANNER.with(|p| {
        let mut p = p.borrow_mut();
        if inverse {
            p.plan_fft_inverse(n)
        } else {
            p.plan_fft_forward(n)
        }
    });
    plan.process(a);
    if inverse {
        let k = 1.0 / n as f64;
        for v in a.iter_mut() {
            *v *= k;
        }
    }
}

/// The smallest power of two that is not less than `n` (1 for 0).
pub fn next_pow2(n: usize) -> usize {
    n.max(1).next_power_of_two()
}

/// Welch power spectrum: `nfft` bins (a power of two, at least 16), DC in the
/// middle (bin `nfft / 2`), linear power, Hann window, half overlap.
pub fn psd(x: &[Cf], nfft: usize) -> Vec<f64> {
    let nfft = next_pow2(nfft.max(16));
    let mut out = vec![0.0; nfft];
    let n = x.len();
    if n == 0 {
        return out;
    }
    let win: Vec<f64> = (0..nfft)
        .map(|i| 0.5 - 0.5 * (2.0 * PI * i as f64 / nfft as f64).cos())
        .collect();
    let wsum: f64 = win.iter().map(|w| w * w).sum();
    let hop = nfft / 2;
    let mut segs = 0usize;
    let mut b = vec![Complex64::new(0.0, 0.0); nfft];
    let mut s = 0usize;
    loop {
        for i in 0..nfft {
            b[i] = if s + i < n {
                c64(x[s + i]) * win[i]
            } else {
                Complex64::new(0.0, 0.0)
            };
        }
        fft(&mut b, false);
        for i in 0..nfft {
            out[(i + nfft / 2) % nfft] += b[i].norm_sqr();
        }
        segs += 1;
        if s + nfft >= n {
            break;
        }
        s += hop;
        if s + nfft > n {
            break;
        }
    }
    let k = segs as f64 * wsum;
    for v in out.iter_mut() {
        *v /= k;
    }
    out
}

/// A complex sample in double precision.
pub fn c64(v: Cf) -> Complex64 {
    Complex64::new(v.re as f64, v.im as f64)
}

/// Shift the signal by `hz` (positive: up).
pub fn mix(x: &[Cf], fs: f64, hz: f64) -> Vec<Cf> {
    if hz == 0.0 || fs <= 0.0 || !hz.is_finite() {
        return x.to_vec();
    }
    let w = 2.0 * PI * hz / fs;
    let step = Complex64::new(w.cos(), w.sin());
    let mut ph = Complex64::new(1.0, 0.0);
    let mut y = Vec::with_capacity(x.len());
    for (i, v) in x.iter().enumerate() {
        let z = c64(*v) * ph;
        y.push(Cf::new(z.re as f32, z.im as f32));
        ph *= step;
        if i & 1023 == 0 {
            ph /= ph.norm();
        }
    }
    y
}

/// Mix `off_hz` to 0, low-pass to `bw_hz` (windowed sinc) and decimate by an
/// integer so that the new rate stays at least 4 x `bw_hz`. Returns the
/// samples and the new rate.
pub fn channelise(x: &[Cf], fs: f64, off_hz: f64, bw_hz: f64) -> (Vec<Cf>, f64) {
    let m = mix(x, fs, -off_hz);
    if bw_hz <= 0.0 || bw_hz * 2.0 >= fs || !bw_hz.is_finite() {
        return (m, fs);
    }
    let dec = ((fs / (4.0 * bw_hz)).floor() as usize).max(1);
    let fc = (0.6 * bw_hz / fs).min(0.45);
    let mut taps = (8 * dec + 1).clamp(31, 1023);
    if taps & 1 == 0 {
        taps += 1;
    }
    let c = taps / 2;
    let mut h = vec![0f32; taps];
    let mut hs = 0.0f64;
    for (i, hv) in h.iter_mut().enumerate() {
        let t = i as f64 - c as f64;
        let s = if t == 0.0 {
            2.0 * fc
        } else {
            (2.0 * PI * fc * t).sin() / (PI * t)
        };
        let d = (taps - 1) as f64;
        let w =
            0.42 - 0.5 * (2.0 * PI * i as f64 / d).cos() + 0.08 * (4.0 * PI * i as f64 / d).cos();
        *hv = (s * w) as f32;
        hs += *hv as f64;
    }
    for v in h.iter_mut() {
        *v = (*v as f64 / hs) as f32;
    }
    let mut y = Vec::with_capacity(m.len() / dec + 1);
    let mut n = 0usize;
    while n < m.len() {
        let mut acc = Cf::new(0.0, 0.0);
        let k0 = c.saturating_sub(n);
        let k1 = taps.min(m.len() + c - n);
        for k in k0..k1 {
            acc += m[n + k - c] * h[k];
        }
        y.push(acc);
        n += dec;
    }
    (y, fs / dec as f64)
}

/// The value at fraction `q` (0..1) of the sorted values; 0 when empty.
pub fn pct(v: &[f64], q: f64) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let mut v: Vec<f64> = v
        .iter()
        .map(|x| if x.is_nan() { 0.0 } else { *x })
        .collect();
    let k = ((q.clamp(0.0, 1.0) * (v.len() - 1) as f64) as usize).min(v.len() - 1);
    v.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
    v[k]
}

/// Median of the values; 0 when empty.
pub fn median(v: &[f64]) -> f64 {
    pct(v, 0.5)
}

/// A running mean over `l` values (shorter at the start).
pub fn moving_average(s: &[f32], l: usize) -> Vec<f32> {
    if l <= 1 {
        return s.to_vec();
    }
    let mut o = Vec::with_capacity(s.len());
    let mut acc = 0.0f64;
    for i in 0..s.len() {
        acc += s[i] as f64;
        if i >= l {
            acc -= s[i - l] as f64;
        }
        o.push((acc / (i + 1).min(l) as f64) as f32);
    }
    o
}

/// Replaces non-finite samples with zero (bad input must not poison an FFT).
pub fn sanitise(x: &[Cf]) -> Vec<Cf> {
    x.iter()
        .map(|v| {
            if v.re.is_finite() && v.im.is_finite() {
                *v
            } else {
                Cf::new(0.0, 0.0)
            }
        })
        .collect()
}

/// A small deterministic random generator (SplitMix64), the same on every
/// platform, for the test signals.
#[derive(Debug, Clone)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng(seed ^ 0x9E37_79B9_7F4A_7C15)
    }
    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    /// Uniform in (0, 1).
    pub fn u01(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    /// Uniform in [a, b] (inclusive).
    pub fn int(&mut self, a: i64, b: i64) -> i64 {
        if b <= a {
            return a;
        }
        a + (self.next_u64() % (b - a + 1) as u64) as i64
    }
    pub fn uniform(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.u01()
    }
    /// Standard normal.
    pub fn gauss(&mut self) -> f64 {
        (-2.0 * self.u01().ln()).sqrt() * (2.0 * PI * self.u01()).cos()
    }
    /// Complex white noise of power `p` (both rails together).
    pub fn noise(&mut self, p: f64) -> Cf {
        let sd = (p / 2.0).sqrt();
        let i = self.gauss() * sd;
        let q = self.gauss() * sd;
        Cf::new(i as f32, q as f32)
    }
}

/// Adds complex white noise so that the signal power over `x` (or 1 when
/// silent) is `snr_db` above the noise power in the whole band.
pub fn add_noise(x: &mut [Cf], snr_db: f64, rng: &mut Rng) {
    let p = 10f64.powf(-snr_db / 10.0);
    for v in x.iter_mut() {
        *v += rng.noise(p);
    }
}

/// A tone at `hz`, amplitude `a`.
pub fn tone(n: usize, fs: f64, hz: f64, a: f32) -> Vec<Cf> {
    let w = 2.0 * PI * hz / fs;
    (0..n)
        .map(|i| {
            let p = (w * i as f64) % (2.0 * PI);
            Cf::from_polar(a, p as f32)
        })
        .collect()
}

/// Power of the samples in dB (10 log10 of the mean |x|^2), -200 when silent.
pub fn power_db(x: &[Cf]) -> f64 {
    if x.is_empty() {
        return -200.0;
    }
    let p: f64 = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / x.len() as f64;
    if p > 0.0 { 10.0 * p.log10() } else { -200.0 }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn psd_finds_a_tone() {
        let fs = 48_000.0;
        let x = tone(8192, fs, 6000.0, 1.0);
        let p = psd(&x, 1024);
        let pk = p
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .unwrap()
            .0;
        let hz = (pk as f64 - 512.0) * fs / 1024.0;
        assert!((hz - 6000.0).abs() < 50.0, "{hz}");
    }

    #[test]
    fn channelise_decimates_and_centres() {
        let fs = 1e6;
        let x = tone(100_000, fs, 200e3, 1.0);
        let (y, fs2) = channelise(&x, fs, 200e3, 10e3);
        assert!((fs2 - 40_000.0).abs() < 1.0, "{fs2}");
        // DC after mixing: the phase does not turn
        let a = y[500];
        let b = y[1500];
        assert!((a - b).norm() < 0.05, "{a} {b}");
    }

    #[test]
    fn fft_round_trip() {
        let mut a: Vec<Complex64> = (0..12).map(|i| Complex64::new(i as f64, -1.0)).collect();
        let b = a.clone();
        fft(&mut a, false);
        fft(&mut a, true);
        for (x, y) in a.iter().zip(b.iter()) {
            assert!((x - y).norm() < 1e-9);
        }
    }

    #[test]
    fn rng_is_deterministic() {
        let mut a = Rng::new(5);
        let mut b = Rng::new(5);
        for _ in 0..100 {
            assert_eq!(a.next_u64(), b.next_u64());
        }
        let m: f64 = (0..10_000).map(|_| a.u01()).sum::<f64>() / 10_000.0;
        assert!((m - 0.5).abs() < 0.02);
    }

    #[test]
    fn helpers_take_empty_and_nan() {
        assert!(psd(&[], 64).iter().all(|v| *v == 0.0));
        assert_eq!(pct(&[], 0.5), 0.0);
        assert_eq!(pct(&[f64::NAN, 1.0], 1.0), 1.0);
        let (y, _) = channelise(&[], 1e6, 0.0, 1e3);
        assert!(y.is_empty());
        let s = sanitise(&[Cf::new(f32::NAN, 1.0)]);
        assert_eq!(s[0], Cf::new(0.0, 0.0));
    }
}
