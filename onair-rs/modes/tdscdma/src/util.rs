// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small helpers shared by the modes of this crate: the root raised cosine pulse, FFT plans, a safe sample read,
//! the IEEE remainder, and the test driver that runs a generator through a receiver.

use onair_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

pub use onair_mode_cell::util::{Rng, clean};

/// Complex double.
pub type Cd = num_complex::Complex<f64>;

/// The impulse response at time `t` (in symbols) of the root raised cosine filter with roll-off `a`, unit energy per
/// symbol, including the two removable singularities (t = 0 and |t| = 1 / (4 a)).
pub fn rrc(t: f64, a: f64) -> f64 {
    if t.abs() < 1e-9 {
        return 1.0 - a + 4.0 * a / PI;
    }
    if a > 0.0 && (t.abs() - 1.0 / (4.0 * a)).abs() < 1e-9 {
        return a / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * a)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * a)).cos());
    }
    ((PI * t * (1.0 - a)).sin() + 4.0 * a * t * (PI * t * (1.0 + a)).cos())
        / (PI * t * (1.0 - 16.0 * a * a * t * t))
}

/// Root raised cosine taps at two samples per chip, `2 h + 1` long, scaled so that the energy is `energy`.
pub fn rrc_taps(h: i32, a: f64, energy: f64) -> Vec<f32> {
    let mut t: Vec<f64> = (-h..=h).map(|k| rrc(f64::from(k) / 2.0, a)).collect();
    let e: f64 = t.iter().map(|v| v * v).sum();
    let g = (energy / e).sqrt();
    for v in t.iter_mut() {
        *v *= g;
    }
    t.into_iter().map(|v| v as f32).collect()
}

/// Upsamples chips by two and pulse-shapes them with `h` (odd length, centred): sample n of the output.
pub fn shape_chips(chips: &[Complex32], taps: &[f32], samples: usize) -> Vec<Complex32> {
    let hh = (taps.len() / 2) as i64;
    let mut out = vec![Complex32::new(0.0, 0.0); samples];
    for (n, o) in out.iter_mut().enumerate() {
        let mut a = Complex32::new(0.0, 0.0);
        for k in -hh..=hh {
            let m = n as i64 - k;
            if m < 0 || m & 1 == 1 {
                continue;
            }
            if let Some(c) = chips.get((m / 2) as usize) {
                a += c * taps[(k + hh) as usize];
            }
        }
        *o = a;
    }
    out
}

/// Filters `x` with the real symmetric taps `h` (centred, zero outside), times `g`.
pub fn filter_centred(x: &[Complex32], h: &[f32], g: f32) -> Vec<Complex32> {
    let hh = (h.len() / 2) as i64;
    let n = x.len() as i64;
    let mut y = vec![Complex32::new(0.0, 0.0); x.len()];
    for (i, o) in y.iter_mut().enumerate() {
        let mut a = Complex32::new(0.0, 0.0);
        for k in -hh..=hh {
            let j = i as i64 + k;
            if j >= 0 && j < n {
                a += x[j as usize] * h[(k + hh) as usize];
            }
        }
        *o = a * g;
    }
    y
}

/// Sample `i` of `y`, zero outside.
#[inline]
pub fn at(y: &[Complex32], i: usize) -> Complex32 {
    y.get(i).copied().unwrap_or_default()
}

/// IEEE remainder of `x / y` (the result is in [-y/2, y/2]).
pub fn remainder(x: f64, y: f64) -> f64 {
    x - (x / y).round() * y
}

/// Floor division.
pub fn floor_div(a: i64, b: i64) -> i64 {
    a.div_euclid(b)
}

/// e^(j p) as f64.
#[inline]
pub fn polar(p: f64) -> Cd {
    Cd::new(p.cos(), p.sin())
}

/// Power in dB (floored).
pub fn db(p: f64) -> f64 {
    10.0 * p.max(1e-20).log10()
}

/// A forward and an inverse FFT plan of one size.
pub struct FftPair {
    pub n: usize,
    pub fwd: Arc<dyn Fft<f32>>,
    pub inv: Arc<dyn Fft<f32>>,
}

impl FftPair {
    pub fn new(n: usize) -> FftPair {
        let mut p = FftPlanner::new();
        FftPair {
            n,
            fwd: p.plan_fft_forward(n),
            inv: p.plan_fft_inverse(n),
        }
    }
}

/// Adds white noise to `v` so that the signal-to-noise ratio over the whole band is `snr_db` (no noise at 200 dB or more).
pub fn add_noise_snr(v: &mut [Complex32], snr_db: f64, seed: u64) {
    if snr_db.is_nan() || snr_db >= 200.0 || v.is_empty() {
        return;
    }
    let p: f64 = v.iter().map(|s| f64::from(s.norm_sqr())).sum::<f64>() / v.len() as f64;
    let sigma = (p * 10f64.powf(-snr_db / 10.0) / 2.0).sqrt();
    Rng::new(seed).add_noise(v, sigma);
}

/// Scales `v` to an RMS of `rms`.
pub fn scale_rms(v: &mut [Complex32], rms: f64) {
    let p: f64 = v.iter().map(|s| f64::from(s.norm_sqr())).sum::<f64>() / v.len().max(1) as f64;
    if p > 0.0 {
        let g = (rms / p.sqrt()) as f32;
        for s in v.iter_mut() {
            *s *= g;
        }
    }
}

/// A looped test signal: one clean loop per transmitter, each turned by its own carrier offset (continuous across
/// the loop), read with an optional sample clock error (cubic interpolation), scaled, plus fresh white noise.
pub struct LoopGen {
    loops: Vec<(Vec<Complex32>, f64)>,
    rate: f64,
    pos: f64,
    step: f64,
    n: u64,
    gain: f32,
    sigma: f64,
    rng: Rng,
}

impl LoopGen {
    /// `loops`: (samples, carrier offset Hz), all the same length. The sum is scaled to an RMS of `rms`; `snr_db` over the
    /// whole band (>= 200: no noise); `clock_ppm`: the transmitters' clock error.
    pub fn new(
        loops: Vec<(Vec<Complex32>, f64)>,
        rate: f64,
        rms: f64,
        snr_db: f64,
        clock_ppm: f64,
        seed: u64,
    ) -> LoopGen {
        let len = loops.iter().map(|l| l.0.len()).min().unwrap_or(0);
        let p: f64 = (0..len)
            .map(|i| f64::from(loops.iter().map(|l| l.0[i]).sum::<Complex32>().norm_sqr()))
            .sum::<f64>()
            / len.max(1) as f64;
        let gain = if p > 0.0 { rms / p.sqrt() } else { 0.0 };
        let sigma = if snr_db.is_nan() || snr_db >= 200.0 {
            0.0
        } else {
            (rms * rms * 10f64.powf(-snr_db / 10.0) / 2.0).sqrt()
        };
        LoopGen {
            loops,
            rate,
            pos: 0.0,
            step: 1.0 + clock_ppm * 1e-6,
            n: 0,
            gain: gain as f32,
            sigma,
            rng: Rng::new(seed),
        }
    }

    pub fn fill(&mut self, out: &mut [Complex32]) {
        let len = self.loops.iter().map(|l| l.0.len()).min().unwrap_or(0);
        if len < 4 {
            out.fill(Complex32::new(0.0, 0.0));
            return;
        }
        for o in out.iter_mut() {
            let k = self.pos as usize;
            let fr = (self.pos - k as f64) as f32;
            let w = [
                -fr * (fr - 1.0) * (fr - 2.0) / 6.0,
                (fr + 1.0) * (fr - 1.0) * (fr - 2.0) / 2.0,
                -(fr + 1.0) * fr * (fr - 2.0) / 2.0,
                (fr + 1.0) * fr * (fr - 1.0) / 6.0,
            ];
            let t = self.n as f64 / self.rate;
            let mut v = Complex32::new(0.0, 0.0);
            for (l, cfo) in &self.loops {
                let s = if fr == 0.0 {
                    l[k % len]
                } else {
                    (0..4).map(|j| l[(k + len + j - 1) % len] * w[j]).sum()
                };
                let ph = 2.0 * PI * (cfo * t).fract();
                v += s * Complex32::new(ph.cos() as f32, ph.sin() as f32);
            }
            *o = v * self.gain + self.rng.noise(self.sigma);
            self.n += 1;
            self.pos += self.step;
            if self.pos >= len as f64 {
                self.pos -= len as f64;
            }
        }
    }
}

#[cfg(test)]
pub mod testing {
    //! The driver the mode tests share.
    use onair_core::{Complex32, Decode, Generator, Receiver, RxOutput, TableOut};

    /// What a run produced.
    #[derive(Default)]
    pub struct Run {
        pub decodes: Vec<Decode>,
        pub tables: Vec<TableOut>,
    }

    impl Run {
        /// The last table with this key.
        pub fn table(&self, key: &str) -> Option<&TableOut> {
            self.tables.iter().rev().find(|t| t.key == key)
        }
        pub fn summaries(&self) -> Vec<String> {
            self.decodes.iter().map(|d| d.summary.clone()).collect()
        }
    }

    /// The value of field `k` of a decode.
    pub fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
        d.fields.iter().find(|f| f.0 == k).map(|f| f.1.as_str())
    }

    /// Feeds `samples` in blocks (cycling through `blocks`).
    pub fn feed(rx: &mut dyn Receiver, samples: &[Complex32], blocks: &[usize]) -> Run {
        let mut run = Run::default();
        let mut out = RxOutput::default();
        let mut i = 0;
        let mut k = 0;
        while i < samples.len() {
            let b = blocks[k % blocks.len()].max(1);
            k += 1;
            let e = (i + b).min(samples.len());
            out.clear();
            rx.process(&samples[i..e], &mut out);
            run.decodes.append(&mut out.decodes);
            run.tables.append(&mut out.tables);
            i = e;
        }
        run
    }

    pub fn generate(g: &mut dyn Generator, n: usize) -> Vec<Complex32> {
        let mut v = vec![Complex32::new(0.0, 0.0); n];
        for c in v.chunks_mut(8192) {
            g.generate(c);
        }
        v
    }

    /// Random, NaN, huge and empty input must not panic.
    pub fn garbage(rx: &mut dyn Receiver, n: usize) {
        let mut rng = super::Rng::new(99);
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        let mut v: Vec<Complex32> = (0..n).map(|_| rng.noise(1.0)).collect();
        rx.process(&v, &mut out);
        for (i, s) in v.iter_mut().enumerate() {
            *s = match i % 4 {
                0 => Complex32::new(f32::NAN, 0.0),
                1 => Complex32::new(f32::INFINITY, -f32::INFINITY),
                2 => Complex32::new(1e30, -1e30),
                _ => Complex32::new(0.0, 0.0),
            };
        }
        rx.process(&v, &mut out);
        rx.reset();
        rx.process(&v[..1], &mut out);
        let _ = rx.status();
        let _ = rx.params();
    }
}
