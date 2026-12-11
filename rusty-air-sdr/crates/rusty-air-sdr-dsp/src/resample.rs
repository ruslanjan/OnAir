// SPDX-License-Identifier: GPL-3.0-or-later
//! Streaming resampler from any rate to any rate.
//!
//! Structure: the ratio `in / out` is split into an integer part `D` and a
//! fractional rest `r = ratio / D` (1 <= r < 2, or r < 1 when upsampling).
//! `D` is done by a chain of [`FirDecimator`] stages (factors of at most 10,
//! cheap wide filters first); `r` by a polyphase filter bank (128 phases,
//! linear interpolation between phases). Every stage keeps its state and
//! phase, so block boundaries do not matter.

use crate::fir::{FirDecimator, Window, design_lowpass, taps_needed};
use crate::util::Sample;
use rusty_air_sdr_core::Complex32;

/// Default pass band: the fraction of the output Nyquist band kept flat.
pub const DEFAULT_PASSBAND: f32 = 0.8;
const PHASES: usize = 128;
const ATTEN_DB: f32 = 70.0;

/// Resampler for samples of type `S`. `Resampler` alone is the complex one;
/// [`AudioResampler`] is the `f32` one.
#[derive(Debug, Clone)]
pub struct Resampler<S: Sample = Complex32> {
    in_rate: f64,
    out_rate: f64,
    stages: Vec<FirDecimator<S>>,
    frac: Option<Polyphase<S>>,
    scratch_a: Vec<S>,
    scratch_b: Vec<S>,
}

/// Real (`f32`) resampler for audio, for example 48 kHz to a 44.1 kHz device.
pub type AudioResampler = Resampler<f32>;

impl<S: Sample> Resampler<S> {
    /// Resampler from `in_rate` to `out_rate` (Hz) with the default pass band
    /// (80 % of the narrower Nyquist band flat, 70 dB alias rejection).
    /// Bad rates give a pass-through.
    pub fn new(in_rate: f64, out_rate: f64) -> Self {
        Self::with_passband(in_rate, out_rate, DEFAULT_PASSBAND)
    }

    /// Like [`Resampler::new`] with a pass band fraction (0.1 ..= 0.95) of
    /// `min(in, out) / 2`.
    pub fn with_passband(in_rate: f64, out_rate: f64, passband: f32) -> Self {
        Self::build(in_rate, out_rate, passband, false)
    }

    /// Like [`Resampler::new`], but always with the fractional stage, so
    /// that [`Resampler::set_trim`] can change the ratio by a small quantity
    /// while it runs (clock correction of a sound card).
    pub fn adjustable(in_rate: f64, out_rate: f64) -> Self {
        Self::build(in_rate, out_rate, DEFAULT_PASSBAND, true)
    }

    fn build(in_rate: f64, out_rate: f64, passband: f32, adjustable: bool) -> Self {
        let ok = |r: f64| r.is_finite() && r > 0.0;
        let (in_rate, out_rate) = if ok(in_rate) && ok(out_rate) {
            (in_rate, out_rate)
        } else {
            (1.0, 1.0)
        };
        let p = if passband.is_finite() {
            passband.clamp(0.1, 0.95)
        } else {
            DEFAULT_PASSBAND
        } as f64;
        let ratio = in_rate / out_rate;
        let mut stages = Vec::new();
        let mut rate = in_rate;
        let d = (ratio + 1e-9).floor();
        let rest = ratio / d.max(1.0);
        if (2.0..1e6).contains(&d) {
            // Absolute pass-band edge that every stage must keep.
            let fp = p * out_rate / 2.0;
            for m in split_factor(d as usize) {
                let out = rate / m as f64;
                // Stop band starts where aliases would land in the pass band.
                let cutoff = (out / 2.0) / rate;
                let transition = ((out - 2.0 * fp) / rate).max(1e-4);
                let n = taps_needed(transition as f32, Window::Kaiser { atten_db: ATTEN_DB });
                let taps = design_lowpass(cutoff, n, Window::Kaiser { atten_db: ATTEN_DB }, 1.0);
                stages.push(FirDecimator::with_taps(m, taps));
                rate = out;
            }
        }
        let rest = if stages.is_empty() { ratio } else { rest };
        let frac = if adjustable || (rest - 1.0).abs() > 1e-12 {
            Some(Polyphase::new(rate, out_rate, p))
        } else {
            None
        };
        Resampler {
            in_rate,
            out_rate,
            stages,
            frac,
            scratch_a: Vec::new(),
            scratch_b: Vec::new(),
        }
    }

    /// Input rate in Hz.
    pub fn in_rate(&self) -> f64 {
        self.in_rate
    }
    /// Output rate in Hz.
    pub fn out_rate(&self) -> f64 {
        self.out_rate
    }
    /// `in_rate / out_rate`.
    pub fn ratio(&self) -> f64 {
        self.in_rate / self.out_rate
    }
    /// Integer decimation factors of the FIR stages (for diagnostics).
    pub fn stage_factors(&self) -> Vec<usize> {
        self.stages.iter().map(|s| s.factor()).collect()
    }
    /// True when a fractional (polyphase) stage is in use.
    pub fn has_fractional_stage(&self) -> bool {
        self.frac.is_some()
    }

    /// Resample a block into `out` (cleared first). Output count per block
    /// varies by one; over time it is exactly `in * out_rate / in_rate`.
    pub fn process(&mut self, input: &[S], out: &mut Vec<S>) {
        self.run(0, input, out);
    }

    /// The factor and the taps of the first integer stage, if there is one
    /// (for [`crate::Channelizer`], which does that stage itself).
    pub(crate) fn first_stage(&self) -> Option<(usize, &[f32])> {
        self.stages.first().map(|s| (s.factor(), s.taps()))
    }

    /// Like [`Resampler::process`] for input that the first integer stage
    /// has already decimated. Only for a resampler with such a stage.
    pub(crate) fn process_after_first(&mut self, input: &[S], out: &mut Vec<S>) {
        self.run(1, input, out);
    }

    /// The stages from number `skip`, then the fractional stage.
    fn run(&mut self, skip: usize, input: &[S], out: &mut Vec<S>) {
        out.clear();
        let mut a = std::mem::take(&mut self.scratch_a);
        let mut b = std::mem::take(&mut self.scratch_b);
        let skip = skip.min(self.stages.len());
        for (i, st) in self.stages[skip..].iter_mut().enumerate() {
            let src: &[S] = if i == 0 { input } else { &a };
            st.process(src, &mut b);
            std::mem::swap(&mut a, &mut b);
        }
        let src: &[S] = if self.stages.len() == skip { input } else { &a };
        match &mut self.frac {
            Some(f) => f.process(src, out),
            None => out.extend(
                src.iter()
                    .map(|&x| if x.finite() { x } else { S::default() }),
            ),
        }
        self.scratch_a = a;
        self.scratch_b = b;
    }

    /// Multiply the ratio `in / out` by `trim` (limits 0.9 and 1.1) from the
    /// next output sample. A `trim` above 1 gives fewer output samples. The
    /// filters and the phase stay, so the change makes no click. True when
    /// the resampler has a fractional stage (see [`Resampler::adjustable`]).
    pub fn set_trim(&mut self, trim: f64) -> bool {
        match &mut self.frac {
            Some(f) => {
                let t = if trim.is_finite() {
                    trim.clamp(0.9, 1.1)
                } else {
                    1.0
                };
                f.step = f.nominal * t;
                true
            }
            None => false,
        }
    }

    /// Clear all state.
    pub fn reset(&mut self) {
        self.stages.iter_mut().for_each(|s| s.reset());
        if let Some(f) = &mut self.frac {
            f.reset();
        }
    }
}

/// Split `d` into factors of at most 10, the largest first
/// (50 -> [10, 5], 25 -> [5, 5]). A prime above 10 stays one stage.
fn split_factor(mut d: usize) -> Vec<usize> {
    let mut primes = Vec::new();
    let mut p = 2;
    while p * p <= d {
        while d.is_multiple_of(p) {
            primes.push(p);
            d /= p;
        }
        p += 1;
    }
    if d > 1 {
        primes.push(d);
    }
    primes.sort_unstable_by(|a, b| b.cmp(a));
    let mut out: Vec<usize> = Vec::new();
    for f in primes {
        if let Some(best) = out.iter_mut().filter(|s| **s * f <= 10).min() {
            *best *= f;
        } else {
            out.push(f);
        }
    }
    out.sort_unstable_by(|a, b| b.cmp(a));
    out
}

/// Polyphase arbitrary-ratio stage.
#[derive(Debug, Clone)]
struct Polyphase<S> {
    /// (PHASES + 1) rows of `k` taps; row p is the filter for fractional delay p / PHASES.
    bank: Vec<f32>,
    k: usize,
    hist: Vec<S>,
    pos: usize,
    mu: f64,
    /// Input samples for each output sample now (`nominal` times the trim).
    step: f64,
    nominal: f64,
}

impl<S: Sample> Polyphase<S> {
    fn new(in_rate: f64, out_rate: f64, p: f64) -> Self {
        let narrow = in_rate.min(out_rate);
        let fp = p * narrow / 2.0;
        let cutoff = (narrow / 2.0) / in_rate;
        let transition = ((narrow - 2.0 * fp) / in_rate).max(1e-3);
        let win = Window::Kaiser { atten_db: ATTEN_DB };
        let k = taps_needed(transition as f32, win).max(4);
        let n = PHASES * k + 1;
        let proto = design_lowpass(cutoff / PHASES as f64, n, win, PHASES as f64);
        let mut bank = vec![0.0f32; (PHASES + 1) * k];
        for ph in 0..=PHASES {
            for j in 0..k {
                let idx = j * PHASES + ph;
                bank[ph * k + j] = proto.get(idx).copied().unwrap_or(0.0);
            }
        }
        Polyphase {
            bank,
            k,
            hist: vec![S::default(); 2 * k],
            pos: 0,
            mu: 0.0,
            step: in_rate / out_rate,
            nominal: in_rate / out_rate,
        }
    }

    fn process(&mut self, input: &[S], out: &mut Vec<S>) {
        out.reserve((input.len() as f64 / self.step) as usize + 2);
        let k = self.k;
        for &x in input {
            let x = if x.finite() { x } else { S::default() };
            self.pos = if self.pos == 0 { k - 1 } else { self.pos - 1 };
            self.hist[self.pos] = x;
            self.hist[self.pos + k] = x;
            let w = &self.hist[self.pos..self.pos + k];
            let mut overflow = false;
            while self.mu < 1.0 {
                let pf = self.mu * PHASES as f64;
                let ph = (pf as usize).min(PHASES - 1);
                let t = (pf - ph as f64) as f32;
                let h0 = &self.bank[ph * k..ph * k + k];
                let h1 = &self.bank[(ph + 1) * k..(ph + 2) * k];
                let mut acc = S::default();
                for ((&s, &a), &b) in w.iter().zip(h0).zip(h1) {
                    acc += s * (a + t * (b - a));
                }
                if acc.finite() {
                    out.push(acc);
                } else {
                    out.push(S::default());
                    overflow = true;
                }
                self.mu += self.step;
            }
            if overflow {
                // Forget the history, keep the timing.
                self.hist.iter_mut().for_each(|v| *v = S::default());
            }
            self.mu -= 1.0;
        }
    }

    fn reset(&mut self) {
        self.hist.iter_mut().for_each(|v| *v = S::default());
        self.pos = 0;
        self.mu = 0.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    fn tone(f: f64, fs: f64, n: usize) -> Vec<Complex32> {
        (0..n)
            .map(|i| {
                let ph = TAU * f * i as f64 / fs;
                Complex32::new(ph.cos() as f32, ph.sin() as f32)
            })
            .collect()
    }

    /// Amplitude of the component at `f` (complex correlation).
    fn amp(x: &[Complex32], f: f64, fs: f64) -> f64 {
        let mut acc = num_complex::Complex64::new(0.0, 0.0);
        for (i, v) in x.iter().enumerate() {
            let ph = -TAU * f * i as f64 / fs;
            acc += num_complex::Complex64::new(v.re as f64, v.im as f64)
                * num_complex::Complex64::new(ph.cos(), ph.sin());
        }
        acc.norm() / x.len() as f64
    }

    fn run(r: &mut Resampler, x: &[Complex32], chunk: usize) -> Vec<Complex32> {
        let mut all = Vec::new();
        let mut out = Vec::new();
        for c in x.chunks(chunk) {
            r.process(c, &mut out);
            all.extend_from_slice(&out);
        }
        all
    }

    #[test]
    fn factors() {
        assert_eq!(split_factor(10), vec![10]);
        assert_eq!(split_factor(50), vec![10, 5]);
        assert_eq!(split_factor(25), vec![5, 5]);
        assert_eq!(split_factor(47), vec![47]);
        assert_eq!(split_factor(64), vec![8, 8]);
    }

    #[test]
    fn rates_and_tone_lands_right() {
        let cases = [
            (2.4e6, 240e3, 30e3, false),
            (2.4e6, 48e3, 10e3, false),
            (2.4e6, 96e3, -20e3, false),
            (2.048e6, 2e6, 300e3, true),
            (2.4e6, 44.1e3, 5e3, true),
            (48e3, 2.4e6, 7e3, true),
        ];
        for (fin, fout, f, frac) in cases {
            let mut r = Resampler::new(fin, fout);
            assert_eq!(r.has_fractional_stage(), frac, "{fin}->{fout}");
            let n = (fin * 0.1) as usize;
            let y = run(&mut r, &tone(f, fin, n), 4099);
            let want = n as f64 * fout / fin;
            assert!(
                (y.len() as f64 - want).abs() <= 2.0,
                "{fin}->{fout}: {} vs {want}",
                y.len()
            );
            let tail = &y[y.len() / 4..];
            let a = amp(tail, f, fout);
            assert!((a - 1.0).abs() < 0.02, "{fin}->{fout}: amplitude {a}");
            // Nothing much anywhere else.
            let other = amp(tail, f + fout * 0.1, fout);
            assert!(other < 0.01, "{fin}->{fout}: leak {other}");
        }
    }

    #[test]
    fn aliases_rejected() {
        for (fin, fout, f) in [
            (2.4e6, 48e3, 100e3),
            (2.4e6, 240e3, 300e3),
            (2.4e6, 44.1e3, 70e3),
        ] {
            let mut r = Resampler::new(fin, fout);
            let y = run(&mut r, &tone(f, fin, (fin * 0.05) as usize), 10_000);
            let p = crate::util::power_db(&y[y.len() / 2..]);
            assert!(p < -55.0, "{fin}->{fout} tone {f}: {p} dB");
        }
    }

    #[test]
    fn block_size_does_not_matter() {
        let x = tone(1234.0, 2.048e6, 100_000);
        let mut a = Resampler::new(2.048e6, 48e3);
        let mut b = Resampler::new(2.048e6, 48e3);
        let ya = run(&mut a, &x, 100_000);
        let yb = run(&mut b, &x, 333);
        assert_eq!(ya.len(), yb.len());
        for (p, q) in ya.iter().zip(&yb) {
            assert!((p - q).norm() < 1e-5);
        }
    }

    #[test]
    fn audio_resampler() {
        let mut r = AudioResampler::new(48e3, 44.1e3);
        let x: Vec<f32> = (0..48_000)
            .map(|i| (TAU * 1000.0 * i as f64 / 48e3).sin() as f32)
            .collect();
        let mut y = Vec::new();
        r.process(&x, &mut y);
        assert!((y.len() as i64 - 44_100).abs() <= 2);
        let tail = &y[10_000..];
        let mut acc = num_complex::Complex64::new(0.0, 0.0);
        for (i, v) in tail.iter().enumerate() {
            let ph = -TAU * 1000.0 * i as f64 / 44.1e3;
            acc += num_complex::Complex64::new(ph.cos(), ph.sin()) * *v as f64;
        }
        let a = 2.0 * acc.norm() / tail.len() as f64;
        assert!((a - 1.0).abs() < 0.02, "{a}");
    }

    #[test]
    fn trim_changes_the_ratio() {
        // 48 kHz to 48 kHz has no fractional stage unless it is asked for
        assert!(!AudioResampler::new(48e3, 48e3).set_trim(1.001));
        let x: Vec<f32> = (0..480_000)
            .map(|i| (TAU * 1000.0 * i as f64 / 48e3).sin() as f32)
            .collect();
        let mut y = Vec::new();
        for (trim, want) in [(1.0, 480_000i64), (1.001, 479_520), (0.999, 480_480)] {
            let mut r = AudioResampler::adjustable(48e3, 48e3);
            assert!(r.set_trim(trim));
            r.process(&x, &mut y);
            assert!((y.len() as i64 - want).abs() <= 2, "{trim}: {}", y.len());
            let peak = y[1000..].iter().fold(0.0f32, |m, v| m.max(v.abs()));
            assert!((peak - 1.0).abs() < 0.02, "{trim}: level {peak}");
        }
        let mut r = AudioResampler::adjustable(8e3, 48e3);
        r.set_trim(f64::NAN);
        r.process(&x[..8000], &mut y);
        assert!((y.len() as i64 - 48_000).abs() <= 2);
    }

    #[test]
    fn bad_input() {
        let mut r = Resampler::new(f64::NAN, 0.0);
        let mut out = Vec::new();
        r.process(&[Complex32::new(1.0, 2.0)], &mut out);
        assert_eq!(out.len(), 1);
        let mut r = Resampler::new(2.4e6, 48e3);
        let mut x = tone(1000.0, 2.4e6, 10_000);
        x[10] = Complex32::new(f32::NAN, f32::INFINITY);
        r.process(&x, &mut out);
        r.process(&[], &mut out);
        assert!(out.is_empty());
        r.process(&tone(1000.0, 2.4e6, 10_000), &mut out);
        assert!(out.iter().all(|v| v.re.is_finite() && v.im.is_finite()));
        let mut r = Resampler::new(1e9, 1.0);
        r.process(&tone(1.0, 1e9, 1000), &mut out);
    }
}
