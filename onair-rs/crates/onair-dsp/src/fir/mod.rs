// SPDX-License-Identifier: GPL-3.0-or-later
//! Windowed-sinc FIR design and streaming FIR filters.
//!
//! All frequencies here are normalised: cycles per sample, 0 ..= 0.5.

use crate::util::Sample;
use onair_core::Complex32;
use std::f64::consts::PI;

/// The most taps that a design function returns.
pub const MAX_TAPS: usize = 8191;

/// The window of a windowed-sinc design.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Window {
    /// Kaiser window with this stop-band attenuation in dB (20 ..= 140).
    Kaiser { atten_db: f32 },
    /// Blackman window (about 74 dB stop band, fixed).
    Blackman,
}

impl Default for Window {
    fn default() -> Self {
        Window::Kaiser { atten_db: 70.0 }
    }
}

/// Low-pass taps with a Kaiser window, 70 dB stop band, unity DC gain.
///
/// `cutoff` is the -6 dB point and `transition` the full transition width,
/// both normalised to the sample rate. The pass band ends at
/// `cutoff - transition / 2`, the stop band starts at `cutoff + transition / 2`.
pub fn lowpass_taps(cutoff: f32, transition: f32) -> Vec<f32> {
    lowpass_taps_with(cutoff, transition, Window::default())
}

/// Number of taps (odd) a design needs for this transition width and window.
pub fn taps_needed(transition: f32, window: Window) -> usize {
    let tw = sane_transition(transition) as f64;
    let n = match window {
        Window::Kaiser { atten_db } => {
            let a = sane_atten(atten_db) as f64;
            ((a - 8.0) / (2.285 * 2.0 * PI * tw)).ceil() + 1.0
        }
        Window::Blackman => (5.5 / tw).ceil(),
    };
    let n = (n as usize).clamp(3, MAX_TAPS);
    n | 1
}

/// Low-pass taps with the given window, unity DC gain. See [`lowpass_taps`].
pub fn lowpass_taps_with(cutoff: f32, transition: f32, window: Window) -> Vec<f32> {
    let n = taps_needed(transition, window);
    design_lowpass(sane_cutoff(cutoff) as f64, n, window, 1.0)
}

/// Real band-pass taps for `low ..= high` (normalised), unity gain at the centre.
pub fn bandpass_taps(low: f32, high: f32, transition: f32) -> Vec<f32> {
    let (low, high) = order(low, high);
    let half = ((high - low) / 2.0).max(1e-6);
    let centre = ((low + high) / 2.0) as f64;
    let lp = lowpass_taps(half, transition);
    let m = (lp.len() - 1) as f64 / 2.0;
    lp.iter()
        .enumerate()
        .map(|(i, &h)| (h as f64 * 2.0 * (2.0 * PI * centre * (i as f64 - m)).cos()) as f32)
        .collect()
}

/// Complex band-pass taps that pass only `low ..= high` (normalised, may be
/// negative: -0.5 ..= 0.5), unity gain. Used for SSB and one-sided filters.
pub fn complex_bandpass_taps(low: f32, high: f32, transition: f32) -> Vec<Complex32> {
    let (low, high) = order(low.clamp(-0.5, 0.5), high.clamp(-0.5, 0.5));
    let half = ((high - low) / 2.0).max(1e-6);
    let centre = ((low + high) / 2.0) as f64;
    let lp = lowpass_taps(half, transition);
    let m = (lp.len() - 1) as f64 / 2.0;
    lp.iter()
        .enumerate()
        .map(|(i, &h)| {
            let ph = 2.0 * PI * centre * (i as f64 - m);
            Complex32::new((h as f64 * ph.cos()) as f32, (h as f64 * ph.sin()) as f32)
        })
        .collect()
}

/// Frequency response magnitude (linear) of real taps at normalised frequency `f`.
pub fn response(taps: &[f32], f: f32) -> f32 {
    let w = 2.0 * PI * f as f64;
    let (mut re, mut im) = (0.0f64, 0.0f64);
    for (i, &h) in taps.iter().enumerate() {
        re += h as f64 * (w * i as f64).cos();
        im -= h as f64 * (w * i as f64).sin();
    }
    (re.hypot(im)) as f32
}

fn order(a: f32, b: f32) -> (f32, f32) {
    let a = if a.is_finite() { a } else { 0.0 };
    let b = if b.is_finite() { b } else { 0.0 };
    if a <= b { (a, b) } else { (b, a) }
}

fn sane_cutoff(c: f32) -> f32 {
    if c.is_finite() {
        c.clamp(1e-6, 0.5)
    } else {
        0.25
    }
}

fn sane_transition(t: f32) -> f32 {
    if t.is_finite() {
        t.clamp(1e-4, 0.5)
    } else {
        0.05
    }
}

fn sane_atten(a: f32) -> f32 {
    if a.is_finite() {
        a.clamp(20.0, 140.0)
    } else {
        70.0
    }
}

fn bessel_i0(x: f64) -> f64 {
    let mut sum = 1.0;
    let mut term = 1.0;
    let q = x * x / 4.0;
    for k in 1..200 {
        term *= q / (k as f64 * k as f64);
        sum += term;
        if term < sum * 1e-16 {
            break;
        }
    }
    sum
}

fn kaiser_beta(a: f64) -> f64 {
    if a > 50.0 {
        0.1102 * (a - 8.7)
    } else if a >= 21.0 {
        0.5842 * (a - 21.0).powf(0.4) + 0.07886 * (a - 21.0)
    } else {
        0.0
    }
}

/// Windowed-sinc low-pass of exactly `n` taps; the taps sum to `gain`.
pub(crate) fn design_lowpass(cutoff: f64, n: usize, window: Window, gain: f64) -> Vec<f32> {
    let n = n.max(1);
    let m = (n - 1) as f64 / 2.0;
    let beta = match window {
        Window::Kaiser { atten_db } => kaiser_beta(sane_atten(atten_db) as f64),
        Window::Blackman => 0.0,
    };
    let i0b = bessel_i0(beta);
    let mut h: Vec<f64> = (0..n)
        .map(|i| {
            let t = i as f64 - m;
            let sinc = if t == 0.0 {
                2.0 * cutoff
            } else {
                (2.0 * PI * cutoff * t).sin() / (PI * t)
            };
            let w = if n == 1 {
                1.0
            } else {
                match window {
                    Window::Kaiser { .. } => {
                        let r = t / m;
                        bessel_i0(beta * (1.0 - r * r).max(0.0).sqrt()) / i0b
                    }
                    Window::Blackman => {
                        let x = 2.0 * PI * i as f64 / (n - 1) as f64;
                        0.42 - 0.5 * x.cos() + 0.08 * (2.0 * x).cos()
                    }
                }
            };
            sinc * w
        })
        .collect();
    let sum: f64 = h.iter().sum();
    if sum.abs() > 1e-12 {
        h.iter_mut().for_each(|v| *v *= gain / sum);
    }
    h.into_iter().map(|v| v as f32).collect()
}

/// Delay line stored twice so that the newest `n` samples are contiguous.
#[derive(Debug, Clone)]
struct DelayLine<S> {
    buf: Vec<S>,
    pos: usize,
    n: usize,
}

impl<S: Sample> DelayLine<S> {
    fn new(n: usize) -> Self {
        let n = n.max(1);
        DelayLine {
            buf: vec![S::default(); 2 * n],
            pos: 0,
            n,
        }
    }
    #[inline]
    fn push(&mut self, x: S) {
        self.pos = if self.pos == 0 {
            self.n - 1
        } else {
            self.pos - 1
        };
        self.buf[self.pos] = x;
        self.buf[self.pos + self.n] = x;
    }
    /// Newest sample first.
    #[inline]
    fn window(&self) -> &[S] {
        &self.buf[self.pos..self.pos + self.n]
    }
    fn reset(&mut self) {
        self.buf.iter_mut().for_each(|v| *v = S::default());
        self.pos = 0;
    }
}

#[inline]
fn dot<S: Sample>(w: &[S], taps: &[f32]) -> S {
    let mut acc = S::default();
    for (&x, &h) in w.iter().zip(taps) {
        acc += x * h;
    }
    acc
}

/// FIR filter with real taps over samples of type `S` (`f32` or `Complex32`).
#[derive(Debug, Clone)]
pub struct Fir<S: Sample = f32> {
    taps: Vec<f32>,
    line: DelayLine<S>,
}

/// FIR filter over real samples.
pub type RealFir = Fir<f32>;
/// FIR filter with real taps over complex samples.
pub type ComplexFir = Fir<Complex32>;

impl<S: Sample> Fir<S> {
    /// New filter. Empty or non-finite taps become a pass-through.
    pub fn new(taps: Vec<f32>) -> Self {
        let taps = if taps.is_empty() || taps.iter().any(|t| !t.is_finite()) {
            vec![1.0]
        } else {
            taps
        };
        let line = DelayLine::new(taps.len());
        Fir { taps, line }
    }
    /// The taps.
    pub fn taps(&self) -> &[f32] {
        &self.taps
    }
    /// Group delay in samples ((taps - 1) / 2 for symmetric taps).
    pub fn delay(&self) -> f32 {
        (self.taps.len() - 1) as f32 / 2.0
    }
    /// Filter one sample.
    #[inline]
    pub fn process_sample(&mut self, x: S) -> S {
        self.line.push(if x.finite() { x } else { S::default() });
        let y = dot(self.line.window(), &self.taps);
        if y.finite() {
            y
        } else {
            self.line.reset();
            S::default()
        }
    }
    /// Filter a block into `out` (cleared first).
    pub fn process(&mut self, input: &[S], out: &mut Vec<S>) {
        out.clear();
        out.reserve(input.len());
        out.extend(input.iter().map(|&x| self.process_sample(x)));
    }
    /// Filter a block in place.
    pub fn process_in_place(&mut self, buf: &mut [S]) {
        buf.iter_mut().for_each(|x| *x = self.process_sample(*x));
    }
    /// Clear the state.
    pub fn reset(&mut self) {
        self.line.reset();
    }
}

/// FIR filter with complex taps over complex samples (for example
/// [`complex_bandpass_taps`]).
#[derive(Debug, Clone)]
pub struct ComplexTapFir {
    taps: Vec<Complex32>,
    line: DelayLine<Complex32>,
}

impl ComplexTapFir {
    /// New filter. Empty or non-finite taps become a pass-through.
    pub fn new(taps: Vec<Complex32>) -> Self {
        let taps = if taps.is_empty() || taps.iter().any(|t| !t.finite()) {
            vec![Complex32::new(1.0, 0.0)]
        } else {
            taps
        };
        let line = DelayLine::new(taps.len());
        ComplexTapFir { taps, line }
    }
    /// Filter one sample.
    #[inline]
    pub fn process_sample(&mut self, x: Complex32) -> Complex32 {
        self.line
            .push(if x.finite() { x } else { Complex32::default() });
        let mut acc = Complex32::default();
        for (&s, &h) in self.line.window().iter().zip(&self.taps) {
            acc += s * h;
        }
        if acc.finite() {
            acc
        } else {
            self.line.reset();
            Complex32::default()
        }
    }
    /// Filter a block into `out` (cleared first).
    pub fn process(&mut self, input: &[Complex32], out: &mut Vec<Complex32>) {
        out.clear();
        out.reserve(input.len());
        out.extend(input.iter().map(|&x| self.process_sample(x)));
    }
    /// Filter a block in place.
    pub fn process_in_place(&mut self, buf: &mut [Complex32]) {
        buf.iter_mut().for_each(|x| *x = self.process_sample(*x));
    }
    /// Clear the state.
    pub fn reset(&mut self) {
        self.line.reset();
    }
}

/// FIR low-pass and integer decimator: one output per `factor` inputs; only the
/// kept outputs are computed.
#[derive(Debug, Clone)]
pub struct FirDecimator<S: Sample = Complex32> {
    taps: Vec<f32>,
    line: DelayLine<S>,
    factor: usize,
    count: usize,
}

impl<S: Sample> FirDecimator<S> {
    /// Decimator with its own anti-alias filter: keeps `passband` (0 < p < 1,
    /// fraction of the output Nyquist band, for example 0.8) and rejects
    /// aliases by 70 dB.
    pub fn new(factor: usize, passband: f32) -> Self {
        let factor = factor.max(1);
        let p = if passband.is_finite() {
            passband.clamp(0.05, 0.98)
        } else {
            0.8
        };
        let m = factor as f32;
        // Pass to p * fs_out / 2, stop at fs_out - p * fs_out / 2 (aliases land outside the pass band).
        let cutoff = 0.5 / m;
        let transition = (1.0 - p) / m;
        let taps = if factor == 1 {
            vec![1.0]
        } else {
            lowpass_taps(cutoff, transition)
        };
        Self::with_taps(factor, taps)
    }
    /// Decimator with given taps.
    pub fn with_taps(factor: usize, taps: Vec<f32>) -> Self {
        let taps = if taps.is_empty() || taps.iter().any(|t| !t.is_finite()) {
            vec![1.0]
        } else {
            taps
        };
        let line = DelayLine::new(taps.len());
        FirDecimator {
            taps,
            line,
            factor: factor.max(1),
            count: 0,
        }
    }
    /// Decimation factor.
    pub fn factor(&self) -> usize {
        self.factor
    }
    /// Number of taps.
    pub fn len(&self) -> usize {
        self.taps.len()
    }
    /// Always false (a decimator has at least one tap).
    pub fn is_empty(&self) -> bool {
        self.taps.is_empty()
    }
    /// Decimate a block into `out` (cleared first). Phase is kept across blocks.
    pub fn process(&mut self, input: &[S], out: &mut Vec<S>) {
        out.clear();
        out.reserve(input.len() / self.factor + 1);
        for &x in input {
            self.line.push(if x.finite() { x } else { S::default() });
            self.count += 1;
            if self.count >= self.factor {
                self.count = 0;
                let y = dot(self.line.window(), &self.taps);
                if y.finite() {
                    out.push(y);
                } else {
                    self.line.reset();
                    out.push(S::default());
                }
            }
        }
    }
    /// Clear the state.
    pub fn reset(&mut self) {
        self.line.reset();
        self.count = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn db(x: f32) -> f32 {
        20.0 * x.max(1e-12).log10()
    }

    #[test]
    fn lowpass_response() {
        let taps = lowpass_taps(0.1, 0.05);
        assert!(taps.len() % 2 == 1);
        assert!(db(response(&taps, 0.0)).abs() < 0.05);
        assert!(db(response(&taps, 0.07)).abs() < 0.1);
        assert!((db(response(&taps, 0.1)) + 6.0).abs() < 0.5);
        for f in [0.13, 0.2, 0.3, 0.45] {
            assert!(
                db(response(&taps, f)) < -65.0,
                "f={f} {}",
                db(response(&taps, f))
            );
        }
        let b = lowpass_taps_with(0.1, 0.05, Window::Blackman);
        assert!(db(response(&b, 0.02)).abs() < 0.1);
        assert!(db(response(&b, 0.2)) < -60.0);
    }

    #[test]
    fn bandpass_response() {
        let t = bandpass_taps(0.1, 0.2, 0.02);
        assert!(db(response(&t, 0.15)).abs() < 0.2);
        assert!(db(response(&t, 0.02)) < -60.0);
        assert!(db(response(&t, 0.3)) < -60.0);
    }

    #[test]
    fn bad_design_input() {
        assert!(!lowpass_taps(f32::NAN, f32::NAN).is_empty());
        assert!(lowpass_taps(0.1, 0.0).len() <= MAX_TAPS);
        assert!(lowpass_taps(-1.0, 9.0).iter().all(|t| t.is_finite()));
    }

    #[test]
    fn complex_bandpass_one_sided() {
        let taps = complex_bandpass_taps(0.02, 0.1, 0.02);
        let mut f = ComplexTapFir::new(taps);
        let mut tone = |fr: f32| -> f32 {
            let mut p = 0.0;
            let n = 4000;
            for i in 0..n {
                let ph = 2.0 * std::f32::consts::PI * fr * i as f32;
                let y = f.process_sample(Complex32::new(ph.cos(), ph.sin()));
                if i > 1000 {
                    p += y.norm_sqr();
                }
            }
            p / (n - 1001) as f32
        };
        assert!((tone(0.06) - 1.0).abs() < 0.02);
        assert!(tone(-0.06) < 1e-5);
    }

    #[test]
    fn fir_streaming_and_nan() {
        let taps = lowpass_taps(0.2, 0.1);
        let x: Vec<f32> = (0..1000)
            .map(|i| ((i * 7919) % 101) as f32 / 50.0 - 1.0)
            .collect();
        let mut a = RealFir::new(taps.clone());
        let mut whole = Vec::new();
        a.process(&x, &mut whole);
        let mut b = RealFir::new(taps);
        let mut parts = Vec::new();
        let mut tmp = Vec::new();
        for c in x.chunks(37) {
            b.process(c, &mut tmp);
            parts.extend_from_slice(&tmp);
        }
        assert_eq!(whole, parts);
        let mut nan = vec![f32::NAN, f32::INFINITY, 1.0, 0.5];
        b.process_in_place(&mut nan);
        assert!(nan.iter().all(|v| v.is_finite()));
        b.process(&[], &mut tmp);
        assert!(tmp.is_empty());
    }

    #[test]
    fn decimator() {
        let mut d = FirDecimator::<Complex32>::new(10, 0.8);
        let x: Vec<Complex32> = (0..10_000)
            .map(|i| {
                let ph = 2.0 * std::f32::consts::PI * 0.01 * i as f32;
                Complex32::new(ph.cos(), ph.sin())
            })
            .collect();
        let mut out = Vec::new();
        let mut all = Vec::new();
        for c in x.chunks(333) {
            d.process(c, &mut out);
            all.extend_from_slice(&out);
        }
        assert_eq!(all.len(), 1000);
        // Tone at 0.1 of the output rate keeps unit amplitude.
        for y in &all[100..] {
            assert!((y.norm() - 1.0).abs() < 0.01);
        }
    }
}
