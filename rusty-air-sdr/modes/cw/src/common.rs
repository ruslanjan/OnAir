// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Shared pieces of the modes of this crate: the deterministic random source of the test signals, white noise,
//! a cached FFT, small text helpers and a test harness.

use rusty_air_sdr_core::{Complex32, Receiver, RxOutput, TextOut};
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

/// Input rate of the sideband modes: complex baseband centred on the dial (suppressed carrier) frequency, the upper
/// sideband audio at positive frequencies.
pub const RATE: f64 = 12_000.0;

/// Deterministic random numbers (SplitMix64) for the test signals and the tests.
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
    /// Uniform in [0, 1).
    pub fn uni(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    /// Standard normal.
    pub fn gauss(&mut self) -> f64 {
        let u = self.uni().max(1e-300);
        let v = self.uni();
        (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()
    }
    /// Below `n` (n > 0).
    pub fn below(&mut self, n: u64) -> u64 {
        self.next_u64() % n.max(1)
    }
}

/// Adds complex white noise of `sigma` per component.
pub fn add_noise(x: &mut [Complex32], sigma: f32, rng: &mut Rng) {
    if sigma <= 0.0 || !sigma.is_finite() {
        return;
    }
    for v in x {
        *v += Complex32::new(rng.gauss() as f32 * sigma, rng.gauss() as f32 * sigma);
    }
}

/// Noise sigma per component that puts a signal of power `p` at `snr_db` in `bw_hz` of a band sampled at `rate`.
pub fn sigma_for(p: f64, snr_db: f64, bw_hz: f64, rate: f64) -> f32 {
    // noise power in bw = 2 sigma^2 * bw / rate
    let n_bw = p / 10f64.powf(snr_db / 10.0);
    ((n_bw * rate / bw_hz / 2.0).max(0.0)).sqrt() as f32
}

/// A forward complex FFT of a fixed size.
#[derive(Clone)]
pub struct FftPlan {
    fft: Arc<dyn Fft<f32>>,
    scratch: Vec<Complex32>,
}

impl FftPlan {
    pub fn new(n: usize) -> FftPlan {
        let fft = FftPlanner::new().plan_fft_forward(n.max(1));
        let scratch = vec![Complex32::default(); fft.get_inplace_scratch_len()];
        FftPlan { fft, scratch }
    }
    pub fn inverse(n: usize) -> FftPlan {
        let fft = FftPlanner::new().plan_fft_inverse(n.max(1));
        let scratch = vec![Complex32::default(); fft.get_inplace_scratch_len()];
        FftPlan { fft, scratch }
    }
    pub fn len(&self) -> usize {
        self.fft.len()
    }
    pub fn is_empty(&self) -> bool {
        self.fft.len() == 0
    }
    /// In place; `buf` must be `len()` long (else nothing happens).
    pub fn run(&mut self, buf: &mut [Complex32]) {
        if buf.len() == self.fft.len() {
            self.fft.process_with_scratch(buf, &mut self.scratch);
        }
    }
}

impl std::fmt::Debug for FftPlan {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "FftPlan({})", self.fft.len())
    }
}

/// Hann window of `n` points (periodic).
pub fn hann(n: usize) -> Vec<f32> {
    (0..n)
        .map(|i| (0.5 - 0.5 * (std::f64::consts::TAU * i as f64 / n as f64).cos()) as f32)
        .collect()
}

/// A non-finite sample becomes 0.
#[inline]
pub fn clean(x: Complex32) -> Complex32 {
    if x.re.is_finite() && x.im.is_finite() && x.re.abs() < 1e15 && x.im.abs() < 1e15 {
        x
    } else {
        Complex32::default()
    }
}

/// Appends running text to `out`, merged with the last piece of the same channel.
pub fn push_text(out: &mut RxOutput, channel: &str, text: &str) {
    if text.is_empty() {
        return;
    }
    if let Some(t) = out.text.iter_mut().rev().find(|t| t.channel == channel) {
        t.text.push_str(text);
        return;
    }
    out.text.push(TextOut {
        channel: channel.to_owned(),
        text: text.to_owned(),
    });
}

/// Keeps the last `max` bytes of a string (at a character boundary).
pub fn keep_tail(s: &mut String, max: usize) {
    if s.len() > max {
        let mut cut = s.len() - max;
        while !s.is_char_boundary(cut) {
            cut += 1;
        }
        s.drain(..cut);
    }
}

/// 10 log10, floored.
pub fn db(p: f64) -> f64 {
    10.0 * (p.max(1e-30)).log10()
}

/// Test harness: everything a receiver put out over a run.
#[derive(Debug, Default)]
pub struct Collected {
    pub decodes: Vec<rusty_air_sdr_core::Decode>,
    pub text: Vec<(String, String)>,
    pub tables: Vec<rusty_air_sdr_core::TableOut>,
    pub images: usize,
}

impl Collected {
    /// The text of each channel, joined.
    pub fn channel_text(&self) -> Vec<(String, String)> {
        let mut v: Vec<(String, String)> = Vec::new();
        for (c, t) in &self.text {
            if let Some(e) = v.iter_mut().find(|(k, _)| k == c) {
                e.1.push_str(t);
            } else {
                v.push((c.clone(), t.clone()));
            }
        }
        v
    }
    pub fn all_text(&self) -> String {
        self.text.iter().map(|(_, t)| t.as_str()).collect()
    }
}

/// Feeds `x` to `rx` in blocks of `block` samples and collects the output.
pub fn feed_blocks(rx: &mut dyn Receiver, x: &[Complex32], block: usize, col: &mut Collected) {
    let mut out = RxOutput::default();
    for c in x.chunks(block.max(1)) {
        out.clear();
        rx.process(c, &mut out);
        col.decodes.append(&mut out.decodes);
        for t in out.text.drain(..) {
            col.text.push((t.channel, t.text));
        }
        col.tables.append(&mut out.tables);
        col.images += out.images.len();
    }
}

/// Samples from a generator.
pub fn generate(g: &mut dyn rusty_air_sdr_core::Generator, n: usize) -> Vec<Complex32> {
    let mut v = vec![Complex32::default(); n];
    for c in v.chunks_mut(4096) {
        g.generate(c);
    }
    v
}

/// Random, NaN, huge and empty input: the receiver must not panic.
pub fn abuse(rx: &mut dyn Receiver, rate: f64) {
    let mut rng = Rng::new(5);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let n = (rate * 3.0) as usize;
    let mut x: Vec<Complex32> = (0..n)
        .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
        .collect();
    rx.process(&x, &mut out);
    for (i, v) in x.iter_mut().enumerate() {
        *v = match i % 5 {
            0 => Complex32::new(f32::NAN, 0.0),
            1 => Complex32::new(f32::INFINITY, f32::NEG_INFINITY),
            2 => Complex32::new(1e30, -1e30),
            _ => Complex32::new(0.0, 0.0),
        };
    }
    rx.process(&x, &mut out);
    for _ in 0..50 {
        rx.process(&x[..1], &mut out);
    }
    let _ = rx.status();
    rx.reset();
    rx.process(&x[..100], &mut out);
}
