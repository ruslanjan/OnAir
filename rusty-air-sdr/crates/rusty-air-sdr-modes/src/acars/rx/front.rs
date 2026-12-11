// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The AM detector: channel filter, 12 kHz, then the audio as the part of the signal in phase with its
//! carrier.
//!
//! An envelope detector also turns the noise that is 90 degrees from the carrier into audio noise, more
//! so the weaker the signal. Here the carrier is found first: the strongest line of a short spectrum gives
//! its frequency (a block starts with a bare carrier, and the carrier is the strongest line of an AM
//! signal throughout), a narrow filter around that line its phase. Both are taken from samples before and
//! after the one detected (the signal waits in a delay line), so the first bits of a block already have
//! a good carrier.

use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::{FirDecimator, fir, fixed_fft::Fft};

const RATE_IN: f32 = 48_000.0;
const RATE: f32 = 12_000.0;
/// Spectrum for the carrier frequency: 10.7 ms, a new one every 2.7 ms.
const FFT: usize = 128;
const HOP: usize = 32;
/// The carrier is looked for this far from the centre (Hz).
const SEARCH_HZ: f32 = 2_600.0;
/// Taps of the carrier filter (5 ms, about +-150 Hz).
const CAR: usize = 61;
const RING: usize = 256;

pub(super) struct Front {
    dec: FirDecimator<Complex32>,
    dec_out: Vec<Complex32>,
    fft: Fft,
    window: Vec<f32>,
    work: Vec<Complex32>,
    /// The last samples at 12 kHz.
    hist: [Complex32; RING],
    /// The same, turned by the carrier frequency (delayed by half a spectrum).
    mixed: [Complex32; RING],
    n: usize,
    freq: f32,
    phase: f32,
    car_taps: Vec<f32>,
}

impl Front {
    pub fn new() -> Self {
        let hann = |k: usize, n: usize| {
            0.5 - 0.5 * (std::f32::consts::TAU * (k as f32 + 0.5) / n as f32).cos()
        };
        let car: Vec<f32> = (0..CAR).map(|k| hann(k, CAR)).collect();
        let sum: f32 = car.iter().sum();
        Front {
            // +-3.6 kHz of audio around a carrier up to 1 kHz off pass untouched; nothing above 6 kHz is left to fold
            dec: FirDecimator::with_taps(
                4,
                fir::lowpass_taps(5_300.0 / RATE_IN, 1_400.0 / RATE_IN),
            ),
            dec_out: Vec::with_capacity(4),
            fft: Fft::new(FFT),
            window: (0..FFT).map(|k| hann(k, FFT)).collect(),
            work: vec![Complex32::default(); FFT],
            hist: [Complex32::default(); RING],
            mixed: [Complex32::default(); RING],
            n: 0,
            freq: 0.0,
            phase: 0.0,
            car_taps: car.iter().map(|t| t / sum).collect(),
        }
    }

    /// One input sample (48 kHz). Every fourth call gives an audio sample (12 kHz, the carrier taken out)
    /// and the carrier amplitude.
    pub fn push(&mut self, x: Complex32) -> Option<(f32, f32)> {
        self.dec.process(&[x], &mut self.dec_out);
        let y = *self.dec_out.first()?;
        self.hist[self.n % RING] = y;
        self.n += 1;
        if self.n.is_multiple_of(HOP) {
            self.find_carrier();
        }
        // the sample in the middle of the spectrum that gave the frequency
        let yd = self.hist[(self.n + RING - 1 - FFT / 2) % RING];
        self.phase = (self.phase - std::f32::consts::TAU * self.freq / RATE)
            .rem_euclid(std::f32::consts::TAU);
        let v = yd * Complex32::from_polar(1.0, self.phase);
        self.mixed[self.n % RING] = v;
        let mut c = Complex32::default();
        for (k, &t) in self.car_taps.iter().enumerate() {
            c += self.mixed[(self.n + RING - k) % RING] * t;
        }
        let mid = self.mixed[(self.n + RING - CAR / 2) % RING];
        let level = c.norm();
        if !(level.is_finite() && level > 0.0) {
            return Some((0.0, 0.0));
        }
        let a = (mid * c.conj()).re / level - level;
        Some((if a.is_finite() { a } else { 0.0 }, level))
    }

    /// The strongest line of the spectrum of the last samples is the carrier.
    fn find_carrier(&mut self) {
        for k in 0..FFT {
            self.work[k] = self.hist[(self.n + RING - FFT + k) % RING] * self.window[k];
        }
        self.fft.forward(&mut self.work);
        let bins = (SEARCH_HZ / RATE * FFT as f32) as i32;
        let power = |w: &[Complex32], b: i32| w[b.rem_euclid(FFT as i32) as usize].norm_sqr();
        let (mut best, mut top) = (0, -1.0f32);
        for b in -bins..=bins {
            let p = power(&self.work, b);
            if p.is_finite() && p > top {
                (best, top) = (b, p);
            }
        }
        if top <= 0.0 {
            return;
        }
        // between the bins: a parabola through the logarithms of the peak and its neighbours
        let l = |b: i32| power(&self.work, b).max(top * 1e-12).ln();
        let (a, m, c) = (l(best - 1), l(best), l(best + 1));
        let den = a - 2.0 * m + c;
        let frac = if den < -1e-9 {
            (0.5 * (a - c) / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        let f = (best as f32 + frac) * RATE / FFT as f32;
        // a carrier that is followed moves little from one spectrum to the next: smooth it
        self.freq = if (f - self.freq).abs() < 40.0 {
            self.freq + 0.3 * (f - self.freq)
        } else {
            f
        };
    }
}
