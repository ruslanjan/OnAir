// SPDX-License-Identifier: GPL-3.0-or-later
//! Demodulators and audio helpers: FM, AM, SSB, de-emphasis, DC blocker,
//! AGC and squelch.

use crate::fir::{ComplexFir, lowpass_taps};
use crate::nco::Nco;
use crate::util::{Sample, finite_or, mean_power, one_pole_alpha, power_to_db};
use rusty_air_sdr_core::Complex32;
use std::f32::consts::PI;

/// De-emphasis time constant of Europe and most of the world (50 us).
pub const TAU_50US: f32 = 50e-6;
/// De-emphasis time constant of the Americas and Korea (75 us).
pub const TAU_75US: f32 = 75e-6;

/// FM quadrature discriminator. Output 1.0 means `+deviation` Hz.
#[derive(Debug, Clone)]
pub struct FmDemod {
    prev: Complex32,
    scale: f32,
}

impl FmDemod {
    /// Discriminator for `sample_rate`; an instantaneous offset of
    /// `deviation_hz` gives output 1.0.
    pub fn new(sample_rate: f32, deviation_hz: f32) -> Self {
        let fs = if sample_rate.is_finite() && sample_rate > 0.0 {
            sample_rate
        } else {
            1.0
        };
        let dev = if deviation_hz.is_finite() && deviation_hz > 0.0 {
            deviation_hz
        } else {
            fs / 4.0
        };
        FmDemod {
            prev: Complex32::default(),
            scale: fs / (2.0 * PI * dev),
        }
    }
    /// Demodulate one sample.
    #[inline]
    pub fn process_sample(&mut self, x: Complex32) -> f32 {
        if !x.finite() {
            self.prev = Complex32::default();
            return 0.0;
        }
        let d = x * self.prev.conj();
        self.prev = x;
        let y = d.im.atan2(d.re) * self.scale;
        finite_or(y, 0.0)
    }
    /// Demodulate a block into `out` (cleared first).
    pub fn process(&mut self, input: &[Complex32], out: &mut Vec<f32>) {
        out.clear();
        out.reserve(input.len());
        out.extend(input.iter().map(|&x| self.process_sample(x)));
    }
    /// Clear the state.
    pub fn reset(&mut self) {
        self.prev = Complex32::default();
    }
}

/// AM envelope detector with carrier (DC) removal. Output is normalised to the
/// carrier level: 100 % modulation gives +-1.
#[derive(Debug, Clone)]
pub struct AmDemod {
    carrier: f32,
    alpha: f32,
}

impl AmDemod {
    /// New detector; the carrier level follows with a 50 ms time constant.
    pub fn new(sample_rate: f32) -> Self {
        AmDemod {
            carrier: 0.0,
            alpha: one_pole_alpha(sample_rate, 0.05),
        }
    }
    /// Demodulate one sample.
    #[inline]
    pub fn process_sample(&mut self, x: Complex32) -> f32 {
        let env = x.norm();
        if !env.is_finite() {
            return 0.0;
        }
        if self.carrier <= 0.0 {
            self.carrier = env;
        } else {
            self.carrier += self.alpha * (env - self.carrier);
        }
        if !self.carrier.is_finite() {
            self.carrier = 0.0;
            return 0.0;
        }
        if self.carrier < 1e-12 {
            return 0.0;
        }
        ((env - self.carrier) / self.carrier).clamp(-2.0, 2.0)
    }
    /// Demodulate a block into `out` (cleared first).
    pub fn process(&mut self, input: &[Complex32], out: &mut Vec<f32>) {
        out.clear();
        out.reserve(input.len());
        out.extend(input.iter().map(|&x| self.process_sample(x)));
    }
    /// Carrier level (linear amplitude).
    pub fn carrier(&self) -> f32 {
        self.carrier
    }
    /// Clear the state.
    pub fn reset(&mut self) {
        self.carrier = 0.0;
    }
}

/// Sideband of [`SsbDemod`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sideband {
    /// Upper sideband: audio is above the carrier (positive frequencies).
    Upper,
    /// Lower sideband: audio is below the carrier.
    Lower,
}

/// SSB demodulator (Weaver method): shifts the wanted audio band to DC,
/// low-passes with real taps, shifts back and takes the real part.
/// Carrier (suppressed) is at DC of the input.
#[derive(Debug, Clone)]
pub struct SsbDemod {
    down: Nco,
    up: Nco,
    filter: ComplexFir,
}

impl SsbDemod {
    /// Demodulator passing `low_hz ..= high_hz` of audio (for example 300 .. 3000).
    pub fn new(sample_rate: f32, sideband: Sideband, low_hz: f32, high_hz: f32) -> Self {
        let fs = if sample_rate.is_finite() && sample_rate > 0.0 {
            sample_rate
        } else {
            48_000.0
        };
        let lo = finite_or(low_hz, 300.0).clamp(0.0, fs * 0.45);
        let hi = finite_or(high_hz, 3000.0).clamp(lo + 10.0, fs * 0.49);
        let centre = (lo + hi) / 2.0;
        let half = (hi - lo) / 2.0;
        let c = match sideband {
            Sideband::Upper => centre,
            Sideband::Lower => -centre,
        } as f64;
        let taps = lowpass_taps(half / fs, (250.0 / fs).max(0.002));
        SsbDemod {
            down: Nco::new(fs as f64, -c),
            up: Nco::new(fs as f64, c),
            filter: ComplexFir::new(taps),
        }
    }
    /// Demodulate one sample.
    #[inline]
    pub fn process_sample(&mut self, x: Complex32) -> f32 {
        let x = if x.finite() { x } else { Complex32::default() };
        let b = self.filter.process_sample(x * self.down.next_sample());
        (b * self.up.next_sample()).re
    }
    /// Demodulate a block into `out` (cleared first).
    pub fn process(&mut self, input: &[Complex32], out: &mut Vec<f32>) {
        out.clear();
        out.reserve(input.len());
        out.extend(input.iter().map(|&x| self.process_sample(x)));
    }
    /// Clear the filter state.
    pub fn reset(&mut self) {
        self.filter.reset();
    }
}

/// FM de-emphasis (one-pole low-pass with time constant `tau`).
#[derive(Debug, Clone)]
pub struct Deemphasis {
    alpha: f32,
    y: f32,
}

impl Deemphasis {
    /// New filter, for example `Deemphasis::new(48_000.0, TAU_50US)`.
    pub fn new(sample_rate: f32, tau_s: f32) -> Self {
        Deemphasis {
            alpha: one_pole_alpha(sample_rate, tau_s),
            y: 0.0,
        }
    }
    /// Filter one sample.
    #[inline]
    pub fn process_sample(&mut self, x: f32) -> f32 {
        self.y += self.alpha * (x - self.y);
        if !self.y.is_finite() {
            self.y = 0.0;
        }
        self.y
    }
    /// Filter a block in place.
    pub fn process_in_place(&mut self, buf: &mut [f32]) {
        buf.iter_mut().for_each(|x| *x = self.process_sample(*x));
    }
    /// Clear the state.
    pub fn reset(&mut self) {
        self.y = 0.0;
    }
}

/// DC blocker `y = x - x[-1] + r * y[-1]`, for `f32` or `Complex32`.
#[derive(Debug, Clone)]
pub struct DcBlocker<S: Sample = f32> {
    r: f32,
    x1: S,
    y1: S,
}

impl<S: Sample> DcBlocker<S> {
    /// DC blocker with a -3 dB corner near `cutoff_hz`.
    pub fn new(sample_rate: f32, cutoff_hz: f32) -> Self {
        let w = 2.0 * PI * cutoff_hz / sample_rate;
        let r = if w.is_finite() && w > 0.0 {
            (-w).exp().clamp(0.5, 0.999_999)
        } else {
            0.999
        };
        DcBlocker {
            r,
            x1: S::default(),
            y1: S::default(),
        }
    }
    /// Filter one sample.
    #[inline]
    pub fn process_sample(&mut self, x: S) -> S {
        if !x.finite() {
            self.reset();
            return S::default();
        }
        let y = x - self.x1 + self.y1 * self.r;
        self.x1 = x;
        self.y1 = if y.finite() { y } else { S::default() };
        self.y1
    }
    /// Filter a block in place.
    pub fn process_in_place(&mut self, buf: &mut [S]) {
        buf.iter_mut().for_each(|x| *x = self.process_sample(*x));
    }
    /// Clear the state.
    pub fn reset(&mut self) {
        self.x1 = S::default();
        self.y1 = S::default();
    }
}

/// Audio AGC: peak follower with fast attack and slow decay; output clipped to +-1.
#[derive(Debug, Clone)]
pub struct Agc {
    target: f32,
    max_gain: f32,
    attack: f32,
    decay: f32,
    peak: f32,
}

impl Agc {
    /// AGC that brings peaks to `target` (0 < target <= 1), with attack and
    /// decay time constants in seconds and a gain limit (linear).
    pub fn new(sample_rate: f32, target: f32, attack_s: f32, decay_s: f32, max_gain: f32) -> Self {
        Agc {
            target: finite_or(target, 0.5).clamp(1e-3, 1.0),
            max_gain: finite_or(max_gain, 1000.0).max(1.0),
            attack: one_pole_alpha(sample_rate, attack_s),
            decay: one_pole_alpha(sample_rate, decay_s),
            peak: 0.0,
        }
    }
    /// Voice defaults: target 0.5, 5 ms attack, 500 ms decay, up to 60 dB gain.
    pub fn audio(sample_rate: f32) -> Self {
        Self::new(sample_rate, 0.5, 0.005, 0.5, 1000.0)
    }
    /// Process one sample.
    #[inline]
    pub fn process_sample(&mut self, x: f32) -> f32 {
        if !x.is_finite() {
            return 0.0;
        }
        let a = x.abs();
        let k = if a > self.peak {
            self.attack
        } else {
            self.decay
        };
        self.peak += k * (a - self.peak);
        if !self.peak.is_finite() {
            self.peak = 0.0;
        }
        let gain = (self.target / self.peak.max(1e-12)).min(self.max_gain);
        (x * gain).clamp(-1.0, 1.0)
    }
    /// Process a block in place.
    pub fn process_in_place(&mut self, buf: &mut [f32]) {
        buf.iter_mut().for_each(|x| *x = self.process_sample(*x));
    }
    /// Current gain (linear).
    pub fn gain(&self) -> f32 {
        (self.target / self.peak.max(1e-12)).min(self.max_gain)
    }
    /// Clear the state.
    pub fn reset(&mut self) {
        self.peak = 0.0;
    }
}

/// Power squelch with hysteresis. Feed each channel block to [`Squelch::update`].
#[derive(Debug, Clone)]
pub struct Squelch {
    threshold_db: f32,
    hysteresis_db: f32,
    level_db: f32,
    open: bool,
}

impl Squelch {
    /// Squelch that opens above `threshold_db` (dBFS) and closes
    /// `hysteresis_db` below it.
    pub fn new(threshold_db: f32, hysteresis_db: f32) -> Self {
        Squelch {
            threshold_db: finite_or(threshold_db, -60.0),
            hysteresis_db: finite_or(hysteresis_db, 3.0).max(0.0),
            level_db: crate::util::FLOOR_DB,
            open: false,
        }
    }
    /// Change the threshold.
    pub fn set_threshold(&mut self, threshold_db: f32) {
        self.threshold_db = finite_or(threshold_db, self.threshold_db);
    }
    /// Threshold in dBFS.
    pub fn threshold(&self) -> f32 {
        self.threshold_db
    }
    /// Measure a block (smoothed) and return whether the squelch is open.
    pub fn update(&mut self, block: &[Complex32]) -> bool {
        if block.is_empty() {
            return self.open;
        }
        let db = power_to_db(mean_power(block));
        self.level_db = if self.level_db <= crate::util::FLOOR_DB {
            db
        } else {
            self.level_db + 0.3 * (db - self.level_db)
        };
        if self.open {
            if self.level_db < self.threshold_db - self.hysteresis_db {
                self.open = false;
            }
        } else if self.level_db >= self.threshold_db {
            self.open = true;
        }
        self.open
    }
    /// Smoothed level in dBFS.
    pub fn level_db(&self) -> f32 {
        self.level_db
    }
    /// True when open.
    pub fn is_open(&self) -> bool {
        self.open
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::goertzel::tone_amplitude;
    use std::f64::consts::TAU;

    #[test]
    fn fm_tone() {
        let fs = 48_000.0;
        let dev = 5000.0;
        let mut ph = 0.0f64;
        let x: Vec<Complex32> = (0..48_000)
            .map(|i| {
                let m = (TAU * 1000.0 * i as f64 / fs).sin();
                ph += TAU * dev * m / fs;
                Complex32::new(ph.cos() as f32, ph.sin() as f32) * 0.3
            })
            .collect();
        let mut d = FmDemod::new(fs as f32, dev as f32);
        let mut y = Vec::new();
        d.process(&x, &mut y);
        let a = tone_amplitude(&y[100..], fs as f32, 1000.0);
        assert!((a - 1.0).abs() < 0.02, "{a}");
        assert!(tone_amplitude(&y[100..], fs as f32, 3000.0) < 0.01);
        assert_eq!(d.process_sample(Complex32::new(f32::NAN, 0.0)), 0.0);
        assert!(d.process_sample(Complex32::new(1.0, 0.0)).is_finite());
    }

    #[test]
    fn am_tone() {
        let fs = 48_000.0;
        let x: Vec<Complex32> = (0..48_000)
            .map(|i| {
                let m = 1.0 + 0.5 * (TAU * 700.0 * i as f64 / fs).sin();
                Complex32::from_polar(0.1 * m as f32, 0.3 * i as f32)
            })
            .collect();
        let mut d = AmDemod::new(fs as f32);
        let mut y = Vec::new();
        d.process(&x, &mut y);
        let a = tone_amplitude(&y[10_000..], fs as f32, 700.0);
        assert!((a - 0.5).abs() < 0.03, "{a}");
    }

    #[test]
    fn ssb_sidebands() {
        let fs = 48_000.0f32;
        // Wanted USB tone at +1000 Hz, unwanted LSB tone at -1500 Hz.
        let x: Vec<Complex32> = (0..48_000)
            .map(|i| {
                let t = i as f64 / fs as f64;
                let a = TAU * 1000.0 * t;
                let b = -TAU * 1500.0 * t;
                Complex32::new((a.cos() + b.cos()) as f32, (a.sin() + b.sin()) as f32)
            })
            .collect();
        let mut usb = SsbDemod::new(fs, Sideband::Upper, 300.0, 3000.0);
        let mut lsb = SsbDemod::new(fs, Sideband::Lower, 300.0, 3000.0);
        let (mut u, mut l) = (Vec::new(), Vec::new());
        usb.process(&x, &mut u);
        lsb.process(&x, &mut l);
        assert!((tone_amplitude(&u[5000..], fs, 1000.0) - 1.0).abs() < 0.03);
        assert!(tone_amplitude(&u[5000..], fs, 1500.0) < 0.003);
        assert!((tone_amplitude(&l[5000..], fs, 1500.0) - 1.0).abs() < 0.03);
        assert!(tone_amplitude(&l[5000..], fs, 1000.0) < 0.003);
    }

    #[test]
    fn deemphasis_corner() {
        let fs = 48_000.0f32;
        let mut d = Deemphasis::new(fs, TAU_50US);
        let fc = 1.0 / (2.0 * PI * TAU_50US); // 3183 Hz
        let mut x: Vec<f32> = (0..48_000)
            .map(|i| (2.0 * PI * fc * i as f32 / fs).sin())
            .collect();
        d.process_in_place(&mut x);
        let a = tone_amplitude(&x[1000..], fs, fc);
        assert!((a - 0.707).abs() < 0.05, "{a}");
    }

    #[test]
    fn dc_blocker_and_agc() {
        let mut dc = DcBlocker::<f32>::new(48_000.0, 10.0);
        let mut x: Vec<f32> = (0..48_000)
            .map(|i| 0.5 + 0.1 * (i as f32 * 0.1).sin())
            .collect();
        dc.process_in_place(&mut x);
        let mean: f32 = x[40_000..].iter().sum::<f32>() / 8000.0;
        assert!(mean.abs() < 1e-3);
        let mut agc = Agc::audio(48_000.0);
        let mut y: Vec<f32> = (0..48_000).map(|i| 0.01 * (i as f32 * 0.1).sin()).collect();
        agc.process_in_place(&mut y);
        let peak = y[40_000..].iter().fold(0.0f32, |m, v| m.max(v.abs()));
        assert!((peak - 0.5).abs() < 0.05, "{peak}");
        assert_eq!(agc.process_sample(f32::NAN), 0.0);
        let mut c = DcBlocker::<Complex32>::new(f32::NAN, f32::NAN);
        assert_eq!(
            c.process_sample(Complex32::new(f32::NAN, 1.0)),
            Complex32::default()
        );
    }

    #[test]
    fn squelch_hysteresis() {
        let mut s = Squelch::new(-30.0, 5.0);
        assert!(!s.update(&[Complex32::new(0.001, 0.0); 100]));
        for _ in 0..10 {
            s.update(&[Complex32::new(0.1, 0.0); 100]); // -20 dB
        }
        assert!(s.is_open());
        for _ in 0..10 {
            s.update(&[Complex32::new(0.025, 0.0); 100]); // -32 dB: inside hysteresis
        }
        assert!(s.is_open());
        for _ in 0..10 {
            s.update(&[Complex32::new(0.001, 0.0); 100]);
        }
        assert!(!s.is_open());
        s.update(&[]);
    }
}
