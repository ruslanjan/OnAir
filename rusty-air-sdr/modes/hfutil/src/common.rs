// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Shared pieces: input cleaning, the looping test-signal generator (frequency offset, clock offset, noise in 3 kHz),
//! output helpers and a test harness.

use rusty_air_sdr_core::{Complex32, Decode, ModeId, RxOutput, TextOut};
pub use rusty_air_sdr_mode_fldigi::common::{FftC, Rng};
use std::f64::consts::PI;

/// Complex input rate of the HF utility receivers (the C++ `hfu::kBaseRate`): the dial at 0 Hz, the audio at +f Hz.
pub const RATE24: f64 = 24_000.0;
/// Source rate asked of a radio.
pub const SRC_RATE: f64 = 2_400_000.0;
/// Most running text kept per receiver.
pub const TEXT_MAX: usize = 6000;

/// A non-finite or absurdly large sample becomes 0.
#[inline]
pub fn clean(x: Complex32) -> Complex32 {
    if x.re.is_finite() && x.im.is_finite() && x.re.abs() < 1e6 && x.im.abs() < 1e6 {
        x
    } else {
        Complex32::default()
    }
}

/// Mean |x|^2 of a block in dB (-200 for an empty block).
pub fn level_db(x: &[Complex32]) -> f32 {
    if x.is_empty() {
        return -200.0;
    }
    let p: f64 = x.iter().map(|v| clean(*v).norm_sqr() as f64).sum::<f64>() / x.len() as f64;
    (10.0 * (p + 1e-20).log10()) as f32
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

/// An event line as a `Decode`.
pub fn event_decode(mode: ModeId, text: &str) -> Decode {
    Decode::new(mode, text).field("event", text)
}

/// Bytes as two-digit hex.
pub fn hex(b: &[u8]) -> String {
    b.iter().map(|v| format!("{v:02X}")).collect()
}

/// Options of the looping test signal.
#[derive(Clone, Debug)]
pub struct LoopOpt {
    /// Output rate.
    pub rate: f64,
    /// Added to every frequency, Hz.
    pub cfo_hz: f64,
    /// Transmitter clock error, ppm (the signal is played this much faster).
    pub ppm: f64,
    /// Signal over noise in 3 kHz, dB (`None`: no noise).
    pub snr_db: Option<f64>,
    /// RMS amplitude of the signal where it is on.
    pub amp: f64,
    /// Silence after the burst before it repeats, s.
    pub gap_sec: f64,
    pub seed: u64,
}

impl Default for LoopOpt {
    fn default() -> Self {
        LoopOpt {
            rate: RATE24,
            cfo_hz: 0.0,
            ppm: 0.0,
            snr_db: Some(30.0),
            amp: 0.2,
            gap_sec: 0.5,
            seed: 1234,
        }
    }
}

/// A fixed burst of complex baseband played in a loop (as the C++ `HfuSynth`): linear interpolation for the clock
/// offset, a frequency offset, and white noise for an SNR in 3 kHz.
pub struct LoopGen {
    sig: Vec<Complex32>,
    pos: f64,
    step: f64,
    nco: f64,
    dnco: f64,
    sigma: f32,
    rng: Rng,
}

impl LoopGen {
    /// `burst` at `opt.rate`; scaled so that the mean power where it is not silent is `amp^2`.
    pub fn new(mut burst: Vec<Complex32>, opt: &LoopOpt) -> Self {
        let (mut p, mut n) = (0.0f64, 0usize);
        for v in &burst {
            let q = v.norm_sqr() as f64;
            if q > 1e-9 {
                p += q;
                n += 1;
            }
        }
        let p = if n > 0 { p / n as f64 } else { 1.0 };
        let g = (opt.amp / p.max(1e-12).sqrt()) as f32;
        for v in burst.iter_mut() {
            *v *= g;
        }
        burst.extend(std::iter::repeat_n(
            Complex32::default(),
            (opt.gap_sec.max(0.0) * opt.rate) as usize,
        ));
        if burst.is_empty() {
            burst.push(Complex32::default());
        }
        let sigma = opt
            .snr_db
            .map(|s| (opt.amp * opt.amp / 10f64.powf(s / 10.0) * opt.rate / 3000.0 / 2.0).sqrt())
            .unwrap_or(0.0) as f32;
        LoopGen {
            sig: burst,
            pos: 0.0,
            step: 1.0 + opt.ppm * 1e-6,
            nco: 0.0,
            dnco: 2.0 * PI * opt.cfo_hz / opt.rate,
            sigma,
            rng: Rng::new(opt.seed),
        }
    }

    /// Length of one loop in samples.
    pub fn period(&self) -> usize {
        self.sig.len()
    }

    pub fn generate(&mut self, out: &mut [Complex32]) {
        let n = self.sig.len();
        for o in out.iter_mut() {
            let k = self.pos as usize % n;
            let k2 = (k + 1) % n;
            let f = (self.pos - self.pos.floor()) as f32;
            let mut v = self.sig[k] * (1.0 - f) + self.sig[k2] * f;
            if self.dnco != 0.0 {
                v *= Complex32::new(self.nco.cos() as f32, self.nco.sin() as f32);
                self.nco = (self.nco + self.dnco) % (2.0 * PI);
            }
            if self.sigma > 0.0 {
                v += Complex32::new(
                    self.rng.gauss() as f32 * self.sigma,
                    self.rng.gauss() as f32 * self.sigma,
                );
            }
            *o = v;
            self.pos += self.step;
            if self.pos >= n as f64 {
                self.pos -= n as f64;
            }
        }
    }
}

#[cfg(test)]
pub mod testutil {
    //! Test harness: a generator into a receiver in blocks.
    use super::*;
    use rusty_air_sdr_core::{Generator, Receiver};

    pub struct Run {
        pub text: String,
        pub decodes: Vec<Decode>,
    }

    pub fn run(g: &mut dyn Generator, rx: &mut dyn Receiver, samples: usize, block: usize) -> Run {
        let mut r = Run {
            text: String::new(),
            decodes: Vec::new(),
        };
        let mut buf = vec![Complex32::default(); block.max(1)];
        let mut done = 0;
        let mut out = RxOutput::default();
        while done < samples {
            let n = block.max(1).min(samples - done);
            g.generate(&mut buf[..n]);
            out.clear();
            rx.process(&buf[..n], &mut out);
            for t in &out.text {
                if t.channel == "rx" {
                    r.text.push_str(&t.text);
                }
            }
            r.decodes.append(&mut out.decodes);
            done += n;
        }
        r
    }

    /// Noise, NaN, empty and huge input do not panic.
    pub fn abuse(rx: &mut dyn Receiver, rate: f64) {
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        let mut rng = Rng::new(9);
        let noise: Vec<Complex32> = (0..(rate * 3.0) as usize)
            .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
            .collect();
        rx.process(&noise, &mut out);
        rx.process(
            &vec![Complex32::new(f32::NAN, f32::INFINITY); 5000],
            &mut out,
        );
        rx.process(&vec![Complex32::new(1e30, -1e30); 5000], &mut out);
        rx.process(&vec![Complex32::new(1.0, 0.0); 30_000], &mut out);
        for _ in 0..200 {
            rx.process(&noise[..1], &mut out);
        }
        let _ = rx.status();
        rx.reset();
        rx.process(&noise[..1000], &mut out);
    }
}
