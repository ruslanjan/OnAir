// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The narrow-FM voice path of one marine VHF channel (port of ChannelRx in core/src/marinevhf/marinevhf_rx.cpp):
//! discriminator (+-5 kHz deviation = full scale), 300 - 3000 Hz voice band, optional 6 dB/octave de-emphasis
//! (750 us), and a quieting squelch: the discriminator's noise from 5.5 kHz up against the voice band, high in noise
//! and low in a real signal, so a weak and a strong signal open at the same quality. The squelch is decided per
//! 10 ms block; the audio runs 30 ms late so the first syllable is not cut, and stays open 150 ms after the signal.
//! Each transmission (squelch open until it has been shut for a second) is reported with its length and level.
//!
//! Input: 48 kHz complex, the channel centred; it is filtered to +-6 kHz here.

use rusty_air_sdr_core::Complex32;
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const RATE: f64 = 48_000.0;
const BLOCK: usize = 480;
const LOOK_BLOCKS: usize = 3;
const HANG_BLOCKS: i32 = 15;
const DEV_HZ: f64 = 5000.0;
const DEEMPH_TAU: f64 = 750e-6;
const DEEMPH_GAIN: f64 = 4.8;
/// A call ends when the squelch has been shut this long.
const CALL_HANG_SEC: f64 = 1.0;

/// Second order filter (RBJ cookbook), double precision.
#[derive(Debug, Clone, Copy, Default)]
struct Biquad {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    z1: f64,
    z2: f64,
}

impl Biquad {
    fn new(high: bool, fc: f64, fs: f64, q: f64) -> Biquad {
        let w = 2.0 * PI * fc / fs;
        let (al, c) = (w.sin() / (2.0 * q), w.cos());
        let a0 = 1.0 + al;
        let (b0, b1) = if high {
            ((1.0 + c) / 2.0 / a0, -(1.0 + c) / a0)
        } else {
            ((1.0 - c) / 2.0 / a0, (1.0 - c) / a0)
        };
        Biquad {
            b0,
            b1,
            b2: b0,
            a1: -2.0 * c / a0,
            a2: (1.0 - al) / a0,
            z1: 0.0,
            z2: 0.0,
        }
    }
    fn run(&mut self, x: f64) -> f64 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        if !y.is_finite() {
            self.z1 = 0.0;
            self.z2 = 0.0;
            return 0.0;
        }
        y
    }
}

/// One transmission.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Call {
    /// Start and end, seconds of signal since the channel began.
    pub start: f64,
    pub end: f64,
    pub peak_db: f64,
    pub mean_db: f64,
}

impl Call {
    pub fn duration(&self) -> f64 {
        (self.end - self.start).max(0.0)
    }
}

#[derive(Debug, Clone)]
struct OpenCall {
    call: Call,
    last_active: f64,
    sum: f64,
    n: u64,
}

/// The voice receiver of one channel.
#[derive(Debug, Clone)]
pub struct NfmChannel {
    /// 0 (opens at the weakest) .. 100 (needs a clean signal).
    pub squelch: i32,
    pub deemphasis: bool,
    chan: rusty_air_sdr_dsp::Fir<Complex32>,
    chan_out: Vec<Complex32>,
    hp300: Biquad,
    lp3k: Biquad,
    hp55: Biquad,
    a_de: f64,
    de: f64,
    prev: Complex32,
    blk: [f32; BLOCK],
    nb: usize,
    pw: f64,
    plo: f64,
    phi: f64,
    qlo: f64,
    qhi: f64,
    init: bool,
    open: bool,
    above: i32,
    hang: i32,
    blocks: u64,
    queue: VecDeque<([f32; BLOCK], bool)>,
    level_db: f64,
    quiet_db: f64,
    call: Option<OpenCall>,
    /// Finished transmissions since the last take.
    pub calls: Vec<Call>,
}

impl Default for NfmChannel {
    fn default() -> Self {
        Self::new()
    }
}

impl NfmChannel {
    pub fn new() -> NfmChannel {
        NfmChannel {
            squelch: 50,
            deemphasis: true,
            chan: rusty_air_sdr_dsp::Fir::new(rusty_air_sdr_dsp::fir::lowpass_taps(
                6000.0 / RATE as f32,
                2500.0 / RATE as f32,
            )),
            chan_out: Vec::new(),
            hp300: Biquad::new(true, 300.0, RATE, std::f64::consts::FRAC_1_SQRT_2),
            lp3k: Biquad::new(false, 3000.0, RATE, std::f64::consts::FRAC_1_SQRT_2),
            hp55: Biquad::new(true, 5500.0, RATE, std::f64::consts::FRAC_1_SQRT_2),
            a_de: 1.0 - (-1.0 / (RATE * DEEMPH_TAU)).exp(),
            de: 0.0,
            prev: Complex32::new(1.0, 0.0),
            blk: [0.0; BLOCK],
            nb: 0,
            pw: 0.0,
            plo: 0.0,
            phi: 0.0,
            qlo: 0.0,
            qhi: 0.0,
            init: false,
            open: false,
            above: 0,
            hang: 0,
            blocks: 0,
            queue: VecDeque::new(),
            level_db: -200.0,
            quiet_db: -20.0,
            call: None,
            calls: Vec::new(),
        }
    }

    pub fn is_open(&self) -> bool {
        self.open
    }
    /// Channel power of the last block, dB.
    pub fn level_db(&self) -> f64 {
        self.level_db
    }
    /// The quieting: voice band over noise band, dB (about -2 for noise alone, +10 for a clean voice).
    pub fn quiet_db(&self) -> f64 {
        self.quiet_db
    }
    /// Seconds of signal processed.
    pub fn time(&self) -> f64 {
        self.blocks as f64 * BLOCK as f64 / RATE
    }
    /// True while a transmission is going on (including its hang time).
    pub fn in_call(&self) -> bool {
        self.call.is_some()
    }
    /// Start of the transmission going on, seconds.
    pub fn call_start(&self) -> Option<f64> {
        self.call.as_ref().map(|c| c.call.start)
    }

    /// Samples in, the gated audio (silence while shut, 30 ms late) appended to `audio`.
    pub fn process(&mut self, x: &[Complex32], audio: &mut Vec<f32>) {
        let mut buf = std::mem::take(&mut self.chan_out);
        buf.clear();
        buf.extend(x.iter().map(|s| {
            if s.re.is_finite() && s.im.is_finite() {
                *s
            } else {
                Complex32::default()
            }
        }));
        self.chan.process_in_place(&mut buf);
        for &s in &buf {
            let s = if s.re.is_finite() && s.im.is_finite() {
                s
            } else {
                Complex32::default()
            };
            self.pw += f64::from(s.norm_sqr());
            let d = s * self.prev.conj();
            self.prev = s;
            let f = f64::from(d.im).atan2(f64::from(d.re)) * (RATE / (2.0 * PI));
            let v = f / DEV_HZ;
            let lo = self.lp3k.run(self.hp300.run(v));
            let hi = self.hp55.run(v);
            self.plo += lo * lo;
            self.phi += hi * hi;
            self.de += self.a_de * (lo - self.de);
            let a = if self.deemphasis {
                self.de * DEEMPH_GAIN
            } else {
                lo
            } * 0.5;
            self.blk[self.nb] = a.clamp(-1.0, 1.0) as f32;
            self.nb += 1;
            if self.nb == BLOCK {
                self.block(audio);
                self.nb = 0;
                self.pw = 0.0;
                self.plo = 0.0;
                self.phi = 0.0;
            }
        }
        self.chan_out = buf;
    }

    fn block(&mut self, audio: &mut Vec<f32>) {
        let lvl = 10.0 * (self.pw / BLOCK as f64 + 1e-20).log10();
        let (lo, hi) = (self.plo / BLOCK as f64, self.phi / BLOCK as f64);
        if !self.init {
            self.qlo = lo;
            self.qhi = hi;
            self.init = true;
        } else {
            self.qlo += 0.4 * (lo - self.qlo);
            self.qhi += 0.4 * (hi - self.qhi);
        }
        let quiet = 10.0 * ((self.qlo + 1e-7) / (self.qhi + 1e-7)).log10();
        // through the +-6 kHz channel filter noise alone measures -3 .. -1.5 dB, a voice at 10 dB CNR about +2 dB
        let thr = -5.0 + 0.1 * f64::from(self.squelch.clamp(0, 100));
        let mut rose = false;
        if !self.open {
            if quiet > thr {
                self.above += 1;
                if self.above >= 2 {
                    self.open = true;
                    rose = true;
                    self.hang = HANG_BLOCKS;
                }
            } else {
                self.above = 0;
            }
        } else if quiet > thr - 1.0 {
            self.hang = HANG_BLOCKS;
        } else {
            self.hang -= 1;
            if self.hang <= 0 {
                self.open = false;
                self.above = 0;
            }
        }
        self.blocks += 1;
        self.level_db = lvl;
        self.quiet_db = quiet;
        let t = self.time();
        // the call log
        if self.open {
            let c = self.call.get_or_insert(OpenCall {
                call: Call {
                    start: t,
                    end: t,
                    peak_db: lvl,
                    mean_db: lvl,
                },
                last_active: t,
                sum: 0.0,
                n: 0,
            });
            c.last_active = t;
            c.call.end = t;
            c.call.peak_db = c.call.peak_db.max(lvl);
            c.sum += lvl;
            c.n += 1;
            c.call.mean_db = c.sum / c.n as f64;
        } else if let Some(c) = self.call.take_if(|c| t - c.last_active >= CALL_HANG_SEC) {
            self.calls.push(c.call);
        }
        // the delayed, gated audio
        if rose {
            for q in self.queue.iter_mut() {
                q.1 = true;
            }
        }
        self.queue.push_back((self.blk, self.open));
        if self.queue.len() > LOOK_BLOCKS
            && let Some((a, gate)) = self.queue.pop_front()
        {
            if gate {
                audio.extend_from_slice(&a);
            } else {
                audio.extend(std::iter::repeat_n(0.0, BLOCK));
            }
        }
    }
}

/// FM test audio of a voice-like signal: three tones under a syllable-rate envelope (as the C++ ATIS test signal).
#[derive(Debug, Clone, Default)]
pub struct VoiceLike {
    t: f64,
    ph: [f64; 3],
}

impl VoiceLike {
    /// The next sample, -1 .. 1, at `rate`.
    pub fn next(&mut self, rate: f64) -> f64 {
        let dt = 1.0 / rate;
        self.t += dt;
        let env = 0.5 + 0.5 * (2.0 * PI * 3.5 * self.t).sin();
        let f = [420.0, 870.0, 1550.0];
        let g = [0.5, 0.3, 0.15];
        let mut s = 0.0;
        for k in 0..3 {
            self.ph[k] = (self.ph[k] + 2.0 * PI * f[k] * dt) % (2.0 * PI);
            s += self.ph[k].sin() * g[k];
        }
        0.7 * env * s
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::{Rng, add_noise, sigma_for};

    fn fm(n: usize, dev: f64) -> Vec<Complex32> {
        let mut v = VoiceLike::default();
        let mut ph = 0.0f64;
        (0..n)
            .map(|_| {
                ph = (ph + 2.0 * PI * dev * v.next(RATE) / RATE) % (2.0 * PI);
                Complex32::new(0.3 * ph.cos() as f32, 0.3 * ph.sin() as f32)
            })
            .collect()
    }

    #[test]
    fn opens_on_voice_shuts_on_noise() {
        let mut x = vec![Complex32::default(); 24_000];
        x.extend(fm(96_000, 3000.0));
        x.extend(vec![Complex32::default(); 120_000]);
        // 10 dB carrier to noise in 12.5 kHz
        add_noise(
            &mut x,
            sigma_for(0.09, 10.0, 12_500.0, RATE),
            &mut Rng::new(1),
        );
        let mut ch = NfmChannel::new();
        let mut a = Vec::new();
        ch.process(&x, &mut a);
        assert_eq!(ch.calls.len(), 1, "{:?}", ch.calls);
        let c = ch.calls[0];
        assert!(
            (c.start - 0.5).abs() < 0.1 && (c.duration() - 2.0).abs() < 0.25,
            "{c:?}"
        );
        // audio while open, silence before
        let e = |r: std::ops::Range<usize>| a[r].iter().map(|v| v * v).sum::<f32>();
        assert_eq!(e(0..20_000), 0.0);
        assert!(e(48_000..96_000) > 100.0);
        assert!(!ch.is_open());
    }

    #[test]
    fn noise_alone_stays_shut() {
        let mut x = vec![Complex32::default(); 240_000];
        add_noise(&mut x, 0.1, &mut Rng::new(2));
        let mut ch = NfmChannel::new();
        let mut a = Vec::new();
        ch.process(&x, &mut a);
        assert!(ch.calls.is_empty() && !ch.in_call());
        assert!(a.iter().all(|v| *v == 0.0));
    }
}
