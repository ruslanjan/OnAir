// SPDX-License-Identifier: GPL-3.0-or-later
//! Test transmitters of the analog modes. Port of `core/src/fm/fm_gen.cpp`
//! (FM stereo with pilot and RDS) plus simple NFM, AM and SSB sources.
//! Every generator works one sample at a time, so the block size never
//! changes the output.

use super::rds::RdsEncoder;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::collections::VecDeque;
use std::f64::consts::TAU;

const AMP: f64 = 0.5;

/// A sine oscillator with an f64 phase.
#[derive(Debug, Clone)]
struct Osc {
    ph: f64,
    step: f64,
}

impl Osc {
    fn new(fs: f64, f: f64) -> Self {
        Osc {
            ph: 0.0,
            step: TAU * f / fs,
        }
    }
    /// sin of the current phase, then advance.
    fn next(&mut self) -> f64 {
        let v = self.ph.sin();
        self.ph = (self.ph + self.step).rem_euclid(TAU);
        v
    }
}

/// Settings of [`FmGenerator`].
#[derive(Debug, Clone)]
pub struct FmGenConfig {
    /// Tones of the left channel: (Hz, amplitude), sum of amplitudes <= 1.
    pub left: Vec<(f64, f64)>,
    /// Tones of the right channel.
    pub right: Vec<(f64, f64)>,
    /// Slow "music" swell of the tones (0 = steady).
    pub swell: f64,
    pub stereo: bool,
    /// Pilot amplitude (MPX units, 0.09 = 9 %).
    pub pilot: f64,
    /// RDS injection (MPX units, 0.04 = 3 kHz).
    pub rds: f64,
    pub pi: u16,
    pub ps: String,
    pub rt: String,
    /// Pre-emphasis in microseconds (tone gains), 0 = none.
    pub preemph_us: f64,
}

impl Default for FmGenConfig {
    fn default() -> Self {
        FmGenConfig {
            left: vec![(440.0, 0.35), (660.0, 0.2)],
            right: vec![(554.4, 0.35), (830.6, 0.2)],
            swell: 0.4,
            stereo: true,
            pilot: 0.09,
            rds: 0.04,
            pi: 0xC201,
            ps: "ONAIR RS".into(),
            rt: "RustyAirSDR test signal".into(),
            preemph_us: 50.0,
        }
    }
}

/// FM broadcast transmitter at 240 kHz: stereo tones, 19 kHz pilot, RDS.
pub struct FmGenerator {
    fs: f64,
    left: Vec<(Osc, f64)>,
    right: Vec<(Osc, f64)>,
    swell_osc: Osc,
    swell: f64,
    stereo: bool,
    pilot_amp: f64,
    rds_amp: f64,
    pilot: f64,
    pilot_step: f64,
    bit_pos: f64,
    bit_step: f64,
    bits: VecDeque<bool>,
    enc: RdsEncoder,
    phase: f64,
}

impl FmGenerator {
    pub fn new(cfg: FmGenConfig) -> Self {
        let fs = crate::analog::FM_RATE;
        let tau = cfg.preemph_us.max(0.0) * 1e-6;
        let mk = |v: &[(f64, f64)]| {
            v.iter()
                .map(|&(f, a)| {
                    let w = TAU * f * tau;
                    (Osc::new(fs, f), a * (1.0 + w * w).sqrt())
                })
                .collect::<Vec<_>>()
        };
        let mut g = FmGenerator {
            fs,
            left: mk(&cfg.left),
            right: mk(&cfg.right),
            swell_osc: Osc::new(fs, 0.3),
            swell: cfg.swell.clamp(0.0, 1.0),
            stereo: cfg.stereo,
            pilot_amp: cfg.pilot,
            rds_amp: cfg.rds,
            pilot: 0.0,
            pilot_step: TAU * 19_000.0 / fs,
            bit_pos: 0.0,
            bit_step: 1187.5 / fs,
            bits: VecDeque::new(),
            enc: RdsEncoder::new(cfg.pi, 10, &cfg.ps, &cfg.rt),
            phase: 0.0,
        };
        g.refill();
        g
    }

    fn refill(&mut self) {
        let mut v = Vec::with_capacity(104);
        self.enc.next_group(&mut v);
        self.bits.extend(v);
    }

    fn mpx(&mut self) -> f64 {
        let sw = 1.0 - self.swell * 0.5 * (1.0 + self.swell_osc.next());
        let l: f64 = self
            .left
            .iter_mut()
            .map(|(o, a)| *a * o.next())
            .sum::<f64>()
            * sw;
        let r: f64 = self
            .right
            .iter_mut()
            .map(|(o, a)| *a * o.next())
            .sum::<f64>()
            * sw;
        let (s1, c1) = self.pilot.sin_cos();
        self.pilot = (self.pilot + self.pilot_step).rem_euclid(TAU);
        let mut m = if self.stereo {
            0.45 * (l + r) + 0.45 * (l - r) * 2.0 * s1 * c1 + self.pilot_amp * s1
        } else {
            0.45 * (l + r)
        };
        if self.rds_amp > 0.0 {
            // Biphase symbol: one sine period per bit, sign = the channel bit.
            let shape = (TAU * self.bit_pos).sin();
            let d = if self.bits.front().copied().unwrap_or(false) {
                1.0
            } else {
                -1.0
            };
            let s3 = s1 * (3.0 - 4.0 * s1 * s1); // sin(3 t)
            m += self.rds_amp * d * shape * s3;
            self.bit_pos += self.bit_step;
            if self.bit_pos >= 1.0 {
                self.bit_pos -= 1.0;
                self.bits.pop_front();
                if self.bits.is_empty() {
                    self.refill();
                }
            }
        }
        m
    }
}

impl Generator for FmGenerator {
    fn mode(&self) -> ModeId {
        crate::analog::FM
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let k = TAU * 75_000.0 / self.fs;
        for o in out {
            let m = self.mpx();
            self.phase = (self.phase + k * m).rem_euclid(TAU);
            *o = Complex32::from_polar(AMP as f32, self.phase as f32);
        }
    }
}

/// NFM transmitter: voice-like bursts (syllables of a gliding pitch with
/// harmonics, 88.5 Hz CTCSS) of 1.8 s, then 1.2 s without a carrier.
pub struct NfmGenerator {
    n: u64,
    phase: f64,
    voice_ph: f64,
    ctcss: Osc,
}

const NFM_PERIOD: u64 = 3 * 48_000;
const NFM_ON: u64 = 1_800 * 48;

impl Default for NfmGenerator {
    fn default() -> Self {
        Self::new()
    }
}

impl NfmGenerator {
    pub fn new() -> Self {
        NfmGenerator {
            n: 0,
            phase: 0.0,
            voice_ph: 0.0,
            ctcss: Osc::new(48_000.0, 88.5),
        }
    }
}

impl Generator for NfmGenerator {
    fn mode(&self) -> ModeId {
        crate::analog::NFM
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let fs = 48_000.0;
        for o in out {
            let t_in = self.n % NFM_PERIOD;
            self.n += 1;
            if t_in >= NFM_ON {
                self.phase = 0.0;
                *o = Complex32::default();
                continue;
            }
            let t = t_in as f64 / fs;
            // syllables at 4 Hz, pitch gliding 300 .. 500 Hz
            let env = (0.5 - 0.5 * (TAU * 4.0 * t).cos()).powf(0.7);
            let pitch = 400.0 + 100.0 * (TAU * 0.7 * t).sin();
            self.voice_ph = (self.voice_ph + TAU * pitch / fs).rem_euclid(TAU);
            let v = 0.5 * self.voice_ph.sin()
                + 0.25 * (2.0 * self.voice_ph).sin()
                + 0.12 * (3.0 * self.voice_ph).sin();
            let audio = 0.8 * env * v + 0.1 * self.ctcss.next();
            self.phase = (self.phase + TAU * 5_000.0 * audio / fs).rem_euclid(TAU);
            *o = Complex32::from_polar(AMP as f32, self.phase as f32);
        }
    }
}

/// AM transmitter: carrier with a 1 kHz tone at 50 % modulation.
pub struct AmGenerator {
    tone: Osc,
}

/// Modulating tone of the AM test signal.
pub const AM_TONE_HZ: f64 = 1_000.0;

impl Default for AmGenerator {
    fn default() -> Self {
        AmGenerator {
            tone: Osc::new(48_000.0, AM_TONE_HZ),
        }
    }
}

impl Generator for AmGenerator {
    fn mode(&self) -> ModeId {
        crate::analog::AM
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out {
            let a = AMP / 1.5 * (1.0 + 0.5 * self.tone.next());
            *o = Complex32::new(a as f32, 0.0);
        }
    }
}

/// SSB transmitter: the two-tone test (700 and 1900 Hz).
pub struct SsbGenerator {
    lower: bool,
    a: f64,
    b: f64,
}

/// The tones of the SSB test signal.
pub const SSB_TONES_HZ: [f64; 2] = [700.0, 1_900.0];

impl SsbGenerator {
    pub fn new(lower: bool) -> Self {
        SsbGenerator {
            lower,
            a: 0.0,
            b: 0.0,
        }
    }
}

impl Generator for SsbGenerator {
    fn mode(&self) -> ModeId {
        if self.lower {
            crate::analog::LSB
        } else {
            crate::analog::USB
        }
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let fs = 48_000.0;
        let sign = if self.lower { -1.0 } else { 1.0 };
        for o in out {
            let v = Complex32::from_polar(0.25, self.a as f32)
                + Complex32::from_polar(0.25, self.b as f32);
            self.a = (self.a + sign * TAU * SSB_TONES_HZ[0] / fs).rem_euclid(TAU);
            self.b = (self.b + sign * TAU * SSB_TONES_HZ[1] / fs).rem_euclid(TAU);
            *o = v;
        }
    }
}
