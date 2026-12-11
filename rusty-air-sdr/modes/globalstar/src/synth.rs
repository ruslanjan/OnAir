// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Globalstar test signal (port of C++ core/src/globalstar/globalstar_gen.cpp): band-limited noise of 1.23 MHz
//! (the look of a CDMA terminal uplink) on the channels of the band that the sample rate covers.

use crate::rx::{CHANNELS, DEFAULT_DIAL_HZ, ID, channel_hz};
use crate::util::{NoiseSource, Rng};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rustfft::FftPlanner;
use std::f64::consts::PI;

/// Length of a pass, seconds.
pub const PASS_SEC: f64 = 40.0;
/// Peak Doppler of a pass, Hz.
pub const PASS_DOPPLER_HZ: f64 = 30_000.0;

/// The pass's Doppler at this time (before `cfo_hz` is added): +30 kHz to -30 kHz over 40 s.
pub fn pass_doppler(sec: f64) -> f64 {
    let s = sec.rem_euclid(PASS_SEC);
    PASS_DOPPLER_HZ * (PI * s / PASS_SEC).cos()
}

/// What the test signal does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scenario {
    /// One channel active throughout with the pass's Doppler sweep, a second carries 300 ms bursts every 800 ms.
    Pass,
    /// One channel, constant Doppler = `cfo_hz`.
    Steady,
    /// Noise only.
    Silence,
}

/// Generator settings.
#[derive(Clone, Copy, Debug)]
pub struct GenConfig {
    pub scenario: Scenario,
    /// Signal to noise in the channel bandwidth, dB (below -100: no noise).
    pub snr_db: f64,
    /// Extra Doppler on every channel, Hz.
    pub cfo_hz: f64,
    /// 10 plays a pass in a tenth of the time.
    pub time_scale: f64,
    /// The channel used, 1 .. 13; 0 = the one nearest the centre of the band sampled.
    pub channel: usize,
    pub seed: u64,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            scenario: Scenario::Pass,
            snr_db: 30.0,
            cfo_hz: 0.0,
            time_scale: 1.0,
            channel: 0,
            seed: 7,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Phase {
    rot: Complex32,
    gain: f32,
}

pub struct GlobalstarGen {
    rate: f64,
    cfg: GenConfig,
    noise: NoiseSource,
    base: Vec<Complex32>,
    amp: f32,
    sigma: f32,
    ch_a: usize,
    ch_b: Option<usize>,
    idx: u64,
    ph: [Phase; 2],
}

const LOOP: usize = 1 << 18;

impl GlobalstarGen {
    pub fn new(rate: f64, cfg: GenConfig) -> GlobalstarGen {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            10e6
        };
        let off = |c: usize| (channel_hz(c) - DEFAULT_DIAL_HZ).abs();
        let mut view: Vec<usize> = (0..CHANNELS)
            .filter(|&c| off(c) + 0.74e6 <= 0.46 * rate)
            .collect();
        if view.is_empty() {
            view.push(6);
        }
        let mut a = view[0];
        for &c in &view {
            if off(c) < off(a) {
                a = c;
            }
        }
        if (1..=CHANNELS).contains(&cfg.channel) {
            a = cfg.channel - 1;
        }
        let mut b: Option<usize> = None;
        for &c in &view {
            if c != a && b.is_none_or(|b| c.abs_diff(a) < b.abs_diff(a)) {
                b = Some(c);
            }
        }
        // a loop of band-limited noise: flat over +-0.5 MHz, a raised-cosine skirt to +-0.615 MHz
        let mut rng = Rng::new(99);
        let mut sp = vec![Complex32::default(); LOOP];
        for (k, v) in sp.iter_mut().enumerate() {
            let f = if k < LOOP / 2 {
                k as f64
            } else {
                k as f64 - LOOP as f64
            } * rate
                / LOOP as f64;
            let af = f.abs();
            let g = if af <= 0.5e6 {
                1.0
            } else if af < 0.615e6 {
                0.5 + 0.5 * (PI * (af - 0.5e6) / 0.115e6).cos()
            } else {
                0.0
            };
            if g > 0.0 {
                *v = Complex32::new((g * rng.gauss()) as f32, (g * rng.gauss()) as f32);
            }
        }
        FftPlanner::new().plan_fft_inverse(LOOP).process(&mut sp);
        let pw: f64 = sp.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / LOOP as f64;
        let norm = (1.0 / pw.max(1e-30).sqrt()) as f32;
        sp.iter_mut().for_each(|v| *v *= norm);
        let lin = 10f64.powf(cfg.snr_db / 10.0);
        let chan_frac = 1.23e6 / rate;
        let mut amp = 0.2;
        let mut nsig = if cfg.snr_db < -100.0 {
            0.0
        } else {
            (amp * amp / (chan_frac * lin) / 2.0).sqrt()
        };
        if nsig > 0.18 {
            amp *= 0.18 / nsig;
            nsig = 0.18;
        }
        let ts = if cfg.time_scale > 0.0 && cfg.time_scale.is_finite() {
            cfg.time_scale
        } else {
            1.0
        };
        GlobalstarGen {
            rate,
            cfg: GenConfig {
                time_scale: ts,
                ..cfg
            },
            noise: NoiseSource::new(cfg.seed),
            base: sp,
            amp: amp as f32,
            sigma: nsig as f32,
            ch_a: a,
            ch_b: b,
            idx: 0,
            ph: [Phase {
                rot: Complex32::new(1.0, 0.0),
                gain: 0.0,
            }; 2],
        }
    }

    /// The main channel (0 .. 12).
    pub fn channel_a(&self) -> usize {
        self.ch_a
    }
    /// The burst channel of the pass scenario (0 .. 12).
    pub fn channel_b(&self) -> Option<usize> {
        self.ch_b
    }

    fn doppler_at(&self, sec: f64) -> f64 {
        match self.cfg.scenario {
            Scenario::Pass => pass_doppler(sec) + self.cfg.cfo_hz,
            _ => self.cfg.cfo_hz,
        }
    }

    fn add_channel(&mut self, out: &mut [Complex32], c: usize, slot: usize, on: bool, dop: f64) {
        let f = channel_hz(c) - DEFAULT_DIAL_HZ + dop;
        let w = 2.0 * PI * f / self.rate;
        let step = Complex32::new(w.cos() as f32, w.sin() as f32);
        let amp = self.amp;
        let p = &mut self.ph[slot];
        let target = if on { 1.0f32 } else { 0.0 };
        if on || p.gain > 0.0 {
            // a burst keys up and down over one chunk (a linear ramp), not in a step that splatters
            let mut pos =
                ((self.idx + slot as u64 * 77_777 + c as u64 * 20_011) % LOOP as u64) as usize;
            for o in out.iter_mut() {
                *o += self.base[pos] * p.rot * (amp * p.gain);
                p.gain = if target > p.gain {
                    target.min(p.gain + 1.0 / 4096.0)
                } else {
                    target.max(p.gain - 1.0 / 4096.0)
                };
                p.rot *= step;
                pos += 1;
                if pos == LOOP {
                    pos = 0;
                }
            }
        } else {
            for _ in 0..out.len() {
                p.rot *= step;
            }
        }
        let n = p.rot.norm();
        p.rot = if n > 0.0 && n.is_finite() {
            p.rot / n
        } else {
            Complex32::new(1.0, 0.0)
        };
    }
}

impl Generator for GlobalstarGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        out.iter_mut().for_each(|v| *v = Complex32::default());
        let mut done = 0;
        while done < out.len() {
            // chunks on a fixed 4096-sample grid: the same signal whatever the block size
            let m = (out.len() - done).min(4096 - (self.idx % 4096) as usize);
            let sec = ((self.idx / 4096 * 4096) as f64 + 2048.0) / self.rate * self.cfg.time_scale;
            let dop = self.doppler_at(sec);
            let a = self.ch_a;
            let on_a = self.cfg.scenario != Scenario::Silence;
            self.add_channel(&mut out[done..done + m], a, 0, on_a, dop);
            if let (Scenario::Pass, Some(b)) = (self.cfg.scenario, self.ch_b) {
                let on = sec.rem_euclid(0.8) < 0.3;
                self.add_channel(&mut out[done..done + m], b, 1, on, dop * 0.4 - 4000.0);
            }
            self.idx += m as u64;
            done += m;
        }
        if self.sigma > 0.0 {
            self.noise.add(out, self.sigma);
        }
    }
}
