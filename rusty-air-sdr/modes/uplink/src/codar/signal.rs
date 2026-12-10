// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CODAR / HF ocean radar test signal (C++ `codar_gen.cpp`). Nothing is transmitted: the samples only exist in memory.
//!
//! Complex white noise plus linear FM sweeps (sawtooth, 10 % blanking at the end of each sweep) of several radars at
//! once; one radar can send a Morse call sign (the whole sweep width keyed on and off, fast repeated sweeps while the
//! key is down) in the second half of its ID cycle.

use crate::uplink::signal::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_mode_cw::cw::morse;
use std::f64::consts::PI;

const NOISE: f64 = 0.1; // rms of the complex noise
const ID_LEAD: f64 = 1.2; // silence at the start of the ID slot
const ID_SWEEP: f64 = 0.005; // repetition of the fast sweeps while the key is down

/// One simulated radar.
#[derive(Debug, Clone, PartialEq)]
pub struct GenRadar {
    /// Sweep centre from the radio's centre, Hz.
    pub offset_hz: f64,
    pub bw_hz: f64,
    pub period_sec: f64,
    /// +1 up, -1 down.
    pub dir: i32,
    /// Level against the config's snr_db.
    pub rel_db: f64,
    /// Where in the repetition the sweep starts.
    pub start_sec: f64,
    /// Keyed during the ID slot ("" none).
    pub callsign: String,
    pub wpm: f64,
    /// The slot is the second half of the cycle.
    pub id_cycle_sec: f64,
}

impl Default for GenRadar {
    fn default() -> Self {
        GenRadar {
            offset_hz: 0.0,
            bw_hz: 50e3,
            period_sec: 0.5,
            dir: 1,
            rel_db: 0.0,
            start_sec: 0.0,
            callsign: String::new(),
            wpm: 15.0,
            id_cycle_sec: 14.0,
        }
    }
}

/// The generator's settings.
#[derive(Debug, Clone, PartialEq)]
pub struct GenConfig {
    pub rate: f64,
    /// The strongest radar over the noise, per bin of the receiver's ~1 ms FFT.
    pub snr_db: f64,
    pub blank: f64,
    pub seed: u64,
    pub noise_only: bool,
    /// A continuous carrier and a 200 kHz/s ionosonde-like chirp across the span (nothing to count).
    pub junk: bool,
    /// Every signal moved by this much (a tuning error), Hz.
    pub offset_hz: f64,
    pub radars: Vec<GenRadar>,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            rate: super::RATE,
            snr_db: 20.0,
            blank: 0.1,
            seed: 1,
            noise_only: false,
            junk: false,
            offset_hz: 0.0,
            radars: test_radars(false),
        }
    }
}

/// Three radars: 50 kHz up / 0.5 s (with the ID "AB1CD" if asked), 100 kHz down / 1 s, 25 kHz up / 0.5 s.
pub fn test_radars(with_id: bool) -> Vec<GenRadar> {
    vec![
        GenRadar {
            offset_hz: -300e3,
            bw_hz: 50e3,
            period_sec: 0.5,
            dir: 1,
            rel_db: 0.0,
            start_sec: 0.1,
            callsign: if with_id {
                "AB1CD".into()
            } else {
                String::new()
            },
            ..GenRadar::default()
        },
        GenRadar {
            offset_hz: 250e3,
            bw_hz: 100e3,
            period_sec: 1.0,
            dir: -1,
            rel_db: -4.0,
            start_sec: 0.35,
            ..GenRadar::default()
        },
        GenRadar {
            offset_hz: 550e3,
            bw_hz: 25e3,
            period_sec: 0.5,
            dir: 1,
            rel_db: -2.0,
            start_sec: 0.2,
            ..GenRadar::default()
        },
    ]
}

struct R {
    r: GenRadar,
    amp: f64,
    phase: f64,
    /// The ID slot at 1 ms.
    key: Vec<u8>,
}

/// The sweep generator.
pub struct CodarGen {
    c: GenConfig,
    dt: f64,
    g: u64,
    rng: Rng,
    rs: Vec<R>,
    junk_phase: f64,
    carrier_phase: f64,
}

/// The FFT size the receiver uses at this rate.
pub fn fft_size(rate: f64) -> usize {
    let mut n = 512usize;
    while (n as f64) < rate / 1000.0 * 0.75 && n < 8192 {
        n *= 2;
    }
    n
}

impl CodarGen {
    pub fn new(c: GenConfig) -> Self {
        let rate = if c.rate.is_finite() && c.rate > 1000.0 {
            c.rate
        } else {
            super::RATE
        };
        // the amplitude that gives snr_db in a bin of the receiver's Hann FFT: bin power = amp^2 (sum w)^2,
        // noise = sigma^2 sum w^2
        let n = fft_size(rate);
        let gain = 2.0 * n as f64 / 3.0;
        let rs = c
            .radars
            .iter()
            .map(|r| {
                let amp = NOISE * (10f64.powf((c.snr_db + r.rel_db) / 10.0) / gain).sqrt();
                let mut key = Vec::new();
                if !r.callsign.is_empty() {
                    let dit = 1.2 / r.wpm.max(5.0);
                    let mut el: Vec<(bool, f64)> = Vec::new();
                    for tok in morse::tokenize(&r.callsign) {
                        if tok == " " {
                            el.push((false, 7.0 * dit));
                            continue;
                        }
                        let code = morse::encode_symbol(&tok).unwrap_or("");
                        let len = code.len();
                        for (i, ch) in code.chars().enumerate() {
                            el.push((true, if ch == '-' { 3.0 } else { 1.0 } * dit));
                            el.push((false, if i + 1 < len { dit } else { 3.0 * dit }));
                        }
                    }
                    key = vec![0u8; (r.id_cycle_sec.clamp(0.0, 600.0) * 500.0) as usize];
                    let mut t = ID_LEAD;
                    for (on, d) in el {
                        if on {
                            let a = (t * 1000.0) as usize;
                            let b = ((t + d) * 1000.0).ceil() as usize;
                            for k in a..b.min(key.len()) {
                                key[k] = 1;
                            }
                        }
                        t += d;
                    }
                }
                R {
                    r: r.clone(),
                    amp,
                    phase: 0.0,
                    key,
                }
            })
            .collect();
        CodarGen {
            dt: 1.0 / rate,
            g: 0,
            rng: Rng::new(c.seed ^ 0x5EED),
            rs,
            junk_phase: 0.0,
            carrier_phase: 0.0,
            c: GenConfig { rate, ..c },
        }
    }

    pub fn fill(&mut self, out: &mut [Complex32]) {
        let fs = self.c.rate;
        let k = NOISE * std::f64::consts::FRAC_1_SQRT_2;
        for o in out.iter_mut() {
            let t = self.g as f64 * self.dt;
            let mut re = self.rng.gauss() * k;
            let mut im = self.rng.gauss() * k;
            if !self.c.noise_only {
                for x in &mut self.rs {
                    let r = &x.r;
                    let mut f = 0.0;
                    let mut on = false;
                    let cyc = t % r.id_cycle_sec;
                    if !x.key.is_empty() && cyc >= 0.5 * r.id_cycle_sec {
                        let s = cyc - 0.5 * r.id_cycle_sec;
                        let i = (s * 1000.0) as usize;
                        if x.key.get(i) == Some(&1) {
                            let u = (t % ID_SWEEP) / ID_SWEEP;
                            f = r.offset_hz + r.dir as f64 * r.bw_hz * (u - 0.5);
                            on = true;
                        }
                    } else {
                        let u = (t - r.start_sec).rem_euclid(r.period_sec);
                        let len = (1.0 - self.c.blank) * r.period_sec;
                        if u < len {
                            f = r.offset_hz + r.dir as f64 * r.bw_hz * (u / len - 0.5);
                            on = true;
                        }
                    }
                    if on {
                        x.phase += 2.0 * PI * (f + self.c.offset_hz) / fs;
                        x.phase = (x.phase + PI).rem_euclid(2.0 * PI) - PI;
                        re += x.amp * x.phase.cos();
                        im += x.amp * x.phase.sin();
                    }
                }
                if self.c.junk {
                    let a =
                        NOISE * (10f64.powf(self.c.snr_db / 10.0) / (2.0 * 2048.0 / 3.0)).sqrt();
                    self.carrier_phase += 2.0 * PI * (500e3 + self.c.offset_hz) / fs;
                    self.carrier_phase = (self.carrier_phase + PI).rem_euclid(2.0 * PI) - PI;
                    re += a * self.carrier_phase.cos();
                    im += a * self.carrier_phase.sin();
                    let span = 0.9 * fs; // an ionosonde-like sweep, 200 kHz/s: crosses the span in several seconds
                    let u = (t * 200e3) % span;
                    self.junk_phase += 2.0 * PI * (u - 0.5 * span + self.c.offset_hz) / fs;
                    self.junk_phase = (self.junk_phase + PI).rem_euclid(2.0 * PI) - PI;
                    re += a * self.junk_phase.cos();
                    im += a * self.junk_phase.sin();
                }
            }
            *o = Complex32::new(re as f32, im as f32);
            self.g += 1;
        }
    }
}

impl Generator for CodarGen {
    fn mode(&self) -> ModeId {
        super::ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.fill(out);
    }
}
