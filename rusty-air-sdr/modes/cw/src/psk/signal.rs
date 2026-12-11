// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! PSK31 test signal (port of core/src/psk/psk_gen.cpp): several PSK signals in white noise, each with its own audio
//! frequency, modulation, text, start, drift and clock error, raised-cosine symbol shaping (BPSK: a reversal is a 0,
//! no change a 1; QPSK: fldigi's phase mapping of the K = 5 code), idle reversals before and after the text.

use super::varicode::{ConvEncoder, qpsk_turns, varicode_bits};
use super::{Modulation, baud};
use crate::common::{Rng, add_noise};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

#[derive(Debug, Clone)]
pub struct PskSignal {
    pub offset_hz: f64,
    pub mode: Modulation,
    pub text: String,
    /// In the signal's bandwidth (the baud rate), dB.
    pub snr_db: f64,
    pub start_sec: f64,
    pub idle_sec: f64,
    pub pause_sec: f64,
    pub repeat: bool,
    pub drift_hz_per_min: f64,
    pub clock_ppm: f64,
}

impl Default for PskSignal {
    fn default() -> Self {
        PskSignal {
            offset_hz: 1000.0,
            mode: Modulation::Bpsk31,
            text: "CQ CQ DE LY2ABC LY2ABC PSE K\n".into(),
            snr_db: 20.0,
            start_sec: 0.3,
            idle_sec: 1.0,
            pause_sec: 2.0,
            repeat: true,
            drift_hz_per_min: 0.0,
            clock_ppm: 0.0,
        }
    }
}

/// The C++ test band, with the simulator's 20 dB added.
pub fn test_signals() -> Vec<PskSignal> {
    vec![
        PskSignal {
            offset_hz: 700.0,
            text: "CQ CQ CQ DE LY2ABC LY2ABC KO24 PSE K\n".into(),
            snr_db: 20.0,
            ..PskSignal::default()
        },
        PskSignal {
            offset_hz: 1050.0,
            text: "DL1XYZ DE G4ABC UR RST 599 NAME JOHN QTH LONDON\nBTU DL1XYZ DE G4ABC KN\n"
                .into(),
            snr_db: 17.0,
            start_sec: 1.1,
            drift_hz_per_min: 3.0,
            ..PskSignal::default()
        },
        PskSignal {
            offset_hz: 1500.0,
            text: "CQ TEST DE OK1XX OK1XX TEST\n".into(),
            snr_db: 14.0,
            start_sec: 0.6,
            clock_ppm: 80.0,
            ..PskSignal::default()
        },
        PskSignal {
            offset_hz: 2200.0,
            text: "SP5AB DE EA3XYZ TNX FER QSO 73 SK\n".into(),
            snr_db: 18.0,
            start_sec: 2.0,
            ..PskSignal::default()
        },
    ]
}

/// The phase steps (eighth turns) of one sending.
pub fn steps(s: &PskSignal) -> Vec<u32> {
    let idle = ((s.idle_sec * baud(s.mode)) as usize).max(8);
    let mut bits = vec![0u8; idle];
    bits.extend(varicode_bits(&s.text));
    bits.extend(std::iter::repeat_n(0u8, idle));
    if s.mode.qpsk() {
        let mut enc = ConvEncoder::default();
        bits.extend([0u8; 8]);
        bits.iter()
            .map(|&b| 2 * qpsk_turns(enc.encode(b)))
            .collect()
    } else {
        bits.iter().map(|&b| if b == 1 { 0 } else { 4 }).collect()
    }
}

struct Sender {
    s: PskSignal,
    amp: f64,
    ph: f64,
    turns: Vec<u32>,
    idx: usize,
    u: f64,
    prev: (f64, f64),
    cur: (f64, f64),
    on: bool,
    done: bool,
    off_left: f64,
}

pub struct PskGen {
    rate: f64,
    sigma: f32,
    snd: Vec<Sender>,
    noise: Rng,
    n: u64,
}

impl PskGen {
    pub fn new(rate: f64, signals: Vec<PskSignal>, noise_sigma: f32, seed: u64) -> PskGen {
        let sig = if noise_sigma > 0.0 {
            noise_sigma as f64
        } else {
            0.02
        };
        let snd = signals
            .into_iter()
            .map(|g| Sender {
                amp: (2.0 * sig * sig * baud(g.mode) / rate * 10f64.powf(g.snr_db / 10.0)).sqrt(),
                ph: 0.0,
                turns: Vec::new(),
                idx: 0,
                u: 0.0,
                prev: (0.0, 0.0),
                cur: (1.0, 0.0),
                on: false,
                done: false,
                off_left: g.start_sec,
                s: g,
            })
            .collect();
        PskGen {
            rate,
            sigma: noise_sigma,
            snd,
            noise: Rng::new(seed),
            n: 0,
        }
    }

    pub fn fill(&mut self, out: &mut [Complex32]) {
        let dt = 1.0 / self.rate;
        out.fill(Complex32::default());
        for g in self.snd.iter_mut() {
            if g.done {
                continue;
            }
            let t_sym = (1.0 + g.s.clock_ppm * 1e-6) / baud(g.s.mode);
            for (i, o) in out.iter_mut().enumerate() {
                let t = (self.n + i as u64) as f64 * dt;
                let f = g.s.offset_hz + g.s.drift_hz_per_min * t / 60.0;
                g.ph = (g.ph + 2.0 * PI * f * dt) % (2.0 * PI);
                if !g.on {
                    if g.done {
                        break;
                    }
                    g.off_left -= dt;
                    if g.off_left > 0.0 {
                        continue;
                    }
                    g.on = true;
                    g.turns = steps(&g.s);
                    g.idx = 0;
                    g.u = 0.0;
                    g.prev = (0.0, 0.0);
                    g.cur = (1.0, 0.0);
                }
                g.u += dt / t_sym;
                if g.u >= 1.0 {
                    g.u -= 1.0;
                    g.prev = g.cur;
                    g.idx += 1;
                    if g.idx > g.turns.len() {
                        g.on = false;
                        if !g.s.repeat {
                            g.done = true;
                        } else {
                            g.off_left = g.s.pause_sec;
                        }
                        continue;
                    }
                    g.cur = if g.idx < g.turns.len() {
                        let a = g.turns[g.idx] as f64 * PI / 4.0;
                        let (c, s) = (a.cos(), a.sin());
                        (g.prev.0 * c - g.prev.1 * s, g.prev.0 * s + g.prev.1 * c)
                    } else {
                        (0.0, 0.0)
                    };
                }
                let w = 0.5 + 0.5 * (PI * g.u).cos();
                let b = (
                    g.prev.0 * w + g.cur.0 * (1.0 - w),
                    g.prev.1 * w + g.cur.1 * (1.0 - w),
                );
                let (c, s) = (g.ph.cos(), g.ph.sin());
                *o += Complex32::new(
                    (g.amp * (b.0 * c - b.1 * s)) as f32,
                    (g.amp * (b.0 * s + b.1 * c)) as f32,
                );
            }
        }
        self.n += out.len() as u64;
        add_noise(out, self.sigma, &mut self.noise);
    }
}

impl Generator for PskGen {
    fn mode(&self) -> ModeId {
        super::ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.fill(out);
    }
}
