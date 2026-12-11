// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! CW test signal (port of core/src/cw/cw_gen.cpp): several keyed carriers in white noise, each with its own offset,
//! speed, Farnsworth spacing, jitter, fading and start time, 4 ms raised-cosine key edges.

use super::morse::{encode_symbol, tokenize};
use crate::common::{Rng, add_noise};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

const EDGE_SEC: f64 = 0.004;

/// One test station.
#[derive(Debug, Clone)]
pub struct CwSignal {
    pub offset_hz: f64,
    pub wpm: f64,
    /// Character speed stays `wpm`; the gaps make the text come at this speed (0: none).
    pub farnsworth_wpm: f64,
    pub dash_ratio: f64,
    pub text: String,
    /// Key-down carrier over the noise in 500 Hz, dB.
    pub snr_db: f64,
    pub start_sec: f64,
    pub pause_sec: f64,
    pub repeat: bool,
    /// Relative standard deviation of every element.
    pub jitter: f64,
    pub qsb_depth_db: f64,
    pub qsb_period_sec: f64,
    pub drift_hz_per_min: f64,
}

impl Default for CwSignal {
    fn default() -> Self {
        CwSignal {
            offset_hz: 0.0,
            wpm: 20.0,
            farnsworth_wpm: 0.0,
            dash_ratio: 3.0,
            text: "CQ CQ DE LY2ABC LY2ABC K".into(),
            snr_db: 10.0,
            start_sec: 0.3,
            pause_sec: 2.0,
            repeat: true,
            jitter: 0.0,
            qsb_depth_db: 0.0,
            qsb_period_sec: 0.0,
            drift_hz_per_min: 0.0,
        }
    }
}

/// Key-down / key-up durations in seconds (first a key-down, ends with a key-up) of a text.
pub fn keying(text: &str, wpm: f64, fw: f64, dash_ratio: f64) -> Vec<f64> {
    let u = 1.2 / wpm.max(1.0);
    let (mut cg, mut wg) = (3.0 * u, 7.0 * u);
    if fw > 0.0 && fw < wpm {
        let ta = (60.0 * wpm - 37.2 * fw) / (fw * wpm); // ARRL: the delay spread over the gaps
        cg = 3.0 * ta / 19.0;
        wg = 7.0 * ta / 19.0;
    }
    let mut d: Vec<f64> = Vec::new();
    for tok in tokenize(text) {
        if tok == " " {
            if let Some(l) = d.last_mut() {
                *l = wg;
            }
            continue;
        }
        let Some(code) = encode_symbol(&tok) else {
            continue;
        };
        for c in code.chars() {
            d.push(if c == '.' { u } else { dash_ratio * u });
            d.push(u);
        }
        if let Some(l) = d.last_mut() {
            *l = cg;
        }
    }
    if let Some(l) = d.last_mut() {
        *l = wg;
    }
    d
}

/// The C++ test band (with the simulator's 20 dB added): four stations at -3000, -1200, +400 and +2500 Hz.
pub fn test_signals() -> Vec<CwSignal> {
    vec![
        CwSignal {
            offset_hz: -3000.0,
            wpm: 20.0,
            text: "CQ CQ DE LY2ABC LY2ABC <AR> K".into(),
            snr_db: 20.0,
            ..CwSignal::default()
        },
        CwSignal {
            offset_hz: -1200.0,
            wpm: 28.0,
            text: "TEST DL1XYZ DL1XYZ TEST".into(),
            snr_db: 17.0,
            start_sec: 1.1,
            ..CwSignal::default()
        },
        CwSignal {
            offset_hz: 400.0,
            wpm: 16.0,
            farnsworth_wpm: 10.0,
            text: "LY2ABC DE G4ABC UR 599 <BT> NAME JOHN <KN>".into(),
            snr_db: 18.0,
            jitter: 0.06,
            qsb_depth_db: 10.0,
            qsb_period_sec: 7.0,
            start_sec: 0.6,
            ..CwSignal::default()
        },
        CwSignal {
            offset_hz: 2500.0,
            wpm: 35.0,
            text: "5NN TU OK1XX <SK>".into(),
            snr_db: 14.0,
            start_sec: 2.0,
            ..CwSignal::default()
        },
    ]
}

struct Sig {
    s: CwSignal,
    amp: f64,
    ph: f64,
    dur: Vec<f64>,
    idx: usize,
    left: f64,
    on: bool,
    waiting: bool,
    done: bool,
    edge: f64,
    rng: Rng,
}

/// The generator.
pub struct CwGen {
    rate: f64,
    sigma: f32,
    sigs: Vec<Sig>,
    noise: Rng,
    n: u64,
}

impl CwGen {
    /// `noise_sigma` per component (0: no noise; the levels are then set as if it were 0.02).
    pub fn new(rate: f64, signals: Vec<CwSignal>, noise_sigma: f32, seed: u64) -> CwGen {
        let ref_sigma = if noise_sigma > 0.0 {
            noise_sigma as f64
        } else {
            0.02
        };
        let sigs = signals
            .into_iter()
            .enumerate()
            .map(|(k, s)| Sig {
                amp: (10f64.powf(s.snr_db / 10.0) * 2.0 * ref_sigma * ref_sigma * 500.0 / rate)
                    .sqrt(),
                ph: 0.0,
                dur: Vec::new(),
                idx: 0,
                left: s.start_sec,
                on: false,
                waiting: true,
                done: false,
                edge: 0.0,
                rng: Rng::new(seed * 7919 + k as u64 * 104_729),
                s,
            })
            .collect();
        CwGen {
            rate,
            sigma: noise_sigma,
            sigs,
            noise: Rng::new(seed),
            n: 0,
        }
    }

    /// Seconds of one sending of a signal's text.
    pub fn message_sec(s: &CwSignal) -> f64 {
        keying(&s.text, s.wpm, s.farnsworth_wpm, s.dash_ratio)
            .iter()
            .sum()
    }

    fn new_sending(g: &mut Sig) {
        g.dur = keying(&g.s.text, g.s.wpm, g.s.farnsworth_wpm, g.s.dash_ratio);
        if g.s.jitter > 0.0 {
            for v in g.dur.iter_mut() {
                *v *= (1.0 + g.s.jitter * g.rng.gauss()).clamp(0.4, 1.6);
            }
        }
        g.idx = 0;
        g.on = !g.dur.is_empty();
        g.left = g.dur.first().copied().unwrap_or(1.0);
    }

    pub fn fill(&mut self, out: &mut [Complex32]) {
        let dt = 1.0 / self.rate;
        out.fill(Complex32::default());
        for g in self.sigs.iter_mut() {
            for (i, o) in out.iter_mut().enumerate() {
                if !g.done {
                    g.left -= dt;
                    while g.left <= 0.0 && !g.done {
                        if g.waiting {
                            g.waiting = false;
                            let carry = g.left;
                            Self::new_sending(g);
                            g.left += carry;
                            continue;
                        }
                        g.idx += 1;
                        if g.idx >= g.dur.len() {
                            g.on = false;
                            if !g.s.repeat {
                                g.done = true;
                                break;
                            }
                            g.waiting = true;
                            g.left += g.s.pause_sec;
                            continue;
                        }
                        g.on = g.idx % 2 == 0;
                        g.left += g.dur[g.idx];
                    }
                }
                let key = g.on && !g.waiting && !g.done;
                let step = if key { dt } else { -dt };
                g.edge = (g.edge + step / EDGE_SEC).clamp(0.0, 1.0);
                let t = (self.n + i as u64) as f64 * dt;
                let f = g.s.offset_hz + g.s.drift_hz_per_min * t / 60.0;
                g.ph = (g.ph + 2.0 * PI * f * dt) % (2.0 * PI);
                if g.edge <= 0.0 {
                    continue;
                }
                let mut a = g.amp * (0.5 - 0.5 * (PI * g.edge).cos());
                if g.s.qsb_depth_db > 0.0 && g.s.qsb_period_sec > 0.0 {
                    a *= 10f64.powf(
                        -g.s.qsb_depth_db / 20.0
                            * (0.5 - 0.5 * (2.0 * PI * t / g.s.qsb_period_sec).cos()),
                    );
                }
                *o += Complex32::new((a * g.ph.cos()) as f32, (a * g.ph.sin()) as f32);
            }
        }
        self.n += out.len() as u64;
        add_noise(out, self.sigma, &mut self.noise);
    }
}

impl Generator for CwGen {
    fn mode(&self) -> ModeId {
        super::ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.fill(out);
    }
}
