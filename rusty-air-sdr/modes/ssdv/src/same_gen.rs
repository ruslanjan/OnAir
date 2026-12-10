// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! NOAA Weather Radio SAME test signal (port of C++ core/src/same/same_gen.cpp): FM with continuous-phase AFSK
//! bursts (16 preamble bytes 0xAB, the header LSB first), each sent three times a second apart, the 1050 Hz
//! attention tone and the end of message "NNNN" three times. Repeats can be corrupted or dropped for the tests.

use crate::same::{BAUD, ID, MARK, SPACE};
use crate::util::{NoiseSource, Rng};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

const WORK: f64 = 96_000.0;
const DEV_AFSK: f64 = 2400.0;
const DEV_TONE: f64 = 3500.0;
const CHAN_BW: f64 = 25_000.0;

pub const TEST_TORNADO: &str = "ZCZC-WXR-TOR-048201-348113-029047+0030-1301530-KHGX/NWS-";
pub const TEST_WEEKLY: &str = "ZCZC-WXR-RWT-029047+0015-1301545-KEAX/NWS-";

/// One message of the test signal.
#[derive(Clone, Debug)]
pub struct GenMessage {
    pub text: String,
    pub repeats: usize,
    /// The burst (0 .. repeats - 1) that gets `corrupt_bits` bit errors in the text part.
    pub corrupt_burst: Option<usize>,
    pub corrupt_bits: usize,
    /// The burst left out.
    pub drop_burst: Option<usize>,
    /// 1050 Hz tone after the header (0: none).
    pub tone_sec: f64,
    /// "NNNN" three times after the tone.
    pub send_eom: bool,
    pub lead_sec: f64,
    pub gap_sec: f64,
}

impl GenMessage {
    pub fn new(text: &str) -> GenMessage {
        GenMessage {
            text: text.into(),
            repeats: 3,
            corrupt_burst: None,
            corrupt_bits: 0,
            drop_burst: None,
            tone_sec: 0.0,
            send_eom: true,
            lead_sec: 0.6,
            gap_sec: 1.0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct GenConfig {
    pub rate: f64,
    /// Signal to noise in 25 kHz, dB (below -100 or 150 and up: no noise).
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub messages: Vec<GenMessage>,
    pub noise_only: bool,
    pub seed: u64,
    /// The messages again from the start when they end.
    pub looped: bool,
}

impl Default for GenConfig {
    fn default() -> Self {
        let mut a = GenMessage::new(TEST_TORNADO);
        a.tone_sec = 1.5;
        let mut b = GenMessage::new(TEST_WEEKLY);
        b.lead_sec = 1.0;
        GenConfig {
            rate: WORK,
            snr_db: 30.0,
            cfo_hz: 0.0,
            messages: vec![a, b],
            noise_only: false,
            seed: 1,
            looped: true,
        }
    }
}

struct Mod {
    out: Vec<Complex32>,
    theta: f64,
    ph: f64,
}

impl Mod {
    fn silence(&mut self, sec: f64) {
        let n = (sec.max(0.0) * WORK).round() as usize;
        self.out
            .extend(std::iter::repeat_n(Complex32::default(), n.min(1 << 26)));
    }
    fn push(&mut self, dev: f64) {
        self.theta += 2.0 * PI * dev / WORK;
        if self.theta > PI {
            self.theta -= 2.0 * PI;
        }
        self.out.push(Complex32::new(
            self.theta.cos() as f32,
            self.theta.sin() as f32,
        ));
    }
    fn bits(&mut self, b: &[u8]) {
        let mut acc = 0.0;
        for &v in b {
            acc += WORK / BAUD;
            let n = acc as usize;
            acc -= n as f64;
            for _ in 0..n {
                self.ph += 2.0 * PI * if v != 0 { MARK } else { SPACE } / WORK;
                if self.ph > 2.0 * PI {
                    self.ph -= 2.0 * PI;
                }
                self.push(DEV_AFSK * self.ph.sin());
            }
        }
    }
    fn tone(&mut self, sec: f64) {
        let mut p = 0.0f64;
        for _ in 0..(sec.max(0.0) * WORK).round() as usize {
            p += 2.0 * PI * 1050.0 / WORK;
            if p > 2.0 * PI {
                p -= 2.0 * PI;
            }
            self.push(DEV_TONE * p.sin());
        }
    }
}

fn burst_bits(text: &str, flip: usize, rng: &mut Rng) -> Vec<u8> {
    let mut s = vec![0xABu8; 16];
    s.extend_from_slice(text.as_bytes());
    let mut b: Vec<u8> = s
        .iter()
        .flat_map(|&c| (0..8).map(move |i| (c >> i) & 1))
        .collect();
    if !text.is_empty() {
        for _ in 0..flip {
            let pos = 16 * 8 + (rng.next_u64() as usize) % (text.len() * 8);
            b[pos] ^= 1;
        }
    }
    b
}

pub struct SameGen {
    cfg: GenConfig,
    bb: Vec<Complex32>,
    pos: f64,
    noise: NoiseSource,
    sigma: f32,
    scale: f32,
    step: Complex32,
    rot: Complex32,
}

impl SameGen {
    pub fn new(cfg: GenConfig) -> SameGen {
        let mut rng = Rng::new(cfg.seed);
        let mut m = Mod {
            out: Vec::new(),
            theta: 0.0,
            ph: 0.0,
        };
        if !cfg.noise_only {
            for g in &cfg.messages {
                m.silence(g.lead_sec);
                for r in 0..g.repeats.min(10) {
                    if Some(r) == g.drop_burst {
                        m.silence(g.gap_sec + 0.5);
                        continue;
                    }
                    let flip = if Some(r) == g.corrupt_burst {
                        g.corrupt_bits
                    } else {
                        0
                    };
                    m.bits(&burst_bits(&g.text, flip, &mut rng));
                    m.silence(g.gap_sec);
                }
                if g.tone_sec > 0.0 {
                    m.tone(g.tone_sec);
                    m.silence(0.5);
                }
                if g.send_eom {
                    for _ in 0..3 {
                        m.bits(&burst_bits("NNNN", 0, &mut rng));
                        m.silence(g.gap_sec);
                    }
                }
            }
            m.silence(1.0);
        } else {
            m.silence(4.0);
        }
        if m.out.is_empty() {
            m.out.push(Complex32::default());
        }
        let rate = if cfg.rate.is_finite() && cfg.rate > 1000.0 {
            cfg.rate
        } else {
            WORK
        };
        let pn = rate / CHAN_BW / 10f64.powf(cfg.snr_db / 10.0);
        let sigma = if !(cfg.snr_db > -100.0 && cfg.snr_db < 150.0) {
            0.0
        } else {
            (pn / 2.0).sqrt() as f32
        };
        let mut scale = if sigma > 0.15 { 0.15 / sigma } else { 1.0 };
        if sigma == 0.0 {
            scale = 0.4;
        }
        let w = 2.0 * PI * cfg.cfo_hz / rate;
        SameGen {
            noise: NoiseSource::new(cfg.seed + 6),
            cfg: GenConfig { rate, ..cfg },
            bb: m.out,
            pos: 0.0,
            sigma,
            scale,
            step: Complex32::new(w.cos() as f32, w.sin() as f32),
            rot: Complex32::new(1.0, 0.0),
        }
    }

    /// Length of one pass through the messages, seconds.
    pub fn cycle_sec(&self) -> f64 {
        self.bb.len() as f64 / WORK
    }
}

impl Generator for SameGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let adv = WORK / self.cfg.rate;
        let len = self.bb.len();
        for o in out.iter_mut() {
            let i0 = self.pos as usize;
            let fr = (self.pos - i0 as f64) as f32;
            let end = i0 + 1 >= len && !self.cfg.looped;
            let a = if i0 < len {
                self.bb[i0]
            } else {
                Complex32::default()
            };
            let b = if end {
                Complex32::default()
            } else {
                self.bb[(i0 + 1) % len]
            };
            *o = (a + (b - a) * fr) * self.rot * self.scale;
            self.rot *= self.step;
            self.pos += adv;
            if self.pos >= len as f64 {
                self.pos = if self.cfg.looped {
                    self.pos - len as f64
                } else {
                    len as f64
                };
            }
        }
        let n = self.rot.norm();
        self.rot = if n > 0.0 && n.is_finite() {
            self.rot / n
        } else {
            Complex32::new(1.0, 0.0)
        };
        if self.sigma > 0.0 {
            self.noise.add(out, self.sigma * self.scale);
        }
    }
}
