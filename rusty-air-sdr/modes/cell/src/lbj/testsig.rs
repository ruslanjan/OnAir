// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LBJ test signal: an endless loop of LBJ bursts (576-bit preamble, POCSAG 1200 bit/s, FM with about 4.2 kHz
//! deviation) carrying fake train data, 0.6 s of silence between them. Nothing is transmitted.

use super::LBJ;
use super::pocsag::{GenPage, burst_bits};
use super::proto::{ADDR_BASIC, format_basic};
use crate::util::{Rng, noise_sigma};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

const BAUD: f64 = 1200.0;
const GAP_SEC: f64 = 0.6;
const EDGE: f64 = 0.3;

/// (train, speed km/h, km post in 0.1 km, direction): what one cycle of the test signal carries.
pub const TEST_MESSAGES: &[(&str, i32, i32, &str)] = &[
    ("19533", 67, 382, "down"),
    ("10482", 112, 12046, "up"),
    ("23017", 0, 50, "down"),
    ("41206", 86, 3119, "up"),
];

pub struct LbjGen {
    rate: f64,
    cfo: f64,
    dev: f64,
    inv: bool,
    bits: Vec<Vec<u8>>,
    idx: usize,
    pos: i64,
    len: i64,
    phase: f64,
    amp: f32,
    sigma: f64,
    rng: Rng,
}

impl LbjGen {
    /// `snr_db`: carrier over noise in 25 kHz (>= 99 = no noise). `cfo_hz`: carrier offset. `rate_scale`: the bit
    /// clock relative to 1200 bit/s (1.0 = exact).
    pub fn new(rate: f64, snr_db: f64, cfo_hz: f64, inverted: bool, seed: u64) -> LbjGen {
        let bits = TEST_MESSAGES
            .iter()
            .map(|m| {
                let p = GenPage {
                    ric: ADDR_BASIC,
                    function: if m.3 == "up" { 3 } else { 1 },
                    digits: format_basic(m.0, m.1, m.2),
                };
                burst_bits(&[p], 576)
            })
            .collect();
        let amp = 0.45f32;
        let mut g = LbjGen {
            rate,
            cfo: cfo_hz,
            dev: 4200.0,
            inv: inverted,
            bits,
            idx: 0,
            pos: 0,
            len: 0,
            phase: 0.0,
            amp,
            sigma: noise_sigma((amp * amp) as f64, snr_db, 25_000.0, rate),
            rng: Rng::new(seed),
        };
        g.enter();
        g
    }

    fn enter(&mut self) {
        self.pos = 0;
        self.len = (self.bits[self.idx].len() as f64 / BAUD * self.rate).round() as i64;
    }
}

impl Generator for LbjGen {
    fn mode(&self) -> ModeId {
        LBJ
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let w0 = 2.0 * PI * self.cfo / self.rate;
        for o in out.iter_mut() {
            let mut v = Complex32::new(0.0, 0.0);
            let b = &self.bits[self.idx];
            if self.pos < self.len {
                let ts = self.pos as f64 / self.rate;
                let u = ts * BAUD;
                let nb = b.len() as i64;
                let k = (u as i64).min(nb - 1);
                let fr = u - k as f64;
                let lev = |j: i64| if b[j as usize] != 0 { -1.0 } else { 1.0 }; // a 1 is the lower frequency
                let mut l = lev(k);
                if fr < EDGE && k > 0 {
                    l = lev(k - 1) + (l - lev(k - 1)) * (0.5 + 0.5 * (PI / 2.0 * fr / EDGE).sin());
                } else if fr > 1.0 - EDGE && k + 1 < nb {
                    l += (lev(k + 1) - l) * (0.5 - 0.5 * (PI / 2.0 * (1.0 - fr) / EDGE).sin());
                }
                let f = if self.inv { -l } else { l } * self.dev;
                self.phase = crate::util::wrap(self.phase + w0 + 2.0 * PI * f / self.rate);
                let ramp = (ts / 0.001)
                    .min((self.len as f64 / self.rate - ts) / 0.001)
                    .clamp(0.0, 1.0);
                let a = self.amp * ramp as f32;
                v = Complex32::new(a * self.phase.cos() as f32, a * self.phase.sin() as f32);
            }
            *o = v + self.rng.noise(self.sigma);
            self.pos += 1;
            if self.pos >= self.len + (GAP_SEC * self.rate).round() as i64 {
                self.idx = (self.idx + 1) % self.bits.len();
                self.enter();
            }
        }
    }
}
