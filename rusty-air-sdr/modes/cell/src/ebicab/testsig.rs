// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Eurobalise up-link test signal: bursts of continuous-phase FSK (+-282.5 kHz around the channel centre, 564.48
//! kbit/s), each repeating one telegram from a random starting bit, with quiet gaps between them.

use super::EBICAB;
use super::proto::{BIT_RATE, FREQ_ONE_HZ, FREQ_ZERO_HZ, Header, encode, user_bits_from_header};
use crate::util::{Rng, wrap};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

/// A test telegram: header NID_C 466, the given group and position, random payload after the end-of-information packet.
pub fn test_telegram(lng: bool, nid_bg: i32, n_pig: i32) -> Vec<u8> {
    let h = Header {
        q_updown: 1,
        m_version: 33,
        n_pig,
        n_total: 2,
        m_mcount: 255,
        nid_c: 466,
        nid_bg,
        q_link: 1,
        first_packet: 255,
        ..Header::default()
    };
    let mut u = user_bits_from_header(&h, if lng { 830 } else { 210 });
    let mut g = Rng::new((nid_bg * 31 + n_pig) as u64);
    for b in u.iter_mut().skip(58) {
        *b = (g.next_u32() & 1) as u8;
    }
    (1..4096)
        .map(|b| encode(&u, lng, b))
        .find(|t| !t.is_empty())
        .unwrap_or_default()
}

#[derive(Clone, Debug)]
pub struct EbicabGenConfig {
    pub rate: f64,
    pub cfo_hz: f64,
    /// Data rate error in ppm (the standard allows 2.5 %).
    pub clock_ppm: f64,
    /// Eb/N0 in dB; >= 99: no noise.
    pub ebn0_db: f64,
    pub amp: f64,
    pub invert: bool,
    pub burst_sec: f64,
    pub gap_sec: f64,
    pub telegrams: Vec<Vec<u8>>,
    pub seed: u64,
}

impl EbicabGenConfig {
    pub fn new(rate: f64) -> EbicabGenConfig {
        EbicabGenConfig {
            rate,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            ebn0_db: 99.0,
            amp: 0.4,
            invert: false,
            burst_sec: 0.006,
            gap_sec: 0.020,
            telegrams: vec![
                test_telegram(true, 1201, 0),
                test_telegram(true, 1201, 1),
                test_telegram(false, 1202, 0),
            ],
            seed: 1,
        }
    }
}

pub struct EbicabGen {
    c: EbicabGenConfig,
    rng: Rng,
    phase: f64,
    sigma: f64,
    tel_idx: usize,
    in_burst: bool,
    left: f64,
    cur: Vec<u8>,
    bit_pos: usize,
    bit_frac: f64,
}

impl EbicabGen {
    pub fn new(c: EbicabGenConfig) -> EbicabGen {
        let sigma = if c.ebn0_db < 99.0 {
            let n0 = c.amp * c.amp / (BIT_RATE * 10f64.powf(c.ebn0_db / 10.0));
            (n0 * c.rate / 2.0).sqrt()
        } else {
            0.0
        };
        EbicabGen {
            rng: Rng::new(c.seed),
            c,
            phase: 0.0,
            sigma,
            tel_idx: 0,
            in_burst: false,
            left: 0.002,
            cur: Vec::new(),
            bit_pos: 0,
            bit_frac: 0.0,
        }
    }

    fn next_phase(&mut self) {
        self.in_burst = !self.in_burst;
        if self.in_burst {
            self.left += self.c.burst_sec;
            if self.c.telegrams.is_empty() {
                self.cur = (0..400).map(|_| (self.rng.next_u32() & 1) as u8).collect();
            } else {
                self.cur = self.c.telegrams[self.tel_idx].clone();
                self.tel_idx = (self.tel_idx + 1) % self.c.telegrams.len();
            }
            if self.cur.is_empty() {
                self.cur = vec![0; 32];
            }
            self.bit_pos = self.rng.next_u32() as usize % self.cur.len();
            self.bit_frac = 0.0;
        } else {
            self.left += self.c.gap_sec;
        }
    }
}

impl Generator for EbicabGen {
    fn mode(&self) -> ModeId {
        EBICAB
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let dt = 1.0 / self.c.rate;
        let bit_dur = 1.0 / (BIT_RATE * (1.0 + self.c.clock_ppm * 1e-6));
        let dev = 0.5 * (FREQ_ONE_HZ - FREQ_ZERO_HZ);
        for o in out.iter_mut() {
            self.left -= dt;
            if self.left <= 0.0 {
                self.next_phase();
            }
            let mut v = Complex32::new(0.0, 0.0);
            if self.in_burst {
                self.bit_frac += dt;
                if self.bit_frac >= bit_dur {
                    self.bit_frac -= bit_dur;
                    self.bit_pos = (self.bit_pos + 1) % self.cur.len();
                }
                let bit = self.cur[self.bit_pos] ^ u8::from(self.c.invert);
                let f = self.c.cfo_hz + if bit != 0 { dev } else { -dev };
                self.phase = wrap(self.phase + 2.0 * PI * f / self.c.rate);
                v = Complex32::new(
                    (self.c.amp * self.phase.cos()) as f32,
                    (self.c.amp * self.phase.sin()) as f32,
                );
            }
            *o = v + self.rng.noise(self.sigma);
        }
    }
}
