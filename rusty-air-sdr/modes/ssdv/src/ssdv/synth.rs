// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SSDV test signal (port of C++ core/src/ssdv/ssdv_gen.cpp): SSDV packets as 2-FSK, plain (MSB first, Gaussian
//! shaped) or RTTY-framed (start bit, 8 data bits LSB first, 2 stop bits), a preamble of 0x55 bytes before the
//! first packet of each pass, noise from Eb/N0.

use super::codec::PKT_SIZE;
use super::{ID, RATE, test_jpeg};
use crate::util::NoiseSource;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::collections::VecDeque;
use std::f64::consts::PI;

#[derive(Clone, Debug)]
pub struct GenConfig {
    pub rate: f64,
    pub baud: f64,
    /// RTTY framing.
    pub asyn: bool,
    /// Peak deviation, Hz; 0: half the baud rate (at least 1200 Hz), RTTY 1.5 times (at least 500 Hz).
    pub deviation_hz: f64,
    /// Gaussian BT; 0: no shaping.
    pub gauss_bt: f64,
    pub amp: f64,
    /// Eb/N0 in dB; 99 and up: no noise.
    pub ebn0_db: f64,
    pub cfo_hz: f64,
    pub drift_hz_per_sec: f64,
    /// The transmitter's bit clock error.
    pub clock_ppm: f64,
    pub invert: bool,
    pub preamble_bytes: usize,
    pub gap_bytes: usize,
    /// The packets, sent in turn and then again.
    pub packets: Vec<[u8; PKT_SIZE]>,
    pub seed: u64,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            rate: RATE,
            baud: 1200.0,
            asyn: false,
            deviation_hz: 0.0,
            gauss_bt: 0.5,
            amp: 0.5,
            ebn0_db: 99.0,
            cfo_hz: 0.0,
            drift_hz_per_sec: 0.0,
            clock_ppm: 0.0,
            invert: false,
            preamble_bytes: 16,
            gap_bytes: 4,
            packets: super::codec::encode_packets(&test_jpeg(96, 64), "RustyAirSDR", 7, 5, false),
            seed: 1,
        }
    }
}

pub struct SsdvGen {
    c: GenConfig,
    noise: NoiseSource,
    sigma: f32,
    bits: VecDeque<u8>,
    next: usize,
    phase: f64,
    sym_phase: f64,
    cur: f64,
    smooth: f64,
    t: f64,
}

impl SsdvGen {
    pub fn new(mut c: GenConfig) -> SsdvGen {
        c.rate = if c.rate.is_finite() && c.rate > 1000.0 {
            c.rate
        } else {
            RATE
        };
        c.baud = if c.baud.is_finite() {
            c.baud.clamp(50.0, c.rate / 4.0)
        } else {
            1200.0
        };
        if c.deviation_hz.is_nan() || c.deviation_hz <= 0.0 {
            c.deviation_hz = if c.asyn {
                (c.baud * 1.5).max(500.0)
            } else {
                (c.baud * 0.5).max(1200.0)
            };
        }
        let sigma = if c.ebn0_db < 99.0 {
            let n0 = c.amp * c.amp / (c.baud * 10f64.powf(c.ebn0_db / 10.0));
            (n0 * c.rate / 2.0).sqrt() as f32
        } else {
            0.0
        };
        SsdvGen {
            noise: NoiseSource::new(c.seed),
            sigma,
            bits: VecDeque::new(),
            next: 0,
            phase: 0.0,
            sym_phase: 0.0,
            cur: 1.0,
            smooth: 0.0,
            t: 0.0,
            c,
        }
    }

    /// Seconds to send every packet once, with the preamble.
    pub fn pass_sec(&self) -> f64 {
        let per = if self.c.asyn { 11.0 } else { 8.0 };
        let bits = self.c.packets.len() as f64
            * ((PKT_SIZE + self.c.gap_bytes) as f64 * per + if self.c.asyn { 4.0 } else { 0.0 })
            + self.c.preamble_bytes as f64 * per;
        bits / self.c.baud
    }

    fn push_byte(&mut self, v: u8) {
        if !self.c.asyn {
            for i in (0..8).rev() {
                self.bits.push_back((v >> i) & 1);
            }
            return;
        }
        self.bits.push_back(0);
        for i in 0..8 {
            self.bits.push_back((v >> i) & 1);
        }
        self.bits.push_back(1);
        self.bits.push_back(1);
    }

    fn refill(&mut self) {
        if self.c.packets.is_empty() {
            self.push_byte(0x55);
            return;
        }
        if self.next == 0 {
            for _ in 0..self.c.preamble_bytes {
                self.push_byte(0x55);
            }
        }
        let p = self.c.packets[self.next];
        for v in p {
            self.push_byte(v);
        }
        self.next = (self.next + 1) % self.c.packets.len();
        for _ in 0..self.c.gap_bytes {
            self.push_byte(0x55);
        }
        if self.c.asyn {
            for _ in 0..4 {
                self.bits.push_back(1);
            }
        }
    }
}

impl Generator for SsdvGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let c = &self.c;
        let baud = c.baud * (1.0 + c.clock_ppm * 1e-6);
        let sps = c.rate / baud;
        // Gaussian filter, approximated by a one-pole smoother whose time constant follows BT
        let alpha = if c.gauss_bt > 0.0 {
            1.0 - (-1.0 / (sps * 0.35 / c.gauss_bt)).exp()
        } else {
            1.0
        };
        for o in out.iter_mut() {
            self.sym_phase += 1.0;
            if self.sym_phase >= sps {
                self.sym_phase -= sps;
                if self.bits.is_empty() {
                    self.refill();
                }
                let b = self.bits.pop_front().unwrap_or(1);
                self.cur = if b != 0 { 1.0 } else { -1.0 };
                if self.c.invert {
                    self.cur = -self.cur;
                }
            }
            let c = &self.c;
            self.smooth += (self.cur - self.smooth) * alpha;
            let f = c.cfo_hz + c.drift_hz_per_sec * self.t + c.deviation_hz * self.smooth;
            self.phase += 2.0 * PI * f / c.rate;
            if self.phase > PI {
                self.phase -= 2.0 * PI;
            } else if self.phase < -PI {
                self.phase += 2.0 * PI;
            }
            *o = Complex32::new(
                (c.amp * self.phase.cos()) as f32,
                (c.amp * self.phase.sin()) as f32,
            );
            self.t += 1.0 / c.rate;
        }
        if self.sigma > 0.0 {
            self.noise.add(out, self.sigma);
        }
    }
}
