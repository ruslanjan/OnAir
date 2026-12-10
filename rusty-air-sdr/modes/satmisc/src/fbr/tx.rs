// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Fleet Broadcast test signal (port of `core/src/fbr/fbr_gen.cpp`). Nothing is transmitted.
//!
//! SIMULATED: differential BPSK at 1200 Bd carrying 16 channels of one bit per 16-bit frame, built from the public
//! description only. The real sync pattern of channel 0 is not published: the generator uses a 31-bit m-sequence of its
//! own (x^5 + x^3 + 1), so only the modem, the frame finder and the channel classifier can be tested with it. Pulse
//! edges are half-cosine over a quarter symbol either side of each boundary.

use crate::common::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

fn mix64(mut z: u64) -> u64 {
    z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// The m-sequence x^5 + x^3 + 1, period 31.
pub fn pn31(frame: u64) -> u8 {
    let mut s = 0x1Fu32;
    let mut seq = [0u8; 31];
    for v in seq.iter_mut() {
        *v = (s & 1) as u8;
        let nb = ((s >> 4) ^ (s >> 2)) & 1;
        s = ((s << 1) | nb) & 0x1F;
    }
    seq[(frame % 31) as usize]
}

pub const SYNC_PERIOD: usize = 31;

/// What a scenario sends.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scenario {
    /// ch0 sync, ch1 and ch4 reversals, ch2 idle 1, ch3 idle 0, the rest random.
    Mixed,
    /// Sync and idle only.
    SyncIdle,
    NoiseOnly,
    /// A plain unmodulated carrier.
    Carrier,
    /// Random on every channel (no sync).
    Random,
}

/// The bit a scenario sends on a channel in a frame (before differential coding and polarity).
pub fn test_bit(sc: Scenario, channel: usize, frame: u64) -> u8 {
    let rnd = |c: usize| (mix64(((c as u64) << 48) ^ frame ^ 0x5151) & 1) as u8;
    match sc {
        Scenario::Mixed => match channel {
            0 => pn31(frame),
            1 | 4 => (frame & 1) as u8,
            2 => 1,
            3 => 0,
            c => rnd(c),
        },
        Scenario::SyncIdle => {
            if channel == 0 {
                pn31(frame)
            } else {
                (channel & 1) as u8
            }
        }
        Scenario::Random => rnd(channel),
        _ => 0,
    }
}

pub struct FbrGen {
    pub rate: f64,
    pub scenario: Scenario,
    pub invert: bool,
    /// Carrier offset from the centre, Hz.
    pub offset_hz: f64,
    pub clock_ppm: f64,
    /// Slow flat fading at 0.5 Hz, dB.
    pub fade_depth_db: f64,
    pub doppler_hz_per_s: f64,
    amp: f64,
    sigma: f64,
    rng: Rng,
    tpos: f64,
    next_idx: u64,
    state: u8,
    prev_a: f64,
    cur_a: f64,
    next_a: f64,
    car_ph: f64,
    t: f64,
}

impl FbrGen {
    /// `snr_db`: symbol power over noise power in 1.2 kHz.
    pub fn new(rate: f64, snr_db: f64, scenario: Scenario) -> FbrGen {
        let rate = if rate.is_finite() && rate >= 4800.0 {
            rate
        } else {
            76_800.0
        };
        let snr = 10f64.powf(snr_db / 10.0);
        // total power 0.04 (rms 0.2); the noise power in 1.2 kHz is 2 sigma^2 x 1200 / rate
        let mut amp = 0.2 / (1.0 + rate / (1200.0 * snr)).sqrt();
        let mut sigma = amp * (rate / (2.0 * 1200.0 * snr)).sqrt();
        if scenario == Scenario::NoiseOnly {
            amp = 0.0;
            sigma = 0.15;
        }
        let mut g = FbrGen {
            rate,
            scenario,
            invert: false,
            offset_hz: 1500.0,
            clock_ppm: 0.0,
            fade_depth_db: 0.0,
            doppler_hz_per_s: 0.0,
            amp,
            sigma,
            rng: Rng::new(1),
            tpos: 0.0,
            next_idx: 0,
            state: 0,
            prev_a: 1.0,
            cur_a: 1.0,
            next_a: 1.0,
            car_ph: 0.0,
            t: 0.0,
        };
        g.cur_a = g.advance();
        g.prev_a = g.cur_a;
        g.next_a = g.advance();
        g
    }

    /// The amplitude of the next symbol: a bit 1 flips the phase (differential BPSK).
    fn advance(&mut self) -> f64 {
        let bit = test_bit(
            self.scenario,
            (self.next_idx % 16) as usize,
            self.next_idx / 16,
        ) ^ u8::from(self.invert);
        self.state ^= bit;
        self.next_idx += 1;
        if self.state != 0 { -1.0 } else { 1.0 }
    }

    fn pulse(&self) -> f64 {
        let w = 0.25;
        if self.tpos < w {
            let x = (self.tpos + w) / (2.0 * w);
            return self.prev_a + (self.cur_a - self.prev_a) * (1.0 - (PI * x).cos()) / 2.0;
        }
        if self.tpos > 1.0 - w {
            let x = (self.tpos - (1.0 - w)) / (2.0 * w);
            return self.cur_a + (self.next_a - self.cur_a) * (1.0 - (PI * x).cos()) / 2.0;
        }
        self.cur_a
    }
}

impl Generator for FbrGen {
    fn mode(&self) -> ModeId {
        ModeId("fleet_broadcast_uhf_satcom")
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let sym_per_sample = 1200.0 * (1.0 + self.clock_ppm * 1e-6) / self.rate;
        let gmin = 10f64.powf(-self.fade_depth_db.max(0.0) / 20.0);
        for o in out.iter_mut() {
            let f = self.offset_hz + self.doppler_hz_per_s * self.t;
            self.car_ph = (self.car_ph + 2.0 * PI * f / self.rate).rem_euclid(2.0 * PI);
            let g = if self.fade_depth_db > 0.0 {
                (1.0 + gmin) / 2.0 + (1.0 - gmin) / 2.0 * (2.0 * PI * 0.5 * self.t).cos()
            } else {
                1.0
            };
            let a = match self.scenario {
                Scenario::Carrier => self.amp * g,
                Scenario::NoiseOnly => 0.0,
                _ => self.amp * g * self.pulse(),
            };
            let s = Complex32::new(
                (a * self.car_ph.cos()) as f32,
                (a * self.car_ph.sin()) as f32,
            );
            *o = s + self.rng.cgauss(self.sigma);
            self.t += 1.0 / self.rate;
            self.tpos += sym_per_sample;
            while self.tpos >= 1.0 {
                self.tpos -= 1.0;
                self.prev_a = self.cur_a;
                self.cur_a = self.next_a;
                self.next_a = self.advance();
            }
        }
    }
}
