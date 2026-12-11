// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! KLW / TDCS test signal: the demo frame of the protocol as 1200 bit/s FFSK (1200 Hz = 1, 1800 Hz = 0) on an FM
//! carrier (2.5 kHz deviation), a burst every 0.3 s of silence, white noise at a stated SNR in 25 kHz. Nothing is
//! transmitted.

use super::proto::{Protocol, air_bits, demo_frame};
use super::{KLW, RAILWAY_RATE, TDCS};
use crate::util::{Rng, remainder};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

pub struct RailwayGen {
    protocol: Protocol,
    rate: f64,
    cfo: f64,
    deviation: f64,
    baud: f64,
    bits: Vec<u8>,
    sigma: f64,
    rng: Rng,
    phase: f64,
    tone: f64,
    burst: u64,
    period: u64,
    pos: u64,
}

impl RailwayGen {
    /// `snr_db` in 25 kHz (>= 200: none), `cfo_hz` the carrier offset, `clock_ppm` the bit clock error.
    pub fn new(
        protocol: Protocol,
        snr_db: f64,
        cfo_hz: f64,
        clock_ppm: f64,
        inverted: bool,
        seed: u64,
    ) -> RailwayGen {
        let rate = RAILWAY_RATE;
        let bits = air_bits(&demo_frame(protocol), inverted);
        let baud = 1200.0 * (1.0 + clock_ppm * 1e-6);
        let burst = (bits.len() as f64 * rate / baud).ceil() as u64;
        let sigma = if snr_db < 200.0 {
            0.4 * (rate / (2.0 * 25_000.0 * 10f64.powf(snr_db / 10.0))).sqrt()
        } else {
            0.0
        };
        RailwayGen {
            protocol,
            rate,
            cfo: cfo_hz,
            deviation: 2500.0,
            baud,
            bits,
            sigma,
            rng: Rng::new(seed),
            phase: 0.0,
            tone: 0.0,
            burst,
            period: burst + (rate * 0.3) as u64,
            pos: 0,
        }
    }
}

impl Generator for RailwayGen {
    fn mode(&self) -> ModeId {
        if self.protocol == Protocol::Tdcs {
            TDCS
        } else {
            KLW
        }
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            if self.pos < self.burst {
                let bit =
                    ((self.pos as f64 * self.baud / self.rate) as usize).min(self.bits.len() - 1);
                let f = if self.bits[bit] != 0 { 1200.0 } else { 1800.0 };
                self.tone = remainder(self.tone + 2.0 * PI * f / self.rate, 2.0 * PI);
                self.phase = remainder(
                    self.phase
                        + 2.0 * PI * (self.cfo + self.deviation * self.tone.sin()) / self.rate,
                    2.0 * PI,
                );
                *o = Complex32::new(
                    (0.4 * self.phase.cos()) as f32,
                    (0.4 * self.phase.sin()) as f32,
                );
            } else {
                *o = Complex32::new(0.0, 0.0);
            }
            self.pos += 1;
            if self.pos >= self.period {
                self.pos = 0;
            }
        }
        if self.sigma > 0.0 {
            self.rng.add_noise(out, self.sigma);
        }
    }
}
