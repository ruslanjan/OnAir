// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Sidewalk test signal: a 1 s loop with a beacon on its hop channel and a data frame on another (both within four channels
//! of the centre), plus white noise; the SNR is in 200 kHz. Port of the SidewalkSynth of core/src/sidewalk/sidewalk_rx.cpp.

use super::proto::{self, DATA, PhyFrame};
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};

pub const GW: u64 = 0x11_2233_4455;
pub const PAN: u64 = 0x0A_0B0C_0D0E;
pub const SEED: u32 = 0x1234_ABCD;
pub const DEVICE: u64 = 0x01_1223_3445;

/// The frames of the loop: (PSDU, channel offset from the centre, start in seconds).
pub fn frames() -> Vec<(Vec<u8>, i32, f64)> {
    let nb = 69;
    (0..2)
        .map(|k| {
            let psdu = if k == 0 {
                proto::build_beacon(GW, PAN, SEED, 100, 1, 0)
            } else {
                proto::build_message(DATA, DEVICE, 0, 7, &[0x5A; 40], true)
            };
            let gch = (proto::beacon_channel(SEED, 100 + k, nb) % 9) as i32 - 4;
            (psdu, gch, 0.15 + 0.45 * k as f64)
        })
        .collect()
}

pub struct SidewalkGen {
    id: ModeId,
    sig: Vec<Complex32>,
    pos: usize,
    sigma: f64,
    rng: Rng,
}

impl SidewalkGen {
    pub fn new(id: ModeId, rate: f64, snr_db: f64, cfo_hz: f64, seed: u64) -> Self {
        let rate = ((rate / 200e3).round() * 200e3).max(400e3);
        let cycle = rate as usize;
        let mut sig = vec![Complex32::new(0.0, 0.0); cycle];
        for (psdu, gch, start) in frames() {
            let iq = proto::modulate(
                &proto::encode_phy(&PhyFrame::new(psdu)),
                rate,
                gch as f64 * 200e3 + cfo_hz,
            );
            let at = (rate * start) as usize;
            for (i, v) in iq.iter().enumerate() {
                if at + i < cycle {
                    sig[at + i] += v * 0.3;
                }
            }
        }
        let sigma = if snr_db.is_finite() && snr_db < 99.0 {
            (0.09 / 10f64.powf(snr_db / 10.0) * (rate / 200e3) / 2.0).sqrt()
        } else {
            0.0
        };
        SidewalkGen {
            id,
            sig,
            pos: 0,
            sigma,
            rng: Rng::new(seed),
        }
    }

    pub fn fill(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            let mut v = self.sig[self.pos];
            self.pos = (self.pos + 1) % self.sig.len();
            if self.sigma > 0.0 {
                v += self.rng.noise(self.sigma);
            }
            *o = v;
        }
    }
}

impl Generator for SidewalkGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.fill(out);
    }
}
