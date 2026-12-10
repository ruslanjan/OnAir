// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The LR-FHSS test signal: four LoRaWAN uplinks (unconfirmed data, DevAddr 26010100 - 26010103, FPort 1, 10 bytes), each on
//! its own hop sequence with three header replicas, one after the other with 0.8 s of noise between. The SNR is that of one
//! hop in one symbol-rate bandwidth (488 Hz). Port of LrfhssSynth in core/src/lrfhss/lrfhss_rx.cpp; each packet is rendered
//! when its turn comes, so only one is held in memory.

use super::proto::{Params, add_packet, packet_seconds};
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_mode_mesh::proto::lorawan_data;

/// Test-signal settings.
#[derive(Clone, Debug)]
pub struct GenConfig {
    pub rate: f64,
    /// Coding rate code: 0 = 1/3, 1 = 2/3, 2 = 1/2, 3 = 5/6.
    pub cr: u8,
    pub ocw_khz: f64,
    /// SNR in 488 Hz (>= 99: no noise).
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub ppm: f64,
    pub seed: u64,
}

impl GenConfig {
    pub fn new(rate: f64) -> Self {
        GenConfig {
            rate,
            cr: 0,
            ocw_khz: 137.0,
            snr_db: 20.0,
            cfo_hz: 0.0,
            ppm: 0.0,
            seed: 11,
        }
    }
}

/// The PHY payload of test packet `k` (0..3).
pub fn test_phy(k: u32) -> Vec<u8> {
    let frm: Vec<u8> = (0..10).map(|i| 0x30 + (k as u8) * 16 + i).collect();
    lorawan_data(
        2,
        0x2601_0100 + k,
        false,
        100 + k as u16,
        &[],
        Some(1),
        &frm,
        0xA5C3_0000 + k,
    )
}

pub fn test_params(c: &GenConfig, k: u32) -> Params {
    Params {
        cr: c.cr.min(3),
        ocw_khz: c.ocw_khz,
        headers: 3,
        seq_id: 17 + 41 * k,
        ..Params::default()
    }
}

/// Length of one packet's slot (packet + 0.8 s).
pub fn cycle_seconds(c: &GenConfig, k: u32) -> f64 {
    packet_seconds(&test_params(c, k), test_phy(k).len()) + 0.8
}

pub struct LrfhssGen {
    id: ModeId,
    c: GenConfig,
    sigma: f64,
    rng: Rng,
    cur: u32,
    buf: Vec<Complex32>,
    pos: usize,
}

impl LrfhssGen {
    pub fn new(id: ModeId, c: GenConfig) -> Self {
        let sigma2 = 0.04 * c.rate / (super::proto::SYM_RATE * 10f64.powf(c.snr_db / 10.0));
        let sigma = if c.snr_db >= 99.0 {
            0.0
        } else {
            (sigma2 / 2.0).sqrt()
        };
        let rng = Rng::new(c.seed);
        let mut g = LrfhssGen {
            id,
            c,
            sigma,
            rng,
            cur: 0,
            buf: Vec::new(),
            pos: 0,
        };
        g.render();
        g
    }

    fn render(&mut self) {
        let k = self.cur;
        let p = test_params(&self.c, k);
        let phy = test_phy(k);
        let n = (cycle_seconds(&self.c, k) * self.c.rate) as usize;
        self.buf.clear();
        self.buf.resize(n, Complex32::new(0.0, 0.0));
        add_packet(
            &mut self.buf,
            self.c.rate,
            0.2 * self.c.rate,
            &p,
            &phy,
            self.c.cfo_hz,
            0.2,
            self.c.ppm,
        );
        self.pos = 0;
    }

    pub fn fill(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            if self.pos >= self.buf.len() {
                self.cur = (self.cur + 1) % 4;
                self.render();
            }
            let mut v = self.buf.get(self.pos).copied().unwrap_or_default();
            if self.sigma > 0.0 {
                v += self.rng.noise(self.sigma);
            }
            *o = v;
            self.pos += 1;
        }
    }
}

impl Generator for LrfhssGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.fill(out);
    }
}
