// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! PilotAware P3i test signal (port of `core/src/p3i/p3i_gen.cpp`). Nothing is transmitted: the samples only exist in memory.
//! Four made-up aircraft circle around a reference position and each send a packet about once a second.

use super::proto::{self, Packet};
use super::{ID, RATE};
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::collections::VecDeque;
use std::f64::consts::{PI, TAU};

/// One burst at `rate`: preamble, sync, frame; NRZ smoothed by two one-bit boxcars, FM with 10 kHz deviation.
/// `raw`: the 31 bytes after the sync sent as they are (tests); `bad_crc` flips a CRC bit.
pub fn burst(
    pkt: &Packet,
    raw: Option<&[u8]>,
    bad_crc: bool,
    rate: f64,
    cfo_hz: f64,
    clock_ppm: f64,
) -> Vec<Complex32> {
    let mut by = vec![0xAAu8; 10];
    by.extend_from_slice(&proto::SYNC);
    let mut f = proto::build_frame(pkt);
    if let Some(r) = raw {
        for (i, v) in f.iter_mut().enumerate() {
            *v = r.get(i).copied().unwrap_or(0);
        }
    }
    if bad_crc {
        f[proto::AFTER_SYNC - 1] ^= 0x10;
    }
    by.extend_from_slice(&f);
    let bits: Vec<u8> = by
        .iter()
        .flat_map(|b| (0..8).rev().map(move |k| (b >> k) & 1))
        .collect();
    let spb = rate / (proto::BIT_RATE * (1.0 + clock_ppm * 1e-6));
    let pad = (spb * 3.0) as usize;
    let n = (spb * bits.len() as f64) as usize + 2 * pad;
    let nrz: Vec<f32> = (0..n)
        .map(|i| {
            let k = ((i as f64 - pad as f64) / spb).floor();
            if k >= 0.0 && (k as usize) < bits.len() {
                if bits[k as usize] == 1 { 1.0 } else { -1.0 }
            } else {
                0.0
            }
        })
        .collect();
    let w = ((spb * 0.6).round() as usize).max(1);
    let boxcar = |s: &[f32]| -> Vec<f32> {
        let mut acc = 0.0f64;
        (0..n)
            .map(|i| {
                acc += f64::from(s[i]);
                if i >= w {
                    acc -= f64::from(s[i - w]);
                }
                (acc / w as f64) as f32
            })
            .collect()
    };
    let b = boxcar(&boxcar(&nrz));
    let mut ph = 0.0f64;
    b.iter()
        .map(|&v| {
            ph = (ph + TAU * (proto::DEVIATION_HZ * f64::from(v) + cfo_hz) / rate) % TAU;
            Complex32::new(ph.cos() as f32, ph.sin() as f32)
        })
        .collect()
}

/// The test signal's settings.
#[derive(Clone, Debug)]
pub struct GenCfg {
    /// Burst power over the noise in 50 kHz, dB (above 99: no noise).
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub lat0: f64,
    pub lon0: f64,
    pub seed: u64,
}

impl Default for GenCfg {
    fn default() -> Self {
        GenCfg {
            snr_db: 25.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            lat0: 54.70,
            lon0: 25.30,
            seed: 9,
        }
    }
}

pub const IDS: [u32; 4] = [0x4CA2D1, 0x406F21, 0x3E1A07, 0x400C55];

pub struct P3iGen {
    cfg: GenCfg,
    rng: Rng,
    noise: Rng,
    amp: f32,
    sigma: f64,
    pos: i64,
    scheduled_to: i64,
    bursts: VecDeque<(i64, Vec<Complex32>)>,
}

impl P3iGen {
    pub fn new(cfg: GenCfg) -> Self {
        let sig = if cfg.snr_db > 99.0 {
            0.0
        } else {
            (RATE / 50000.0 / 10f64.powf(cfg.snr_db / 10.0) / 2.0).sqrt()
        };
        let amp = if sig > 0.4 { 0.4 / sig } else { 0.5 };
        P3iGen {
            rng: Rng::new(cfg.seed),
            noise: Rng::new(cfg.seed ^ 0x55),
            cfg,
            amp: amp as f32,
            sigma: sig * amp,
            pos: 0,
            scheduled_to: 0,
            bursts: VecDeque::new(),
        }
    }

    fn schedule_second(&mut self) {
        let sec0 = self.scheduled_to as f64 / RATE;
        for (i, &id) in IDS.iter().enumerate() {
            let fi = i as f64;
            let t = sec0 + 0.05 + 0.2 * fi + 0.03 * f64::from(self.rng.next_u32() & 15) / 16.0;
            let (r, speed) = (2500.0 + 1200.0 * fi, 35.0 + 8.0 * fi);
            let th = speed / r * t + fi;
            let lat = self.cfg.lat0 + r * th.cos() / 111320.0;
            let lon =
                self.cfg.lon0 + r * th.sin() / (111320.0 * (self.cfg.lat0 * PI / 180.0).cos());
            let pkt = Packet {
                icao: id,
                lat,
                lon,
                alt_m: 600 + 150 * i as u32,
                track_deg: ((((th + PI / 2.0) * 180.0 / PI) % 360.0 + 360.0) % 360.0) as u32,
                speed_kt: (speed * 1.944) as u32,
                ac_type: 1 + i as u8,
                msd: [0; 4],
            };
            let b = burst(&pkt, None, false, RATE, self.cfg.cfo_hz, self.cfg.clock_ppm);
            self.bursts.push_back(((t * RATE) as i64, b));
        }
        self.scheduled_to += RATE as i64;
    }
}

impl Generator for P3iGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let end = self.pos + out.len() as i64;
        while self.scheduled_to < end + (RATE * 0.5) as i64 {
            self.schedule_second();
        }
        out.fill(Complex32::new(0.0, 0.0));
        let pos = self.pos;
        self.bursts.retain(|(s0, s)| s0 + s.len() as i64 > pos);
        for (s0, s) in &self.bursts {
            let (a, b) = ((*s0).max(pos), (s0 + s.len() as i64).min(end));
            for k in a..b {
                out[(k - pos) as usize] += s[(k - s0) as usize] * self.amp;
            }
        }
        self.noise.add_noise(out, 2.0 * self.sigma * self.sigma);
        self.pos = end;
    }
}
