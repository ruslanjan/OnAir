// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FLARM test signal (port of `core/src/flarm/flarm_gen.cpp`). Nothing is transmitted: the samples only exist in memory.
//! Made-up gliders and light aircraft circle around a reference position and send V6 packets about once a second on 868.2
//! and 868.4 MHz (radio at 868.3 MHz); one has the no-track flag, one the stealth flag, one sends the newer protocol.
//! Packets are encrypted for the generator's clock: the computer's clock when it is made, or a set time.

use super::proto::{self, V6};
use super::{ID, RATE};
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::collections::VecDeque;
use std::f64::consts::{PI, TAU};

/// One transmission.
#[derive(Clone, Debug, Default)]
pub struct Tx {
    pub pkt: V6,
    /// Unix seconds the payload is encrypted for.
    pub key_time: u32,
    /// 24 bytes sent as they are (the newer protocol, garbage), else the encrypted `pkt`.
    pub raw: Option<Vec<u8>>,
    pub cfo_hz: f64,
    pub bad_crc: bool,
}

fn chips_of(tx: &Tx) -> Vec<u8> {
    let pay: [u8; proto::PAYLOAD_BYTES] = match &tx.raw {
        Some(r) => std::array::from_fn(|i| r.get(i).copied().unwrap_or(0)),
        None => proto::encode_v6(&tx.pkt, tx.key_time),
    };
    let mut chips: Vec<u8> = (0..16).map(|i| (i & 1) as u8).collect();
    let mut f = proto::frame_to_chips(&pay, true);
    if tx.bad_crc {
        let o = 64 + 40;
        f[o] ^= 1;
        f[o + 1] ^= 1;
    }
    chips.extend(f);
    chips
}

/// One burst at the channel's own centre: GFSK +-50 kHz, BT 0.5, Manchester chips, a short preamble.
pub fn burst(tx: &Tx, rate: f64, clock_ppm: f64) -> Vec<Complex32> {
    let chips = chips_of(tx);
    let tchip = (1.0 + clock_ppm * 1e-6) / proto::CHIP_RATE;
    let sigma = 0.2650 * tchip;
    let n = ((chips.len() + 6) as f64 * tchip * rate) as usize;
    let fr: Vec<f32> = (0..n)
        .map(|i| {
            let t = i as f64 / rate / tchip - 3.0;
            let c = (t.floor().max(0.0) as usize).min(chips.len() - 1);
            if chips[c] != 0 { 1.0 } else { -1.0 }
        })
        .collect();
    let half = (3.0 * sigma * rate).ceil() as i64;
    let mut g: Vec<f64> = (-half..=half)
        .map(|k| {
            let x = k as f64 / rate / sigma;
            (-0.5 * x * x).exp()
        })
        .collect();
    let gs: f64 = g.iter().sum();
    g.iter_mut().for_each(|v| *v /= gs);
    let mut ph = 0.0f64;
    let mut out: Vec<Complex32> = (0..n as i64)
        .map(|i| {
            let s: f64 = (-half..=half)
                .map(|k| {
                    g[(k + half) as usize] * f64::from(fr[(i + k).clamp(0, n as i64 - 1) as usize])
                })
                .sum();
            ph = (ph + TAU * (50000.0 * s + tx.cfo_hz) / rate) % TAU;
            Complex32::new(ph.cos() as f32, ph.sin() as f32)
        })
        .collect();
    let ramp = (n / 2).min((rate * 4e-6) as usize + 1);
    for i in 0..ramp {
        let a = i as f32 / ramp as f32;
        out[i] *= a;
        out[n - 1 - i] *= a;
    }
    out
}

/// The made-up aircraft: id, address type, aircraft type, no-track, stealth, newer protocol.
pub const DEMO: [(u32, u8, u8, bool, bool, bool); 6] = [
    (0xDD1234, proto::ADDR_FLARM, 1, false, false, false),
    (0xDDA5B6, proto::ADDR_FLARM, 2, false, false, false),
    (0x3F7C11, proto::ADDR_ICAO, 8, false, false, false),
    (0xDD9999, proto::ADDR_FLARM, 1, true, false, false),
    (0xDD8888, proto::ADDR_FLARM, 7, false, true, false),
    (0xDD7777, proto::ADDR_FLARM, 1, false, false, true),
];

#[derive(Clone, Debug)]
pub struct GenCfg {
    /// A packet's power over the noise in 200 kHz, dB (above 99: no noise).
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub lat0: f64,
    pub lon0: f64,
    /// Unix time of the first sample (None: the computer's clock).
    pub unix0: Option<f64>,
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
            unix0: None,
            seed: 5,
        }
    }
}

pub struct FlarmGen {
    cfg: GenCfg,
    unix0: f64,
    rng: Rng,
    noise: Rng,
    amp: f32,
    sigma: f64,
    pos: i64,
    scheduled_to: i64,
    bursts: VecDeque<(i64, usize, Vec<Complex32>)>,
    lo: [[Complex32; 8]; 2],
}

impl FlarmGen {
    pub fn new(cfg: GenCfg) -> Self {
        let unix0 = cfg.unix0.unwrap_or_else(|| {
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_secs_f64())
                .unwrap_or(1.8e9)
        });
        let sig = if cfg.snr_db > 99.0 {
            0.0
        } else {
            (RATE / 200000.0 / 10f64.powf(cfg.snr_db / 10.0) / 2.0).sqrt()
        };
        let amp = if sig > 0.4 { 0.4 / sig } else { 0.5 };
        let lo = std::array::from_fn(|c| {
            let f = if c == 1 { 100e3 } else { -100e3 };
            std::array::from_fn(|n| {
                let a = TAU * f * n as f64 / RATE;
                Complex32::new(a.cos() as f32, a.sin() as f32)
            })
        });
        FlarmGen {
            rng: Rng::new(cfg.seed),
            noise: Rng::new(cfg.seed ^ 0xAA),
            cfg,
            unix0,
            amp: amp as f32,
            sigma: sig * amp,
            pos: 0,
            scheduled_to: 0,
            bursts: VecDeque::new(),
            lo,
        }
    }

    fn schedule_second(&mut self) {
        let sec0 = self.scheduled_to as f64 / RATE;
        for (i, &(id, addr_type, ac_type, no_track, stealth, newer)) in DEMO.iter().enumerate() {
            let fi = i as f64;
            let t = sec0 + 0.05 + 0.15 * fi + 0.04 * f64::from(self.rng.next_u32() & 15) / 16.0;
            let channel = (i + sec0 as usize) & 1;
            let mut tx = Tx {
                key_time: (self.unix0 + t) as u32,
                cfo_hz: self.cfg.cfo_hz,
                ..Tx::default()
            };
            if newer {
                let mut r: Vec<u8> = (0..proto::PAYLOAD_BYTES)
                    .map(|_| self.rng.next_u32() as u8)
                    .collect();
                r[..3].copy_from_slice(&id.to_le_bytes()[..3]);
                r[3] = 0x22;
                tx.raw = Some(r);
            } else {
                let r = 3000.0 + 1500.0 * fi;
                let speed = if i == 2 { 38.0 } else { 24.0 + 2.0 * fi };
                let th = speed / r * ((self.unix0 - 1.7e9) % 100_000.0 + t) + fi;
                let lat = self.cfg.lat0 + r * th.cos() / 111320.0;
                let lon =
                    self.cfg.lon0 + r * th.sin() / (111320.0 * (self.cfg.lat0 * PI / 180.0).cos());
                let p = &mut tx.pkt;
                p.addr = id;
                p.addr_type = addr_type;
                p.aircraft_type = ac_type;
                p.no_track = no_track;
                p.stealth = stealth;
                (p.lat19, p.lon20) = proto::pack_position(lat, lon);
                p.alt = (900.0 + 120.0 * fi + 100.0 * (0.1 * t).sin()) as u32;
                let track = (((th + PI / 2.0) * 180.0 / PI) % 360.0 + 360.0) % 360.0;
                proto::pack_velocity(speed, track, if i == 1 { 3.2 } else { -0.6 + 0.4 * fi }, p);
            }
            let b = burst(&tx, RATE, self.cfg.clock_ppm);
            self.bursts.push_back(((t * RATE) as i64, channel, b));
        }
        self.scheduled_to += RATE as i64;
    }
}

impl Generator for FlarmGen {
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
        self.bursts.retain(|(s0, _, s)| s0 + s.len() as i64 > pos);
        for (s0, ch, s) in &self.bursts {
            let (a, b) = ((*s0).max(pos), (s0 + s.len() as i64).min(end));
            for k in a..b {
                out[(k - pos) as usize] +=
                    s[(k - s0) as usize] * self.lo[*ch][(k & 7) as usize] * self.amp;
            }
        }
        self.noise.add_noise(out, 2.0 * self.sigma * self.sigma);
        self.pos = end;
    }
}
