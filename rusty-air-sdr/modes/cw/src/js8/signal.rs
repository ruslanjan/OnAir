// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! JS8Call test signal (port of core/src/js8/js8_gen.cpp): stations in white noise, each sending one message (a
//! heartbeat, a CQ, a directed command, free text over several frames, a relay) in its submode's slots, again every
//! few slots: 8-FSK, continuous phase, 79 symbols, 10 ms ramps, its own audio frequency, SNR (in 2500 Hz), time
//! offset and drift. The slots start at sample 0.

use super::proto::{self, FIRST, LAST, SPECS, SYMBOLS};
use crate::common::{Rng, add_noise};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

#[derive(Debug, Clone)]
pub enum Kind {
    Heartbeat,
    Cq(u8),
    /// Command code and its number (an SNR).
    Directed(u8, i32),
    /// Command (31 free text, 5 relay) and the text.
    Text(u8, String),
}

#[derive(Debug, Clone)]
pub struct Station {
    pub kind: Kind,
    pub submode: usize,
    pub call: String,
    pub grid: String,
    pub to: String,
    pub hz: f64,
    pub snr_db: f64,
    pub dt: f64,
    pub drift_hz_per_min: f64,
    pub first_slot: i64,
    /// Its message starts again this many slots after the last frame (0: once).
    pub every_slots: i64,
}

impl Default for Station {
    fn default() -> Self {
        Station {
            kind: Kind::Heartbeat,
            submode: 0,
            call: "LY2ABC".into(),
            grid: "KO24".into(),
            to: String::new(),
            hz: 1000.0,
            snr_db: -5.0,
            dt: 0.0,
            drift_hz_per_min: 0.0,
            first_slot: 0,
            every_slots: 4,
        }
    }
}

/// The C++ test stations.
pub fn test_stations() -> Vec<Station> {
    vec![
        Station {
            kind: Kind::Heartbeat,
            call: "LY2ABC".into(),
            grid: "KO24".into(),
            hz: 600.0,
            snr_db: -8.0,
            every_slots: 1,
            ..Station::default()
        },
        Station {
            kind: Kind::Cq(0),
            call: "DL1XYZ".into(),
            grid: "JO62".into(),
            hz: 1100.0,
            snr_db: -12.0,
            dt: 0.4,
            every_slots: 4,
            ..Station::default()
        },
        Station {
            kind: Kind::Directed(25, -12),
            call: "OK1XX".into(),
            grid: "JN79".into(),
            to: "LY2ABC".into(),
            hz: 1500.0,
            snr_db: -6.0,
            first_slot: 1,
            every_slots: 4,
            ..Station::default()
        },
        Station {
            kind: Kind::Text(31, "HELLO FROM LONDON. HOW COPY?".into()),
            call: "G4ABC".into(),
            grid: "IO91".into(),
            to: "DL1XYZ".into(),
            hz: 1900.0,
            snr_db: -4.0,
            dt: -0.3,
            every_slots: 2,
            ..Station::default()
        },
        Station {
            kind: Kind::Text(5, "SP5AB PLEASE RELAY. TNX".into()),
            call: "EA3XYZ".into(),
            grid: "JN11".into(),
            to: "OK1XX".into(),
            hz: 2400.0,
            snr_db: -6.0,
            every_slots: 3,
            ..Station::default()
        },
        Station {
            kind: Kind::Heartbeat,
            submode: 1,
            call: "YL2XYZ".into(),
            grid: "KO26".into(),
            hz: 2800.0,
            snr_db: -2.0,
            every_slots: 1,
            ..Station::default()
        },
        Station {
            kind: Kind::Cq(7),
            submode: 2,
            call: "ES1ABC".into(),
            grid: "KO29".into(),
            hz: 350.0,
            snr_db: 0.0,
            first_slot: 1,
            every_slots: 1,
            ..Station::default()
        },
    ]
}

/// The tones of each frame of a station's message.
pub fn station_frames(g: &Station) -> Vec<[u8; SYMBOLS]> {
    let fr: Vec<([u8; 72], u8)> = match &g.kind {
        Kind::Heartbeat => proto::pack_heartbeat(&g.call, &g.grid)
            .map(|m| vec![(m, FIRST | LAST)])
            .unwrap_or_default(),
        Kind::Cq(i) => proto::pack_cq(&g.call, &g.grid, *i)
            .map(|m| vec![(m, FIRST | LAST)])
            .unwrap_or_default(),
        Kind::Directed(c, n) => proto::build_message(&g.call, &g.to, *c, *n, ""),
        Kind::Text(c, t) => proto::build_message(&g.call, &g.to, *c, 0, t),
    };
    fr.iter()
        .map(|(m, f)| proto::tones(g.submode, &proto::frame_bits(m, *f)))
        .collect()
}

struct Sender {
    s: Station,
    frames: Vec<[u8; SYMBOLS]>,
    amp: f64,
    ph: f64,
}

pub struct Js8Gen {
    rate: f64,
    sigma: f32,
    snd: Vec<Sender>,
    noise: Rng,
    n: u64,
}

impl Js8Gen {
    pub fn new(rate: f64, stations: Vec<Station>, noise_sigma: f32, seed: u64) -> Js8Gen {
        let sig = if noise_sigma > 0.0 {
            noise_sigma as f64
        } else {
            0.02
        };
        let snd = stations
            .into_iter()
            .map(|s| Sender {
                frames: station_frames(&s),
                amp: (2.0 * sig * sig * 2500.0 / rate * 10f64.powf(s.snr_db / 10.0)).sqrt(),
                ph: 0.0,
                s,
            })
            .filter(|s| !s.frames.is_empty())
            .collect();
        Js8Gen {
            rate,
            sigma: noise_sigma,
            snd,
            noise: Rng::new(seed),
            n: 0,
        }
    }

    pub fn fill(&mut self, out: &mut [Complex32]) {
        let dt = 1.0 / self.rate;
        out.fill(Complex32::default());
        for g in self.snd.iter_mut() {
            let sp = SPECS[g.s.submode.min(2)];
            let (p, baud, dur) = (sp.period, sp.baud(), sp.dur_sec());
            let nf = g.frames.len() as i64;
            let cyc = nf + g.s.every_slots.max(0);
            for (i, o) in out.iter_mut().enumerate() {
                let t = (self.n + i as u64) as f64 * dt;
                let off = sp.start_sec + g.s.dt;
                let k = ((t - off) / p).floor();
                let tt = t - (k * p + off);
                if tt < 0.0 || tt >= dur {
                    continue;
                }
                let rel = k as i64 - g.s.first_slot;
                if rel < 0 || (g.s.every_slots <= 0 && rel >= nf) {
                    continue;
                }
                let idx = if g.s.every_slots <= 0 { rel } else { rel % cyc };
                if idx >= nf {
                    continue;
                }
                let sym = ((tt * baud) as usize).min(SYMBOLS - 1);
                let f = g.s.hz
                    + g.s.drift_hz_per_min * t / 60.0
                    + g.frames[idx as usize][sym] as f64 * baud;
                g.ph = (g.ph + 2.0 * PI * f * dt) % (2.0 * PI);
                let edge = (tt.min(dur - tt) / 0.01).min(1.0);
                let a = g.amp * (0.5 - 0.5 * (PI * edge).cos());
                *o += Complex32::new((a * g.ph.cos()) as f32, (a * g.ph.sin()) as f32);
            }
        }
        self.n += out.len() as u64;
        add_noise(out, self.sigma, &mut self.noise);
    }
}

impl Generator for Js8Gen {
    fn mode(&self) -> ModeId {
        super::ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.fill(out);
    }
}
