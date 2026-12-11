// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Bluetooth Classic (BR/EDR) discovery: devices and piconets from their access codes (LAP), and discoverable devices from their inquiry
//! responses (FHS: address, class of device), over the 1 MHz channels a 20 Msps capture holds. Port of core/src/btc; the baseband pieces
//! follow libbtbb (GPL-2.0-or-later, see proto.rs). Receive only: nothing pages, inquires or answers; no payload beyond the FHS is read.

pub mod proto;
pub mod rx;
#[cfg(test)]
mod tests;

use crate::util::{Noise, Rng, erf};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use proto::{Fhs, GIAC, make_access_code, make_fhs_packet};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("bluetooth_classic");
pub const RATE: f64 = 20e6;
const DEV: f64 = 160e3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Kind {
    Id,
    Response,
    Piconet,
}

#[derive(Clone, Debug)]
pub struct GenDevice {
    pub kind: Kind,
    /// Id: the LAP sent (the GIAC for an inquiry); Piconet: the master's LAP
    pub lap: u32,
    pub fhs: Fhs,
    pub hdr_clk: u32,
    /// k: 2402 + k MHz
    pub channel: i32,
    pub offset_hz: f64,
    pub level_db: f64,
    pub period: f64,
    pub phase: f64,
    pub truncate: f64,
}

impl Default for GenDevice {
    fn default() -> Self {
        GenDevice {
            kind: Kind::Id,
            lap: GIAC,
            fhs: Fhs::default(),
            hdr_clk: 0,
            channel: 0,
            offset_hz: 0.,
            level_db: 0.,
            period: 0.5,
            phase: 0.,
            truncate: 1.,
        }
    }
}

#[derive(Clone, Debug)]
pub struct GenConfig {
    pub rate: f64,
    pub center_hz: f64,
    /// carrier to noise of a 0 dB device in 1 MHz; >= 99: no noise
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub amp: f64,
    pub seed: u32,
    pub devs: Vec<GenDevice>,
    /// a 20 MHz wide noise burst every second from this time (s), -1 none
    pub wifi_at: f64,
    pub wifi_len: f64,
    pub wifi_db: f64,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            rate: RATE,
            center_hz: 2441e6,
            snr_db: 30.,
            cfo_hz: 0.,
            amp: 0.1,
            seed: 1,
            devs: test_scene(),
            wifi_at: -1.,
            wifi_len: 300e-6,
            wifi_db: 10.,
        }
    }
}

/// A phone and a headset answering inquiries, a scanning laptop (GIAC IDs) and two piconets, on channels around 2441 MHz.
pub fn test_scene() -> Vec<GenDevice> {
    let resp =
        |lap: u32, uap: u8, nap: u16, cod: u32, ch: i32, off: f64, per: f64, ph: f64, hc: u32| {
            GenDevice {
                kind: Kind::Response,
                channel: ch,
                offset_hz: off,
                period: per,
                phase: ph,
                hdr_clk: hc,
                fhs: Fhs {
                    lap,
                    uap,
                    nap,
                    cod,
                    clk: 0x123456 + lap % 1000,
                    scan_rep_mode: 1,
                    ..Default::default()
                },
                ..Default::default()
            }
        };
    vec![
        resp(
            0xA1B2C3,
            0x5E,
            0x1234,
            (1 << 22) | (1 << 20) | (2 << 8) | (3 << 2) | 1,
            38,
            20e3,
            0.50,
            0.10,
            0x15,
        ),
        resp(
            0x0F0E0D,
            0x7A,
            0xC0DE,
            (1 << 21) | (4 << 8) | (1 << 2) | 1,
            44,
            -30e3,
            0.55,
            0.22,
            0x2A,
        ),
        GenDevice {
            kind: Kind::Id,
            lap: GIAC,
            channel: 41,
            offset_hz: 10e3,
            period: 0.45,
            phase: 0.30,
            ..Default::default()
        },
        GenDevice {
            kind: Kind::Piconet,
            lap: 0x3C5A96,
            channel: 35,
            offset_hz: -40e3,
            period: 0.40,
            phase: 0.05,
            ..Default::default()
        },
        GenDevice {
            kind: Kind::Piconet,
            lap: 0xE17B24,
            channel: 47,
            offset_hz: 55e3,
            period: 0.43,
            phase: 0.17,
            ..Default::default()
        },
    ]
}

/// GFSK at 1 Msym/s, BT 0.5, +-160 kHz.
fn modulate(bits: &[u8], rate: f64) -> Vec<Complex32> {
    let alpha = PI * (2.0 / 2f64.ln()).sqrt() * 0.5;
    let half = (2.5 * rate / 1e6).ceil() as i64;
    let g: Vec<f64> = (-half..=half)
        .map(|i| {
            let t = i as f64 * 1e6 / rate;
            0.5 * (erf(alpha * (t + 0.5)) - erf(alpha * (t - 0.5)))
        })
        .collect();
    let sps = rate / 1e6;
    let n = ((bits.len() as f64 + 6.) * sps) as usize;
    let mut f = vec![0f64; n];
    for (k, &b) in bits.iter().enumerate() {
        let c = ((k as f64 + 3.5) * sps).round() as i64;
        let a = if b != 0 { 1. } else { -1. };
        for j in -half..=half {
            let idx = c + j;
            if idx >= 0 && (idx as usize) < n {
                f[idx as usize] += a * g[(j + half) as usize];
            }
        }
    }
    let mut ph = 0.;
    f.iter()
        .map(|&v| {
            ph += 2. * PI * DEV * v / rate;
            Complex32::new(ph.cos() as f32, ph.sin() as f32)
        })
        .collect()
}

struct Dev {
    wave: Vec<Complex32>,
    offset_hz: f64,
    amp: f64,
    period: f64,
    phase: f64,
}

pub struct BtcGen {
    c: GenConfig,
    devs: Vec<Dev>,
    noise: Noise,
    rng: Rng,
    n: u64,
}

impl BtcGen {
    pub fn new(c: GenConfig) -> Self {
        let mut r2 = Rng::new(c.seed as u64 + 77);
        let devs = c
            .devs
            .iter()
            .map(|d| {
                let mut bits = match d.kind {
                    Kind::Id => make_access_code(d.lap, false),
                    Kind::Response => make_fhs_packet(&d.fhs, d.hdr_clk),
                    Kind::Piconet => {
                        let mut b = make_access_code(d.lap, true);
                        b.extend((0..54 + 240).map(|_| (r2.next_u32() & 1) as u8));
                        b
                    }
                };
                bits.truncate(((bits.len() as f64 * d.truncate).floor() as usize).max(8));
                Dev {
                    wave: modulate(&bits, c.rate),
                    offset_hz: d.offset_hz
                        + (2402e6 + d.channel as f64 * 1e6 - c.center_hz)
                        + c.cfo_hz,
                    amp: c.amp * 10f64.powf(d.level_db / 20.),
                    period: d.period,
                    phase: d.phase,
                }
            })
            .collect();
        BtcGen {
            noise: Noise::new(c.seed),
            rng: Rng::new(c.seed as u64),
            devs,
            c,
            n: 0,
        }
    }

    pub fn generate(&mut self, out: &mut [Complex32]) {
        let cnt = out.len();
        out.fill(Complex32::new(0., 0.));
        if self.c.snr_db < 99. {
            let p = self.c.amp * self.c.amp * self.c.rate / 1e6 / 10f64.powf(self.c.snr_db / 10.);
            self.noise.add(out, p);
        }
        let rate = self.c.rate;
        let t0 = self.n as f64 / rate;
        for d in &self.devs {
            let dur = d.wave.len() as f64 / rate;
            let j0 = ((t0 - dur - d.phase) / d.period).floor().max(0.) as u64;
            for j in j0.. {
                let ts = d.phase + j as f64 * d.period;
                if ts >= t0 + cnt as f64 / rate {
                    break;
                }
                if ts + dur <= t0 {
                    continue;
                }
                let s0 = (ts * rate).round() as i64;
                for (i, o) in out.iter_mut().enumerate() {
                    let k = (self.n + i as u64) as i64 - s0;
                    if k < 0 || k as usize >= d.wave.len() {
                        continue;
                    }
                    let a = 2. * PI * (d.offset_hz * (self.n + i as u64) as f64 / rate).fract();
                    *o += d.wave[k as usize] * Complex32::from_polar(d.amp as f32, a as f32);
                }
            }
        }
        if self.c.wifi_at >= 0. {
            let wl = self.c.wifi_len * rate;
            let a = self.c.amp * 10f64.powf(self.c.wifi_db / 20.) / (rate / 20e6).sqrt();
            for (i, o) in out.iter_mut().enumerate() {
                let t = (self.n + i as u64) as f64 / rate - self.c.wifi_at;
                if t >= 0. && t.fract() * rate < wl {
                    *o += Complex32::new(
                        (a * self.rng.gauss()) as f32,
                        (a * self.rng.gauss()) as f32,
                    );
                }
            }
        }
        self.n += cnt as u64;
    }
}

/// The built-in scene at 20 Msps centred on 2441 MHz, 30 dB C/N in 1 MHz.
pub struct BtcTestGen(pub BtcGen);

impl Default for BtcTestGen {
    fn default() -> Self {
        BtcTestGen(BtcGen::new(GenConfig::default()))
    }
}

impl Generator for BtcTestGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.generate(out);
    }
}
