// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DJI test signal (port of `core/src/dji/dji_gen.cpp`). Nothing is transmitted: the samples only exist in memory.
//!
//! Scenarios: 0 all together (DroneID, an OcuSync-like train and Wi-Fi-like bursts), 1 DroneID only, 2 an OcuSync-like train
//! (1 ms of OFDM every 2 ms, 10 or 20 MHz), 3 a Lightbridge-like train (0.7 ms every 1 ms), 4 Wi-Fi-like noise bursts only,
//! 5 DroneID with colliding wideband bursts. DroneID sits 5 MHz below the centre, the trains 5 MHz above (10 MHz ones).

use super::ID;
use super::dsp::{Fft, Resampler, mix_in_place};
use super::proto::{self, DroneId};
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};

pub const SERIAL: &str = "OnAirTestDrone01";
pub const DRONE_ID_MHZ: f64 = -5.0;
pub const TRAIN_MHZ: f64 = 5.0;
const LEVEL: f64 = 0.16;

#[derive(Clone, Debug)]
pub struct GenCfg {
    pub rate: f64,
    pub scenario: u32,
    /// DroneID without its first symbol.
    pub eight: bool,
    /// The OcuSync-like train 20 MHz wide.
    pub wide: bool,
    /// DroneID period, s.
    pub period: f64,
    /// A signal's power while on over the whole capture's noise, dB.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub seed: u64,
}

impl Default for GenCfg {
    fn default() -> Self {
        GenCfg {
            rate: super::RATE,
            scenario: 0,
            eight: false,
            wide: false,
            period: 0.64,
            snr_db: 25.0,
            cfo_hz: 0.0,
            seed: 7,
        }
    }
}

/// Random-QPSK OFDM symbols with cyclic prefix at native rate (nfft x 15 kHz); the first `repeat_first` symbols alike.
fn ofdm_native(
    rng: &mut Rng,
    n_sym: usize,
    nfft: usize,
    cp: usize,
    carriers: i64,
    repeat_first: usize,
) -> Vec<Complex32> {
    let mut fft = Fft::new(nfft);
    let sc = 1.0 / (carriers as f32).sqrt();
    let mut out = Vec::new();
    let mut first: Option<Vec<Complex32>> = None;
    for s in 0..n_sym {
        let f = match &first {
            Some(f) if s < repeat_first => f.clone(),
            _ => {
                let mut f = vec![Complex32::default(); nfft];
                for k in -carriers / 2..=carriers / 2 {
                    if k != 0 {
                        let r = rng.next_u32();
                        f[((k + nfft as i64) % nfft as i64) as usize] =
                            proto::qpsk((r & 1) as u8, ((r >> 3) & 1) as u8);
                    }
                }
                if s == 0 {
                    first = Some(f.clone());
                }
                f
            }
        };
        let mut t = f;
        fft.inverse(&mut t);
        t.iter_mut().for_each(|v| *v *= sc);
        out.extend_from_slice(&t[nfft - cp..]);
        out.extend_from_slice(&t);
    }
    out
}

struct Src {
    kind: u32,
    next: f64,
    count: u32,
}

pub struct DjiGen {
    cfg: GenCfg,
    rng: Rng,
    noise: Rng,
    sigma2: f64,
    pos: u64,
    srcs: Vec<Src>,
    pending: Vec<(i64, Vec<Complex32>)>,
    tmpl: [Vec<Vec<Complex32>>; 4],
}

impl DjiGen {
    pub fn new(cfg: GenCfg) -> DjiGen {
        let sc = cfg.scenario.min(5);
        let mut g = DjiGen {
            rng: Rng::new(cfg.seed),
            noise: Rng::new(cfg.seed ^ 0x5A5A),
            sigma2: if cfg.snr_db > 99.0 {
                0.0
            } else {
                (LEVEL / 10f64.powf(cfg.snr_db / 20.0)).powi(2)
            },
            cfg,
            pos: 0,
            srcs: Vec::new(),
            pending: Vec::new(),
            tmpl: Default::default(),
        };
        if matches!(sc, 0 | 1 | 5) {
            g.srcs.push(Src {
                kind: 0,
                next: 0.05,
                count: 0,
            });
        }
        if matches!(sc, 0 | 2) {
            g.srcs.push(Src {
                kind: 1,
                next: 0.01,
                count: 0,
            });
            g.prerender(1);
        }
        if sc == 3 {
            g.srcs.push(Src {
                kind: 2,
                next: 0.01,
                count: 0,
            });
            g.prerender(2);
        }
        if matches!(sc, 0 | 4 | 5) {
            g.srcs.push(Src {
                kind: 3,
                next: 0.02,
                count: 0,
            });
            g.prerender(3);
        }
        g
    }

    fn prerender(&mut self, kind: usize) {
        let mut r = Rng::new(100 + kind as u64);
        let rate = self.cfg.rate;
        if kind == 1 || kind == 2 {
            for _ in 0..3 {
                let (native, nrate): (Vec<Complex32>, f64) = if kind == 1 && self.cfg.wide {
                    (ofdm_native(&mut r, 14, 2048, 144, 1200, 0), 30.72e6)
                } else if kind == 1 {
                    (ofdm_native(&mut r, 14, 1024, 72, 600, 0), 15.36e6)
                } else {
                    (ofdm_native(&mut r, 10, 1024, 72, 600, 2), 15.36e6)
                };
                let cut = nrate.min(rate) * 0.5 * 0.93;
                let no = (native.len() as f64 * rate / nrate) as usize;
                self.tmpl[kind].push(Resampler::new(nrate, rate, cut).run(&native, 0.0, no));
            }
        } else {
            for v in 0..8u64 {
                let us = 100.0 + r.uniform() * 1400.0;
                let mut w = vec![Complex32::default(); (us * 1e-6 * rate) as usize];
                Rng::new(20 + v).add_noise(&mut w, 1.0);
                self.tmpl[3].push(w);
            }
        }
    }

    fn put(&mut self, mut w: Vec<Complex32>, sec: f64, off_mhz: f64) {
        let p: f64 = w.iter().map(|v| f64::from(v.norm_sqr())).sum::<f64>() / w.len().max(1) as f64;
        let g = (LEVEL / p.max(1e-30).sqrt()) as f32;
        w.iter_mut().for_each(|v| *v *= g);
        if off_mhz != 0.0 {
            mix_in_place(&mut w, off_mhz * 1e6, self.cfg.rate, 0.0);
        }
        self.pending.push(((sec * self.cfg.rate).floor() as i64, w));
    }

    fn schedule(&mut self, i: usize) {
        let t = self.srcs[i].next;
        let count = self.srcs[i].count;
        let rate = self.cfg.rate;
        match self.srcs[i].kind {
            0 => {
                let c = f64::from(count);
                let lat = 51.4468 + 0.00002 * c;
                let lon = 7.2679 + 0.00003 * c;
                let id = DroneId {
                    seq: 1000 + count as u16,
                    state: 8179,
                    serial: SERIAL.into(),
                    lat_raw: proto::deg_to_raw(lat),
                    lon_raw: proto::deg_to_raw(lon),
                    alt_raw: 4054 + 3 * count as i16,
                    height_raw: 305 + count as i16,
                    v_north: 29,
                    v_east: 84,
                    v_up: 0,
                    yaw: 127,
                    gps_ms: 1_650_894_651_295 + (t * 1000.0) as u64,
                    app_lat_raw: proto::deg_to_raw(43.2682071),
                    app_lon_raw: proto::deg_to_raw(6.6401597),
                    home_lat_raw: proto::deg_to_raw(51.4468438),
                    home_lon_raw: proto::deg_to_raw(7.2679321),
                    device_type: 60,
                    ..DroneId::default()
                };
                let mut bits = proto::turbo_encode(&proto::pack_drone_id(&id));
                for (b, s) in bits
                    .iter_mut()
                    .zip(proto::scrambler_bits(proto::BURST_BITS, 0))
                {
                    *b ^= s;
                }
                let b = proto::build_burst(&bits, !self.cfg.eight);
                let cut = proto::FS.min(rate) * 0.5 * 0.93;
                let frac = self.rng.uniform();
                let w = Resampler::new(proto::FS, rate, cut).run(
                    &b,
                    -frac * proto::FS / rate,
                    (b.len() as f64 * rate / proto::FS) as usize + 2,
                );
                self.put(w, t, DRONE_ID_MHZ);
                if self.cfg.scenario == 5 {
                    // a wideband burst that starts a little before or after the DroneID burst: they overlap
                    let v = self.tmpl[3][self.rng.next_u32() as usize % self.tmpl[3].len()].clone();
                    let dt = self.rng.uniform() * 1.0e-3 - 0.3e-3;
                    self.put(v, t + dt, 0.0);
                }
                self.srcs[i].next = t + self.cfg.period;
            }
            1 => {
                let v = self.tmpl[1][count as usize % self.tmpl[1].len()].clone();
                self.put(v, t, if self.cfg.wide { 0.0 } else { TRAIN_MHZ });
                self.srcs[i].next = t + 0.002;
            }
            2 => {
                let v = self.tmpl[2][count as usize % self.tmpl[2].len()].clone();
                self.put(v, t, TRAIN_MHZ);
                self.srcs[i].next = t + 0.001;
            }
            _ => {
                let v = self.tmpl[3][self.rng.next_u32() as usize % self.tmpl[3].len()].clone();
                self.put(v, t, 0.0);
                let u = self.rng.uniform();
                self.srcs[i].next = t + match self.cfg.scenario {
                    5 => 0.04 + 0.1 * u,
                    0 => 0.02 + 0.04 * u,
                    _ => 0.0005 + 0.006 * u,
                };
            }
        }
        self.srcs[i].count += 1;
    }
}

impl Generator for DjiGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        out.fill(Complex32::default());
        let n = out.len() as i64;
        let t1 = (self.pos as f64 + n as f64) / self.cfg.rate;
        for i in 0..self.srcs.len() {
            while self.srcs[i].next < t1 {
                self.schedule(i);
            }
        }
        let pos = self.pos as i64;
        self.pending.retain(|(start, w)| {
            let a = start - pos;
            let b = a + w.len() as i64;
            for k in a.max(0)..b.min(n) {
                out[k as usize] += w[(k - a) as usize];
            }
            b > n
        });
        if self.cfg.cfo_hz != 0.0 {
            mix_in_place(out, self.cfg.cfo_hz, self.cfg.rate, self.pos as f64);
        }
        self.noise.add_noise(out, self.sigma2);
        self.pos += out.len() as u64;
    }
}
