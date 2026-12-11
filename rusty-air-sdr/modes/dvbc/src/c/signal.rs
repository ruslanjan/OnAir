// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The DVB-C test transmitter (port of `dvbc::Signal`): energy dispersal, RS(204,188), Forney interleaver I = 12,
//! differential QAM mapping, root raised cosine pulse shaping by a polyphase interpolator at any sample rate, then
//! an echo, spectral inversion, a carrier offset, a symbol clock offset and white noise.

use super::map::{Mapper, net_bitrate, rrc};
use crate::util::Noise;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_dvbt::dvbt::core::{ConvInterleaver, RS, dispersal};

/// A packet source.
pub type TsSource = Box<dyn FnMut() -> [u8; 188] + Send>;

#[derive(Clone, Debug)]
pub struct SignalConfig {
    /// QAM index: 0 16, 1 32, 2 64, 3 128, 4 256-QAM.
    pub qam: usize,
    pub symbol_rate: f64,
    /// 0.15 annex A, 0.13 annex C.
    pub roll_off: f64,
    pub sample_rate: f64,
    /// Es/N0 in dB; 200 = no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// The symbol rate is higher by this many ppm.
    pub clock_ppm: f64,
    pub inverted: bool,
    /// 0 = off: one echo this many dB below the main path, this late, with this phase.
    pub echo_db: f64,
    pub echo_us: f64,
    pub echo_deg: f64,
    pub level: f64,
    pub seed: u64,
}

impl Default for SignalConfig {
    fn default() -> Self {
        SignalConfig {
            qam: 2,
            symbol_rate: 6.952e6,
            roll_off: 0.15,
            sample_rate: 10e6,
            snr_db: 40.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            inverted: false,
            echo_db: 0.0,
            echo_us: 0.5,
            echo_deg: 60.0,
            level: 0.2,
            seed: 1,
        }
    }
}

impl SignalConfig {
    pub fn net_bitrate(&self) -> f64 {
        net_bitrate(self.qam, self.symbol_rate)
    }
}

const HALF: usize = 12;
const PHASES: usize = 256;

pub struct Signal {
    cfg: SignalConfig,
    ts: TsSource,
    map: Mapper,
    il: ConvInterleaver,
    sym: Vec<Complex32>,
    sym_base: usize,
    t: f64,
    step: f64,
    taps: Vec<f32>,
    echo: Vec<Complex32>,
    echo_pos: usize,
    echo_gain: Complex32,
    ph: f64,
    dph: f64,
    noise: f32,
    scale: f32,
    rng: Noise,
    packets: u64,
}

impl Signal {
    pub fn new(cfg: SignalConfig, ts: TsSource) -> Self {
        let l = 2 * HALF;
        let mut taps = vec![0f32; PHASES * l];
        for p in 0..PHASES {
            for j in 0..l {
                taps[p * l + j] = rrc(
                    p as f64 / PHASES as f64 + HALF as f64 - 1.0 - j as f64,
                    cfg.roll_off,
                ) as f32;
            }
        }
        let snr = 10f64.powf(cfg.snr_db / 10.0);
        let var = if cfg.snr_db >= 199.0 {
            0.0
        } else {
            cfg.sample_rate / (cfg.symbol_rate * snr)
        };
        let (echo, echo_gain) = if cfg.echo_db > 0.0 {
            let n = ((cfg.echo_us * 1e-6 * cfg.sample_rate).round() as usize).max(1);
            (
                vec![Complex32::new(0.0, 0.0); n],
                Complex32::from_polar(
                    10f32.powf(-cfg.echo_db as f32 / 20.0),
                    cfg.echo_deg.to_radians() as f32,
                ),
            )
        } else {
            (Vec::new(), Complex32::new(0.0, 0.0))
        };
        Signal {
            step: cfg.symbol_rate * (1.0 + cfg.clock_ppm * 1e-6) / cfg.sample_rate,
            noise: (var / 2.0).sqrt() as f32,
            scale: (cfg.level / (1.0 + var).sqrt()) as f32,
            dph: 2.0 * std::f64::consts::PI * cfg.cfo_hz / cfg.sample_rate,
            map: Mapper::new(cfg.qam),
            rng: Noise::new(cfg.seed),
            cfg,
            ts,
            il: ConvInterleaver::new(false),
            sym: Vec::new(),
            sym_base: 0,
            t: HALF as f64,
            taps,
            echo,
            echo_pos: 0,
            echo_gain,
            ph: 0.0,
            packets: 0,
        }
    }

    pub fn config(&self) -> &SignalConfig {
        &self.cfg
    }

    pub fn packets_sent(&self) -> u64 {
        self.packets
    }

    fn refill(&mut self) {
        let d = dispersal();
        let mut il = Vec::with_capacity(8 * 204);
        for (i, key) in d.iter().enumerate() {
            let mut p = (self.ts)();
            p[0] = if i == 0 { 0xB8 } else { 0x47 };
            for j in 1..188 {
                p[j] ^= key[j];
            }
            let mut blk = [0u8; 204];
            RS.encode(&p, &mut blk);
            il.extend_from_slice(&blk);
        }
        self.il.process(&mut il);
        self.map.push(&il, &mut self.sym);
        self.packets += 8;
    }

    pub fn generate(&mut self, out: &mut [Complex32]) {
        let l = 2 * HALF;
        for o in out.iter_mut() {
            let fl = self.t.floor();
            let k0 = fl as usize + 1 - HALF;
            while k0 + l > self.sym_base + self.sym.len() {
                self.refill();
            }
            let p = (((self.t - fl) * PHASES as f64) as usize).min(PHASES - 1);
            let h = &self.taps[p * l..p * l + l];
            let s = &self.sym[k0 - self.sym_base..k0 - self.sym_base + l];
            let mut y = Complex32::new(0.0, 0.0);
            for (a, b) in h.iter().zip(s) {
                y += b * *a;
            }
            if !self.echo.is_empty() {
                let d = self.echo[self.echo_pos];
                self.echo[self.echo_pos] = y;
                self.echo_pos = (self.echo_pos + 1) % self.echo.len();
                y += self.echo_gain * d;
            }
            if self.cfg.inverted {
                y = y.conj();
            }
            y *= Complex32::new(self.ph.cos() as f32, self.ph.sin() as f32);
            self.ph += self.dph;
            if self.ph > std::f64::consts::PI {
                self.ph -= 2.0 * std::f64::consts::PI;
            } else if self.ph < -std::f64::consts::PI {
                self.ph += 2.0 * std::f64::consts::PI;
            }
            if self.noise > 0.0 {
                y += self.rng.complex(self.noise);
            }
            *o = y * self.scale;
            self.t += self.step;
            if k0 - self.sym_base > 200_000 {
                self.sym.drain(..100_000);
                self.sym_base += 100_000;
            }
        }
    }
}
