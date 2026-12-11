// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DTMB test signal: the transmitter model ([`FrameTx`]) followed by the square-root raised cosine filter at any sample rate,
//! an echo channel, a carrier and clock offset and white noise.

use crate::defs::*;
use crate::front::dot_ri;
use crate::tx::{FrameTx, TsSource, TxConfig};
use rusty_air_sdr_core::Complex32;

const HALF: usize = 24; // pulse span on each side, symbols
const PHASES: usize = 2048;
const POOL: usize = 1 << 18;
const HIST: usize = 1 << 16;

fn xorshift(s: &mut u32) -> u32 {
    *s ^= *s << 13;
    *s ^= *s >> 17;
    *s ^= *s << 5;
    *s
}

/// One echo: attenuation in dB, delay in output samples (negative: before the main path).
#[derive(Clone, Copy, Debug)]
pub struct Echo {
    pub attenuation_db: f64,
    pub delay: f64,
}

#[derive(Clone, Debug)]
pub struct SignalConfig {
    pub tx: TxConfig,
    /// Output sample rate, Hz (above 1.0516 times the symbol rate).
    pub rate: f64,
    /// [`symbol_rate_for`] of the channel: 5.67 Msym/s for a 6 MHz channel.
    pub symbol_rate: f64,
    /// Carrier to noise power in the symbol rate bandwidth; above 150 no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// The receiver's clock runs this many ppm slow: the signal is read this much faster.
    pub sro_ppm: f64,
    pub echoes: Vec<Echo>,
    /// RMS of the output samples.
    pub rms: f32,
    pub seed: u32,
}

impl Default for SignalConfig {
    fn default() -> Self {
        SignalConfig {
            tx: TxConfig::default(),
            rate: 10e6,
            symbol_rate: SYMBOL_RATE,
            snr_db: 40.0,
            cfo_hz: 0.0,
            sro_ppm: 0.0,
            echoes: Vec::new(),
            rms: 0.22,
            seed: 1,
        }
    }
}

struct Path {
    gain: f32,
    delay: usize,
}

/// The endless test signal.
pub struct Signal {
    tx: FrameTx,
    sre: Vec<f32>,
    sim: Vec<f32>,
    frame: Vec<Complex32>,
    base: i64,
    tau: f64,
    step: f64,
    table: Vec<f32>,
    pool: Vec<Complex32>,
    hist: Vec<Complex32>,
    hist_pos: usize,
    paths: Vec<Path>,
    rot: Complex32,
    cur: Complex32,
    noise_sigma: f32,
    gain: f32,
    rnd: u32,
    produced: u64,
}

impl Signal {
    pub fn new(cfg: &SignalConfig, ts: TsSource) -> Signal {
        let mut table = vec![0f32; PHASES * 2 * HALF];
        for p in 0..PHASES {
            let f = p as f64 / PHASES as f64;
            for k in 0..2 * HALF {
                table[p * 2 * HALF + k] = srrc_pulse((HALF as f64 - 1.0 - k as f64) + f) as f32;
            }
        }
        let rate = if cfg.rate.is_finite() && cfg.rate > 0.0 {
            cfg.rate
        } else {
            10e6
        };
        let step = cfg.symbol_rate / rate * (1.0 + cfg.sro_ppm * 1e-6);
        let dph = 2.0 * std::f64::consts::PI * cfg.cfo_hz / rate;
        let main_delay = cfg
            .echoes
            .iter()
            .map(|e| (-e.delay.round()) as i64)
            .max()
            .unwrap_or(0)
            .max(0);
        let mut paths = vec![Path {
            gain: 1.0,
            delay: main_delay as usize,
        }];
        let mut power = 1.0;
        for e in &cfg.echoes {
            let g = 10f64.powf(-e.attenuation_db / 20.0);
            let d = (main_delay + e.delay.round() as i64).clamp(0, HIST as i64 - 1) as usize;
            paths.push(Path {
                gain: g as f32,
                delay: d,
            });
            power += g * g;
        }
        let n_pow = if cfg.snr_db > 150.0 {
            0.0
        } else {
            power * 10f64.powf(-cfg.snr_db / 10.0) * (rate / cfg.symbol_rate)
        };
        let mut rnd = cfg
            .seed
            .wrapping_mul(747_796_405)
            .wrapping_add(2_891_336_453);
        if rnd == 0 {
            rnd = 1;
        }
        let mut pool = Vec::new();
        if n_pow > 0.0 {
            let mut s = cfg.seed.wrapping_mul(2_654_435_761).wrapping_add(17) | 1;
            let mut uni = || (xorshift(&mut s) as f64 + 1.0) / 4_294_967_297.0;
            pool.reserve(POOL);
            for _ in 0..POOL {
                let r = (-2.0 * uni().ln()).sqrt();
                let a = 2.0 * std::f64::consts::PI * uni();
                pool.push(Complex32::new((r * a.cos()) as f32, (r * a.sin()) as f32));
            }
        }
        Signal {
            tx: FrameTx::new(cfg.tx, ts),
            sre: Vec::new(),
            sim: Vec::new(),
            frame: Vec::new(),
            base: 0,
            tau: 0.0,
            step,
            table,
            pool,
            hist: if cfg.echoes.is_empty() {
                Vec::new()
            } else {
                vec![Complex32::new(0.0, 0.0); HIST]
            },
            hist_pos: 0,
            paths,
            rot: Complex32::new(dph.cos() as f32, dph.sin() as f32),
            cur: Complex32::new(1.0, 0.0),
            noise_sigma: (n_pow / 2.0).sqrt() as f32,
            gain: (cfg.rms as f64 / (power + n_pow).sqrt()) as f32,
            rnd,
            produced: 0,
        }
    }

    pub fn tx(&self) -> &FrameTx {
        &self.tx
    }

    fn ensure(&mut self, up_to: i64) {
        while self.base + (self.sre.len() as i64) < up_to {
            self.tx.next_frame(&mut self.frame);
            self.sre.extend(self.frame.iter().map(|v| v.re));
            self.sim.extend(self.frame.iter().map(|v| v.im));
        }
    }

    /// The next `out.len()` samples.
    pub fn generate(&mut self, out: &mut [Complex32]) {
        let taps = 2 * HALF;
        for o in out.iter_mut() {
            let i0 = self.tau.floor() as i64;
            self.ensure(i0 + HALF as i64 + 1);
            let first = i0 - HALF as i64 + 1;
            let p = (((self.tau - i0 as f64) * PHASES as f64).round() as usize).min(PHASES - 1);
            let w = &self.table[p * taps..(p + 1) * taps];
            let off = first - self.base;
            let (mut ar, mut ai) = (0f32, 0f32);
            if off >= 0 {
                let o = off as usize;
                (ar, ai) = dot_ri(&self.sre[o..o + taps], &self.sim[o..o + taps], w);
            } else {
                for (k, &wk) in w.iter().enumerate() {
                    let j = off + k as i64;
                    if j >= 0 {
                        ar += wk * self.sre[j as usize];
                        ai += wk * self.sim[j as usize];
                    }
                }
            }
            let mut v = Complex32::new(ar, ai);
            if !self.hist.is_empty() {
                self.hist[self.hist_pos & (HIST - 1)] = v;
                let mut acc = Complex32::new(0.0, 0.0);
                for pa in &self.paths {
                    acc += self.hist[self.hist_pos.wrapping_sub(pa.delay) & (HIST - 1)] * pa.gain;
                }
                self.hist_pos += 1;
                v = acc;
            }
            v *= self.cur;
            self.cur *= self.rot;
            self.produced += 1;
            if self.produced & 4095 == 0 {
                self.cur /= self.cur.norm();
            }
            *o = v;
            self.tau += self.step;
        }
        if self.noise_sigma > 0.0 && !self.pool.is_empty() {
            let mut i = 0;
            while i < out.len() {
                let len = 512.min(out.len() - i);
                let r = xorshift(&mut self.rnd);
                let start = r as usize & (POOL - 1);
                let sgn = if r >> 31 != 0 {
                    -self.noise_sigma
                } else {
                    self.noise_sigma
                };
                for k in 0..len {
                    out[i + k] += self.pool[(start + k) & (POOL - 1)] * sgn;
                }
                i += len;
            }
        }
        for o in out.iter_mut() {
            *o = Complex32::new(
                (o.re * self.gain).clamp(-0.98, 0.98),
                (o.im * self.gain).clamp(-0.98, 0.98),
            );
        }
        let keep = self.tau.floor() as i64 - HALF as i64 - 2;
        if keep - self.base > 65536 {
            let d = (keep - self.base) as usize;
            self.sre.drain(..d);
            self.sim.drain(..d);
            self.base += d as i64;
        }
    }
}

/// Numbered test packets for bit-exact checks: PID 0x100, packet n carries n and a pseudo-random fill derived from n and the seed.
pub fn test_packet(seed: u32, k: u32) -> [u8; 188] {
    let mut p = [0u8; 188];
    p[0] = 0x47;
    p[1] = 0x01;
    p[2] = 0x00;
    p[3] = 0x10 | (k & 15) as u8;
    p[4..8].copy_from_slice(&k.to_be_bytes());
    let mut s = (seed ^ k.wrapping_mul(0x9E37_79B1)) | 1;
    for b in p.iter_mut().skip(8) {
        *b = (xorshift(&mut s) >> 11) as u8;
    }
    p
}

/// A source of numbered test packets.
pub fn test_packet_source(seed: u32) -> TsSource {
    let mut n = 0u32;
    Box::new(move |p: &mut [u8; 188]| {
        *p = test_packet(seed, n);
        n = n.wrapping_add(1);
    })
}

/// The number of a test packet of that seed, if `pkt` is one.
pub fn check_test_packet(pkt: &[u8], seed: u32) -> Option<u32> {
    if pkt.len() < 188 || pkt[0] != 0x47 {
        return None;
    }
    let k = u32::from_be_bytes([pkt[4], pkt[5], pkt[6], pkt[7]]);
    (test_packet(seed, k)[..] == pkt[..188]).then_some(k)
}
