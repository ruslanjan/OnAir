// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CMMB: the test signal. The transmitter model at 10 MHz brought to the output rate by a root raised
//! cosine interpolator (which also makes the clock offset), an echo channel, a carrier offset and white
//! noise at a stated C/N (measured in 8 MHz), scaled to an rms of 0.22. Deterministic for a seed.

use crate::defs::{SAMPLE_RATE, SLOT_SAMPLES, TxConfig};
use crate::tx::{FrameTx, PayloadSource};
use onair_core::Complex32;

const HALF: usize = 24;
const PHASES: usize = 2048;
const ROLL_OFF: f64 = 0.05;
const POOL: usize = 1 << 18;
const HIST: usize = 1 << 16;
const NOISE_BAND: f64 = 8e6;

/// The impairments of the test signal.
#[derive(Clone, Debug)]
pub struct SignalConfig {
    pub tx: TxConfig,
    /// The output rate, Hz.
    pub rate: f64,
    /// C/N in dB in the 8 MHz channel (above 150: no noise).
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// The transmitter clock is this many ppm fast against the receiver's.
    pub sro_ppm: f64,
    /// (attenuation dB, delay in output samples); a negative delay comes before the main path.
    pub echoes: Vec<(f64, f64)>,
    pub rms: f32,
    pub seed: u32,
}

impl Default for SignalConfig {
    fn default() -> Self {
        SignalConfig {
            tx: TxConfig::default(),
            rate: SAMPLE_RATE,
            snr_db: 200.0,
            cfo_hz: 0.0,
            sro_ppm: 0.0,
            echoes: Vec::new(),
            rms: 0.22,
            seed: 1,
        }
    }
}

fn rrc(t: f64) -> f64 {
    use std::f64::consts::PI;
    let a = ROLL_OFF;
    if t.abs() < 1e-9 {
        return 1.0 - a + 4.0 * a / PI;
    }
    if ((4.0 * a * t).abs() - 1.0).abs() < 1e-9 {
        return a / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * a)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * a)).cos());
    }
    ((PI * t * (1.0 - a)).sin() + 4.0 * a * t * (PI * t * (1.0 + a)).cos())
        / (PI * t * (1.0 - (4.0 * a * t) * (4.0 * a * t)))
}

fn xorshift(s: &mut u32) -> u32 {
    *s ^= *s << 13;
    *s ^= *s >> 17;
    *s ^= *s << 5;
    *s
}

/// The test signal.
pub struct Signal {
    tx: FrameTx,
    stream: Vec<Complex32>,
    base: usize,
    tau: f64,
    step: f64,
    table: Vec<f32>,
    paths: Vec<(f32, usize)>,
    hist: Vec<Complex32>,
    hist_pos: usize,
    rot: Complex32,
    cur: Complex32,
    pool: Vec<Complex32>,
    rnd: u32,
    sigma: f32,
    gain: f32,
    produced: u64,
    slot: Vec<Complex32>,
}

impl Signal {
    pub fn new(cfg: SignalConfig, src: PayloadSource) -> Signal {
        let mut table = vec![0f32; PHASES * 2 * HALF];
        for p in 0..PHASES {
            let f = p as f64 / PHASES as f64;
            for k in 0..2 * HALF {
                table[p * 2 * HALF + k] = rrc((HALF as f64 - 1.0 - k as f64) + f) as f32;
            }
        }
        let rate = if cfg.rate.is_finite() && cfg.rate > 1e6 {
            cfg.rate
        } else {
            SAMPLE_RATE
        };
        let ppm = if cfg.sro_ppm.is_finite() {
            cfg.sro_ppm.clamp(-1000.0, 1000.0)
        } else {
            0.0
        };
        let step = SAMPLE_RATE / rate * (1.0 + ppm * 1e-6);
        let dph = 2.0 * std::f64::consts::PI * cfg.cfo_hz / rate;
        let main = cfg
            .echoes
            .iter()
            .map(|e| (-e.1.round()).max(0.0) as usize)
            .max()
            .unwrap_or(0);
        let mut paths = vec![(1.0f32, main.min(HIST - 1))];
        let mut power = 1.0;
        for &(db, d) in &cfg.echoes {
            let g = 10f64.powf(-db / 20.0);
            let delay = (main as f64 + d.round()).clamp(0.0, (HIST - 1) as f64) as usize;
            paths.push((g as f32, delay));
            power += g * g;
        }
        let mut tx = FrameTx::new(cfg.tx, src);
        let mut stream = Vec::with_capacity(SLOT_SAMPLES * 2);
        tx.next_slot(&mut stream);
        let sig_power =
            stream.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / stream.len() as f64;
        let signal_power = sig_power * power;
        let npow = if cfg.snr_db > 150.0 || !cfg.snr_db.is_finite() {
            0.0
        } else {
            signal_power * 10f64.powf(-cfg.snr_db / 10.0) * (rate / NOISE_BAND)
        };
        let mut rnd = cfg
            .seed
            .wrapping_mul(747_796_405)
            .wrapping_add(2_891_336_453);
        if rnd == 0 {
            rnd = 1;
        }
        let mut pool = Vec::new();
        if npow > 0.0 {
            let mut s = rnd ^ 0x9E37_79B9;
            if s == 0 {
                s = 1;
            }
            let mut u = || (xorshift(&mut s) as f64 + 1.0) / 4_294_967_297.0;
            pool = (0..POOL)
                .map(|_| {
                    let r = (-2.0 * u().ln()).sqrt();
                    let th = 2.0 * std::f64::consts::PI * u();
                    Complex32::new((r * th.cos()) as f32, (r * th.sin()) as f32)
                })
                .collect();
        }
        Signal {
            tx,
            stream,
            base: 0,
            tau: 0.0,
            step,
            table,
            hist: if paths.len() > 1 {
                vec![Complex32::new(0.0, 0.0); HIST]
            } else {
                Vec::new()
            },
            paths,
            hist_pos: 0,
            rot: Complex32::new(dph.cos() as f32, dph.sin() as f32),
            cur: Complex32::new(1.0, 0.0),
            pool,
            rnd,
            sigma: (npow / 2.0).sqrt() as f32,
            gain: (cfg.rms as f64 / (signal_power + npow).sqrt()) as f32,
            produced: 0,
            slot: Vec::new(),
        }
    }

    /// The echoes and the carrier offset of one sample.
    fn finish(&mut self, v: &mut Complex32) {
        if !self.hist.is_empty() {
            self.hist[self.hist_pos & (HIST - 1)] = *v;
            let mut a = Complex32::new(0.0, 0.0);
            for &(g, d) in &self.paths {
                a += self.hist[self.hist_pos.wrapping_sub(d) & (HIST - 1)] * g;
            }
            self.hist_pos += 1;
            *v = a;
        }
        *v *= self.cur;
        self.cur *= self.rot;
        self.produced += 1;
        if self.produced & 4095 == 0 {
            self.cur /= self.cur.norm();
        }
    }

    pub fn generate(&mut self, out: &mut [Complex32]) {
        let n = out.len();
        for o in out.iter_mut() {
            let i0 = self.tau.floor() as usize;
            while self.base + self.stream.len() < i0 + HALF + 1 {
                self.slot.clear();
                self.tx.next_slot(&mut self.slot);
                self.stream.extend_from_slice(&self.slot);
            }
            if self.step == 1.0 {
                // the native rate without a clock offset: the samples as they are
                let mut v = self.stream[i0 - self.base];
                self.finish(&mut v);
                *o = v;
                self.tau += 1.0;
                continue;
            }
            let p = (((self.tau - i0 as f64) * PHASES as f64).round() as usize).min(PHASES - 1);
            let w = &self.table[p * 2 * HALF..(p + 1) * 2 * HALF];
            let mut acc = Complex32::new(0.0, 0.0);
            let first = i0 as isize - HALF as isize + 1;
            for (k, &wk) in w.iter().enumerate() {
                let j = first + k as isize - self.base as isize;
                if j >= 0 {
                    acc += self.stream[j as usize] * wk;
                }
            }
            let mut v = acc;
            self.finish(&mut v);
            *o = v;
            self.tau += self.step;
        }
        if self.sigma > 0.0 {
            let mut i = 0;
            while i < n {
                let len = 512.min(n - i);
                let r = xorshift(&mut self.rnd);
                let start = r as usize & (POOL - 1);
                let sg = if r >> 31 != 0 {
                    -self.sigma
                } else {
                    self.sigma
                };
                for k in 0..len {
                    out[i + k] += self.pool[(start + k) & (POOL - 1)] * sg;
                }
                i += len;
            }
        }
        for o in out.iter_mut() {
            *o = Complex32::new(
                (o.re * self.gain).clamp(-0.89, 0.89),
                (o.im * self.gain).clamp(-0.89, 0.89),
            );
        }
        let keep = (self.tau.floor() as usize).saturating_sub(HALF + 2);
        if keep > self.base + 65536 {
            let d = keep - self.base;
            self.stream.drain(..d);
            self.base += d;
        }
    }
}

/// Numbered test packets (the layout of the C++ app): PID 0x100, packet n carries n and a pseudo random
/// fill derived from n and the seed.
pub fn test_packet(seed: u32, k: u32) -> [u8; 188] {
    let mut p = [0u8; 188];
    p[0] = 0x47;
    p[1] = 0x01;
    p[2] = 0x00;
    p[3] = 0x10 | (k & 15) as u8;
    p[4..8].copy_from_slice(&k.to_be_bytes());
    let mut s = (seed ^ k.wrapping_mul(0x9E37_79B1)) | 1;
    for b in p[8..].iter_mut() {
        *b = (xorshift(&mut s) >> 11) as u8;
    }
    p
}

/// The number of a test packet, when it is one of that seed.
pub fn check_test_packet(p: &[u8], seed: u32) -> Option<u32> {
    if p.len() < 188 || p[0] != 0x47 || p[1] != 0x01 || p[2] != 0x00 {
        return None;
    }
    let k = u32::from_be_bytes([p[4], p[5], p[6], p[7]]);
    (test_packet(seed, k)[..] == p[..188]).then_some(k)
}

pub fn test_packet_source(seed: u32) -> PayloadSource {
    let mut n = 0u32;
    Box::new(move |v: &mut Vec<u8>| {
        v.extend_from_slice(&test_packet(seed, n));
        n = n.wrapping_add(1);
    })
}
