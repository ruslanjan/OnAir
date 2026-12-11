// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! nRF24L01 Enhanced ShockBurst test signal (port of core/src/nrf24/nrf24_gen.cpp): GFSK, Gaussian filter BT 0.5,
//! deviation 160 kHz at 250 kbit/s and 1 Mbit/s, 320 kHz at 2 Mbit/s; frames separated by quiet gaps, in white
//! noise (Eb/N0), with a carrier offset (the crystals of the real chips are up to 40 ppm off, 100 kHz at 2.4 GHz).

use crate::proto::{self, Frame};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_mode_halow::util::Rng;
use std::f64::consts::PI;

fn dev_for(kbps: u32) -> f64 {
    if kbps >= 2000 { 320e3 } else { 160e3 }
}

/// The frequency of every sample of one transmission: NRZ bits through a Gaussian filter (BT 0.5), times the deviation;
/// 2 bits of carrier at each end.
fn shape(bits: &[u8], kbps: u32, rate: f64, clock_ppm: f64) -> Vec<f32> {
    if bits.is_empty() {
        return Vec::new();
    }
    let bps = kbps as f64 * 1e3 * (1.0 + clock_ppm * 1e-6);
    let sps = rate / bps;
    let pad = 2i64;
    let n = ((bits.len() as f64 + 2.0 * pad as f64) * sps).ceil() as usize;
    let nrz: Vec<f32> = (0..n)
        .map(|i| {
            let k = (i as f64 / sps).floor() as i64 - pad;
            let bit = bits[k.clamp(0, bits.len() as i64 - 1) as usize];
            if bit != 0 { 1.0 } else { -1.0 }
        })
        .collect();
    let sigma = 2f64.ln().sqrt() / (2.0 * PI * 0.5) * sps;
    let half = (3.0 * sigma).ceil() as i64;
    let mut g: Vec<f64> = (-half..=half)
        .map(|i| (-0.5 * (i as f64 / sigma).powi(2)).exp())
        .collect();
    let sum: f64 = g.iter().sum();
    g.iter_mut().for_each(|v| *v /= sum);
    let dev = dev_for(kbps);
    (0..n as i64)
        .map(|i| {
            let mut a = 0.0;
            for k in -half..=half {
                let j = (i + k).clamp(0, n as i64 - 1) as usize;
                a += g[(k + half) as usize] * nrz[j] as f64;
            }
            (a * dev) as f32
        })
        .collect()
}

#[derive(Clone, Debug)]
pub struct GenConfig {
    pub rate: f64,
    /// 250, 1000, 2000; overridden per frame by `rates` when that is not empty.
    pub rate_kbps: u32,
    pub cfo_hz: f64,
    /// Eb/N0 in dB at `rate_kbps` (the noise stays the same when `rates` mixes rates); >= 99: no noise.
    pub ebn0_db: f64,
    pub amp: f64,
    /// Quiet time between frames.
    pub gap_sec: f64,
    pub clock_ppm: f64,
    /// Sent one after the other, then the list starts again.
    pub frames: Vec<Frame>,
    pub rates: Vec<u32>,
    /// Bursts of random bits instead of frames (negative tests).
    pub random_bits: bool,
    pub seed: u64,
}

impl GenConfig {
    pub fn new(rate: f64) -> Self {
        GenConfig {
            rate,
            rate_kbps: 1000,
            cfo_hz: 0.0,
            ebn0_db: 99.0,
            amp: 0.4,
            gap_sec: 0.002,
            clock_ppm: 0.0,
            frames: Vec::new(),
            rates: Vec::new(),
            random_bits: false,
            seed: 1,
        }
    }
}

pub struct Nrf24Gen {
    c: GenConfig,
    id: ModeId,
    rng: Rng,
    phase: f64,
    sigma: f64,
    idx: usize,
    cur: Vec<f32>,
    pos: usize,
    in_frame: bool,
    gap_left: f64,
    cur_rate: u32,
}

impl Nrf24Gen {
    pub fn new(id: ModeId, c: GenConfig) -> Self {
        let mut g = Nrf24Gen {
            rng: Rng::new(c.seed),
            id,
            phase: 0.0,
            sigma: 0.0,
            idx: 0,
            cur: Vec::new(),
            pos: 0,
            in_frame: false,
            gap_left: 0.001,
            cur_rate: c.rate_kbps,
            c,
        };
        g.noise_for(g.c.rate_kbps);
        g
    }

    /// The noise is set once, for `rate_kbps` (the C++ changed it with every frame's rate, so a mixed-rate signal had
    /// noise steps of up to 9 dB between frames, which the burst detector took for bursts).
    fn noise_for(&mut self, kbps: u32) {
        self.sigma = if self.c.ebn0_db < 99.0 {
            let n0 =
                self.c.amp * self.c.amp / (kbps as f64 * 1e3 * 10f64.powf(self.c.ebn0_db / 10.0));
            (n0 * self.c.rate / 2.0).sqrt()
        } else {
            0.0
        };
    }

    fn silent(&self) -> bool {
        self.c.frames.is_empty() && !self.c.random_bits
    }

    fn next_frame(&mut self) {
        let mut kbps = self.c.rate_kbps;
        let bits = if self.c.random_bits || self.c.frames.is_empty() {
            (0..120).map(|_| (self.rng.next_u32() & 1) as u8).collect()
        } else {
            let f = &self.c.frames[self.idx % self.c.frames.len()];
            if !self.c.rates.is_empty() {
                kbps = self.c.rates[self.idx % self.c.rates.len()];
            }
            self.idx += 1;
            proto::encode(f)
        };
        self.cur_rate = kbps;
        self.cur = shape(&bits, kbps, self.c.rate, self.c.clock_ppm);
        self.pos = 0;
        self.in_frame = !self.cur.is_empty();
        if !self.in_frame {
            self.gap_left = self.c.gap_sec.max(1e-4);
        }
    }

    fn sample(&mut self) -> Complex32 {
        let (mut re, mut im) = (0.0, 0.0);
        if !self.in_frame {
            self.gap_left -= 1.0 / self.c.rate;
            if self.gap_left <= 0.0 {
                if self.silent() {
                    self.gap_left = 1e9;
                } else {
                    self.next_frame();
                }
            }
        }
        if self.in_frame {
            let f = self.c.cfo_hz + self.cur[self.pos] as f64;
            self.phase = (self.phase + 2.0 * PI * f / self.c.rate) % (2.0 * PI);
            // the power amplifier ramps up and down over one bit instead of a hard key (a wideband click)
            let ramp = (self.c.rate / (self.cur_rate as f64 * 1e3))
                .round()
                .max(2.0) as usize;
            let left = self.cur.len() - 1 - self.pos;
            let w = if self.pos < ramp {
                0.5 * (1.0 - (PI * (self.pos as f64 + 0.5) / ramp as f64).cos())
            } else if left < ramp {
                0.5 * (1.0 - (PI * (left as f64 + 0.5) / ramp as f64).cos())
            } else {
                1.0
            };
            re = self.c.amp * w * self.phase.cos();
            im = self.c.amp * w * self.phase.sin();
            self.pos += 1;
            if self.pos >= self.cur.len() {
                self.in_frame = false;
                self.gap_left = self.c.gap_sec;
            }
        }
        if self.sigma > 0.0 {
            re += self.sigma * self.rng.gauss();
            im += self.sigma * self.rng.gauss();
        }
        Complex32::new(re as f32, im as f32)
    }
}

impl Generator for Nrf24Gen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            *o = self.sample();
        }
    }
}

fn mk(address: &[u8], pid: u8, no_ack: bool, payload: &[u8], crc_bits: u32) -> Frame {
    Frame {
        address: address.to_vec(),
        pid,
        no_ack,
        payload: payload.to_vec(),
        crc_bits,
        start_bit: 0,
    }
}

/// The frames of the test signal (nrf24TestFrames): a few devices, CRC-16 and CRC-8, addresses of 3, 4 and 5 bytes,
/// text and binary payloads. `crc_mode` 0: CRC-16 frames, 1: CRC-8 frames, 2: both.
pub fn test_frames(crc_mode: u32) -> Vec<Frame> {
    let mut v = Vec::new();
    if crc_mode != 1 {
        v.push(mk(&[0xE7; 5], 0, false, b"Hello nRF24", 16));
        v.push(mk(&[0xC2; 5], 1, false, b"temp=21.5C hum=40%", 16));
        v.push(mk(
            &[0x12, 0x34, 0x56, 0x78],
            2,
            true,
            b"mouse dx=3 dy=-2",
            16,
        ));
        v.push(mk(&[0xA5, 0x5A, 0x3C], 3, false, b"ping", 16));
    }
    if crc_mode != 0 {
        v.push(mk(
            &[0x01, 0x23, 0x45, 0x67, 0x89],
            0,
            false,
            b"light on",
            8,
        ));
        v.push(mk(
            &[0x01, 0x23, 0x45, 0x67, 0x89],
            1,
            false,
            b"light off",
            8,
        ));
        v.push(mk(
            &[0xB3, 0xB4, 0xB5, 0xB6],
            2,
            false,
            &[0x00, 0x01, 0x02, 0xFF, 0x10],
            8,
        ));
    }
    v
}
