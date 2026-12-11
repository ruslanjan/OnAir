// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DECT test signal: port of `core/src/dect/dect_gen.cpp`. Base stations send a beacon every frame in their slot
//! (Nt with the RFPI on even frames, Qt system information on odd ones), and optionally a handset answers 12 slots
//! later. GFSK with BT 0.5 and a deviation of +-288 kHz; the S- and A-fields are real, the B-field random bits.

use crate::proto::*;
use crate::{ID, RATE};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

const DEV_HZ: f64 = 288_000.0;

/// A small deterministic PRNG (xorshift64*), with Gaussian numbers by Box-Muller.
#[derive(Debug, Clone)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    /// Uniform in (0, 1).
    pub fn uniform(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    pub fn gauss(&mut self) -> f64 {
        let (u, v) = (self.uniform(), self.uniform());
        (-2.0 * u.ln()).sqrt() * (2.0 * PI * v).cos()
    }
}

/// One base station of the test signal.
#[derive(Debug, Clone, PartialEq)]
pub struct GenBase {
    pub rfpi: u64,
    /// 0 .. 23.
    pub slot: usize,
    pub amp_scale: f64,
    /// The complemented form of the A-field CRC.
    pub inverted: bool,
    /// Every beacon gets a wrong CRC.
    pub bad_crc: bool,
}

impl Default for GenBase {
    fn default() -> Self {
        GenBase {
            rfpi: 0x01_00A5_C3D1,
            slot: 0,
            amp_scale: 1.0,
            inverted: false,
            bad_crc: false,
        }
    }
}

/// The Qt tail the test bases send.
pub const TEST_QT: u64 = 0x01_2345_6789;

/// The C++ test bases: one at slot 0 and (option != 1) a weaker one at slot 5.
pub fn test_bases(two: bool) -> Vec<GenBase> {
    let mut v = vec![GenBase::default()];
    if two {
        v.push(GenBase {
            rfpi: 0x01_00F3_1A22,
            slot: 5,
            amp_scale: 0.6,
            ..GenBase::default()
        });
    }
    v
}

/// Generator settings.
#[derive(Debug, Clone, PartialEq)]
pub struct GenCfg {
    /// Output rate, samples/s.
    pub rate: f64,
    /// Signal to noise, dB, with the noise counted in a bandwidth of the bit rate (1.152 MHz).
    pub snr_db: f64,
    /// Carrier offset of the bursts, Hz.
    pub cfo_hz: f64,
    /// Where the carrier sits in the output, Hz.
    pub dial_offset_hz: f64,
    pub amp: f64,
    pub seed: u64,
    pub noise_only: bool,
    /// A handset burst 12 slots after each base station's.
    pub handset: bool,
    pub bases: Vec<GenBase>,
}

impl Default for GenCfg {
    fn default() -> Self {
        GenCfg {
            rate: RATE,
            snr_db: 30.0,
            cfo_hz: 0.0,
            dial_offset_hz: 0.0,
            amp: 0.5,
            seed: 1,
            noise_only: false,
            handset: true,
            bases: test_bases(true),
        }
    }
}

/// The DECT test signal.
pub struct DectGen {
    c: GenCfg,
    rng: Rng,
    frame: Vec<Complex32>,
    pos: usize,
    frame_no: u64,
    sigma: f64,
    gauss_sigma: f64,
    phase: f64,
}

impl Default for DectGen {
    fn default() -> Self {
        Self::new(GenCfg::default())
    }
}

impl DectGen {
    pub fn new(mut c: GenCfg) -> Self {
        if !c.rate.is_finite() || c.rate < 1e5 {
            c.rate = RATE;
        }
        c.rate = c.rate.min(100e6);
        let frame_len = (FRAME_SEC * c.rate).round().max(1.0) as usize;
        let snr = if c.snr_db.is_finite() { c.snr_db } else { 30.0 };
        let sigma = (c.amp * c.amp / 10f64.powf(snr / 10.0) * c.rate / BIT_RATE).sqrt();
        let mut g = DectGen {
            rng: Rng::new(c.seed),
            c,
            frame: vec![Complex32::default(); frame_len],
            pos: 0,
            frame_no: 0,
            sigma,
            // Gaussian filter BT 0.5, in bit periods
            gauss_sigma: 2f64.ln().sqrt() / (2.0 * PI * 0.5),
            phase: 0.0,
        };
        g.build_frame();
        g
    }

    fn bits_of(b: &mut Vec<u8>, v: u64, n: u32) {
        for i in (0..n).rev() {
            b.push(((v >> i) & 1) as u8);
        }
    }

    /// Adds one burst starting at `slot`. The pulse of one bit has area 1 in bit periods, so a run of equal bits sits
    /// at exactly +-1 (+-288 kHz), evaluated at the exact bit time.
    fn add_burst(&mut self, slot: usize, bits: &[u8], amp: f64, cfo: f64) {
        let rate = self.c.rate;
        let t_bit = rate / BIT_RATE;
        let start = (slot as f64 * (FRAME_SEC / SLOTS as f64) * rate).round() as usize;
        let half = (1.5 * t_bit).ceil() as usize;
        let len = (bits.len() as f64 * t_bit).ceil() as usize + 2 * half;
        let mut f = vec![0f32; len];
        let gs = self.gauss_sigma;
        let norm = 1.0 / (gs * (2.0 * PI).sqrt());
        for (k, &bit) in bits.iter().enumerate() {
            let centre = (k as f64 + 0.5) * t_bit + half as f64;
            let c0 = centre.round() as i64;
            let sgn = if bit != 0 { 1.0 } else { -1.0 };
            for i in -(half as i64)..=(half as i64) {
                let idx = c0 + i;
                if idx < 0 || idx >= len as i64 {
                    continue;
                }
                let t = (idx as f64 - centre) / t_bit;
                f[idx as usize] += (sgn * norm * (-t * t / (2.0 * gs * gs)).exp()) as f32;
            }
        }
        let mut ph = 0f64;
        let frame_len = self.frame.len();
        for (i, &fi) in f.iter().enumerate() {
            ph += 2.0 * PI * (DEV_HZ * f64::from(fi) + cfo) / rate;
            if start + i < half {
                continue;
            }
            let at = start + i - half;
            if at >= frame_len {
                continue;
            }
            // a short ramp at both ends of the burst
            let edge = i.min(len - 1 - i).min(16) as f64 / 16.0;
            let a = amp * edge;
            self.frame[at] += Complex32::new((a * ph.cos()) as f32, (a * ph.sin()) as f32);
        }
    }

    fn build_frame(&mut self) {
        self.frame.fill(Complex32::default());
        if self.c.noise_only {
            return;
        }
        let bases = self.c.bases.clone();
        for b in &bases {
            let mut bits = Vec::with_capacity(420);
            Self::bits_of(&mut bits, u64::from(SYNC_RFP), 32);
            let nt = self.frame_no.is_multiple_of(2);
            let mut a = if nt {
                make_afield(TA_NT, 1, 0, 0, b.rfpi, b.inverted)
            } else {
                make_afield(TA_QT, 1, 0, 0, TEST_QT, b.inverted)
            };
            if b.bad_crc {
                a ^= 0x5;
            }
            Self::bits_of(&mut bits, a, 64);
            for _ in 0..324 {
                bits.push((self.rng.next_u64() & 1) as u8);
            }
            let amp = self.c.amp * b.amp_scale;
            self.add_burst(b.slot % SLOTS, &bits, amp, self.c.cfo_hz);
            if self.c.handset {
                let mut pb = Vec::with_capacity(420);
                Self::bits_of(&mut pb, u64::from(SYNC_PP), 32);
                // the C++ sent a random Ct tail every frame; a few fixed ones keep the decode list readable
                let tail = 0x00_C0FF_EE00 | (self.frame_no / 2 % 4);
                Self::bits_of(&mut pb, make_afield(TA_CT0, 0, 0, 0, tail, false), 64);
                for _ in 0..324 {
                    pb.push((self.rng.next_u64() & 1) as u8);
                }
                self.add_burst((b.slot + 12) % SLOTS, &pb, amp * 0.7, self.c.cfo_hz);
            }
        }
    }

    /// Fills `out`.
    pub fn fill(&mut self, out: &mut [Complex32]) {
        let w = 2.0 * PI * self.c.dial_offset_hz / self.c.rate;
        let ns = self.sigma / 2f64.sqrt();
        for o in out.iter_mut() {
            let v = self.frame[self.pos];
            let m = Complex32::new(self.phase.cos() as f32, self.phase.sin() as f32);
            self.phase += w;
            if self.phase > PI {
                self.phase -= 2.0 * PI;
            } else if self.phase < -PI {
                self.phase += 2.0 * PI;
            }
            let n = Complex32::new(
                (ns * self.rng.gauss()) as f32,
                (ns * self.rng.gauss()) as f32,
            );
            *o = v * m + n;
            self.pos += 1;
            if self.pos >= self.frame.len() {
                self.pos = 0;
                self.frame_no += 1;
                self.build_frame();
            }
        }
    }
}

impl Generator for DectGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.fill(out);
    }
}
