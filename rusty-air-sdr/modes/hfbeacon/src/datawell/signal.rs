// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Datawell buoy HF link test signal. Port of core/src/datawell/datawell_gen.cpp.
//!
//! 2FSK (the HXV format): continuous-phase 2FSK, tones 129 Hz apart, 81.92 baud, carrying 64-bit vectors built from the
//! documented HXV layout: sync word, system file words, spectrum words, sinusoidal heave / north / west displacements,
//! BCH parity, the WR-SG option. 4FSK: four tones 78 Hz apart at 81.92 baud carrying a SYNTHETIC test frame of our
//! own (0xD391, 12 random bytes, CRC-16/CCITT-FALSE, 128 bits): the over-the-air HVA format is not public, so only the
//! modem and the frame finder can be tested with it.

use super::frames::{SPECS, crc_compute};
use super::hxv;
use super::rx::{BAUD, SHIFT_2FSK, SPACING_4FSK};
use crate::common::Rng;
use rusty_air_sdr_core::Complex32;

pub const TEST_SYNC: u16 = 0xD391;
pub const TEST_FRAME_BITS: usize = 128;

/// The 12 bit system file word number `num` of the test sea state.
pub fn test_sys_word(num: usize) -> u32 {
    const W: [u32; 16] = [
        0x0B2,         // GPS fix, module ok, Tn 2
        340,           // Hrms = 0.85 m
        56,            // fz = 56 / 400 Hz (Tz about 7.1 s)
        1000,          // PSDmax = 5000 exp(-1000 / 200)
        600,           // Tr = 25 C
        470,           // Tw = 18.5 C
        (26 << 4) | 1, // 26 weeks of operational life, battery status 1
        160,           // accelerometer offsets +0.2, 0, -0.1 m/s2
        0,
        0x800 | 80,
        0,
        0,
        0,
        0,
        64,             // orientation 90 degrees
        (6 << 8) | 225, // inclination (90 / 128) (225 - 128 + 6 / 16)
    ];
    let lat = (54.5 / 90.0 * 8_388_608.0f64).round() as u32;
    let lon = (5.2 / 180.0 * 8_388_608.0f64).round() as u32;
    match num & 15 {
        10 => lat >> 12,
        11 => lat & 0xFFF,
        12 => 0x800 | (lon >> 12), // west
        13 => lon & 0xFFF,
        n => W[n],
    }
}

/// The raw fields of spectrum entry n of the test sea state.
#[derive(Debug, Clone, Copy)]
pub struct SpecRaw {
    pub n: u32,
    pub dir: u32,
    pub slsb: u32,
    pub m2lsb: u32,
    pub n2lsb: u32,
    pub rpsd: u32,
    pub s: u32,
    pub m2: u32,
    pub n2: u32,
    pub k: u32,
}

pub fn test_spec_raw(n: u32) -> SpecRaw {
    SpecRaw {
        n,
        dir: (40 + 3 * n) & 0xFF,
        slsb: n & 3,
        m2lsb: (n + 1) & 3,
        n2lsb: (n + 2) & 3,
        rpsd: 100 + 40 * n,
        s: 30 + n,
        m2: 150 + n,
        n2: 110 + n,
        k: 100 + n,
    }
}

pub fn test_spec_word(n: u32, k: u32) -> u16 {
    let r = test_spec_raw(n);
    (match k {
        0 => (r.slsb << 14) | (r.n << 8) | r.dir,
        1 => (r.m2lsb << 14) | (r.n2lsb << 12) | r.rpsd,
        2 => (r.s << 8) | r.m2,
        _ => (r.n2 << 8) | r.k,
    }) as u16
}

/// Displacements (cm) at time t (s).
pub fn test_disp(t: f64) -> (i32, i32, i32) {
    let w = std::f64::consts::TAU / 7.2;
    let h = (60.0 * (w * t).sin() + 20.0 * (std::f64::consts::TAU * t / 3.1).sin()).round() as i32;
    let n = (30.0 * (w * t + 1.0).sin()).round() as i32;
    let e = (25.0 * (w * t).cos()).round() as i32;
    (h, n, e)
}

#[derive(Debug, Clone)]
pub struct DwGenConfig {
    pub rate: f64,
    /// In 100 Hz; 99 or more: no noise, a fixed level.
    pub snr_db: f64,
    pub four: bool,
    pub noise_only: bool,
    pub carrier_only: bool,
    pub invert: bool,
    pub wrsg: bool,
    pub offset_hz: f64,
    pub clock_ppm: f64,
    pub seed: u64,
}

impl Default for DwGenConfig {
    fn default() -> Self {
        DwGenConfig {
            rate: 48_000.0,
            snr_db: 20.0,
            four: false,
            noise_only: false,
            carrier_only: false,
            invert: false,
            wrsg: false,
            offset_hz: 1500.0,
            clock_ppm: 0.0,
            seed: 1,
        }
    }
}

const NOISE_C: f64 = 0.12;

pub struct DwGen {
    c: DwGenConfig,
    rng: Rng,
    amp: f64,
    phase: f64,
    started: bool,
    clean: bool,
    sym_pos: f64,
    frame: Vec<u8>,
    fpos: usize,
    level: usize,
    lfsr: u32,
    vi: u64,
}

impl DwGen {
    pub fn new(c: DwGenConfig) -> DwGen {
        let n0 = 2.0 * NOISE_C * NOISE_C / c.rate;
        let clean = c.snr_db >= 99.0;
        let amp = if clean {
            0.3
        } else {
            (10f64.powf(c.snr_db / 10.0) * n0 * 100.0).sqrt()
        };
        DwGen {
            rng: Rng::new(c.seed),
            lfsr: (c.seed as u32).wrapping_mul(2_654_435_761).wrapping_add(1),
            c,
            amp,
            phase: 0.0,
            started: false,
            clean,
            sym_pos: 0.0,
            frame: Vec::new(),
            fpos: 0,
            level: 0,
            vi: 0,
        }
    }

    fn new_hxv(&mut self) {
        let pos = self.vi % 18;
        let blk = ((self.vi / 18) % 16) as u32;
        let cyc: u16 = match pos {
            0 => 0x7FFF,
            1 => ((blk << 12) | test_sys_word(blk as usize)) as u16,
            _ => {
                let g = ((pos - 2) / 4) as u32;
                let k = ((pos - 2) % 4) as u32;
                test_spec_word(4 * blk + g, k)
            }
        };
        let (h, mut n, mut w) = test_disp(self.vi as f64 / 1.28);
        if self.c.wrsg {
            // WR-SG: two vertical samples and the 0xAAA dummy
            n = test_disp((self.vi as f64 + 0.5) / 1.28).0;
            w = -682;
        }
        let v = hxv::encode(cyc, h, n, w);
        self.frame = (0..64).rev().map(|i| ((v >> i) & 1) as u8).collect();
        self.fpos = 0;
        self.vi += 1;
    }

    fn new_frame(&mut self) {
        if !self.c.four {
            self.new_hxv();
            return;
        }
        let mut by = vec![(TEST_SYNC >> 8) as u8, TEST_SYNC as u8];
        let mut pay = Vec::with_capacity(12);
        for _ in 0..12 {
            self.lfsr = self
                .lfsr
                .wrapping_mul(1_664_525)
                .wrapping_add(1_013_904_223);
            pay.push((self.lfsr >> 24) as u8);
        }
        let crc = crc_compute(&SPECS[0], &pay); // CRC-16/CCITT-FALSE
        by.extend(&pay);
        by.push((crc >> 8) as u8);
        by.push(crc as u8);
        self.frame = by
            .iter()
            .flat_map(|b| (0..8).rev().map(move |k| (b >> k) & 1))
            .collect();
        self.fpos = 0;
    }

    fn next_level(&mut self) -> usize {
        if self.fpos >= self.frame.len() {
            self.new_frame();
        }
        if !self.c.four {
            let v = self.frame[self.fpos] as usize;
            self.fpos += 1;
            return if self.c.invert { v ^ 1 } else { v };
        }
        let v = ((self.frame[self.fpos] << 1) | self.frame[self.fpos + 1]) as usize;
        self.fpos += 2;
        if self.c.invert { v ^ 3 } else { v }
    }

    pub fn generate(&mut self, out: &mut [Complex32]) {
        let fs = self.c.rate;
        let baud = BAUD * (1.0 + self.c.clock_ppm * 1e-6);
        let step = if self.c.four {
            SPACING_4FSK
        } else {
            SHIFT_2FSK
        };
        let nl = if self.c.four { 4.0 } else { 2.0 };
        let keyed = !self.c.noise_only && !self.c.carrier_only;
        for o in out.iter_mut() {
            let (mut re, mut im) = (0.0, 0.0);
            if !self.clean {
                re = self.rng.gauss() * NOISE_C;
                im = self.rng.gauss() * NOISE_C;
            }
            if !self.started {
                self.started = true;
                self.level = if keyed { self.next_level() } else { 0 };
            }
            if !self.c.noise_only {
                let mut f = self.c.offset_hz;
                if !self.c.carrier_only {
                    f += (self.level as f64 - 0.5 * (nl - 1.0)) * step;
                }
                self.phase += std::f64::consts::TAU * f / fs;
                if self.phase > std::f64::consts::PI {
                    self.phase -= std::f64::consts::TAU;
                } else if self.phase < -std::f64::consts::PI {
                    self.phase += std::f64::consts::TAU;
                }
                re += self.amp * self.phase.cos();
                im += self.amp * self.phase.sin();
            }
            self.sym_pos += baud / fs;
            if self.sym_pos >= 1.0 {
                self.sym_pos -= 1.0;
                if keyed {
                    self.level = self.next_level();
                }
            }
            *o = Complex32::new(re as f32, im as f32);
        }
    }
}
