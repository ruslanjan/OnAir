// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MOBITEX test signal (after core/src/mobitex/mobitex_rcv.cpp): a two-block frame every 2 s at 8 kbit/s, 2-FSK +-2 kHz (modulation index
//! 0.5), an unmodulated carrier between frames. The C++ fixed a 20 kHz tuning offset into the signal; here the signal is centred (the engine
//! tunes), and the tests set a frequency and clock-rate error.

use super::fec::{crc16_x25, encode12, interleave_index};
use super::rx::{RATE, SPS};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};

/// The test network's sync word.
pub const TEST_SYNC: u16 = 0xA5C3;
pub const TEST_BASE: u8 = 42;
pub const TEST_CONTROL: u8 = 3;
/// The blocks of the test frame.
pub const TEST_BLOCKS: [&[u8; 18]; 2] = [b"RustyAirSDR test 1", b"RustyAirSDR test 2"];
const DEV_HZ: f64 = 2000.0;
const AMP: f32 = 0.5;
const CYCLE_S: f64 = 2.0;

fn push_bits(out: &mut Vec<u8>, v: u32, n: usize) {
    for k in (0..n).rev() {
        out.push(((v >> k) & 1) as u8);
    }
}

/// The bits of one frame as the hunter reads them: preamble, sync, three Hamming words of header, the blocks.
pub fn frame_bits(sync: u16, base: u8, control: u8, blocks: &[&[u8]]) -> Vec<u8> {
    let mut bits = Vec::new();
    for i in 0..16 {
        bits.push((i & 1) as u8);
    }
    push_bits(&mut bits, u32::from(sync), 16);
    for m in [base, control, blocks.len() as u8] {
        push_bits(&mut bits, u32::from(encode12(m)), 12);
    }
    for blk in blocks {
        let mut d = [0u8; 20];
        let n = blk.len().min(18);
        d[..n].copy_from_slice(&blk[..n]);
        let crc = crc16_x25(&d[..18]);
        d[18] = (crc >> 8) as u8;
        d[19] = crc as u8;
        let mut y = Vec::with_capacity(240);
        for p in d.chunks_exact(2) {
            let w0 = u32::from(encode12(p[0]));
            let w1 = u32::from(encode12(p[1]));
            push_bits(&mut y, w0 >> 4, 8);
            push_bits(&mut y, ((w0 & 0xF) << 4) | (w1 >> 8), 8);
            push_bits(&mut y, w1 & 0xFF, 8);
        }
        let at = bits.len();
        bits.resize(at + 240, 0);
        for (i, &b) in y.iter().enumerate() {
            bits[at + interleave_index(i)] = b;
        }
    }
    bits
}

/// Generator options (the tests set them).
#[derive(Debug, Clone)]
pub struct GenOptions {
    /// Carrier offset, Hz.
    pub cfo_hz: f64,
    /// Symbol clock error, parts per million.
    pub ppm: f64,
}

impl Default for GenOptions {
    fn default() -> Self {
        GenOptions {
            cfo_hz: 0.0,
            ppm: 0.0,
        }
    }
}

pub struct MobitexGen {
    id: ModeId,
    bits: Vec<u8>,
    opt: GenOptions,
    /// Sample index within the cycle.
    pos: u64,
    cycle: u64,
    phase: f64,
    /// Frames started.
    pub sent: u64,
}

impl MobitexGen {
    pub fn new(id: ModeId, opt: GenOptions) -> Self {
        let blocks: Vec<&[u8]> = TEST_BLOCKS.iter().map(|b| &b[..]).collect();
        MobitexGen {
            id,
            bits: frame_bits(TEST_SYNC, TEST_BASE, TEST_CONTROL, &blocks),
            opt,
            pos: 0,
            cycle: (CYCLE_S * RATE) as u64,
            phase: 0.0,
            sent: 0,
        }
    }
    /// Signal power of the output.
    pub fn power() -> f64 {
        f64::from(AMP * AMP)
    }
}

impl Generator for MobitexGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let sps = SPS as f64 / (1.0 + self.opt.ppm * 1e-6);
        let tau = std::f64::consts::TAU;
        for o in out.iter_mut() {
            if self.pos == 0 {
                self.sent += 1;
            }
            // half a second of carrier first, then the frame
            let t = self.pos as f64 - 0.5 * RATE;
            let k = if t >= 0.0 {
                (t / sps) as usize
            } else {
                usize::MAX
            };
            let f = match self.bits.get(k) {
                Some(&b) => {
                    if b != 0 {
                        DEV_HZ
                    } else {
                        -DEV_HZ
                    }
                }
                None => 0.0,
            };
            self.phase = (self.phase + tau * (f + self.opt.cfo_hz) / RATE) % tau;
            *o = Complex32::new(AMP * self.phase.cos() as f32, AMP * self.phase.sin() as f32);
            self.pos += 1;
            if self.pos >= self.cycle {
                self.pos = 0;
            }
        }
    }
}
