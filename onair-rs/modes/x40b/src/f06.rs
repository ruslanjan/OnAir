// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FSK200/1000 (Enigma designations F06 and F06a): 200 Bd two-tone FSK with 1000 Hz shift (port of
//! `core/src/x40/x40_rivet_f06.cpp`). Synchronous 288-bit blocks behind a 32-bit sync word; F06 carries figure groups,
//! F06a files. Ported from Rivet (FSK2001000.java, F06a.java, CRC.java):
//!   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//!   This program comes with ABSOLUTELY NO WARRANTY.
//! From Rivet: the sync word and its inverse, the block layout (11-bit block number, 16 data bytes spread over nibbles of
//! bytes 6 - 23, CRC-16/X-25 over them), the divider block, the header block every 16 blocks, the three kinds of traffic
//! (F06 figure groups, plain ASCII blocks, F06a files) and when to switch between them. New: the tone-pair search, matched
//! tone filters and symbol clock, a sync word with up to three wrong bits accepted when the CRC then holds, the correction
//! of one wrong bit of a block by the CRC, block renumbering from a confirmed reference and repeat suppression.

use crate::common::*;
use crate::rivet::*;
use onair_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("fsk200_1000");

const SHIFT: f64 = 1000.0;
const BAUD: f64 = 200.0;
const BLOCK_BITS: usize = 288;
const SYNC: u32 = 0x7D12_B0E6;

/// CRC-16 as Rivet's CRC(16, 0x1021, 0xffff, 0xffff, true, true).
pub fn crc16x25(d: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &v in d {
        c ^= v as u16;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0x8408
            } else {
                c >> 1
            };
        }
    }
    c ^ 0xFFFF
}

#[derive(Clone, Copy, Default)]
struct Block {
    index: i32,
    data: [u8; 16],
    crc: u16,
    calc: u16,
    divider: bool,
}

/// f: the 36 bytes of a block, the first bit of the sync = top bit of f[0].
fn unpack(f: &[u8; 36]) -> Block {
    let zeros = f[5..36].iter().filter(|&&v| v == 0).count();
    let mut b = Block {
        divider: zeros >= 30,
        index: ((f[4] as i32) << 3) | ((f[5] as i32 & 224) >> 5),
        ..Default::default()
    };
    let d = &mut b.data;
    d[0] = (f[6] & 0xf0) | ((f[8] >> 4) & 0x0f);
    d[1] = (f[10] & 0xf0) | ((f[12] >> 4) & 0x0f);
    d[2] = (f[14] & 0xf0) | ((f[16] >> 4) & 0x0f);
    d[3] = (f[18] & 0xf0) | ((f[20] >> 4) & 0x0f);
    d[4] = (f[22] & 0xf0) | (f[6] & 0x0f);
    d[5] = ((f[8] << 4) & 0xf0) | (f[10] & 0x0f);
    d[6] = ((f[12] << 4) & 0xf0) | (f[14] & 0x0f);
    d[7] = ((f[16] << 4) & 0xf0) | (f[18] & 0x0f);
    d[8] = ((f[20] << 4) & 0xf0) | (f[22] & 0x0f);
    d[9] = (f[7] & 0xf0) | ((f[9] >> 4) & 0x0f);
    d[10] = (f[11] & 0xf0) | ((f[13] >> 4) & 0x0f);
    d[11] = (f[15] & 0xf0) | ((f[17] >> 4) & 0x0f);
    d[12] = (f[19] & 0xf0) | ((f[21] >> 4) & 0x0f);
    d[13] = (f[23] & 0xf0) | (f[7] & 0x0f);
    d[14] = ((f[9] << 4) & 0xf0) | (f[11] & 0x0f);
    d[15] = ((f[13] << 4) & 0xf0) | (f[15] & 0x0f);
    b.crc = ((f[17] as u16 & 15) << 12)
        | ((f[19] as u16 & 15) << 8)
        | ((f[21] as u16 & 15) << 4)
        | (f[23] as u16 & 15);
    b.calc = crc16x25(&b.data);
    b
}

/// Twelve 10-bit numbers and two 4-bit figures of an F06 block.
fn figures(d: &[u8; 16]) -> [i32; 14] {
    let d: Vec<i32> = d.iter().map(|&v| v as i32).collect();
    [
        (d[0] << 2) | (d[1] >> 6),
        ((d[1] << 4) & 0x3ff) | (d[2] >> 4),
        ((d[2] << 6) & 0x3ff) | (d[3] >> 2),
        ((d[3] << 8) & 0x3ff) | d[4],
        (d[5] << 2) | (d[6] >> 6),
        ((d[6] << 4) & 0x3ff) | (d[7] >> 4),
        ((d[7] << 6) & 0x3ff) | (d[8] >> 2),
        ((d[8] << 8) & 0x3ff) | d[9],
        (d[10] << 2) | (d[11] >> 6),
        ((d[11] << 4) & 0x3ff) | (d[12] >> 4),
        ((d[12] << 6) & 0x3ff) | (d[13] >> 2),
        ((d[13] << 8) & 0x3ff) | d[14],
        d[15] >> 4,
        d[15] & 0x0f,
    ]
}

fn figures_valid(d: &[u8; 16]) -> bool {
    let g = figures(d);
    g[..12].iter().all(|&v| v <= 999) && g[12] <= 9 && g[13] <= 9
}

const TX: [&str; 3] = ["F06 figure groups", "ASCII", "F06a file"];

pub struct F06 {
    bank: ToneBank,
    clk: SymbolClock,
    bits: Vec<u8>,
    soft: Vec<f32>,
    pos: usize,
    hold: usize,
    nbits: i64,
    tx: usize,
    blocks: u32,
    good: u32,
    bad: u32,
    fixed: u32,
    ascii: bool,
    inverted: bool,
    pos8: [i32; 8],
    recent: Vec<i32>,
    last_idx: i32,
    last_bits: i64,
    confirmed: bool,
}

impl F06 {
    fn new() -> Self {
        F06 {
            bank: ToneBank::default(),
            clk: SymbolClock::default(),
            bits: vec![0; BLOCK_BITS],
            soft: vec![0.0; BLOCK_BITS],
            pos: 0,
            hold: 0,
            nbits: 0,
            tx: 0,
            blocks: 0,
            good: 0,
            bad: 0,
            fixed: 0,
            ascii: true,
            inverted: false,
            pos8: [0; 8],
            recent: Vec::new(),
            last_idx: -1,
            last_bits: 0,
            confirmed: false,
        }
    }
    /// Bit i of the 288-bit window (0 = oldest).
    fn bit(&self, i: usize) -> u8 {
        self.bits[(self.pos + i) % BLOCK_BITS]
    }
    fn soft_at(&self, i: usize) -> f32 {
        self.soft[(self.pos + i) % BLOCK_BITS]
    }
    fn is_header(&self, index: i32) -> bool {
        self.pos8.iter().any(|&p| p != 0 && p == index)
    }
}
impl ContMode for F06 {
    fn search(&self) -> Search {
        Search {
            tones: vec![-SHIFT / 2.0, SHIFT / 2.0],
            min_ratio: 1.25,
            half_w: (0.35 * SHIFT).min(BAUD),
            guard_step: SHIFT,
            guards: 0,
            min_z: 9.0,
            lo: -3000.0,
            hi: 3000.0,
            track: 20.0,
            periodic: false,
            spacing: 0.0,
            replay_sec: 16.0,
        }
    }
    fn setup(&mut self, rate: f64) {
        let t = rate / BAUD;
        self.bank
            .configure(rate, &[-SHIFT / 2.0, SHIFT / 2.0], t.round() as usize);
        self.clk.configure(t, 32, 16.0);
    }
    fn restart(&mut self) {
        self.recent.clear();
        self.last_idx = -1;
        self.confirmed = false;
        self.bank.reset();
        self.clk.reset();
        self.bits = vec![0; BLOCK_BITS];
        self.soft = vec![0.0; BLOCK_BITS];
        self.pos = 0;
        self.nbits = 0;
        self.hold = 0;
    }
    fn lost(&mut self, _c: &Ctx, _out: &mut Sink) {}
    fn sample(&mut self, y: C32, c: &Ctx, out: &mut Sink) {
        self.bank.push(y);
        if !self.clk.push(self.bank.max_e() as f64) {
            return;
        }
        let (lo, hi) = (self.bank.e(0), self.bank.e(1));
        self.bits[self.pos] = (hi > lo) as u8; // the low tone is 0 (Rivet, not inverted)
        self.soft[self.pos] = (hi - lo).abs() / (hi + lo + 1e-30);
        self.pos = (self.pos + 1) % BLOCK_BITS;
        self.nbits += 1;
        if self.hold > 0 {
            self.hold -= 1;
            return;
        }
        if self.nbits < BLOCK_BITS as i64 {
            return;
        }
        let mut w = 0u32;
        for i in 0..32 {
            w = (w << 1) | self.bit(i) as u32;
        }
        let (dn, di) = ((w ^ SYNC).count_ones(), (w ^ !SYNC).count_ones());
        if dn <= 3 {
            self.block(false, dn, c, out);
        } else if di <= 3 {
            self.block(true, di, c, out);
        }
    }
    fn fill(&self, c: &Ctx, t: &mut Tel) {
        if !c.locked {
            t.headline = if self.good > 0 {
                format!("FSK200/1000: {} blocks so far, searching", self.good)
            } else {
                "searching for FSK200/1000 tones".into()
            };
            return;
        }
        t.headline = if self.blocks > 0 {
            format!(
                "FSK200/1000 {}: {} blocks, {} with a CRC error",
                TX[self.tx], self.good, self.bad
            )
        } else {
            format!(
                "FSK200/1000 tones found (offset {:+.0} Hz), waiting for a block",
                c.df
            )
        };
        t.fact("traffic", TX[self.tx]);
        t.fact(
            "tones",
            format!(
                "{:.0} / {:.0} Hz from the dial{}",
                c.df - SHIFT / 2.0,
                c.df + SHIFT / 2.0,
                if self.inverted { " (reversed)" } else { "" }
            ),
        );
        t.fact("signal to noise (3 kHz)", format!("{:.1} dB", c.snr_db()));
        t.fact(
            "blocks",
            format!(
                "{} good ({} corrected), {} CRC errors",
                self.good, self.fixed, self.bad
            ),
        );
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Decoder,
        RATE,
        Box::new(Continuous::new(F06::new())),
    ))
}

mod block;
mod generator;
pub use generator::*;

#[cfg(test)]
mod tests;
