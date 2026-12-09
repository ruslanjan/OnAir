// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Single-tone HF serial modems: MIL-STD-188-110A/C fixed-frequency serial tone (75 to 4800 bit/s) and STANAG 4285
//! (75 to 3600 bit/s), with the STANAG 5066 D_PDU framing that often rides on them (port of
//! core/src/hfutil/hfu_serial.cpp). Written from the published documents (MIL-STD-188-110C section 5.3.2; STANAG 4285
//! Annexes A and E; the D_PDU layout as read by Wireshark's packet-s5066dts.c). Nothing is decrypted.
//!
//! Input: complex baseband at 24 kHz with the 1800 Hz sub-carrier at +1800 Hz (upper sideband of the dial). It is mixed
//! down, root-raised-cosine filtered and taken at two samples a symbol (4800 Hz); a fractionally spaced decision
//! feedback equaliser follows the channel on the known symbols (preamble, probes, references). The work runs every
//! 50 ms of input, so the output does not depend on how the input is cut.

use crate::common::clean;
use onair_core::Complex32;
use std::collections::VecDeque;
use std::f64::consts::PI;

type C = Complex32;

pub const BASE_RATE: f64 = 24_000.0;
const CARRIER: f64 = 1800.0;
/// 24 kHz to 4800 Hz, two samples per symbol.
const DECIM: usize = 5;
/// Decimated samples between runs of the decoder.
const HOP: usize = 240;
const EOM: u32 = 0x4B65_A5B2;
const SOM: u32 = 0x0387_3C3C;

fn tribit(t: i32) -> C {
    let a = (t & 7) as f64 * PI / 4.0;
    C::new(a.cos() as f32, a.sin() as f32)
}

/// Root raised cosine at 24 kHz, 10 samples per symbol, roll-off 0.35, 12 symbols long, unit energy.
fn rrc() -> Vec<f32> {
    let (sps, half, b) = (10i32, 60i32, 0.35f64);
    let mut h = Vec::new();
    let mut e = 0.0;
    for i in -half..=half {
        let t = i as f64 / sps as f64;
        let v = if i == 0 {
            1.0 - b + 4.0 * b / PI
        } else if ((4.0 * b * t).abs() - 1.0).abs() < 1e-9 {
            b / 2f64.sqrt()
                * ((1.0 + 2.0 / PI) * (PI / (4.0 * b)).sin()
                    + (1.0 - 2.0 / PI) * (PI / (4.0 * b)).cos())
        } else {
            ((PI * t * (1.0 - b)).sin() + 4.0 * b * t * (PI * t * (1.0 + b)).cos())
                / (PI * t * (1.0 - 16.0 * b * b * t * t))
        };
        h.push(v);
        e += v * v;
    }
    h.iter().map(|v| (v / e.sqrt()) as f32).collect()
}

fn par(v: u32) -> u32 {
    v.count_ones() & 1
}

// ---- MIL-STD-188-110 tables ----
const SYNC_SCR: [i32; 32] = [
    7, 4, 3, 0, 5, 1, 5, 0, 2, 2, 1, 1, 5, 7, 4, 3, 5, 0, 2, 6, 2, 1, 6, 2, 0, 0, 5, 0, 5, 2, 6, 6,
];
const PRE: [[i32; 8]; 8] = [
    [0, 0, 0, 0, 0, 0, 0, 0],
    [0, 4, 0, 4, 0, 4, 0, 4],
    [0, 0, 4, 4, 0, 0, 4, 4],
    [0, 4, 4, 0, 0, 4, 4, 0],
    [0, 0, 0, 0, 4, 4, 4, 4],
    [0, 4, 0, 4, 4, 0, 4, 0],
    [0, 0, 4, 4, 4, 4, 0, 0],
    [0, 4, 4, 0, 4, 0, 0, 4],
];
const FIXED: [i32; 9] = [0, 1, 3, 0, 1, 3, 1, 2, 0];
fn pre_tribit(ch: i32, k: usize) -> i32 {
    PRE[(ch & 7) as usize][k & 7]
}
/// A 1 is put above the two-bit value (the worked example 23 -> 5, 5, 7).
fn count_sym(two: usize) -> i32 {
    4 + (two & 3) as i32
}

#[derive(Clone, Copy, Debug)]
struct Mil110Mode {
    bps: i32,
    d1s: i32,
    d2s: i32,
    d1l: i32,
    d2l: i32,
    bits_per_sym: usize,
    u: usize,
    k: usize,
    rep: usize,
}

const MIL: [Mil110Mode; 7] = [
    Mil110Mode {
        bps: 4800,
        d1s: 7,
        d2s: 6,
        d1l: -1,
        d2l: -1,
        bits_per_sym: 3,
        u: 32,
        k: 16,
        rep: 1,
    },
    Mil110Mode {
        bps: 2400,
        d1s: 6,
        d2s: 4,
        d1l: 4,
        d2l: 4,
        bits_per_sym: 3,
        u: 32,
        k: 16,
        rep: 1,
    },
    Mil110Mode {
        bps: 1200,
        d1s: 6,
        d2s: 5,
        d1l: 4,
        d2l: 5,
        bits_per_sym: 2,
        u: 20,
        k: 20,
        rep: 1,
    },
    Mil110Mode {
        bps: 600,
        d1s: 6,
        d2s: 6,
        d1l: 4,
        d2l: 6,
        bits_per_sym: 1,
        u: 20,
        k: 20,
        rep: 1,
    },
    Mil110Mode {
        bps: 300,
        d1s: 6,
        d2s: 7,
        d1l: 4,
        d2l: 7,
        bits_per_sym: 1,
        u: 20,
        k: 20,
        rep: 2,
    },
    Mil110Mode {
        bps: 150,
        d1s: 7,
        d2s: 4,
        d1l: 5,
        d2l: 4,
        bits_per_sym: 1,
        u: 20,
        k: 20,
        rep: 4,
    },
    Mil110Mode {
        bps: 75,
        d1s: 7,
        d2s: 5,
        d1l: 5,
        d2l: 5,
        bits_per_sym: 2,
        u: 32,
        k: 0,
        rep: 1,
    },
];

fn find_mode(d1: i32, d2: i32) -> Option<(Mil110Mode, bool)> {
    for m in MIL {
        if m.d1s == d1 && m.d2s == d2 {
            return Some((m, false));
        }
        if m.d1l == d1 && m.d2l == d2 {
            return Some((m, true));
        }
    }
    None
}

fn intl_dims(bps: i32, lng: bool) -> (usize, usize) {
    match bps {
        2400 => (40, if lng { 576 } else { 72 }),
        1200 => (40, if lng { 288 } else { 36 }),
        75 => (if lng { 20 } else { 10 }, if lng { 36 } else { 9 }),
        _ => (40, if lng { 144 } else { 18 }),
    }
}

/// Scrambler of the 110 data phase: 12 stages, x^12 + x^6 + x^4 + x + 1, eight shifts per symbol, period 160.
#[derive(Clone)]
struct Scr110 {
    r: u32,
    n: i32,
}
impl Scr110 {
    fn new() -> Self {
        Scr110 { r: 0xBAD, n: 0 }
    }
    fn next(&mut self) -> i32 {
        if self.n == 160 {
            self.r = 0xBAD;
            self.n = 0;
        }
        for _ in 0..8 {
            let fb = (self.r >> 11) & 1;
            self.r = ((self.r << 1) & 0xFFF) | fb;
            if fb != 0 {
                self.r ^= (1 << 1) | (1 << 4) | (1 << 6);
            }
        }
        self.n += 1;
        (self.r & 7) as i32
    }
}

// ---- STANAG 4285 ----
fn sync4285() -> Vec<i32> {
    let mut r: u32 = 0b11010;
    (0..80)
        .map(|_| {
            let s = (r & 1) as i32;
            let fb = (r ^ (r >> 2)) & 1;
            r = (r >> 1) | (fb << 4);
            s
        })
        .collect()
}
fn scr4285() -> Vec<i32> {
    let mut r: u32 = 0x1FF;
    (0..176)
        .map(|_| {
            let s = (r & 7) as i32;
            for _ in 0..3 {
                let fb = (r ^ (r >> 4)) & 1;
                r = (r >> 1) | (fb << 8);
            }
            s
        })
        .collect()
}
/// Data (true) or reference (false), of the 176 scrambled symbols: 32 data + 16 reference three times, then 32 data.
fn is_data4285(k: usize) -> bool {
    if k < 144 { k % 48 < 32 } else { true }
}
const K3BIT4285: [i32; 8] = [1, 0, 2, 3, 6, 7, 5, 4];

#[derive(Clone, Copy, Debug)]
struct Prof4285 {
    bps: i32,
    coded: bool,
    j: usize,
    rep: usize,
    phy_bits: usize,
    name: &'static str,
}

const P4285: [Prof4285; 15] = [
    Prof4285 {
        bps: 2400,
        coded: true,
        j: 4,
        rep: 1,
        phy_bits: 3,
        name: "2400 bit/s coded (8-PSK), short",
    },
    Prof4285 {
        bps: 1200,
        coded: true,
        j: 2,
        rep: 1,
        phy_bits: 2,
        name: "1200 bit/s coded (QPSK), short",
    },
    Prof4285 {
        bps: 600,
        coded: true,
        j: 1,
        rep: 1,
        phy_bits: 1,
        name: "600 bit/s coded, short",
    },
    Prof4285 {
        bps: 300,
        coded: true,
        j: 1,
        rep: 2,
        phy_bits: 1,
        name: "300 bit/s coded, short",
    },
    Prof4285 {
        bps: 150,
        coded: true,
        j: 1,
        rep: 4,
        phy_bits: 1,
        name: "150 bit/s coded, short",
    },
    Prof4285 {
        bps: 75,
        coded: true,
        j: 1,
        rep: 8,
        phy_bits: 1,
        name: "75 bit/s coded, short",
    },
    Prof4285 {
        bps: 3600,
        coded: false,
        j: 0,
        rep: 1,
        phy_bits: 3,
        name: "3600 bit/s uncoded",
    },
    Prof4285 {
        bps: 2400,
        coded: false,
        j: 0,
        rep: 1,
        phy_bits: 2,
        name: "2400 bit/s uncoded",
    },
    Prof4285 {
        bps: 1200,
        coded: false,
        j: 0,
        rep: 1,
        phy_bits: 1,
        name: "1200 bit/s uncoded",
    },
    Prof4285 {
        bps: 2400,
        coded: true,
        j: 48,
        rep: 1,
        phy_bits: 3,
        name: "2400 bit/s coded (8-PSK), long",
    },
    Prof4285 {
        bps: 1200,
        coded: true,
        j: 24,
        rep: 1,
        phy_bits: 2,
        name: "1200 bit/s coded (QPSK), long",
    },
    Prof4285 {
        bps: 600,
        coded: true,
        j: 12,
        rep: 1,
        phy_bits: 1,
        name: "600 bit/s coded, long",
    },
    Prof4285 {
        bps: 300,
        coded: true,
        j: 12,
        rep: 2,
        phy_bits: 1,
        name: "300 bit/s coded, long",
    },
    Prof4285 {
        bps: 150,
        coded: true,
        j: 12,
        rep: 4,
        phy_bits: 1,
        name: "150 bit/s coded, long",
    },
    Prof4285 {
        bps: 75,
        coded: true,
        j: 12,
        rep: 8,
        phy_bits: 1,
        name: "75 bit/s coded, long",
    },
];

/// The forced-profile choices: "auto", then the profiles by name.
pub fn profile_names_4285() -> Vec<&'static str> {
    let mut v = vec!["auto"];
    v.extend(P4285.iter().map(|p| p.name));
    v
}

/// Convolutional (de)interleaver of Annex E: 32 rows.
#[derive(Clone, Default)]
struct Delay4285 {
    rows: Vec<VecDeque<f32>>,
}
impl Delay4285 {
    fn new(j: usize) -> Self {
        Delay4285 {
            rows: (0..32)
                .map(|r| VecDeque::from(vec![0.0; j * (31 - r)]))
                .collect(),
        }
    }
    fn cycle(&mut self, inp: &[f32; 32], out: &mut [f32; 32]) {
        for r in 0..32 {
            let q = &mut self.rows[r];
            q.push_back(inp[r]);
            out[r] = q.pop_front().unwrap_or(0.0);
        }
    }
}

// ---- Viterbi: K = 7, rate 1/2 (133, 171 octal, T1 first), streaming. Soft values: positive favours 0. ----
#[derive(Clone)]
pub struct Viterbi {
    m: [f32; 64],
    dec: Vec<u64>,
    emitted: usize,
}

impl Default for Viterbi {
    fn default() -> Self {
        Viterbi {
            m: [0.0; 64],
            dec: Vec::new(),
            emitted: 0,
        }
    }
}

mod gen_serial;
mod parser5066;
mod rx;
mod rx_llr8;
mod rx_process_frame;

pub use gen_serial::*;
pub use parser5066::*;

#[cfg(test)]
mod tests;
