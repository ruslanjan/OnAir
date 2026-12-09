// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! HF utility FSK / MFSK text modes, receive only, and their test generators (port of core/src/hfutil/hfu_fsk.cpp).
//! Written from public descriptions; each decoder reads only what those describe:
//! ARQ-E and ARQ-N (ITA2-P, 7 bit words), AUTOSPEC and SPREAD 11/21/51 (10 bit Bauer code), G-TOR (Golay, interleaver,
//! CRC), DCF49 / DCF39 EFR teleswitch (200 Bd, DIN 19244 frames; the Semagyr-TOP and Versacom content stays hex),
//! Piccolo Mk VI and Coquelet-8 (tone pairs).
//!
//! Input: complex baseband at 24 kHz, the audio frequency f at +f Hz (upper sideband of the dial). It is filtered and
//! decimated to 8 kHz; the work runs every 50 ms of input, so the output does not depend on how the input is cut.

use crate::common::{FftC, clean};
use onair_core::Complex32;
use onair_dsp::FirDecimator;
use std::collections::BTreeMap;
use std::f64::consts::PI;

const FS: f64 = 8000.0;
const DECIM: usize = 3;
/// Decimated samples between two runs of the decoder.
const HOP: usize = 400;
/// Gain of the symbol clock tracking (fraction of the measured timing error applied per transition).
const CLOCK_GAIN: f64 = 0.06;

type C = Complex32;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FskKind {
    ArqE,
    ArqN,
    Autospec,
    Spread,
    GTor,
    Efr,
    Piccolo6,
    Coquelet8,
}

impl FskKind {
    pub fn name(self) -> &'static str {
        match self {
            FskKind::ArqE => "ARQ-E",
            FskKind::ArqN => "ARQ-N",
            FskKind::Autospec => "AUTOSPEC",
            FskKind::Spread => "SPREAD",
            FskKind::GTor => "G-TOR",
            FskKind::Efr => "EFR teleswitch",
            FskKind::Piccolo6 => "Piccolo Mk VI",
            FskKind::Coquelet8 => "Coquelet-8",
        }
    }
    fn mfsk(self) -> bool {
        matches!(self, FskKind::Piccolo6 | FskKind::Coquelet8)
    }
}

// ---- ITA2 (LSB = first element) ----
const LTR: &[u8; 32] = b"\0E\nA SIU\rDRJNFCKTZLWHYPQOBG\x0fMXV\x0e";
const FIG: &[u8; 32] = b"\x003\n- \x0787\r$4',!:(5\")2#6019?&\x0f./;\x0e";

#[derive(Default, Clone)]
struct Ita2 {
    fig: bool,
}

impl Ita2 {
    fn put(&mut self, c: i32) -> String {
        let c = (c & 31) as usize;
        if c == 31 {
            self.fig = false;
            return String::new();
        }
        if c == 27 {
            self.fig = true;
            return String::new();
        }
        if c == 0 {
            return String::new();
        }
        let ch = if self.fig { FIG[c] } else { LTR[c] };
        if ch == 0x0f || ch == 0x0e || ch == 0x07 {
            return String::new();
        }
        (ch as char).to_string()
    }
}

fn encode_ita(ch: u8, fig: &mut bool, out: &mut Vec<i32>) {
    let ch = ch.to_ascii_uppercase();
    for v in 1..32 {
        if v == 27 || v == 31 {
            continue;
        }
        if LTR[v] == ch {
            if *fig {
                out.push(31);
                *fig = false;
            }
            out.push(v as i32);
            return;
        }
    }
    for v in 1..32 {
        if v == 27 || v == 31 {
            continue;
        }
        if FIG[v] == ch {
            if !*fig {
                out.push(27);
                *fig = true;
            }
            out.push(v as i32);
            return;
        }
    }
}

fn weight5(v: i32) -> u32 {
    ((v & 31) as u32).count_ones()
}
/// Bauer code word: 5 bits, then their repetition, inverted when the five have even parity.
fn bauer_check(d: i32) -> i32 {
    if weight5(d).is_multiple_of(2) {
        !d & 31
    } else {
        d & 31
    }
}

/// Piccolo tone pair matrix [tone1 A..F][tone2 A..F]; LTR is E/F, FIG is F/F; SYNC is D/E and E/D, MI is E/E.
const PICC: [[&str; 6]; 6] = [
    ["", "E", "\n", " ", "S", "A"],
    ["\r", "D", "R", "N", "F", "J"],
    ["T", "Z", "L", "H", "Y", "W"],
    ["I", "U", "P", "", "", "Q"],
    ["C", "K", "V", "", "", ""],
    ["O", "B", "G", "M", "X", ""],
];
/// Coquelet: tone 1..8 of group 1 carries bits 3, 4, 5; tone 5..8 of group 2 carries bits 1, 2.
const COQ1: [i32; 8] = [7, 3, 1, 4, 5, 6, 2, 0];
const COQ2: [i32; 4] = [3, 2, 1, 0];
fn bits_from_coq(t1: usize, t2: usize) -> i32 {
    (COQ2[t2 & 3] * 8) | COQ1[t1 & 7]
}
fn coq_to_ita(v: i32) -> i32 {
    let mut r = 0;
    for i in 0..5 {
        if v & (1 << (4 - i)) != 0 {
            r |= 1 << i;
        }
    }
    r
}

// ---- G-TOR ----
/// The Golay (24, 12) parity table of G-TOR: check bits of every 12-bit value.
pub fn gtor_golay_table() -> Vec<u16> {
    const B: [u32; 12] = [
        0xDC5, 0xB8B, 0x717, 0xE2D, 0xC5B, 0x8B7, 0x16F, 0x2DD, 0x5B9, 0xB71, 0x6E3, 0xFFE,
    ];
    (0..4096u32)
        .map(|i| {
            let mut v = 0;
            for (j, b) in B.iter().enumerate() {
                if i & (0x800 >> j) != 0 {
                    v ^= b;
                }
            }
            v as u16
        })
        .collect()
}

/// CRC-16 (CCITT reflected, 0x8408, preset 0xFFFF, inverted) of a G-TOR frame.
pub fn gtor_crc(p: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &b in p {
        c ^= b as u16;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0x8408
            } else {
                c >> 1
            };
        }
    }
    !c
}

// ---- Generator ----
/// Test signal options (`hfu::FskGenCfg`).
#[derive(Clone, Debug)]
pub struct FskGenCfg {
    pub kind: FskKind,
    pub baud: f64,
    pub shift: f64,
    pub centre: f64,
    /// ARQ-E: every 4th or 8th character inverted.
    pub cycle: usize,
    /// SPREAD 11, 21, 51.
    pub depth: usize,
    pub gtor_baud: i32,
    /// The Golay form of the G-TOR data frame.
    pub gtor_golay: bool,
    /// Piccolo, Coquelet tone length.
    pub tone_ms: f64,
    pub lead_sec: f64,
    pub tail_sec: f64,
    pub idle_chars: usize,
}

impl FskGenCfg {
    pub fn new(kind: FskKind) -> Self {
        FskGenCfg {
            kind,
            baud: 96.0,
            shift: 400.0,
            centre: 1500.0,
            cycle: 8,
            depth: 11,
            gtor_baud: 300,
            gtor_golay: false,
            tone_ms: 50.0,
            lead_sec: 0.3,
            tail_sec: 0.2,
            idle_chars: 60,
        }
    }
}

fn tone_burst(f0: f64, freq: &[f64], sym_sec: f64, out: &mut Vec<C>) {
    let fs = 24_000.0;
    let mut ph = 0.0f64;
    for &f in freq {
        let n = (sym_sec * fs).round() as usize;
        let dp = 2.0 * PI * (f0 + f) / fs;
        for _ in 0..n {
            out.push(C::new(ph.cos() as f32, ph.sin() as f32) * 0.3);
            ph += dp;
            if ph > 2.0 * PI {
                ph -= 2.0 * PI;
            }
        }
    }
}

mod gen_fsk;
mod rx;
mod rx_efr_parse;
mod rx_words_arq;

pub use gen_fsk::*;

#[cfg(test)]
mod tests;
