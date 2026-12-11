// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The 33-tone keyboard modem of IFKP (port of core/src/fsq/kbd33.cpp with `ifkp = true`).
//!
//! One of 33 tones per symbol, 3 bins of a 4096-point spectrum at 16 kHz apart (11.719 Hz). The data is the step from
//! the previous tone, tone = (previous + symbol + 1) mod 33, symbol 0..31. A character is one or two symbols (base-29 /
//! base-32 varicode). Speeds 0.5 / 1.0 / 2.0 (symbols of 8192 / 4096 / 2048 samples at 16 kHz: 1.95 / 3.9 / 7.8 baud),
//! band 387 Hz. Parameters and the varicode are those of fldigi's IFKP modem (W1HKJ, Dave Freese and contributors,
//! GPL-3.0-or-later), see THIRD_PARTY.md. The receiver is the RustyAirSDR one (the same as FSQ's in rusty-air-sdr-mode-cw, with the
//! IFKP spacing, speeds and varicode).
//!
//! Receiver: 8 kHz complex audio (USB, dial at 0 Hz). A 4096-point averaged spectrum finds a box as wide as the band
//! with more power than its sides; the tone grid comes from where single-frame peaks fall modulo the spacing; 73 grid
//! positions are mixed down and summed in blocks of 16 samples as running sums; speed and symbol timing come from
//! those sums; then every symbol is the strongest position, the window is nudged early / late and the grid follows
//! the phase turn of the winning tone.

use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_cw::common::FftPlan;
use rustfft::num_complex::Complex64 as Cd;
use std::f64::consts::PI;

pub const TONES: i32 = 33;
pub const SPEEDS: usize = 3;
/// The modem's own sample rate (it fixes the tone spacing and the symbol lengths).
pub const IFKP_RATE: f64 = 16000.0;
pub const SPEED_NAMES: [&str; SPEEDS] = ["0.5", "1.0", "2.0"];
const SYM_LEN: [f64; SPEEDS] = [8192.0, 4096.0, 2048.0];

pub const SPACING: f64 = 3.0 * IFKP_RATE / 4096.0;
pub fn sym_sec(speed: usize) -> f64 {
    SYM_LEN[speed.min(SPEEDS - 1)] / IFKP_RATE
}
pub fn band_hz() -> f64 {
    TONES as f64 * SPACING
}

struct Codes {
    single: [i32; 29],
    pair: [[i32; 3]; 29],
    enc: [[i8; 2]; 256],
    has: [bool; 256],
}

fn build_codes() -> Codes {
    let mut c = Codes {
        single: [0; 29],
        pair: [[-1; 3]; 29],
        enc: [[0; 2]; 256],
        has: [false; 256],
    };
    for i in 1..=26 {
        c.single[i] = b'a' as i32 + i as i32 - 1;
    }
    c.single[27] = b'.' as i32;
    // IFKP: symbol 28 is the space, symbol 0 the idle (no character), the new line is 28 + marker 30
    c.single[28] = b' ' as i32;
    c.single[0] = 0;
    let m29 = b"@ABCDEFGHIJKLMNOPQRSTUVWXYZ,?";
    let m30 = b"~1234567890!\"#$%&'()*+-/:;<>";
    for i in 0..29 {
        c.pair[i][0] = m29[i] as i32;
    }
    for i in 0..28 {
        c.pair[i][1] = m30[i] as i32;
    }
    c.pair[28][1] = b'\n' as i32;
    let m31 = [
        '=' as i32,
        '[' as i32,
        '\\' as i32,
        ']' as i32,
        '^' as i32,
        '_' as i32,
        '{' as i32,
        '|' as i32,
        '}' as i32,
        '`' as i32,
        177,
        247,
        176,
        215,
        163,
    ];
    for i in 0..15 {
        c.pair[i][2] = m31[i];
    }
    c.pair[27][2] = 8;
    c.pair[28][2] = 127;
    for i in 0..29 {
        let ch = c.single[i];
        if ch > 0 && !c.has[ch as usize] {
            c.has[ch as usize] = true;
            c.enc[ch as usize] = [i as i8, -1];
        }
    }
    for i in 0..29 {
        for j in 0..3 {
            let ch = c.pair[i][j];
            if ch > 0 && ch < 256 && !c.has[ch as usize] {
                c.has[ch as usize] = true;
                c.enc[ch as usize] = [i as i8, (29 + j) as i8];
            }
        }
    }
    c
}

fn codes() -> &'static Codes {
    static C: std::sync::OnceLock<Codes> = std::sync::OnceLock::new();
    C.get_or_init(build_codes)
}

/// The symbols of a character (second -1 when one), None when it has no code.
pub fn encode(ch: u8) -> Option<(i32, i32)> {
    let c = codes();
    c.has[ch as usize].then(|| (c.enc[ch as usize][0] as i32, c.enc[ch as usize][1] as i32))
}

/// Symbols in, characters out.
#[derive(Debug, Clone, Default)]
pub struct CharDecoder {
    have: bool,
    prev: usize,
}

impl CharDecoder {
    pub fn reset(&mut self) {
        self.have = false;
    }
    /// The character completed by this symbol: Some(0) none, None for a symbol that cannot be.
    pub fn push(&mut self, sym: i32) -> Option<i32> {
        if !(0..=31).contains(&sym) {
            self.have = false;
            return None;
        }
        if !self.have {
            if sym < 29 {
                self.prev = sym as usize;
                self.have = true;
                return Some(0);
            }
            return None;
        }
        if sym < 29 {
            let c = codes().single[self.prev];
            self.prev = sym as usize;
            return Some(c);
        }
        self.have = false;
        Some(codes().pair[self.prev][(sym - 29) as usize])
    }
    pub fn flush(&mut self) -> i32 {
        if !self.have {
            return 0;
        }
        self.have = false;
        codes().single[self.prev]
    }
}

/// The tones of a text: the reference tone, then one per symbol, then `idle_tail` idle characters.
pub fn tone_sequence(text: &str, start_tone: i32, idle_tail: usize) -> Vec<i32> {
    let mut tone = start_tone.rem_euclid(TONES);
    let mut t = vec![tone];
    let mut sym = |s: i32, t: &mut Vec<i32>| {
        tone = (tone + s + 1) % TONES;
        t.push(tone);
    };
    for ch in text.bytes() {
        if let Some((a, b)) = encode(ch) {
            sym(a, &mut t);
            if b >= 0 {
                sym(b, &mut t);
            }
        }
    }
    // the IFKP idle character is the single symbol 0
    for _ in 0..idle_tail {
        sym(0, &mut t);
    }
    t
}

// ------------------------------------------------------------------ receiver

pub const FS: f64 = 8000.0;
pub const LO_HZ: f64 = 100.0;
pub const HI_HZ: f64 = 3900.0;
pub const POS: usize = 73;
const BLK: usize = 16;
const RING_B: i64 = 4096;
const HIST_B: i64 = 3750;
const MARGIN: f64 = 20.0;
const N: usize = 4096;
const HOP: i64 = 2048;
const LAT_N: usize = 2048;
const LAT_HOP: i64 = 1024;
const GATE: f64 = 0.16;
const DROP_PF: f64 = 0.12;
const ACCEPT_PF: f64 = 0.20;
const RAW_BITS: u32 = 17;
const MASK: i64 = (1 << RAW_BITS) - 1;
/// Samples handed to the receiver at a time (as the C++): the output does not depend on the caller's block size.
pub const CHUNK: usize = 512;

#[derive(Clone, Copy, Default)]
struct Fit {
    score: f64,
    pf: f64,
    rep: f64,
    speed: i32,
    start: i64,
}

pub struct Rx {
    pub speed_req: i32,
    raw: Vec<Complex32>,
    n: i64,
    fft: FftPlan,
    fft_lat: FftPlan,
    win: Vec<f32>,
    win_lat: Vec<f32>,
    avg_p: Vec<f32>,
    frames: i32,
    floor_lin: f32,
    cooldown: f64,
    lo_bin: usize,
    hi_bin: usize,
    pub locked: bool,
    pub speed: i32,
    pub syncs: u32,
    nbd: f64,
    grid0: f64,
    pub afc: f64,
    omega: [f64; POS],
    valid: [bool; POS],
    w: Vec<Cd>,
    b: [Cd; POS],
    stp: [Cd; POS],
    pre: Vec<Cd>,
    gb_done: i64,
    gb_first: i64,
    sym_pos: f64,
    prev_tone: i32,
    dec: CharDecoder,
    pub ema_pf: f64,
    pub snr: f64,
    pub n_sym: u64,
    pub n_drop: u64,
    block_count: u32,
    /// characters decoded, with their time in seconds
    pub chars: Vec<(i32, f64)>,
}

impl Default for Rx {
    fn default() -> Self {
        Self::new()
    }
}

// The receiver is the FSQ one (one source file); the constants of this module make it IFKP.
#[path = "../../../cw/src/fsq/kbd33/rx.rs"]
mod rx;

#[cfg(test)]
mod tests;
