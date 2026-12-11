// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CDR (China Digital Radio, GY/T 268.1-2013): the parameters and building blocks of the physical layer that the transmitter and the
//! receiver share. Port of `core/src/cdr/cdr_phy.cpp`. Clause and table numbers refer to GY/T 268.1-2013.
//!
//! The signal: OFDM at 816 ksps, sub-frames of 160 ms (a beacon and SN OFDM symbols), four sub-frames make a logical frame of 640 ms,
//! four logical frames a super frame. The spectrum is built from 100 kHz sub-bands (some only half used) placed around the centre of an
//! FM channel, so that an analogue FM programme can keep the middle (spectrum modes 9, 10, 22 and 23).

use rusty_air_sdr_core::Complex32;
use std::collections::HashMap;
use std::f64::consts::PI;
use std::sync::{Arc, Mutex, OnceLock};

type C = Complex32;

pub const FS: f64 = 816_000.0;
pub const SUBFRAME_LEN: usize = 130_560;
pub const SI_BITS: usize = 48;
pub const SI_CODED: usize = 216;
pub const SI_SYMBOLS: usize = 108;

/// Table 1 and the tables of clause 5 that depend on the transmission mode.
#[derive(Debug, Clone, Copy)]
pub struct TxParams {
    pub tm: i32,
    pub ns: usize,
    pub nb: usize,
    pub tu: usize,
    pub tcp: usize,
    pub ts: usize,
    pub tbcp: usize,
    pub tb: usize,
    pub tg: usize,
    pub sn: usize,
    pub nv: usize,
    pub df: f64,
    pub dfb: f64,
    pub l: usize,
    pub nzc: i64,
    pub m: i64,
    pub si_rows: usize,
    pub si_per_row: usize,
    pub si_pos: [[usize; 4]; 2],
    pub sdis_rows: usize,
    pub sdis_valid: usize,
    pub msds_per_band: usize,
    pub sdis_per_band: usize,
    pub q: [usize; 3],
}

const TX: [TxParams; 3] = [
    TxParams {
        tm: 1,
        ns: 2048,
        nb: 1024,
        tu: 2048,
        tcp: 240,
        ts: 2288,
        tbcp: 384,
        tb: 2432,
        tg: 23,
        sn: 56,
        nv: 242,
        df: 398.4375,
        dfb: 796.875,
        l: 120,
        nzc: 967,
        m: 48,
        si_rows: 27,
        si_per_row: 4,
        si_pos: [[11, 55, 75, 103], [144, 164, 192, 228]],
        sdis_rows: 2,
        sdis_valid: 0,
        msds_per_band: 46080,
        sdis_per_band: 1704,
        q: [846, 1698, 2550],
    },
    TxParams {
        tm: 2,
        ns: 1024,
        nb: 512,
        tu: 1024,
        tcp: 140,
        ts: 1164,
        tbcp: 332,
        tb: 1356,
        tg: 12,
        sn: 111,
        nv: 122,
        df: 796.875,
        dfb: 1593.75,
        l: 60,
        nzc: 487,
        m: 12,
        si_rows: 54,
        si_per_row: 2,
        si_pos: [[15, 43, 0, 0], [84, 104, 0, 0]],
        sdis_rows: 3,
        sdis_valid: 72,
        msds_per_band: 46080,
        sdis_per_band: 1576,
        q: [782, 1570, 2358],
    },
    TxParams {
        tm: 3,
        ns: 2048,
        nb: 1024,
        tu: 2048,
        tcp: 56,
        ts: 2104,
        tbcp: 168,
        tb: 2216,
        tg: 21,
        sn: 61,
        nv: 242,
        df: 398.4375,
        dfb: 796.875,
        l: 120,
        nzc: 967,
        m: 48,
        si_rows: 27,
        si_per_row: 4,
        si_pos: [[11, 55, 75, 103], [144, 164, 192, 228]],
        sdis_rows: 1,
        sdis_valid: 128,
        msds_per_band: 50688,
        sdis_per_band: 1360,
        q: [674, 1354, 2034],
    },
];

pub fn tx_params(tm: i32) -> Option<&'static TxParams> {
    if (1..=3).contains(&tm) {
        Some(&TX[tm as usize - 1])
    } else {
        None
    }
}

pub const QPSK: usize = 0;
pub const QAM16: usize = 1;
pub const QAM64: usize = 2;

pub fn mod_bits(m: usize) -> usize {
    2 + 2 * m
}

pub fn mod_text(m: i32) -> &'static str {
    match m {
        0 => "QPSK",
        1 => "16QAM",
        2 => "64QAM",
        _ => "-",
    }
}

/// Table 2: the six spectrum modes.
#[derive(Debug, Clone, Copy)]
pub struct SpectrumMode {
    pub index: i32,
    pub class_a: bool,
    pub ni: usize,
    pub nominal_khz: i32,
    pub halves: usize,
    pub half: [(usize, bool); 4],
    pub inner_khz: i32,
    pub outer_khz: i32,
    pub text: &'static str,
}

const SPEC: [SpectrumMode; 6] = [
    SpectrumMode {
        index: 1,
        class_a: false,
        ni: 1,
        nominal_khz: 0,
        halves: 2,
        half: [(3, false), (3, true), (0, false), (0, false)],
        inner_khz: 0,
        outer_khz: 50,
        text: "100 kHz, all digital",
    },
    SpectrumMode {
        index: 2,
        class_a: true,
        ni: 2,
        nominal_khz: 50,
        halves: 4,
        half: [(2, false), (2, true), (3, false), (3, true)],
        inner_khz: 0,
        outer_khz: 100,
        text: "200 kHz, all digital",
    },
    SpectrumMode {
        index: 9,
        class_a: true,
        ni: 1,
        nominal_khz: 150,
        halves: 2,
        half: [(1, false), (4, true), (0, false), (0, false)],
        inner_khz: 150,
        outer_khz: 200,
        text: "2 x 50 kHz beside stereo FM",
    },
    SpectrumMode {
        index: 10,
        class_a: false,
        ni: 2,
        nominal_khz: 200,
        halves: 4,
        half: [(1, false), (1, true), (5, false), (5, true)],
        inner_khz: 150,
        outer_khz: 250,
        text: "2 x 100 kHz beside stereo FM",
    },
    SpectrumMode {
        index: 22,
        class_a: false,
        ni: 1,
        nominal_khz: 100,
        halves: 2,
        half: [(2, false), (4, true), (0, false), (0, false)],
        inner_khz: 100,
        outer_khz: 150,
        text: "2 x 50 kHz beside mono FM",
    },
    SpectrumMode {
        index: 23,
        class_a: true,
        ni: 2,
        nominal_khz: 150,
        halves: 4,
        half: [(1, false), (1, true), (4, false), (4, true)],
        inner_khz: 100,
        outer_khz: 200,
        text: "2 x 100 kHz beside mono FM",
    },
];

pub fn spectrum_mode(index: i32) -> Option<&'static SpectrumMode> {
    SPEC.iter().find(|s| s.index == index)
}

pub const SPECTRUM_MODES: [i32; 6] = [1, 2, 9, 10, 22, 23];

pub fn nominal_code(khz: i32) -> i32 {
    khz / 50
}

/// Annex C: carrier numbers (FFT bins around the signal centre) of one half-sub-band, ascending; sync = the beacon's sync signal.
pub fn half_carriers(tm: i32, class_a: bool, band: usize, upper: bool, sync: bool) -> Vec<i32> {
    const OFDM13B: [i32; 5] = [-502, -250, 0, 250, 502];
    const OFDM13A: [i32; 4] = [-376, -126, 126, 376];
    const OFDM2B: [i32; 5] = [-250, -126, 0, 126, 250];
    const OFDM2A: [i32; 4] = [-188, -62, 62, 188];
    const SYNC13B: [i32; 5] = [-251, -125, 0, 125, 251];
    const SYNC13A: [i32; 4] = [-188, -63, 63, 188];
    const SYNC2B: [i32; 5] = [-125, -63, 0, 63, 125];
    const SYNC2A: [i32; 4] = [-94, -31, 31, 94];
    let t2 = tm == 2;
    if band < 1 || band > if class_a { 4 } else { 5 } {
        return Vec::new();
    }
    let c: &[i32] = match (sync, t2, class_a) {
        (true, true, true) => &SYNC2A,
        (true, true, false) => &SYNC2B,
        (true, false, true) => &SYNC13A,
        (true, false, false) => &SYNC13B,
        (false, true, true) => &OFDM2A,
        (false, true, false) => &OFDM2B,
        (false, false, true) => &OFDM13A,
        (false, false, false) => &OFDM13B,
    };
    let h = match (sync, t2) {
        (true, true) => 30,
        (true, false) => 60,
        (false, true) => 61,
        (false, false) => 121,
    };
    let centre = c[band - 1];
    (1..=h)
        .map(|i| {
            if upper {
                centre + i
            } else {
                centre - h - 1 + i
            }
        })
        .collect()
}

pub const ELEM_DATA: u8 = 0;
pub const ELEM_SI: u8 = 1;
pub const ELEM_PILOT: u8 = 2;

/// Where the symbols of one transmission mode / spectrum mode go.
#[derive(Debug)]
pub struct Layout {
    pub tm: i32,
    pub sm: i32,
    pub ni: usize,
    pub nv: usize,
    pub cols: usize,
    pub sn: usize,
    pub tp: &'static TxParams,
    pub spec: &'static SpectrumMode,
    pub carrier: Vec<i32>,
    pub sync_carrier: Vec<i32>,
    pub beacon_seq: Vec<C>,
    pub kind: Vec<u8>,
    pub si_sym: Vec<i16>,
    pub si_half: Vec<i16>,
    pub pilot: Vec<C>,
    /// Logical frame: element p = q * SN * cols + row * cols + col.
    pub sdis_pos: Vec<usize>,
    pub msds_pos: Vec<usize>,
}

impl Layout {
    pub fn elems(&self) -> usize {
        4 * self.sn * self.cols
    }
    pub fn codewords_for(&self, m: usize) -> usize {
        self.msds_pos.len() * mod_bits(m) / 9216
    }
    pub fn sdi_bits(&self, m: usize) -> usize {
        (self.tp.q[m.min(2)] + 6) * self.ni - 6
    }
    pub fn msd_bits(&self, m: usize, rate: usize) -> usize {
        self.codewords_for(m) * super::ldpc::info_bits(rate)
    }
}

/// 5.6.2: columns (1-based) of the scattered pilots in a row of type (a - 1) mod 3.
fn pilot_columns(tm: i32, ty: usize) -> Vec<usize> {
    let (up, lo, n_up, n_lo): ([i32; 3], [i32; 3], [i32; 3], [i32; 3]) = if tm == 2 {
        ([62, 66, 70], [61, 57, 53], [5, 4, 4], [5, 4, 4])
    } else {
        ([122, 126, 130], [121, 117, 113], [10, 9, 9], [10, 9, 9])
    };
    let mut c = Vec::new();
    for p in -n_lo[ty]..=0 {
        c.push((12 * p + lo[ty]) as usize);
    }
    for p in 0..=n_up[ty] {
        c.push((12 * p + up[ty]) as usize);
    }
    c
}

mod build_layout;
mod conv_decode;

pub use build_layout::*;
pub use conv_decode::*;

#[cfg(test)]
mod tests;
