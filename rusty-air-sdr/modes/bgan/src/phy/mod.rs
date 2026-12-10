// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! BGAN (ETSI TS 102 744 "Family SL") forward bearers, physical layer: bearer parameters, frame layout,
//! unique words, constellations, scrambler, turbo code. TS 102 744-2-1 clauses 5.2 and 5.3, tables from
//! its Annex C (`data/tables.deflate`, made by `tools/bgan_tables.py` of the C++ app).
//!
//! Forward bearers only, and only the bearers whose tables are published: F80T1Q-1B is defined in the
//! standard but has no interleaver tables; it can be recognised (frame structure) but not decoded.

use crate::tables_index::{BLOB_RAW, INDEX};
use rusty_air_sdr_core::Complex32;
use std::sync::OnceLock;

/// Modulation of a FEC block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mod {
    Q4,
    Q16,
    Q32,
    Q64,
}

/// One forward bearer type (TS 102 744-2-1 Table 5.10).
#[derive(Clone, Copy, Debug)]
pub struct Bearer {
    pub name: &'static str,
    /// The FBearerType value that names it in signalling, 0 = none assigned.
    pub fbearer_type: i32,
    pub sym_rate: i32,
    pub rolloff: f64,
    pub modulation: Mod,
    /// Modulator output symbols per 80 ms frame.
    pub mos: usize,
    pub uw: usize,
    /// Pilots per frame.
    pub ps: usize,
    /// Data symbols between pilots.
    pub ds: usize,
    /// Encoded symbols per FEC block.
    pub teo: usize,
    pub blocks: usize,
    /// 80 ms outer (block) interleaver: FR80T2.5 / FR80T5.
    pub outer: bool,
    /// X4/16: later blocks may be QPSK or 16-QAM (ForwardBearerCodeRate AVP).
    pub dynamic: bool,
    /// Index into the published tables, -1 = none published.
    pub family: i32,
    /// X4/16 only: table family of the 16-QAM blocks.
    pub family16: i32,
    /// |I| = |Q| of the unique word and pilot symbols.
    pub uw_axis: f32,
    /// Q bearers: UW bit 0 = + (upper right); all others: bit 1 = +.
    pub uw_zero_is_plus: bool,
}

const S2: f32 = std::f32::consts::FRAC_1_SQRT_2;
const A16: f32 = 0.948_683_3;

macro_rules! b {
    ($n:expr, $fb:expr, $r:expr, $ro:expr, $m:expr, $mos:expr, $ps:expr, $ds:expr, $teo:expr, $bl:expr, $o:expr, $dy:expr, $fa:expr, $f16:expr, $ax:expr, $zp:expr) => {
        Bearer {
            name: $n,
            fbearer_type: $fb,
            sym_rate: $r,
            rolloff: $ro,
            modulation: $m,
            mos: $mos,
            uw: 40,
            ps: $ps,
            ds: $ds,
            teo: $teo,
            blocks: $bl,
            outer: $o,
            dynamic: $dy,
            family: $fa,
            family16: $f16,
            uw_axis: $ax,
            uw_zero_is_plus: $zp,
        }
    };
}

/// TS 102 744-2-1 Table 5.10, 5.2, 5.2.3 and the unique word figures.
#[rustfmt::skip]
pub const BEARERS: [Bearer; 13] = [
    b!("F80T0.25Q-1B",      0,  8400, 0.25, Mod::Q4,    672, 88,   6,  544,  1, false, false,  0, -1, S2, true),
    b!("F80T1Q-1B",         4, 33600, 0.25, Mod::Q4,   2688, 88,  29, 2560,  1, false, false, -1, -1, S2, true),
    b!("F80T1Q-4B",         1, 33600, 0.25, Mod::Q4,   2688, 88,  29,  640,  4, false, false,  1, -1, S2, true),
    b!("F80T1X-4B",         2, 33600, 0.25, Mod::Q16,  2688, 88,  29,  640,  4, false, false,  2, -1, A16, false),
    b!("FR80T2.5X4/16-5B",  5, 84000, 0.13, Mod::Q4,   6720, 90,  73, 1318,  5, true,  true,   4,  5, S2, false),
    b!("FR80T2.5X16-5B",    6, 84000, 0.13, Mod::Q16,  6720, 90,  73, 1318,  5, true,  false,  5, -1, A16, false),
    b!("FR80T2.5X32-6B",    7, 84000, 0.13, Mod::Q32,  6720, 92,  71, 1098,  6, true,  false,  6, -1, 0.922, false),
    b!("FR80T2.5X64-7B",    8, 84000, 0.13, Mod::Q64,  6720, 93,  70,  941,  7, true,  false,  7, -1, 0.9386, false),
    b!("F80T4.5X-8B",       3, 151200, 0.25, Mod::Q16, 12096, 88, 136, 1496,  8, false, false,  3, -1, A16, false),
    b!("FR80T5X4/16-9B",    9, 168000, 0.13, Mod::Q4,  13440, 89, 149, 1479,  9, true,  true,   8,  9, S2, false),
    b!("FR80T5X16-9B",     10, 168000, 0.13, Mod::Q16, 13440, 89, 149, 1479,  9, true,  false,  9, -1, A16, false),
    b!("FR80T5X32-11B",    11, 168000, 0.13, Mod::Q32, 13440, 90, 147, 1210, 11, true,  false, 10, -1, 0.922, false),
    b!("FR80T5X64-13B",    12, 168000, 0.13, Mod::Q64, 13440, 88, 151, 1024, 13, true,  false, 11, -1, 0.9386, false),
];

/// Subtypes: L8 .. L1, R, H1 .. H6.
pub const SUBTYPES: usize = 15;

/// The 40-bit unique words, first symbol in bit 39 (Figure 5.15).
pub const UW: [u64; SUBTYPES] = [
    0xE4564ADABD,
    0xBED8B3EAD2,
    0xF2F5F496A6,
    0xC91136428A,
    0xF9A42BB1AB,
    0xD4E357299C,
    0x4CB9D9D174,
    0x6AAF7A6E4E,
    0xC240E96587,
    0x514BB8BA62,
    0xB5896CCDDF,
    0xA87B0DA6C9,
    0x5A1A679D6F,
    0x61FEA54943,
    0xA32AD281C4,
];

const SUB_NAMES: [&str; SUBTYPES] = [
    "L8", "L7", "L6", "L5", "L4", "L3", "L2", "L1", "R", "H1", "H2", "H3", "H4", "H5", "H6",
];

struct Consts {
    q4: [Complex32; 4],
    q16: [Complex32; 16],
    q32: [Complex32; 32],
    q64: [Complex32; 64],
}

/// One FEC block's tables (Annex C).
#[derive(Debug)]
pub struct Table {
    pub family: usize,
    pub subtype: usize,
    /// d length (user data + 4 flush bits).
    pub n: usize,
    pub symbols: usize,
    pub bps: usize,
    /// Interleaver, q index -> data index.
    pub perm: Vec<u16>,
    /// `symbols * bps` entries; per symbol b[n-1] .. b0, indices into d[N], p[N], q[N].
    pub map: Vec<u16>,
}

struct Tables {
    t: Vec<Table>,
    grid: [[Option<usize>; SUBTYPES]; 12],
}

/// Frame layout: the symbol index in the frame of every data symbol (transmission order) and of every pilot.
#[derive(Clone, Debug, Default)]
pub struct FrameLayout {
    pub data_pos: Vec<usize>,
    pub pilot_pos: Vec<usize>,
}

const TRELLIS: [[(usize, u8); 2]; 16] = {
    let mut t = [[(0usize, 0u8); 2]; 16];
    let mut s = 0;
    while s < 16 {
        t[s][0] = step(s, 0);
        t[s][1] = step(s, 1);
        s += 1;
    }
    t
};

/// Table 5.11: the flush bits as a function of the final state.
#[rustfmt::skip]
const FLUSH: [[u8; 4]; 16] = [
    [0,0,0,0],[1,0,0,0],[1,1,0,0],[0,1,0,0],[0,1,1,0],[1,1,1,0],[1,0,1,0],[0,0,1,0],
    [0,0,1,1],[1,0,1,1],[1,1,1,1],[0,1,1,1],[0,1,0,1],[1,1,0,1],[1,0,0,1],[0,0,0,1],
];

const NEG: f32 = -1e30;

/// Early-stop test of the turbo decoder on the current decision.
pub type StopTest<'a> = &'a dyn Fn(&[u8]) -> bool;

/// Turbo decoder of one FEC block (keeps its work buffers).
#[derive(Default)]
pub struct TurboDecoder {
    a: Vec<f32>,
    b: Vec<f32>,
    ld: Vec<f32>,
    lp: Vec<f32>,
    lq: Vec<f32>,
    ext1: Vec<f32>,
    ext2: Vec<f32>,
}

mod turbo_decoder;

pub use turbo_decoder::*;
