// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ERMES paging, ETS 300 133-4: 4-level FM, 3125 baud, one batch of 154 (or, for the last batch of a subsequence, 190)
//! codewords of 30 bits at a time. Written from the published specification. No public ERMES recording was found and no
//! networks are known to be on the air: simulated signals only.

use super::{Dec, Facts, Sink};
use crate::util::lowpass;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::ComplexFir;
use std::collections::HashMap;
use std::f64::consts::PI;
use std::sync::LazyLock;

mod ermes_dec;
mod ermes_impl;

pub use ermes_dec::*;
pub use ermes_impl::*;

pub const BAUD: f64 = 3125.0;
pub const SPS: usize = 8;
/// The work rate.
pub const RATE: f64 = BAUD * SPS as f64;
const WORD_SYMS: u32 = 15;
const BATCH: i32 = 154;
const BATCH_LAST: i32 = 190;
const OUTER: f32 = 4687.5;
const INNER: f32 = 1562.5;
const TRACK: f32 = 120.0; // hertz of mean early-late difference that moves the symbol clock by one sample

pub const PREAMBLE: u32 = 0b001000100010001000100010001000;
pub const SYNC: u32 = 0b100010100010000010100000101010;
pub const APT: u32 = 0b100100111000011000100011100100;
pub const DELIM: u32 = 0b110101011110011111101110111011;

const GEN: u32 = 0b1101011001101; // x^12 + x^11 + x^9 + x^7 + x^6 + x^3 + x^2 + 1

static TABLE: LazyLock<HashMap<u32, u32>> = LazyLock::new(|| {
    let mut t = HashMap::new();
    for i in 0..30 {
        t.insert(rem30(1 << i), 1u32 << i);
        for j in i + 1..30 {
            t.insert(rem30((1 << i) | (1 << j)), (1u32 << i) | (1 << j));
        }
    }
    t
});

/// The system information of a batch.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ErmesSystem {
    pub country: u32,
    pub oper: u32,
    pub area: u32,
    pub eti: u32,
    pub bai: u32,
    pub fsi: u32,
    pub cycle: u32,
    pub subseq: u32,
    pub batch: u32,
    pub ssit: u32,
    pub ssif: u32,
}

#[derive(Clone, Default)]
struct Ph {
    hist: [f32; 30],
    hi: usize,
    active: bool,
    dc: f32,
    /// -1 when the batch is read turned over (a mirrored spectrum).
    sign: f32,
    nsym: u32,
    words_done: i32,
    cur: u32,
    stage: u8,
    apt_seen: u32,
    blocks_left: i32,
    total: i32,
    si: [u32; 3],
    addrs: Vec<u32>,
    block: Vec<u32>,
    bad_in_block: u32,
    mstate: u8,
    hdr0: u32,
    cat: u32,
    aii: u32,
    addr: u32,
    mdata: Vec<u32>,
    sys: ErmesSystem,
}

pub struct Ermes {
    lp: ComplexFir,
    prev: Complex32,
    n: u64,
    integ: f32,
    buf: [f32; SPS],
    hist: [f32; 5],
    ph: Vec<Ph>,
    act: Option<usize>,
    wait: i32,
    terr: f32,
    tn: u32,
    batches: u64,
    addresses: u64,
    messages: u64,
    repaired: u64,
    syncs: u64,
    net: String,
}

// ---------------------------------------------------------------- test signal

/// One message of a generated batch.
pub struct ErmesMsg {
    pub addr: u32,
    pub cat: u32,
    pub data: Vec<u32>,
}

const LEVEL: [f32; 4] = [-4687.5, -1562.5, 4687.5, 1562.5];
