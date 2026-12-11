// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Golay Sequential Code (GSC) pagers (port of `core/src/x40/x40_gsc.cpp` and `gsc_proto.h`): FSK ±4.5 kHz, preamble, start
//! code and address words at 300 bit/s (Golay (23,12), each bit sent twice), comma and data at 600 bit/s (BCH (15,7)
//! interleaved by eight). The bit clock runs at 600 bit/s with an early-late loop; blocks are hunted by their comma, start
//! code, address or activation words, then followed block by block. Tone, numeric, alphanumeric and voice pages are listed.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::f64::consts::PI;
use std::sync::OnceLock;

pub const ID: ModeId = ModeId("gsc");
pub const RATE: f64 = 24_000.0;

// ---- protocol ----

pub const PREAMBLE_WORDS: [u32; 10] = [2030, 1628, 3198, 647, 191, 3315, 1949, 2540, 1560, 2335];
pub const WORD1: [u32; 50] = [
    721, 2731, 2952, 1387, 1578, 1708, 2650, 1747, 2580, 1376, 2692, 696, 1667, 3800, 3552, 3424,
    1384, 3595, 876, 3124, 2285, 2608, 899, 3684, 3129, 2124, 1287, 2616, 1647, 3216, 375, 1232,
    2824, 1840, 408, 3127, 3387, 882, 3468, 3267, 1575, 3463, 3152, 2572, 1252, 2592, 1552, 835,
    1440, 160,
];
pub const START_CODE: u32 = 713;
pub const ACTIVATION_ASSUMED: u32 = 3061;
const ILLEGAL_LOW: [u32; 16] = [
    0, 25, 51, 103, 206, 340, 363, 412, 445, 530, 642, 726, 782, 810, 825, 877,
];
const ILLEGAL_HIGH: [u32; 7] = [0, 292, 425, 584, 631, 841, 851];
pub const COMMA_BITS: usize = 28;
pub const BLOCK_BITS: usize = 121;
const PREAMBLE_REPEATS: usize = 18;
pub const FAST_BAUD: f64 = 600.0;
const ALL_ONES23: u32 = 0x7F_FFFF;
const NUMERIC_NULL: u32 = 10;
const ALPHA_NULL: u32 = 0x3E;
const ALPHA_NEWLINE: u32 = 0x3C;
const ALPHA_SPARE: u32 = 0x3F;

// ---- receiver ----

const WORK: f64 = 24_000.0;
const CHAN_CUT: f64 = 9_000.0;
const YRING: usize = 1024;
const BITRING: usize = 4096;
const VOICE_TIMEOUT: f64 = 60.0;
const PREAMBLE_MEMORY: f64 = 4.0;

#[derive(Clone, Copy, Default)]
struct Slow {
    hard: u32,
    soft: [f32; 23],
}

#[derive(Default, Clone)]
struct Pending {
    on: bool,
    id: String,
    desc: String,
    blocks: Vec<[u32; 8]>,
    more: bool,
}

#[derive(Default, Clone, Copy)]
struct Addr {
    ok: bool,
    w1: usize,
    w2: u32,
    function: u32,
    flips: u32,
}

pub struct GscDec {
    dec: Decimator,
    rate: f64,
    sps: f64,
    box_n: usize,
    prev: C32,
    y: Vec<f32>,
    fq: Vec<f32>,
    fq_pos: usize,
    acc: f64,
    n: i64,
    next_t: f64,
    omega: f64,
    s_prev: f32,
    bits: Vec<f32>,
    bi: i64,
    hi: f64,
    lo: f64,
    locked: bool,
    pol: i32,
    block_end: i64,
    misses: u32,
    pend: Pending,
    voice_open: bool,
    voice_t: f64,
    voice_word: u32,
    pre_idx: i32,
    pre_raw_inv: bool,
    pre_t: f64,
    last_pre_event: f64,
    batch: bool,
    group: i32,
    pages: u64,
    tone: u64,
    numeric: u64,
    alpha: u64,
    voice: u64,
    snr: f32,
    have: bool,
    n_pre: u64,
    n_sc: u64,
    n_addr: u64,
    n_ac: u64,
    n_lost: u64,
    last_kind: String,
    last_what: String,
    w1_tx: [u32; 50],
    pre_tx: [u32; 10],
    sc_tx: u32,
    bch: [u16; 128],
}

impl Default for GscDec {
    fn default() -> Self {
        GscDec {
            dec: Decimator::default(),
            rate: WORK,
            sps: 40.0,
            box_n: 40,
            prev: C32::new(1.0, 0.0),
            y: vec![0.0; YRING],
            fq: vec![0.0; 40],
            fq_pos: 0,
            acc: 0.0,
            n: 0,
            next_t: 0.0,
            omega: 0.0,
            s_prev: 0.0,
            bits: vec![0.0; BITRING],
            bi: -1,
            hi: 1500.0,
            lo: -1500.0,
            locked: false,
            pol: 1,
            block_end: 0,
            misses: 0,
            pend: Pending::default(),
            voice_open: false,
            voice_t: 0.0,
            voice_word: 0,
            pre_idx: -1,
            pre_raw_inv: false,
            pre_t: -1e9,
            last_pre_event: -1e9,
            batch: false,
            group: -1,
            pages: 0,
            tone: 0,
            numeric: 0,
            alpha: 0,
            voice: 0,
            snr: 0.0,
            have: false,
            n_pre: 0,
            n_sc: 0,
            n_addr: 0,
            n_ac: 0,
            n_lost: 0,
            last_kind: String::new(),
            last_what: String::new(),
            w1_tx: [0; 50],
            pre_tx: [0; 10],
            sc_tx: 0,
            bch: [0; 128],
        }
    }
}

fn pc(v: u32) -> u32 {
    v.count_ones()
}

impl Decoder for GscDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self
            .dec
            .configure(fs, d, CHAN_CUT.min(0.45 * fs / d as f64))
        {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.sps = self.rate / FAST_BAUD;
        self.box_n = (self.sps.round() as usize).max(2);
        for i in 0..50 {
            self.w1_tx[i] = tx_mask(golay_word(WORD1[i]));
        }
        for i in 0..10 {
            self.pre_tx[i] = tx_mask(golay_word(PREAMBLE_WORDS[i]));
        }
        self.sc_tx = tx_mask(golay_word(START_CODE));
        for i in 0..128 {
            self.bch[i] = bch_word(i as u32);
        }
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.prev = C32::new(1.0, 0.0);
        self.y = vec![0.0; YRING];
        self.n = 0;
        self.acc = 0.0;
        self.fq = vec![0.0; self.box_n];
        self.fq_pos = 0;
        self.next_t = self.sps + self.box_n as f64;
        self.omega = 0.0;
        self.s_prev = 0.0;
        self.bits = vec![0.0; BITRING];
        self.bi = -1;
        self.hi = 1500.0;
        self.lo = -1500.0;
        self.locked = false;
        self.pol = 1;
        self.block_end = 0;
        self.misses = 0;
        self.pend = Pending::default();
        self.voice_open = false;
        self.pre_idx = -1;
        self.pre_raw_inv = false;
        self.pre_t = -1e9;
        self.last_pre_event = -1e9;
        self.batch = false;
        self.group = -1;
        self.pages = 0;
        self.tone = 0;
        self.numeric = 0;
        self.alpha = 0;
        self.voice = 0;
        self.snr = 0.0;
        self.have = false;
        self.n_pre = 0;
        self.n_sc = 0;
        self.n_addr = 0;
        self.n_ac = 0;
        self.n_lost = 0;
        self.last_kind.clear();
        self.last_what.clear();
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            if let Some(z) = self.dec.push(s) {
                self.sample(z, out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        t.headline = if self.pages > 0 {
            format!(
                "{} page(s); last: {} {}",
                self.pages, self.last_kind, self.last_what
            )
        } else if self.locked {
            "receiving GSC blocks".into()
        } else {
            "searching for GSC (preamble, start code, address)".into()
        };
        t.fact(
            "pages",
            format!(
                "{} tone, {} numeric, {} alphanumeric, {} voice",
                self.tone, self.numeric, self.alpha, self.voice
            ),
        );
        t.fact(
            "state",
            if self.locked {
                "block lock"
            } else if self.voice_open {
                "voice message on the channel"
            } else {
                "searching"
            },
        );
        if self.group >= 0 {
            t.fact(
                "preamble",
                format!(
                    "{} ({} mode)",
                    self.group,
                    if self.batch { "batch" } else { "single call" }
                ),
            );
        }
        t.fact(
            "polarity",
            if self.pol > 0 {
                "normal (higher frequency = 1)"
            } else {
                "inverted"
            },
        );
        t.fact("deviation", format!("{:.0} Hz", 0.5 * (self.hi - self.lo)));
        t.fact(
            "carrier offset",
            format!("{:+.0} Hz", 0.5 * (self.hi + self.lo)),
        );
        t.fact("bit clock", format!("{:+.0} ppm", -self.omega * 1e6));
        t.fact(
            "search",
            format!(
                "{} preambles, {} start codes, {} addresses, {} activation words found while searching; {} lock losses",
                self.n_pre, self.n_sc, self.n_addr, self.n_ac, self.n_lost
            ),
        );
        t.fact(
            "bit rates",
            "300 bit/s preamble, start code and address words; 600 bit/s comma and data",
        );
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Decoder,
        RATE,
        Box::<GscDec>::default(),
    ))
}

mod code;
mod generator;
mod hunt;
mod message;
pub use code::*;
pub use generator::*;

#[cfg(test)]
mod tests;
