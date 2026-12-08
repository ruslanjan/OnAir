// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Golay Sequential Code (GSC) pagers (port of `core/src/x40/x40_gsc.cpp` and `gsc_proto.h`): FSK ±4.5 kHz, preamble, start
//! code and address words at 300 bit/s (Golay (23,12), each bit sent twice), comma and data at 600 bit/s (BCH (15,7)
//! interleaved by eight). The bit clock runs at 600 bit/s with an early-late loop; blocks are hunted by their comma, start
//! code, address or activation words, then followed block by block. Tone, numeric, alphanumeric and voice pages are listed.

use crate::common::*;
use onair_core::{Generator, ModeId, Receiver};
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

pub fn golay_parity(d: u32) -> u32 {
    let mut w = (d & 0xFFF) << 11;
    for b in (11..=22).rev() {
        if (w >> b) & 1 != 0 {
            w ^= 0xC75 << (b - 11);
        }
    }
    w & 0x7FF
}
pub fn golay_word(d: u32) -> u32 {
    (d & 0xFFF) << 11 | golay_parity(d)
}
fn golay_tx_bit(cw: u32, k: usize) -> u8 {
    (if k < 12 {
        (cw >> (11 + k)) & 1
    } else {
        (cw >> (k - 12)) & 1
    }) as u8
}
fn tx_mask(cw: u32) -> u32 {
    (0..23).fold(0, |m, k| m | (golay_tx_bit(cw, k) as u32) << k)
}
fn rev7(v: u32) -> u32 {
    (0..7).fold(0, |r, b| {
        if (v >> b) & 1 != 0 {
            r | 1 << (6 - b)
        } else {
            r
        }
    })
}
pub fn bch_word(info7: u32) -> u16 {
    let i = rev7(info7 & 0x7F);
    let mut w = i << 8;
    for b in (8..=14).rev() {
        if (w >> b) & 1 != 0 {
            w ^= 0x1D1 << (b - 8);
        }
    }
    (i << 8 | (w & 0xFF)) as u16
}
pub fn bch_info(cw: u16) -> u32 {
    rev7(((cw >> 8) & 0x7F) as u32)
}

pub fn illegal_address(g: u32, a: u32) -> bool {
    if g < 50 {
        ILLEGAL_LOW.contains(&a)
    } else {
        ILLEGAL_HIGH.contains(&a)
    }
}

/// (preamble, word-1 index, word 2, legal) of a 6-digit pager code.
pub fn words_of_code(code: u32) -> (u32, usize, u32, bool) {
    if code > 999_999 {
        return (0, 0, 0, false);
    }
    let (i, g, a) = (code / 100_000, code / 1000 % 100, code % 1000);
    (
        (i + g % 10) % 10,
        (g % 50) as usize,
        (a / 50) * 100 + a % 50 + if g >= 50 { 50 } else { 0 },
        !illegal_address(g, a),
    )
}
pub fn code_of_words(w1: usize, w2: u32) -> Option<(u32, u32)> {
    if w1 >= 50 || w2 > 1999 {
        return None;
    }
    let (hi, lo) = (w2 / 100, w2 % 100);
    let g = w1 as u32 + if lo >= 50 { 50 } else { 0 };
    let a = hi * 50 + lo % 50;
    (a <= 999).then_some((g, a))
}
fn function_of(inv1: bool, inv2: bool) -> u32 {
    match (inv1, inv2) {
        (false, false) => 1,
        (false, true) => 2,
        (true, false) => 3,
        (true, true) => 4,
    }
}

fn numeric_value(c: char) -> Option<u32> {
    match c {
        '0'..='9' => Some(c as u32 - '0' as u32),
        'U' | 'u' => Some(11),
        ' ' => Some(12),
        '-' => Some(13),
        '=' => Some(14),
        'E' | 'e' => Some(15),
        _ => None,
    }
}
fn numeric_char(v: u32) -> Option<char> {
    const K: [char; 16] = [
        '0', '1', '2', '3', '4', '5', '6', '7', '8', '9', '\0', 'U', ' ', '-', '=', 'E',
    ];
    let c = K[(v & 15) as usize];
    (c != '\0').then_some(c)
}
pub fn alpha_value(c: char) -> u32 {
    let mut a = c as u32;
    if a == '\n' as u32 || a == '\r' as u32 {
        return ALPHA_NEWLINE;
    }
    if (b'A' as u32..=b'Z' as u32).contains(&a) {
        a = a - 'A' as u32 + 'a' as u32;
    }
    if a == '\\' as u32 {
        return 0x20;
    }
    if a == '{' as u32 || a == '}' as u32 {
        return (a & 0x1F) | 0x20;
    }
    if (0x20..=0x3F).contains(&a) {
        return a & 0x1F;
    }
    if (0x61..=0x7A).contains(&a) {
        return (a & 0x1F) | 0x20;
    }
    0
}
/// Some(None) = the null (end), None = spare, Some(Some(c)) = a character.
fn alpha_char(s: u32) -> Option<Option<char>> {
    let s = s & 0x3F;
    if s == ALPHA_NULL {
        return Some(None);
    }
    if s == ALPHA_NEWLINE {
        return Some(Some('\n'));
    }
    if s == ALPHA_SPARE {
        return None;
    }
    if s < 0x20 {
        return Some(char::from_u32(0x20 | s));
    }
    let a = 0x60 | (s & 0x1F);
    if a == 0x60 {
        return Some(Some('\\'));
    }
    if (b'a' as u32..=b'z' as u32).contains(&a) {
        return Some(char::from_u32(a - 'a' as u32 + 'A' as u32));
    }
    Some(char::from_u32(a))
}

fn pack_block(sym: &[u32], bits_per: usize, more: bool) -> [u32; 8] {
    let mut p = 0u64;
    for (i, &s) in sym.iter().enumerate() {
        if i * bits_per >= 48 {
            break;
        }
        p |= ((s & ((1 << bits_per) - 1)) as u64) << (i * bits_per);
    }
    if more {
        p |= 1 << 48;
    }
    let mut info = [0u32; 8];
    let mut s = 0;
    for w in 0..7 {
        info[w] = ((p >> (7 * w)) & 0x7F) as u32;
        s += info[w];
    }
    info[7] = s & 0x7F;
    info
}
fn unpack_block(info: &[u32; 8], bits_per: usize) -> Option<(Vec<u32>, bool)> {
    let mut s = 0;
    let mut p = 0u64;
    for w in 0..7 {
        s += info[w];
        p |= ((info[w] & 0x7F) as u64) << (7 * w);
    }
    if (s & 0x7F) != (info[7] & 0x7F) {
        return None;
    }
    let sym = (0..48 / bits_per)
        .map(|i| ((p >> (i * bits_per)) & ((1 << bits_per) - 1)) as u32)
        .collect();
    Some((sym, (p >> 48) & 1 != 0))
}

fn push_comma(out: &mut Vec<u8>, n: usize, first: u8) {
    out.extend((0..n).map(|i| (first + i as u8) & 1));
}
fn push_slow_word(out: &mut Vec<u8>, cw: u32) {
    for k in 0..23 {
        let b = golay_tx_bit(cw, k);
        out.push(b);
        out.push(b);
    }
}
fn push_two_word_block(out: &mut Vec<u8>, c1: u32, c2: u32) {
    push_comma(out, COMMA_BITS, golay_tx_bit(c1, 0));
    push_slow_word(out, c1);
    out.push(1 - golay_tx_bit(c2, 0));
    push_slow_word(out, c2);
}
pub fn push_preamble(out: &mut Vec<u8>, index: u32, batch: bool) {
    let mut cw = golay_word(PREAMBLE_WORDS[(index % 10) as usize]);
    if batch {
        cw ^= ALL_ONES23;
    }
    push_comma(out, COMMA_BITS, golay_tx_bit(cw, 0));
    for _ in 0..PREAMBLE_REPEATS {
        push_slow_word(out, cw);
    }
}
pub fn push_start_code(out: &mut Vec<u8>) {
    let cw = golay_word(START_CODE);
    push_two_word_block(out, cw, cw ^ ALL_ONES23);
}
pub fn push_activation(out: &mut Vec<u8>) {
    let cw = golay_word(ACTIVATION_ASSUMED);
    push_two_word_block(out, cw, cw ^ ALL_ONES23);
}
pub fn push_address(out: &mut Vec<u8>, w1: usize, w2: u32, function: u32) {
    let mut c1 = golay_word(WORD1[w1 % 50]);
    let mut c2 = golay_word(w2);
    if function == 3 || function == 4 {
        c1 ^= ALL_ONES23;
    }
    if function == 2 || function == 4 {
        c2 ^= ALL_ONES23;
    }
    push_two_word_block(out, c1, c2);
}
fn push_data_block(out: &mut Vec<u8>, info: &[u32; 8]) {
    let cw: Vec<u16> = info.iter().map(|&i| bch_word(i)).collect();
    out.push(1 - ((cw[0] >> 14) & 1) as u8);
    for b in (0..=14).rev() {
        for w in &cw {
            out.push(((w >> b) & 1) as u8);
        }
    }
}
pub fn push_message(out: &mut Vec<u8>, text: &str, numeric: bool) -> usize {
    let chars: Vec<char> = text.chars().collect();
    let (per, bits_per) = if numeric { (12, 4) } else { (8, 6) };
    let n = if chars.is_empty() {
        1
    } else {
        chars.len().div_ceil(per)
    };
    for b in 0..n {
        let sym: Vec<u32> = (0..per)
            .map(|i| match chars.get(b * per + i) {
                Some(&c) => {
                    if numeric {
                        numeric_value(c).unwrap_or(12)
                    } else {
                        alpha_value(c)
                    }
                }
                None => {
                    if numeric {
                        NUMERIC_NULL
                    } else {
                        ALPHA_NULL
                    }
                }
            })
            .collect();
        push_data_block(out, &pack_block(&sym, bits_per, b + 1 < n));
    }
    n
}

/// Maximum-likelihood soft decision over all 4096 Golay (23,12) words: (data, bits that disagree).
fn golay_soft(rx: u32, rel: &[u8; 23]) -> (u32, u32) {
    static BOOK: OnceLock<Vec<u32>> = OnceLock::new();
    let book = BOOK.get_or_init(|| (0..4096).map(golay_word).collect());
    let (mut best, mut bc) = (0u32, u32::MAX);
    for (d, &w) in book.iter().enumerate() {
        let mut diff = w ^ rx;
        let mut c = 0u32;
        while diff != 0 && c < bc {
            c += rel[diff.trailing_zeros() as usize] as u32;
            diff &= diff - 1;
        }
        if c < bc {
            bc = c;
            best = d as u32;
        }
    }
    (best, (book[best as usize] ^ rx).count_ones())
}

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

impl GscDec {
    fn now(&self) -> f64 {
        self.n as f64 / self.rate
    }
    fn y_at(&self, t: f64) -> f32 {
        let i0 = t.floor() as i64;
        let f = (t - i0 as f64) as f32;
        let m = YRING as i64 - 1;
        let y0 = self.y[(i0 & m) as usize];
        let y1 = self.y[((i0 + 1) & m) as usize];
        y0 + (y1 - y0) * f
    }
    fn sample(&mut self, z: C32, out: &mut Sink) {
        let p = z * self.prev.conj();
        self.prev = z;
        let f = p.im.atan2(p.re) * (self.rate / (2.0 * PI)) as f32;
        self.acc += (f - self.fq[self.fq_pos]) as f64;
        self.fq[self.fq_pos] = f;
        self.fq_pos += 1;
        if self.fq_pos == self.box_n {
            self.fq_pos = 0;
        }
        self.y[(self.n & (YRING as i64 - 1)) as usize] = (self.acc / self.box_n as f64) as f32;
        if self.n & 4095 == 0 {
            self.acc = self.fq.iter().map(|&v| v as f64).sum();
        }
        self.n += 1;
        if (self.n - 1) as f64 >= self.next_t + 1.0 {
            let raw = self.y_at(self.next_t);
            let mid = self.y_at(self.next_t - 0.5 * self.sps);
            self.bit(raw, mid, out);
        }
    }
    fn bit(&mut self, raw: f32, mid: f32, out: &mut Sink) {
        self.have = true;
        let dc = 0.5 * (self.hi + self.lo);
        let amp = (0.5 * (self.hi - self.lo)).max(400.0);
        let a = if self.locked { 0.01 } else { 0.04 };
        if raw as f64 > dc {
            self.hi += a * (raw as f64 - self.hi);
        } else {
            self.lo += a * (raw as f64 - self.lo);
        }
        let s = (((raw as f64 - dc) / amp) as f32).clamp(-2.0, 2.0);
        let m = (((mid as f64 - dc) / amp) as f32).clamp(-2.0, 2.0);
        let edge = (s > 0.0) != (self.s_prev > 0.0) && (s - self.s_prev).abs() > 0.8;
        let e = if edge {
            ((s - self.s_prev) * m).clamp(-2.0, 2.0) as f64
        } else {
            0.0
        };
        self.s_prev = s;
        self.omega =
            (self.omega * if self.locked { 1.0 } else { 0.9995 } - 4e-5 * e).clamp(-0.004, 0.004);
        self.next_t += self.sps * (1.0 + self.omega) - 0.04 * e * self.sps;
        self.bi += 1;
        self.bits[(self.bi & (BITRING as i64 - 1)) as usize] = s;
        self.step(out);
    }
    fn b(&self, k: i64) -> f32 {
        self.bits[(k & (BITRING as i64 - 1)) as usize]
    }
    fn slow(&self, start: i64, pol: i32) -> Slow {
        let mut w = Slow::default();
        for k in 0..23 {
            let v = pol as f32 * (self.b(start + 2 * k) + self.b(start + 2 * k + 1));
            w.soft[k as usize] = v;
            if v > 0.0 {
                w.hard |= 1 << k;
            }
        }
        w
    }
    fn comma_transitions(&self, start: i64) -> u32 {
        (0..COMMA_BITS as i64 - 1)
            .filter(|&k| (self.b(start + k) > 0.0) != (self.b(start + k + 1) > 0.0))
            .count() as u32
    }
    /// (index, inverted, distance)
    fn best_w1(&self, hard: u32) -> (usize, bool, u32) {
        let mut c = (0usize, false, 99u32);
        for i in 0..50 {
            let d = pc(hard ^ self.w1_tx[i]);
            if d < c.2 {
                c = (i, false, d);
            }
            if 23 - d < c.2 {
                c = (i, true, 23 - d);
            }
        }
        c
    }
    fn known_word(&self, tx: u32) -> bool {
        let near = |w: u32| {
            let d = pc(tx ^ w);
            d <= 4 || d >= 19
        };
        self.w1_tx.iter().any(|&w| near(w))
            || self.pre_tx.iter().any(|&w| near(w))
            || near(self.sc_tx)
    }
    fn soft23(&self, w: &Slow) -> (u32, u32) {
        let mut rel = [0u8; 23];
        let mut rx = 0u32;
        for k in 0..23 {
            let pos = if k < 12 { 11 + k } else { k - 12 };
            if (w.hard >> k) & 1 != 0 {
                rx |= 1 << pos;
            }
            rel[pos] = (w.soft[k].abs() * 64.0 + 1.0).min(255.0) as u8;
        }
        golay_soft(rx, &rel)
    }
    fn address(&self, st: i64, pol: i32, max_w1: u32, max_w2: u32, strict: bool) -> Addr {
        let mut r = Addr::default();
        let s1 = self.slow(st + COMMA_BITS as i64, pol);
        let s2 = self.slow(st + COMMA_BITS as i64 + 47, pol);
        let (ci, cinv, cd) = self.best_w1(s1.hard);
        if cd > max_w1 {
            return r;
        }
        let (mut data, flips2) = self.soft23(&s2);
        if flips2 > max_w2 {
            return r;
        }
        let mut inv2 = false;
        if data >= 2048 {
            data ^= 0xFFF;
            inv2 = true;
        }
        if data == 0 {
            return r;
        }
        let cw2 = golay_word(data) ^ if inv2 { ALL_ONES23 } else { 0 };
        if strict {
            let first2 = golay_tx_bit(cw2, 0);
            let sep = (pol as f32 * self.b(st + COMMA_BITS as i64 + 46) > 0.0) as u8;
            let first1 = golay_tx_bit(golay_word(WORD1[ci]) ^ if cinv { ALL_ONES23 } else { 0 }, 0);
            let comma0 = (pol as f32 * self.b(st) > 0.0) as u8;
            if sep == first2 || comma0 != first1 {
                return r;
            }
        }
        r.ok = true;
        r.w1 = ci;
        r.w2 = data;
        r.function = function_of(cinv, inv2);
        r.flips = cd + flips2;
        r
    }
    fn sc_match(&self, st: i64, pol: i32, max_total: u32) -> Option<i32> {
        let s1 = self.slow(st + COMMA_BITS as i64, pol);
        let s2 = self.slow(st + COMMA_BITS as i64 + 47, pol);
        let dn = pc(s1.hard ^ self.sc_tx) + pc(s2.hard ^ self.sc_tx ^ ALL_ONES23);
        let di = pc(s1.hard ^ self.sc_tx ^ ALL_ONES23) + pc(s2.hard ^ self.sc_tx);
        if dn <= max_total && dn <= di {
            Some(pol)
        } else if di <= max_total {
            Some(-pol)
        } else {
            None
        }
    }
    fn activation(&self, st: i64, pol: i32, max_total: u32) -> Option<u32> {
        let s1 = self.slow(st + COMMA_BITS as i64, pol);
        let s2 = self.slow(st + COMMA_BITS as i64 + 47, pol);
        let mut c = Slow::default();
        for k in 0..23 {
            let v = s1.soft[k] - s2.soft[k];
            c.soft[k] = v;
            if v > 0.0 {
                c.hard |= 1 << k;
            }
        }
        let (d, _) = self.soft23(&c);
        let tx = tx_mask(golay_word(d));
        if pc(s1.hard ^ tx) + pc(s2.hard ^ tx ^ ALL_ONES23) > max_total || self.known_word(tx) {
            return None;
        }
        Some(d)
    }
    fn data_block(&self, st: i64, pol: i32) -> Option<[u32; 8]> {
        let mut info = [0u32; 8];
        for w in 0..8 {
            let mut r = [0f32; 15];
            for p in 0..15 {
                r[p] = pol as f32 * self.b(st + 1 + p as i64 * 8 + w as i64);
            }
            let (mut best, mut bi) = (f32::NEG_INFINITY, 0usize);
            for c in 0..128 {
                let mut s = 0.0;
                for p in 0..15 {
                    s += if (self.bch[c] >> (14 - p)) & 1 != 0 {
                        r[p]
                    } else {
                        -r[p]
                    };
                }
                if s > best {
                    best = s;
                    bi = c;
                }
            }
            let f = (0..15)
                .filter(|&p| (((self.bch[bi] >> (14 - p)) & 1) != 0) != (r[p] > 0.0))
                .count();
            if f > 2 {
                return None;
            }
            info[w] = bch_info(self.bch[bi]);
        }
        let s: u32 = info[..7].iter().sum();
        ((s & 0x7F) == info[7]).then_some(info)
    }
    fn block_quality(&mut self, st: i64, out: &mut Sink) {
        let n = BLOCK_BITS as f64;
        let m = (0..BLOCK_BITS as i64)
            .map(|k| self.b(st + k).abs() as f64)
            .sum::<f64>()
            / n;
        let v = (0..BLOCK_BITS as i64)
            .map(|k| {
                let d = self.b(st + k).abs() as f64 - m;
                d * d
            })
            .sum::<f64>()
            / n;
        self.snr = (10.0 * (m * m / v.max(1e-4)).max(1e-3).log10()) as f32;
        out.good(self.snr, 0.5 * (self.hi + self.lo));
    }

    fn step(&mut self, out: &mut Sink) {
        if self.bi < BLOCK_BITS as i64 + 200 {
            return;
        }
        if !self.locked {
            self.preamble_hunt(out);
            if self.voice_open && self.now() - self.voice_t > VOICE_TIMEOUT {
                self.voice_open = false;
            }
            self.hunt(out);
        } else {
            if self.voice_open && self.voice_end_search(out) {
                return;
            }
            if self.bi == self.block_end {
                self.locked_block(out);
            }
        }
    }
    fn preamble_hunt(&mut self, out: &mut Sink) {
        for pol in [1, -1] {
            let w = self.slow(self.bi - 45, pol);
            for i in 0..10 {
                if pc(w.hard ^ self.pre_tx[i]) > 2 {
                    continue;
                }
                let w0 = self.slow(self.bi - 45 - 46, pol);
                if pc(w0.hard ^ self.pre_tx[i]) > 3 {
                    continue;
                }
                self.pre_idx = i as i32;
                self.pre_raw_inv = pol < 0;
                self.pre_t = self.now();
                if self.now() - self.last_pre_event > 1.0 {
                    self.last_pre_event = self.now();
                    out.energy();
                    self.n_pre += 1;
                }
                return;
            }
        }
    }
    fn sc_score(&self, st: i64) -> (u32, i32) {
        let s1 = self.slow(st + COMMA_BITS as i64, 1);
        let s2 = self.slow(st + COMMA_BITS as i64 + 47, 1);
        let dn = pc(s1.hard ^ self.sc_tx) + pc(s2.hard ^ self.sc_tx ^ ALL_ONES23);
        let di = pc(s1.hard ^ self.sc_tx ^ ALL_ONES23) + pc(s2.hard ^ self.sc_tx);
        (dn.min(di), if dn <= di { 1 } else { -1 })
    }
    fn addr_score(&self, st: i64) -> u32 {
        let s1 = self.slow(st + COMMA_BITS as i64, self.pol);
        let s2 = self.slow(st + COMMA_BITS as i64 + 47, self.pol);
        self.best_w1(s1.hard).2 + self.soft23(&s2).1
    }
    fn ac_score(&self, st: i64, word: u32) -> u32 {
        let s1 = self.slow(st + COMMA_BITS as i64, self.pol);
        let s2 = self.slow(st + COMMA_BITS as i64 + 47, self.pol);
        let tx = tx_mask(golay_word(word));
        pc(s1.hard ^ tx) + pc(s2.hard ^ tx ^ ALL_ONES23)
    }
    fn ac_peak(&self, st: i64, max: u32) -> bool {
        let w = self.voice_word;
        let sv = self.ac_score(st, w);
        sv <= max && sv <= self.ac_score(st - 1, w) && sv <= self.ac_score(st + 1, w)
    }
    fn voice_end_search(&mut self, out: &mut Sink) -> bool {
        let st = self.bi - BLOCK_BITS as i64;
        if st + BLOCK_BITS as i64 - 1 == self.block_end - BLOCK_BITS as i64 {
            return false;
        }
        if self.comma_transitions(st) < 20 || !self.ac_peak(st, 6) {
            return false;
        }
        self.lock(st, out);
        self.n_ac += 1;
        self.on_activation(self.voice_word, out);
        true
    }
    fn hunt(&mut self, out: &mut Sink) {
        let st = self.bi - BLOCK_BITS as i64;
        let ct = self.comma_transitions(st);
        if ct < 14 {
            return;
        }
        let (sc, raw_pol) = self.sc_score(st);
        if sc <= 6 && sc <= self.sc_score(st - 1).0 && sc <= self.sc_score(st + 1).0 {
            self.pol = raw_pol;
            self.lock(st, out);
            self.n_sc += 1;
            self.on_start(out);
            return;
        }
        if ct >= 24 {
            let a = self.address(st, self.pol, 2, 2, true);
            if a.ok {
                let sa = self.addr_score(st);
                if sa <= self.addr_score(st - 1) && sa <= self.addr_score(st + 1) {
                    self.lock(st, out);
                    self.n_addr += 1;
                    self.group = -1;
                    self.batch = false;
                    self.on_address(a, out);
                    return;
                }
            }
        }
        if self.voice_open && ct >= 20 && self.ac_peak(st, 6) {
            self.lock(st, out);
            self.n_ac += 1;
            self.on_activation(self.voice_word, out);
        }
    }
    fn lock(&mut self, st: i64, out: &mut Sink) {
        self.locked = true;
        self.block_end = st + (BLOCK_BITS as i64 - 1) + BLOCK_BITS as i64;
        self.misses = 0;
        self.block_quality(st, out);
    }
    fn locked_block(&mut self, out: &mut Sink) {
        let st = self.block_end - (BLOCK_BITS as i64 - 1);
        self.block_end += BLOCK_BITS as i64;
        let ct = self.comma_transitions(st);
        if ct >= 10 && self.sc_match(st, self.pol, 8) == Some(self.pol) {
            self.misses = 0;
            self.block_quality(st, out);
            self.on_start(out);
            return;
        }
        if self.pend.on
            && let Some(info) = self.data_block(st, self.pol)
        {
            self.misses = 0;
            self.block_quality(st, out);
            self.on_data(info, out);
            return;
        }
        if ct >= 20 {
            let a = self.address(st, self.pol, 3, 3, true);
            if a.ok {
                self.misses = 0;
                self.block_quality(st, out);
                self.on_address(a, out);
                return;
            }
        }
        if ct >= 16
            && let Some(word) = self.activation(st, self.pol, 6)
            && ((self.pend.on && self.pend.blocks.is_empty())
                || (self.voice_open && word == self.voice_word))
        {
            self.misses = 0;
            self.block_quality(st, out);
            self.on_activation(word, out);
            return;
        }
        self.finish(out);
        out.bad();
        self.misses += 1;
        if self.misses >= 2 {
            self.locked = false;
            self.misses = 0;
            self.n_lost += 1;
        }
    }

    fn on_start(&mut self, out: &mut Sink) {
        self.finish(out);
        if self.pre_idx >= 0 && self.now() - self.pre_t < PREAMBLE_MEMORY {
            self.group = self.pre_idx;
            self.batch = self.pre_raw_inv != (self.pol < 0);
        } else {
            self.group = -1;
            self.batch = false;
        }
        self.pre_idx = -1;
    }
    fn code_text(&self, a: &Addr) -> String {
        match code_of_words(a.w1, a.w2) {
            None => format!("W1 {:02} W2 {}", a.w1, a.w2),
            Some((g, ad)) => {
                if self.group >= 0 {
                    format!(
                        "{}{:05}",
                        (self.group - (g % 10) as i32 + 10) % 10,
                        g * 1000 + ad
                    )
                } else {
                    format!("N{:05}", g * 1000 + ad)
                }
            }
        }
    }
    fn on_address(&mut self, a: Addr, out: &mut Sink) {
        self.finish(out);
        let mut where_ = if self.group >= 0 {
            format!(
                "preamble {}, {}",
                self.group,
                if self.batch { "batch" } else { "single call" }
            )
        } else {
            "no preamble seen".to_string()
        };
        if let Some((g, ad)) = code_of_words(a.w1, a.w2)
            && illegal_address(g, ad)
        {
            where_ += ", a code the plan forbids";
        }
        self.pend = Pending {
            on: true,
            id: self.code_text(&a),
            desc: format!(
                "address {} (W1{} W2{}), {}, {} bit(s) corrected",
                a.function,
                if a.function >= 3 { " inverted," } else { "," },
                if a.function == 2 || a.function == 4 {
                    " inverted"
                } else {
                    ""
                },
                where_,
                a.flips
            ),
            ..Pending::default()
        };
    }
    fn on_data(&mut self, info: [u32; 8], out: &mut Sink) {
        if !self.pend.on {
            out.bad();
            return;
        }
        self.pend.blocks.push(info);
        let more = unpack_block(&info, 4).is_some_and(|(_, m)| m);
        self.pend.more = more;
        if !more || self.pend.blocks.len() >= 20 {
            self.finish(out);
        }
    }
    fn on_activation(&mut self, word: u32, out: &mut Sink) {
        if self.pend.on && self.pend.blocks.is_empty() {
            let p = std::mem::take(&mut self.pend);
            self.emit(
                "Voice page",
                p.id,
                format!(
                    "tone and voice: alert, then analog voice on the channel (not decoded); activation word {word}; {}",
                    p.desc
                ),
                out,
            );
            self.voice += 1;
            self.voice_open = true;
            self.voice_t = self.now();
            self.voice_word = word;
            return;
        }
        self.finish(out);
        if self.voice_open && word == self.voice_word {
            let d = self.now() - self.voice_t;
            self.emit(
                "Voice end",
                String::new(),
                format!("activation word {word} again: the voice message ended after {d:.1} s"),
                out,
            );
            self.voice_open = false;
            self.locked = false;
        }
    }
    fn numeric_text(bl: &[[u32; 8]]) -> (String, u32, u32) {
        let (mut s, mut good, mut total) = (String::new(), 0, 0);
        for blk in bl {
            let Some((sym, _)) = unpack_block(blk, 4) else {
                continue;
            };
            for v in sym {
                total += 1;
                match numeric_char(v) {
                    None => good += 1,
                    Some(c) => {
                        if c.is_ascii_digit() || c == ' ' || c == '-' {
                            good += 1;
                        }
                        s.push(c);
                    }
                }
            }
        }
        (s.trim_end_matches(' ').to_string(), good, total)
    }
    fn alpha_text(bl: &[[u32; 8]]) -> (String, u32, u32) {
        let (mut s, mut good, mut total, mut ended) = (String::new(), 0, 0, false);
        for blk in bl {
            let Some((sym, _)) = unpack_block(blk, 6) else {
                continue;
            };
            for v in sym {
                total += 1;
                match alpha_char(v) {
                    Some(None) => {
                        good += 1;
                        ended = true;
                    }
                    None => {}
                    Some(Some(c)) => {
                        if ended {
                            s.push(' ');
                            ended = false;
                        }
                        if c.is_ascii_uppercase() || c.is_ascii_digit() || " .,?!\n-:/".contains(c)
                        {
                            good += 1;
                        }
                        s.push(if c == '\n' { '|' } else { c });
                    }
                }
            }
        }
        (s.trim_end_matches(' ').to_string(), good, total)
    }
    fn finish(&mut self, out: &mut Sink) {
        if !self.pend.on {
            return;
        }
        let p = std::mem::take(&mut self.pend);
        if p.blocks.is_empty() {
            self.emit("Tone page", p.id, format!("tone only; {}", p.desc), out);
            self.tone += 1;
            return;
        }
        let (num, gn, tn) = Self::numeric_text(&p.blocks);
        let (al, ga, ta) = Self::alpha_text(&p.blocks);
        let qn = if tn > 0 { gn as f64 / tn as f64 } else { 0.0 };
        let qa = if ta > 0 { ga as f64 / ta as f64 } else { 0.0 };
        let is_num = qn >= qa;
        let tail = format!(
            "; {} block(s){}; {}",
            p.blocks.len(),
            if p.more {
                ", the last says more follow (cut short)"
            } else {
                ""
            },
            p.desc
        );
        let other = if (qn - qa).abs() < 0.15 {
            format!(
                " [read as {}: {}]",
                if is_num { "alphanumeric" } else { "numeric" },
                if is_num { &al } else { &num }
            )
        } else {
            String::new()
        };
        if is_num {
            self.emit("Numeric page", p.id, num + &other + &tail, out);
            self.numeric += 1;
        } else {
            self.emit("Alpha page", p.id, al + &other + &tail, out);
            self.alpha += 1;
        }
    }
    fn emit(&mut self, kind: &str, id: String, text: String, out: &mut Sink) {
        if kind != "Voice end" {
            self.pages += 1;
        }
        self.last_kind = kind.into();
        self.last_what = id.clone();
        out.row(kind, id, text, self.snr);
    }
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

// ---- generator ----

#[derive(Clone, Copy)]
pub struct GscPath {
    pub offset_hz: f64,
    pub drift_hz_s: f64,
    pub ppm: f64,
    pub ppm_per_s: f64,
    pub dev_hz: f64,
    pub invert: bool,
}
impl Default for GscPath {
    fn default() -> Self {
        GscPath {
            offset_hz: 0.0,
            drift_hz_s: 0.0,
            ppm: 0.0,
            ppm_per_s: 0.0,
            dev_hz: 4500.0,
            invert: false,
        }
    }
}

#[derive(Clone, Default)]
pub struct GscSeg {
    pub bits: Vec<u8>,
    pub voice_sec: f64,
}

#[derive(Clone, Copy, PartialEq)]
pub enum PageType {
    Tone,
    Numeric,
    Alpha,
    Voice,
}

#[derive(Clone)]
pub struct Page {
    pub code: u32,
    pub function: u32,
    pub ty: PageType,
    pub text: String,
}

fn address_of(b: &mut Vec<u8>, pg: &Page) {
    let (_, w1, w2, _) = words_of_code(pg.code);
    push_address(b, w1, w2, pg.function);
}

/// Each page sent alone: preamble, start code, address, message or activation + voice + activation.
pub fn single(pages: &[Page]) -> Vec<GscSeg> {
    let mut s = Vec::new();
    for pg in pages {
        let mut g = GscSeg::default();
        push_preamble(&mut g.bits, words_of_code(pg.code).0, false);
        push_start_code(&mut g.bits);
        address_of(&mut g.bits, pg);
        match pg.ty {
            PageType::Numeric | PageType::Alpha => {
                push_message(&mut g.bits, &pg.text, pg.ty == PageType::Numeric);
            }
            PageType::Voice => {
                push_activation(&mut g.bits);
                g.voice_sec = 2.0;
                s.push(g);
                g = GscSeg::default();
                push_activation(&mut g.bits);
            }
            PageType::Tone => {}
        }
        push_comma(&mut g.bits, 2 * BLOCK_BITS, 1);
        s.push(g);
    }
    s
}

/// A batch: one inverted preamble, a start code, then the pages back to back.
pub fn batch(preamble: u32, pages: &[Page]) -> Vec<GscSeg> {
    let mut g = GscSeg::default();
    push_preamble(&mut g.bits, preamble, true);
    push_start_code(&mut g.bits);
    let mut blocks = 0;
    for pg in pages {
        address_of(&mut g.bits, pg);
        blocks += 1;
        if pg.ty == PageType::Numeric || pg.ty == PageType::Alpha {
            blocks += push_message(&mut g.bits, &pg.text, pg.ty == PageType::Numeric);
        }
    }
    while blocks < 16 {
        push_comma(&mut g.bits, BLOCK_BITS, 1);
        blocks += 1;
    }
    push_comma(&mut g.bits, BLOCK_BITS, 1);
    vec![g]
}

/// Non-battery-saver: a 75 Hz square-wave preamble, no start code.
pub fn no_preamble(pages: &[Page]) -> Vec<GscSeg> {
    let mut g = GscSeg::default();
    for i in 0..225 {
        let v = ((i / 2) & 1) as u8;
        g.bits.extend_from_slice(&[v; 4]);
    }
    for pg in pages {
        address_of(&mut g.bits, pg);
        if pg.ty == PageType::Numeric || pg.ty == PageType::Alpha {
            push_message(&mut g.bits, &pg.text, pg.ty == PageType::Numeric);
        }
    }
    push_comma(&mut g.bits, 2 * BLOCK_BITS, 1);
    vec![g]
}

pub fn gsc_signal(segs: &[GscSeg], fs: f64, p: &GscPath, seed: u64) -> Vec<C32> {
    let mut fr: Vec<f32> = vec![0.0; fs as usize];
    let mut t = 1.0;
    let mut r = Rng::new(seed);
    for s in segs {
        let mut acc = 0.0;
        for &v in &s.bits {
            let ppm = p.ppm + p.ppm_per_s * t;
            let dur = (1.0 / FAST_BAUD) * (1.0 + ppm * 1e-6);
            acc += dur * fs;
            let n = acc.floor();
            acc -= n;
            let sgn = if v != 0 { 1.0 } else { -1.0 } * if p.invert { -1.0 } else { 1.0 };
            fr.extend(std::iter::repeat_n((sgn * p.dev_hz) as f32, n as usize));
            t += dur;
        }
        if s.voice_sec > 0.0 {
            let n = (s.voice_sec * fs) as usize;
            let (mut p1, mut p2, mut env) = (0f64, 0f64, 0f64);
            for i in 0..n {
                if i % 2000 == 0 {
                    env = 0.3 + 0.7 * r.gauss().abs();
                }
                p1 += 2.0 * PI * 430.0 / fs;
                p2 += 2.0 * PI * 1170.0 / fs;
                fr.push((env * 1800.0 * (p1.sin() + 0.6 * p2.sin())) as f32);
            }
            t += s.voice_sec;
        }
    }
    fr.extend(std::iter::repeat_n(0.0, fs as usize));
    let a = 1.0 - (-2.0 * PI * 900.0 / fs).exp();
    let mut y = 0.0;
    let mut m = FmMod::default();
    fr.iter()
        .enumerate()
        .map(|(i, &f)| {
            y += a * (f as f64 - y);
            let tt = i as f64 / fs;
            m.step(y + p.offset_hz + p.drift_hz_s * tt, fs)
        })
        .collect()
}

/// Noise for an SNR in 12.5 kHz (unit-amplitude signal).
pub fn gsc_noise(x: &mut [C32], snr_db: f64, fs: f64, seed: u64) {
    let power = 10f64.powf(-snr_db / 10.0) * fs / 12500.0;
    let mut r = Rng::new(seed);
    for v in x.iter_mut() {
        *v += r.cnoise((power / 2.0).sqrt());
    }
}

pub fn mix_pages() -> Vec<Page> {
    vec![
        Page {
            code: 954853,
            function: 1,
            ty: PageType::Tone,
            text: String::new(),
        },
        Page {
            code: 10362,
            function: 2,
            ty: PageType::Numeric,
            text: "555 1234-99".into(),
        },
        Page {
            code: 123456,
            function: 3,
            ty: PageType::Alpha,
            text: "CALL THE OFFICE AT 9".into(),
        },
        Page {
            code: 789012,
            function: 4,
            ty: PageType::Voice,
            text: String::new(),
        },
    ]
}

pub fn generator() -> Box<dyn Generator> {
    let mut x = gsc_signal(&single(&mix_pages()), RATE, &GscPath::default(), 7);
    x.truncate(x.len().saturating_sub((RATE * 0.5) as usize));
    Box::new(LoopGen::new(ID, x, 0.05, 7))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn bits_of(v: u32, n: usize) -> String {
        (0..n)
            .rev()
            .map(|i| if (v >> i) & 1 != 0 { '1' } else { '0' })
            .collect()
    }
    fn has(o: &onair_core::RxOutput, kind: &str, id: &str, what: &str) -> bool {
        o.decodes.iter().any(|d| {
            let f = |k: &str| {
                d.fields
                    .iter()
                    .find(|x| x.0 == k)
                    .map(|x| x.1.as_str())
                    .unwrap_or("")
            };
            f("kind") == kind && (id.is_empty() || f("id") == id) && f("text").contains(what)
        })
    }
    fn count(o: &onair_core::RxOutput, kind: &str) -> usize {
        o.decodes
            .iter()
            .filter(|d| d.fields.iter().any(|x| x.0 == "kind" && x.1 == kind))
            .count()
    }
    fn pages(o: &onair_core::RxOutput) -> usize {
        ["Tone page", "Numeric page", "Alpha page", "Voice page"]
            .iter()
            .map(|k| count(o, k))
            .sum()
    }

    #[test]
    fn protocol() {
        let par = [
            "10000000011",
            "00001111110",
            "11000001001",
            "01111111000",
            "00001111010",
            "00000111001",
            "00011110000",
            "01000001111",
            "01111111001",
            "11100010001",
        ];
        for i in 0..10 {
            assert_eq!(
                bits_of(golay_parity(PREAMBLE_WORDS[i]), 11),
                par[i],
                "preamble {i}"
            );
        }
        assert_eq!(bits_of(golay_parity(START_CODE), 11), "01000000011");
        assert_eq!(words_of_code(954853), (3, 4, 1753, true));
        assert_eq!(bits_of(golay_parity(1753), 11), "00010101101");
        for c in (0..100_000).step_by(7) {
            let (_, w1, w2, _) = words_of_code(c);
            let (g, a) = code_of_words(w1, w2).unwrap_or((9999, 0));
            assert_eq!(g * 1000 + a, c % 100_000);
        }
        assert!(!words_of_code(10363).3 && !words_of_code(51292).3 && words_of_code(10362).3);
        for i in 0..128 {
            assert_eq!(bch_info(bch_word(i)), i);
        }
        assert_eq!((1..128).map(|i| bch_word(i).count_ones()).min(), Some(5));
        assert_eq!((1..4096).map(|i| golay_word(i).count_ones()).min(), Some(7));
        let sym = vec![1, 2, 3, 4, 5, 6, 7, 8, 9, 0, 12, 13];
        assert_eq!(
            unpack_block(&pack_block(&sym, 4, true), 4),
            Some((sym, true))
        );
        for c in "HELLO 42".chars() {
            assert_eq!(alpha_char(alpha_value(c)), Some(Some(c)));
        }
        assert!(alpha_value('A') == 0x21 && alpha_value(' ') == 0 && alpha_value('0') == 0x10);
    }

    fn check_mix(what: &str, o: &onair_core::RxOutput) {
        assert!(has(o, "Tone page", "954853", "address 1"), "{what}: tone");
        assert!(
            has(o, "Numeric page", "010362", "555 1234-99"),
            "{what}: numeric"
        );
        assert!(
            has(o, "Alpha page", "123456", "CALL THE OFFICE AT 9"),
            "{what}: alpha"
        );
        assert!(has(o, "Voice page", "789012", "address 4"), "{what}: voice");
        assert_eq!(count(o, "Voice end"), 1, "{what}");
        assert_eq!(
            pages(o),
            4,
            "{what}: {:#?}",
            o.decodes.iter().map(|d| &d.summary).collect::<Vec<_>>()
        );
    }

    #[test]
    fn paths() {
        let p = |off, drift, ppm, pps, dev, inv| GscPath {
            offset_hz: off,
            drift_hz_s: drift,
            ppm,
            ppm_per_s: pps,
            dev_hz: dev,
            invert: inv,
        };
        let cases = [
            ("clean", p(0.0, 0.0, 0.0, 0.0, 4500.0, false)),
            (
                "offset -2.5 kHz, drift +150 Hz/s",
                p(-2500.0, 150.0, 0.0, 0.0, 4500.0, false),
            ),
            (
                "clock -800 ppm drifting +120 ppm/s",
                p(-300.0, 0.0, -800.0, 120.0, 4500.0, false),
            ),
            ("deviation 3 kHz", p(700.0, 0.0, 200.0, 0.0, 3000.0, false)),
            ("spectrum inverted", p(400.0, 0.0, 0.0, 0.0, 4500.0, true)),
        ];
        for (what, path) in cases {
            let fs = if path.dev_hz < 4000.0 { 48_000.0 } else { RATE };
            let mut x = gsc_signal(&single(&mix_pages()), fs, &path, 7);
            // SNR 18 dB in 12.5 kHz
            gsc_noise(&mut x, 18.0, fs, 3);
            let mut rx = X40Rx::new(ID, Kind::Decoder, fs, Box::<GscDec>::default());
            check_mix(what, &run(&mut rx, &x, 4096));
        }
    }

    #[test]
    fn batch_and_no_preamble() {
        let pre = words_of_code(301234).0;
        let bp = vec![
            Page {
                code: 301234,
                function: 1,
                ty: PageType::Tone,
                text: String::new(),
            },
            Page {
                code: 301235,
                function: 2,
                ty: PageType::Tone,
                text: String::new(),
            },
            Page {
                code: 311777,
                function: 1,
                ty: PageType::Numeric,
                text: "0123456789".into(),
            },
            Page {
                code: 321999,
                function: 3,
                ty: PageType::Alpha,
                text: "BATCH MODE".into(),
            },
        ];
        let path = GscPath {
            offset_hz: -600.0,
            ppm: 400.0,
            ..GscPath::default()
        };
        let mut x = gsc_signal(&batch(pre, &bp), RATE, &path, 7);
        gsc_noise(&mut x, 16.0, RATE, 9);
        let o = run(receiver().as_mut(), &x, 4096);
        assert!(has(&o, "Tone page", "301234", "batch"));
        assert!(has(&o, "Tone page", "301235", "address 2"));
        assert!(has(&o, "Numeric page", "311777", "0123456789"));
        assert!(has(&o, "Alpha page", "321999", "BATCH MODE"));
        assert_eq!(pages(&o), 4);

        let np = vec![
            Page {
                code: 4321,
                function: 1,
                ty: PageType::Tone,
                text: String::new(),
            },
            Page {
                code: 55500,
                function: 2,
                ty: PageType::Numeric,
                text: "911".into(),
            },
        ];
        let path = GscPath {
            offset_hz: 1200.0,
            ppm: -500.0,
            ..GscPath::default()
        };
        let mut x = gsc_signal(&no_preamble(&np), RATE, &path, 7);
        gsc_noise(&mut x, 16.0, RATE, 11);
        let o = run(receiver().as_mut(), &x, 4096);
        assert!(has(&o, "Tone page", "N04321", "no preamble"));
        assert!(has(&o, "Numeric page", "N55500", "911"));
    }

    #[test]
    fn threshold_blocks_false() {
        // 10 dB in 12.5 kHz with offset +800 Hz and clock +300 ppm: every page of the mix
        let path = GscPath {
            offset_hz: 800.0,
            ppm: 300.0,
            ..GscPath::default()
        };
        let x0 = gsc_signal(&single(&mix_pages()), RATE, &path, 7);
        let mut x = x0.clone();
        gsc_noise(&mut x, 10.0, RATE, 21);
        check_mix("10 dB", &run(receiver().as_mut(), &x, 4096));
        let want = events(&run(receiver().as_mut(), &x0, 4096));
        for b in [1, 37] {
            assert_eq!(events(&run(receiver().as_mut(), &x0, b)), want, "block {b}");
        }
        // noise only, and a plain carrier: no pages
        let mut n = vec![C32::new(0.0, 0.0); (RATE * 30.0) as usize];
        add_noise(&mut n, (0.5f64).sqrt(), 901);
        assert_eq!(pages(&run(receiver().as_mut(), &n, 4096)), 0);
        let mut c = vec![C32::new(1.0, 0.0); (RATE * 10.0) as usize];
        gsc_noise(&mut c, 20.0, RATE, 5);
        assert_eq!(pages(&run(receiver().as_mut(), &c, 4096)), 0);
        // random FSK at 300 and 600 bit/s, 20 s each: no pages
        for (baud, seed) in [(300.0, 8u64), (600.0, 4)] {
            let mut r = Rng::new(seed);
            let mut m = FmMod::default();
            let (mut hz, mut next) = (4500.0, 0.0);
            let mut f: Vec<C32> = (0..(RATE * 20.0) as usize)
                .map(|i| {
                    if i as f64 >= next {
                        hz = if r.bit() != 0 { 4500.0 } else { -4500.0 };
                        next += RATE / baud;
                    }
                    m.step(hz, RATE)
                })
                .collect();
            gsc_noise(&mut f, 20.0, RATE, seed);
            assert_eq!(
                pages(&run(receiver().as_mut(), &f, 4096)),
                0,
                "random FSK {baud}"
            );
        }
        robustness(receiver(), RATE);
    }
}
