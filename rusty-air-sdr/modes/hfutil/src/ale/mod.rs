// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! HF ALE, second generation (MIL-STD-188-141 appendix A, the same as FED-STD-1045): receiver and test signal
//! (port of core/src/ale/ale_proto.cpp, ale_rx.cpp and ale_gen.cpp).
//!
//! Signal: 8-FSK on upper sideband, 125 baud (8 ms symbols), tones 750 .. 2500 Hz in 250 Hz steps, three bits a tone
//! (Gray coded), 375 bit/s. Word: 24 bits, a 3-bit preamble (the word type) and three 7-bit characters. Its two 12-bit
//! halves A and B each become an extended Golay (24,12) code word (B sent inverted); the two are interleaved and a stuff
//! bit closes 49 bits; the 49 bits are sent three times (147 bits, 49 tones, 392 ms) and the receiver takes a majority
//! vote of each bit.
//!
//! Receiver: the input (complex at 12 kHz, the dial at 0 Hz) becomes 8 kHz upper sideband audio. Every 2 audio samples
//! (1/32 of a symbol) the eight tones are measured over the last 8 ms and the strongest taken. A word is tried at every
//! one of those instants from the 49 tones that end there: majority vote, deinterleaving, Golay. Out of sync, a word
//! with few vote and Golay errors, the best of the following symbol time, sets the word clock; in sync the next word is
//! looked for one word time later within +-4 instants, and two missed words end the transmission. The words of a
//! transmission make a call (TO, THRU, TIS / TWS, AMD, LQA), matched against the calls before it (a response, its
//! acknowledgement, the responders of a net call). Each word also gives the tone offset, which the AFC follows; while
//! nothing is in sync, the averaged audio spectrum finds a tuning error up to +-400 Hz.

use crate::common::{FftC, LoopGen, LoopOpt, level_db, push_text};
use rusty_air_sdr_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_mode_fldigi::common::UsbFront;
use std::f64::consts::PI;
use std::sync::OnceLock;

pub const ID: ModeId = ModeId("hf_ale");
/// Complex input rate (the dial at 0 Hz).
pub const RATE: f64 = 12_000.0;

pub const BAUD: f64 = 125.0;
pub const TONE0: f64 = 750.0;
pub const TONE_STEP: f64 = 250.0;
pub const WORD_SYMBOLS: usize = 49;
/// One word, s.
pub const TW: f64 = 0.392;

pub const DATA: i32 = 0;
pub const THRU: i32 = 1;
pub const TO: i32 = 2;
pub const TWS: i32 = 3;
pub const FROM: i32 = 4;
pub const TIS: i32 = 5;
pub const CMD: i32 = 6;
pub const REP: i32 = 7;

pub fn type_name(t: i32) -> &'static str {
    const N: [&str; 8] = ["DATA", "THRU", "TO", "TWS", "FROM", "TIS", "CMD", "REP"];
    if (0..8).contains(&t) {
        N[t as usize]
    } else {
        "?"
    }
}

const GRAY: [i32; 8] = [0, 1, 3, 2, 6, 7, 5, 4];
/// Tone index -> tribit.
pub fn tribit(tone: usize) -> i32 {
    GRAY[tone & 7]
}
/// Tribit -> tone index.
pub fn tone(tb: i32) -> usize {
    GRAY.iter().position(|&g| g == (tb & 7)).unwrap_or(0)
}

// ---- Golay (24,12): generator x^11 + x^10 + x^6 + x^5 + x^4 + x^2 + 1, then an overall parity bit ----
const POLY: u32 = 0xC75;

fn parity11(d12: u32) -> u32 {
    let mut r = d12 << 11;
    for b in (11..=22).rev() {
        if r & (1 << b) != 0 {
            r ^= POLY << (b - 11);
        }
    }
    r & 0x7FF
}

/// Data in the top 12 bits of the 24.
pub fn golay_encode(d: u32) -> u32 {
    let d = d & 0xFFF;
    let c23 = (d << 11) | parity11(d);
    (c23 << 1) | (c23.count_ones() & 1)
}

fn syndrome(c24: u32) -> u32 {
    (c24 & 0xFFF) ^ (golay_encode(c24 >> 12) & 0xFFF)
}

fn table() -> &'static Vec<Option<u32>> {
    static T: OnceLock<Vec<Option<u32>>> = OnceLock::new();
    T.get_or_init(|| {
        let mut t = vec![None; 4096];
        let mut put = |p: u32| {
            let s = syndrome(p) as usize;
            if t[s].is_none() {
                t[s] = Some(p);
            }
        };
        put(0);
        for i in 0..24 {
            put(1 << i);
        }
        for i in 0..24 {
            for j in i + 1..24 {
                put((1 << i) | (1 << j));
            }
        }
        for i in 0..24 {
            for j in i + 1..24 {
                for k in j + 1..24 {
                    put((1 << i) | (1 << j) | (1 << k));
                }
            }
        }
        t
    })
}

/// The data (12 bits) and the bits corrected (0 .. 3), or None when more than 3 are wrong.
pub fn golay_decode(rx: u32) -> (u32, Option<u32>) {
    let rx = rx & 0xFF_FFFF;
    match table()[syndrome(rx) as usize] {
        Some(e) => ((rx ^ e) >> 12, Some(e.count_ones())),
        None => (rx >> 12, None),
    }
}

pub fn basic_char(c: u8) -> bool {
    c.is_ascii_uppercase() || c.is_ascii_digit() || c == b'@' || c == b'?'
}
pub fn ascii_char64(c: u8) -> bool {
    (0x20..=0x5F).contains(&c)
}

pub fn make_word(t: i32, c1: u8, c2: u8, c3: u8) -> u32 {
    (((t & 7) as u32) << 21)
        | (((c1 & 0x7F) as u32) << 14)
        | (((c2 & 0x7F) as u32) << 7)
        | (c3 & 0x7F) as u32
}

/// The 147 bits of a word as sent: the 49 interleaved bits, three times.
pub fn word_bits(w: u32) -> [u8; 147] {
    let a = golay_encode(w >> 12);
    let b = golay_encode(w & 0xFFF) ^ 0xFF_FFFF;
    let mut one = [0u8; 49];
    for k in 0..24 {
        one[2 * k] = ((a >> (23 - k)) & 1) as u8;
        one[2 * k + 1] = ((b >> (23 - k)) & 1) as u8;
    }
    let mut out = [0u8; 147];
    for r in 0..3 {
        out[49 * r..49 * r + 49].copy_from_slice(&one);
    }
    out
}

#[derive(Clone, Debug, Default)]
pub struct Word {
    pub ok: bool,
    pub w: u32,
    pub typ: i32,
    pub c: [u8; 3],
    /// Bits whose three copies were not unanimous (0 .. 49).
    pub vote_errs: u32,
    /// Bits Golay corrected in A and B (4 for a half that failed).
    pub golay_errs: u32,
    pub stuff_ok: bool,
}

impl Word {
    pub fn text(&self) -> String {
        self.c.iter().map(|&b| b as char).collect()
    }
}

/// The vote, deinterleaving and both Golay words; ok when both decode.
pub fn decode_bits(inp: &[u8; 147]) -> Word {
    let mut w = Word::default();
    let mut one = [0u8; 49];
    for i in 0..49 {
        let s = inp[i] + inp[49 + i] + inp[98 + i];
        one[i] = (s >= 2) as u8;
        if s == 1 || s == 2 {
            w.vote_errs += 1;
        }
    }
    let (mut a, mut b) = (0u32, 0u32);
    for k in 0..24 {
        a = (a << 1) | one[2 * k] as u32;
        b = (b << 1) | one[2 * k + 1] as u32;
    }
    b ^= 0xFF_FFFF;
    w.stuff_ok = one[48] == 0;
    let (da, ea) = golay_decode(a);
    let (db, eb) = golay_decode(b);
    w.ok = ea.is_some() && eb.is_some();
    w.golay_errs = ea.unwrap_or(4) + eb.unwrap_or(4);
    w.w = (da << 12) | db;
    w.typ = ((w.w >> 21) & 7) as i32;
    w.c = [
        ((w.w >> 14) & 0x7F) as u8,
        ((w.w >> 7) & 0x7F) as u8,
        (w.w & 0x7F) as u8,
    ];
    w
}

/// The words of an address: the first word of type `first`, then DATA, REP, DATA ... padded with '@'.
pub fn address_words(first: i32, addr: &str) -> Vec<u32> {
    let mut a: Vec<u8> = addr.bytes().collect();
    while !a.len().is_multiple_of(3) {
        a.push(b'@');
    }
    if a.is_empty() {
        a = b"@@@".to_vec();
    }
    a.chunks(3)
        .enumerate()
        .map(|(i, c)| {
            let t = if i == 0 {
                first
            } else if i % 2 == 1 {
                DATA
            } else {
                REP
            };
            make_word(t, c[0], c[1], c[2])
        })
        .collect()
}

/// AMD text (ASCII-64, padded with spaces) in CMD, DATA, REP ... words.
pub fn amd_words(text: &str) -> Vec<u32> {
    let mut a: Vec<u8> = text.bytes().collect();
    while !a.len().is_multiple_of(3) || a.is_empty() {
        a.push(b' ');
    }
    a.chunks(3)
        .enumerate()
        .map(|(i, c)| {
            let t = if i == 0 {
                CMD
            } else if i % 2 == 1 {
                DATA
            } else {
                REP
            };
            make_word(t, c[0], c[1], c[2])
        })
        .collect()
}

/// LQA report as a CMD word: 'a', then BER (5 bits), SINAD (5 bits), multipath (4 bits).
pub fn lqa_word(ber: i32, sinad: i32, mp: i32) -> u32 {
    let v =
        ((ber.clamp(0, 31) as u32) << 9) | ((sinad.clamp(0, 31) as u32) << 4) | (mp & 15) as u32;
    make_word(CMD, b'a', ((v >> 7) & 0x7F) as u8, (v & 0x7F) as u8)
}

/// The '@' padding off (not of "@?@" or "@@?").
pub fn trim_address(a: &str) -> String {
    if a == "@?@" || a == "@@?" {
        return a.to_string();
    }
    a.trim_end_matches('@').to_string()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CallKind {
    Sounding,
    Individual,
    Group,
    AllCall,
    AnyCall,
    Unknown,
}

impl CallKind {
    pub fn name(self) -> &'static str {
        match self {
            CallKind::Sounding => "Sounding",
            CallKind::Individual => "Individual",
            CallKind::Group => "Group",
            CallKind::AllCall => "AllCall",
            CallKind::AnyCall => "AnyCall",
            CallKind::Unknown => "Unknown",
        }
    }
}

/// One transmission put together from its words.
#[derive(Clone, Debug)]
pub struct Call {
    pub to: Vec<String>,
    pub thru: Vec<String>,
    pub from: String,
    /// TIS, TWS or -1.
    pub conclusion: i32,
    pub amd: String,
    pub cmds: Vec<String>,
    pub lqa: Option<(i32, i32, i32)>,
    pub words: usize,
    pub kind: CallKind,
}

/// Words to calls: the words of one transmission in order, then `finish` when the signal is gone.
#[derive(Default)]
pub struct Assembler {
    fields: Vec<(i32, String)>,
    cur: Option<(i32, String)>,
    words: usize,
}

impl Assembler {
    pub fn is_empty(&self) -> bool {
        self.words == 0
    }
    fn close(&mut self) {
        if let Some(f) = self.cur.take()
            && self.fields.len() < 256
        {
            self.fields.push(f);
        }
    }
    pub fn add(&mut self, w: &Word) {
        self.words += 1;
        if w.typ == DATA || w.typ == REP {
            if let Some(c) = self.cur.as_mut()
                && c.1.len() < 300
            {
                c.1.push_str(&w.text());
            }
            return;
        }
        self.close();
        self.cur = Some((w.typ, w.text()));
    }
    pub fn finish(&mut self) -> Call {
        self.close();
        let mut c = Call {
            to: vec![],
            thru: vec![],
            from: String::new(),
            conclusion: -1,
            amd: String::new(),
            cmds: vec![],
            lqa: None,
            words: self.words,
            kind: CallKind::Unknown,
        };
        let add_u = |v: &mut Vec<String>, s: String| {
            if !s.is_empty() && !v.contains(&s) {
                v.push(s);
            }
        };
        let mut last_amd = String::new();
        for (t, text) in std::mem::take(&mut self.fields) {
            match t {
                TO => add_u(&mut c.to, trim_address(&text)),
                THRU => add_u(&mut c.thru, trim_address(&text)),
                TIS | TWS => {
                    c.from = trim_address(&text);
                    c.conclusion = t;
                }
                FROM => {
                    if c.from.is_empty() {
                        c.from = trim_address(&text);
                    }
                }
                CMD => {
                    let b = text.as_bytes();
                    if b.is_empty() {
                        continue;
                    }
                    let k = b[0];
                    if k >= 0x60 {
                        let s = if k == b'a' && b.len() >= 3 {
                            let v = (((b[1] & 0x7F) as u32) << 7) | (b[2] & 0x7F) as u32;
                            let q = ((v >> 9) as i32, ((v >> 4) & 31) as i32, (v & 15) as i32);
                            c.lqa = Some(q);
                            format!("LQA BER {} SINAD {} MP {}", q.0, q.1, q.2)
                        } else {
                            let mut v = 0u32;
                            for &x in b.iter().take(3).skip(1) {
                                v = (v << 7) | (x & 0x7F) as u32;
                            }
                            format!("CMD {} 0x{v:04X}", k as char)
                        };
                        add_u(&mut c.cmds, s);
                    } else if text != last_amd {
                        // an AMD text (once, however often it was repeated)
                        last_amd = text.clone();
                        let t = text.trim_end_matches(' ');
                        if !c.amd.is_empty() {
                            c.amd.push(' ');
                        }
                        c.amd.push_str(t);
                    }
                }
                _ => {}
            }
        }
        c.kind = if c.to.iter().any(|a| a == "@?@") {
            CallKind::AllCall
        } else if c.to.iter().any(|a| a == "@@?") {
            CallKind::AnyCall
        } else if !c.thru.is_empty() {
            CallKind::Group
        } else if !c.to.is_empty() {
            CallKind::Individual
        } else if !c.from.is_empty() {
            CallKind::Sounding
        } else {
            CallKind::Unknown
        };
        self.words = 0;
        c
    }
}

// ---- Receiver ----
const FS: f64 = 8000.0;
const SPS: usize = 64;
const HOP: usize = 2;
const HPS: i64 = (SPS / HOP) as i64;
const WORD_HOPS: i64 = WORD_SYMBOLS as i64 * HPS;
const TRACK: i64 = 4;
const AUDIO_N: usize = 8192;
const HOP_N: usize = 4096;
const ACQ_VOTE: u32 = 10;
const ACQ_GOLAY: u32 = 2;
const TRACK_VOTE: u32 = 24;
const SPEC_N: usize = 1024;
const SEARCH_HZ: f64 = 400.0;
const EVENTS_KEEP: usize = 200;
const STATIONS_KEEP: usize = 200;

/// Characters a word of its type can carry.
fn plausible(w: &Word) -> bool {
    if w.typ == CMD {
        return w.c[0] >= 0x20;
    }
    w.c.iter().all(|&c| {
        if w.typ == DATA || w.typ == REP {
            ascii_char64(c)
        } else {
            basic_char(c)
        }
    })
}

fn printable(s: &str) -> String {
    s.chars()
        .map(|c| if (' '..='~').contains(&c) { c } else { '.' })
        .collect()
}

mod receiver;
mod receiver_flush_out;
mod receiver_impl;

pub use receiver::*;
pub use receiver_flush_out::*;

#[cfg(test)]
mod tests;
