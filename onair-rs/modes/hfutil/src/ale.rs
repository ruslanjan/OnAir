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
use onair_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use onair_mode_fldigi::common::UsbFront;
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

/// A call heard.
#[derive(Clone, Debug)]
pub struct AleEvent {
    /// Seconds of input since the start (its first word).
    pub time: f64,
    pub dial_hz: f64,
    pub from: String,
    pub to: String,
    /// "Sounding", "Individual", "Net", "Group", "AllCall", "AnyCall", "Response", "Ack", "Net response".
    pub typ: String,
    pub tis: bool,
    pub amd: String,
    pub cmd: String,
    pub ber: f32,
    pub snr_db: f32,
    pub cfo_hz: f32,
    pub words: usize,
}

#[derive(Clone, Debug)]
struct Station {
    address: String,
    last: f64,
    dial: f64,
    count: u32,
    snr: f32,
    ber: f32,
    typ: String,
}

pub struct AleReceiver {
    usb: UsbFront,
    aud: Vec<f32>,
    ring: Vec<f32>,
    na: i64,
    hsym: Vec<u8>,
    hq: Vec<f32>,
    hbest: Vec<f32>,
    hother: Vec<f32>,
    nh: i64,
    afc: f64,
    tw_afc: f64,
    twc: Vec<[f32; SPS]>,
    tws: Vec<[f32; SPS]>,
    fft: FftC,
    sp_pow: Vec<f32>,
    sp_next: i64,
    sp_blocks: i64,
    sp_last_word: i64,
    sp_cand: f64,
    locked: bool,
    acq: bool,
    acq_end: i64,
    next: i64,
    best_h: i64,
    best: Word,
    best_m: f32,
    misses: u32,
    asm: Assembler,
    tx_time: f64,
    tx_vote: u32,
    tx_words: usize,
    tx_snr: f64,
    events: Vec<AleEvent>,
    stations: Vec<Station>,
    learned_nets: Vec<String>,
    nets: Vec<String>,
    dial_hz: f64,
    words_ok: u64,
    words_missed: u64,
    last_snr: f32,
    level: f32,
    calls: u64,
    // per process() call
    pending_words: String,
    pending_events: Vec<AleEvent>,
    stations_changed: bool,
}

impl Default for AleReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl AleReceiver {
    pub fn new() -> Self {
        let mut r = AleReceiver {
            usb: UsbFront::new(),
            aud: Vec::new(),
            ring: vec![0.0; AUDIO_N],
            na: 0,
            hsym: vec![0; HOP_N],
            hq: vec![0.0; HOP_N],
            hbest: vec![0.0; HOP_N],
            hother: vec![0.0; HOP_N],
            nh: 0,
            afc: 0.0,
            tw_afc: 1e9,
            twc: vec![[0.0; SPS]; 8],
            tws: vec![[0.0; SPS]; 8],
            fft: FftC::new(SPEC_N),
            sp_pow: vec![0.0; SPEC_N],
            sp_next: SPEC_N as i64,
            sp_blocks: 0,
            sp_last_word: 0,
            sp_cand: 1e9,
            locked: false,
            acq: false,
            acq_end: 0,
            next: 0,
            best_h: -1,
            best: Word::default(),
            best_m: -1e9,
            misses: 0,
            asm: Assembler::default(),
            tx_time: 0.0,
            tx_vote: 0,
            tx_words: 0,
            tx_snr: 0.0,
            events: Vec::new(),
            stations: Vec::new(),
            learned_nets: Vec::new(),
            nets: Vec::new(),
            dial_hz: 0.0,
            words_ok: 0,
            words_missed: 0,
            last_snr: 0.0,
            level: -200.0,
            calls: 0,
            pending_words: String::new(),
            pending_events: Vec::new(),
            stations_changed: false,
        };
        r.set_twiddles();
        r
    }

    /// Addresses known to be nets: calls to them are net calls at once.
    pub fn set_nets(&mut self, nets: Vec<String>) {
        self.nets = nets;
    }

    pub fn events(&self) -> &[AleEvent] {
        &self.events
    }

    fn set_twiddles(&mut self) {
        self.tw_afc = self.afc;
        for k in 0..8 {
            let f = TONE0 + TONE_STEP * k as f64 + self.afc;
            for n in 0..SPS {
                let a = 2.0 * PI * f * n as f64 / FS;
                self.twc[k][n] = a.cos() as f32;
                self.tws[k][n] = a.sin() as f32;
            }
        }
    }

    fn time_of(&self, sample: i64) -> f64 {
        sample as f64 / FS
    }

    fn measure(&mut self) {
        if (self.afc - self.tw_afc).abs() > 1.0 {
            self.set_twiddles();
        }
        let mut p = [0f32; 8];
        let s0 = self.na - SPS as i64;
        for k in 0..8 {
            let (mut re, mut im) = (0f32, 0f32);
            for n in 0..SPS {
                let v = self.ring[((s0 + n as i64) as usize) & (AUDIO_N - 1)];
                re += v * self.twc[k][n];
                im -= v * self.tws[k][n];
            }
            p[k] = re * re + im * im;
        }
        let mut b = 0;
        let mut tot = 0f32;
        for k in 0..8 {
            tot += p[k];
            if p[k] > p[b] {
                b = k;
            }
        }
        let i = (self.nh as usize) & (HOP_N - 1);
        self.hsym[i] = tribit(b) as u8;
        self.hq[i] = if tot > 0.0 { p[b] / tot } else { 0.0 };
        self.hbest[i] = p[b];
        self.hother[i] = (tot - p[b]) / 7.0;
    }

    fn candidate(&self, h: i64) -> (Word, f32) {
        let mut bits = [0u8; 147];
        let mut q = 0f32;
        for s in 0..WORD_SYMBOLS {
            let i = ((h - (WORD_SYMBOLS - 1 - s) as i64 * HPS) as usize) & (HOP_N - 1);
            let tb = self.hsym[i];
            bits[3 * s] = (tb >> 2) & 1;
            bits[3 * s + 1] = (tb >> 1) & 1;
            bits[3 * s + 2] = tb & 1;
            q += self.hq[i];
        }
        let w = decode_bits(&bits);
        let m = q - 1.5 * (w.vote_errs + w.golay_errs) as f32 + if w.stuff_ok { 0.5 } else { 0.0 };
        (w, m)
    }

    /// The tone offset of a word: power at its tones plus d, d = -60 .. 60 Hz.
    fn offset_of(&self, h: i64) -> f64 {
        const KD: usize = 13;
        let mut e = [0f64; KD];
        for s in 0..WORD_SYMBOLS {
            let hh = h - (WORD_SYMBOLS - 1 - s) as i64 * HPS;
            let k = tone(self.hsym[(hh as usize) & (HOP_N - 1)] as i32);
            let s0 = HOP as i64 * hh;
            if self.na - s0 > AUDIO_N as i64 - 8 || s0 < 0 {
                return 0.0;
            }
            for (d, ed) in e.iter_mut().enumerate() {
                let f = TONE0 + TONE_STEP * k as f64 + self.afc + 10.0 * (d as f64 - 6.0);
                let w = -2.0 * PI * f / FS;
                let (mut re, mut im) = (0f64, 0f64);
                for n in 0..SPS {
                    let v = self.ring[((s0 + n as i64) as usize) & (AUDIO_N - 1)] as f64;
                    let a = w * n as f64;
                    re += v * a.cos();
                    im += v * a.sin();
                }
                *ed += re * re + im * im;
            }
        }
        let mut b = 0;
        for d in 1..KD {
            if e[d] > e[b] {
                b = d;
            }
        }
        let mut frac = 0.0;
        if b > 0 && b < KD - 1 {
            let den = e[b - 1] - 2.0 * e[b] + e[b + 1];
            if den < 0.0 {
                frac = 0.5 * (e[b - 1] - e[b + 1]) / den;
            }
        }
        10.0 * (b as f64 - 6.0 + frac.clamp(-0.5, 0.5))
    }

    fn emit(&mut self, w: &Word, h: i64) {
        let end_sample = SPS as i64 + HOP as i64 * h;
        let time = self.time_of(end_sample) - TW;
        let (mut sb, mut so) = (0f64, 0f64);
        for s in 0..WORD_SYMBOLS as i64 {
            let i = ((h - s * HPS) as usize) & (HOP_N - 1);
            sb += self.hbest[i] as f64;
            so += self.hother[i] as f64;
        }
        let snr = if so > 0.0 {
            ((sb - so) / so).max(1e-3) * BAUD / 3000.0
        } else {
            1e-3
        };
        let snr_db = (10.0 * snr.log10()) as f32;
        let d = self.offset_of(h);
        self.afc = (self.afc + 0.5 * d).clamp(-SEARCH_HZ, SEARCH_HZ);
        self.sp_last_word = self.na;
        if self.asm.is_empty() {
            self.tx_time = time;
            self.tx_vote = 0;
            self.tx_words = 0;
            self.tx_snr = 0.0;
        }
        self.asm.add(w);
        self.tx_vote += w.vote_errs;
        self.tx_words += 1;
        self.tx_snr += snr_db as f64;
        self.words_ok += 1;
        self.last_snr = snr_db;
        if self.pending_words.len() < 4000 {
            self.pending_words.push_str(&format!(
                "{:>8.3} s  {:<4} {}  (vote {}, Golay {})\n",
                time,
                type_name(w.typ),
                printable(&w.text()),
                w.vote_errs,
                w.golay_errs
            ));
        }
    }

    fn is_net(&self, a: &str) -> bool {
        self.nets
            .iter()
            .chain(self.learned_nets.iter())
            .any(|n| n == a)
    }

    /// End the transmission in progress (two missed words, or the end of a recording).
    pub fn end_tx(&mut self) {
        self.locked = false;
        self.acq = false;
        self.misses = 0;
        if self.asm.is_empty() {
            return;
        }
        let c = self.asm.finish();
        if c.kind == CallKind::Unknown {
            return;
        }
        let mut to = c.to.join(", ");
        for t in &c.thru {
            if !to.is_empty() {
                to.push_str(", ");
            }
            to.push_str(t);
        }
        let mut e = AleEvent {
            time: self.tx_time,
            dial_hz: self.dial_hz,
            from: c.from.clone(),
            to,
            typ: c.kind.name().to_string(),
            tis: c.conclusion == TIS,
            amd: c.amd.clone(),
            cmd: c.cmds.join("; "),
            ber: if self.tx_words > 0 {
                self.tx_vote as f32 / (147.0 * self.tx_words as f32)
            } else {
                0.0
            },
            snr_db: if self.tx_words > 0 {
                (self.tx_snr / self.tx_words as f64) as f32
            } else {
                0.0
            },
            cfo_hz: self.afc as f32,
            words: self.tx_words,
        };
        if c.kind == CallKind::Individual && c.to.len() == 1 && !c.from.is_empty() {
            let to = c.to[0].clone();
            if self.is_net(&to) {
                e.typ = "Net".into();
            } else {
                let mut learned = None;
                for it in self.events.iter_mut().rev() {
                    if e.time - it.time > 20.0 {
                        break;
                    }
                    if it.from != to {
                        continue; // the called station's last transmission decides
                    }
                    if (it.typ == "Individual" || it.typ == "Net") && it.to == c.from {
                        e.typ = "Response".into();
                    } else if it.typ == "Response" && it.to == c.from {
                        e.typ = "Ack".into();
                    } else if (it.typ == "Individual" || it.typ == "Net")
                        && it.to != c.from
                        && !it.to.contains(',')
                    {
                        // a station other than the one called answers: the call went to a net
                        e.typ = "Net response".into();
                        if it.typ != "Net" {
                            it.typ = "Net".into();
                            learned = Some(it.to.clone());
                        }
                    }
                    break;
                }
                if let Some(n) = learned
                    && !self.is_net(&n)
                    && self.learned_nets.len() < 100
                {
                    self.learned_nets.push(n);
                }
            }
        }
        self.events.push(e.clone());
        if self.events.len() > EVENTS_KEEP {
            self.events.remove(0);
        }
        if !e.from.is_empty() {
            match self.stations.iter_mut().find(|s| s.address == e.from) {
                Some(s) => {
                    s.count += 1;
                    s.last = e.time;
                    s.dial = e.dial_hz;
                    s.snr = e.snr_db;
                    s.ber = e.ber;
                    s.typ = e.typ.clone();
                }
                None => self.stations.push(Station {
                    address: e.from.clone(),
                    last: e.time,
                    dial: e.dial_hz,
                    count: 1,
                    snr: e.snr_db,
                    ber: e.ber,
                    typ: e.typ.clone(),
                }),
            }
            self.stations.sort_by(|a, b| b.last.total_cmp(&a.last));
            self.stations.truncate(STATIONS_KEEP);
            self.stations_changed = true;
        }
        self.calls += 1;
        self.pending_events.push(e);
    }

    fn spectrum(&mut self) {
        let s0 = self.na - SPEC_N as i64;
        let mut b: Vec<Complex32> = (0..SPEC_N)
            .map(|n| {
                let w = 0.5 - 0.5 * (2.0 * PI * n as f64 / SPEC_N as f64).cos();
                Complex32::new(
                    self.ring[((s0 + n as i64) as usize) & (AUDIO_N - 1)] * w as f32,
                    0.0,
                )
            })
            .collect();
        self.fft.forward(&mut b);
        let a = if self.sp_blocks < 8 {
            1.0 / (self.sp_blocks + 1) as f32
        } else {
            0.125
        };
        for k in 0..SPEC_N / 2 {
            let p = b[k].norm_sqr();
            if p.is_finite() {
                self.sp_pow[k] += a * (p - self.sp_pow[k]);
            }
        }
        self.sp_blocks += 1;
        if self.locked || self.acq || self.sp_blocks < 4 || self.sp_blocks & 3 != 0 {
            return;
        }
        let bin = FS / SPEC_N as f64;
        let band = |f: f64| {
            let c = (f / bin).round() as i64;
            let mut e = 0.0f64;
            for k in c - 4..=c + 4 {
                if k > 0 && k < SPEC_N as i64 / 2 {
                    e += self.sp_pow[k as usize] as f64;
                }
            }
            e
        };
        let (mut best, mut best_d, mut best_out) = (-1e300, 0.0, 0.0);
        let mut d = -SEARCH_HZ;
        while d <= SEARCH_HZ + 1e-9 {
            let inb: f64 = (0..8).map(|k| band(TONE0 + TONE_STEP * k as f64 + d)).sum();
            let outb = 0.5 * (band(TONE0 - TONE_STEP + d) + band(TONE0 + TONE_STEP * 8.0 + d));
            let sc = inb / 8.0 - outb;
            if sc > best {
                best = sc;
                best_d = d;
                best_out = outb;
            }
            d += bin;
        }
        // only a clear error, seen twice, with no word for 2.5 s
        let cand = best > 0.5 * best_out && (best_d - self.afc).abs() > 60.0;
        let quiet = (self.na - self.sp_last_word) as f64 > 2.5 * FS;
        if cand && quiet && (best_d - self.sp_cand).abs() < 16.0 {
            self.afc = best_d;
            self.sp_cand = 1e9;
        } else {
            self.sp_cand = if cand { best_d } else { 1e9 };
        }
    }

    fn step(&mut self) {
        self.measure();
        let h = self.nh;
        self.nh += 1;
        if h < (WORD_SYMBOLS as i64 - 1) * HPS {
            return;
        }
        if !self.locked {
            let (w, m) = self.candidate(h);
            let good = w.ok
                && w.vote_errs <= ACQ_VOTE
                && w.golay_errs <= ACQ_GOLAY
                && w.stuff_ok
                && plausible(&w);
            if good && (!self.acq || m > self.best_m) {
                if !self.acq {
                    self.acq_end = h + HPS;
                }
                self.acq = true;
                self.best = w;
                self.best_m = m;
                self.best_h = h;
            }
            if self.acq && h >= self.acq_end {
                self.acq = false;
                self.locked = true;
                self.misses = 0;
                let (b, bh) = (self.best.clone(), self.best_h);
                self.emit(&b, bh);
                self.next = bh + WORD_HOPS;
                self.best_h = -1;
            }
            return;
        }
        if h >= self.next - TRACK && h <= self.next + TRACK {
            let (w, m) = self.candidate(h);
            if w.ok
                && w.vote_errs <= TRACK_VOTE
                && plausible(&w)
                && (self.best_h < 0 || m > self.best_m)
            {
                self.best = w;
                self.best_m = m;
                self.best_h = h;
            }
        }
        if h == self.next + TRACK {
            if self.best_h >= 0 {
                let (b, bh) = (self.best.clone(), self.best_h);
                self.emit(&b, bh);
                self.next = bh + WORD_HOPS;
                self.misses = 0;
            } else {
                self.words_missed += 1;
                self.next += WORD_HOPS;
                self.misses += 1;
                if self.misses >= 2 {
                    self.end_tx();
                }
            }
            self.best_h = -1;
        }
    }

    fn audio(&mut self, x: &[f32]) {
        for &v in x {
            self.ring[(self.na as usize) & (AUDIO_N - 1)] = if v.is_finite() { v } else { 0.0 };
            self.na += 1;
            if self.na >= self.sp_next {
                self.sp_next += SPEC_N as i64 / 2;
                self.spectrum();
            }
            if self.na >= SPS as i64 && (self.na as usize) & (HOP - 1) == 0 {
                self.step();
            }
        }
    }

    fn flush_out(&mut self, out: &mut RxOutput) {
        push_text(out, "words", &std::mem::take(&mut self.pending_words));
        for e in std::mem::take(&mut self.pending_events) {
            let mut s = format!("{} {}", e.typ, e.from);
            if !e.to.is_empty() {
                s.push_str(&format!(" -> {}", e.to));
            }
            if !e.amd.is_empty() {
                s.push_str(&format!("  AMD: {}", e.amd));
            }
            let mut d = Decode::new(ID, s)
                .field("type", &e.typ)
                .field("from", &e.from)
                .field("to", &e.to)
                .field("conclusion", if e.tis { "TIS" } else { "TWS" })
                .field("words", e.words)
                .field("ber", format!("{:.3}", e.ber))
                .field("snr_db", format!("{:.1}", e.snr_db))
                .field("cfo_hz", format!("{:.1}", e.cfo_hz))
                .field("time_s", format!("{:.3}", e.time));
            if !e.amd.is_empty() {
                d = d.field("amd", &e.amd);
            }
            if !e.cmd.is_empty() {
                d = d.field("cmd", &e.cmd);
            }
            if e.dial_hz > 0.0 {
                d = d.field("dial_hz", format!("{:.0}", e.dial_hz));
            }
            out.decodes.push(d);
            let mut t = format!("{} {}", e.typ, e.from);
            if !e.to.is_empty() {
                t.push_str(&format!(" -> {}", e.to));
            }
            if !e.amd.is_empty() {
                t.push_str(&format!("  AMD: {}", e.amd));
            }
            if !e.cmd.is_empty() {
                t.push_str(&format!("  [{}]", e.cmd));
            }
            t.push('\n');
            push_text(out, "rx", &t);
        }
        if self.stations_changed {
            self.stations_changed = false;
            out.tables.push(TableOut {
                key: "stations".into(),
                title: "ALE stations".into(),
                columns: [
                    "Address",
                    "Last heard (s)",
                    "Calls",
                    "Last type",
                    "SNR dB",
                    "BER",
                    "Dial kHz",
                ]
                .iter()
                .map(|s| s.to_string())
                .collect(),
                rows: self
                    .stations
                    .iter()
                    .map(|s| {
                        vec![
                            s.address.clone(),
                            format!("{:.1}", s.last),
                            s.count.to_string(),
                            s.typ.clone(),
                            format!("{:.1}", s.snr),
                            format!("{:.3}", s.ber),
                            if s.dial > 0.0 {
                                format!("{:.1}", s.dial / 1e3)
                            } else {
                                String::new()
                            },
                        ]
                    })
                    .collect(),
            });
        }
    }
}

impl Receiver for AleReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !iq.is_empty() {
            self.level = level_db(iq);
        }
        let mut aud = std::mem::take(&mut self.aud);
        for chunk in iq.chunks(4096) {
            let c: Vec<Complex32> = chunk.iter().map(|v| crate::common::clean(*v)).collect();
            aud.clear();
            self.usb.process(&c, &mut aud);
            self.audio(&aud);
        }
        self.aud = aud;
        self.flush_out(out);
    }
    fn status(&self) -> RxStatus {
        let mut text = if self.locked {
            "ALE: receiving words".to_string()
        } else {
            "ALE: listening".to_string()
        };
        text.push_str(&format!(
            ", {} words, {} calls, tuning {:+.0} Hz",
            self.words_ok, self.calls, self.afc
        ));
        RxStatus {
            locked: self.locked,
            level_db: self.level,
            snr_db: (self.words_ok > 0).then_some(self.last_snr),
            text,
            decodes: self.calls,
        }
    }
    fn reset(&mut self) {
        // after a retune: the calls and stations stay (as the C++)
        let events = std::mem::take(&mut self.events);
        let stations = std::mem::take(&mut self.stations);
        let nets = std::mem::take(&mut self.nets);
        let learned = std::mem::take(&mut self.learned_nets);
        let (dial, calls) = (self.dial_hz, self.calls);
        *self = AleReceiver::new();
        self.events = events;
        self.stations = stations;
        self.nets = nets;
        self.learned_nets = learned;
        self.dial_hz = dial;
        self.calls = calls;
    }
    fn set_tuning(&mut self, center: f64, offset: f64) {
        let d = center + offset;
        self.dial_hz = if d.is_finite() && d > 0.0 { d } else { 0.0 };
    }
}

// ---- Generator ----
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum GenKind {
    Sounding,
    Individual,
    Net,
    Group,
    Amd,
    AllCall,
}

#[derive(Clone, Debug)]
pub struct GenCall {
    pub kind: GenKind,
    pub from: String,
    pub to: String,
    /// Net: the members that answer; Group: the addresses called (THRU).
    pub members: Vec<String>,
    /// Amd: the message (ASCII-64).
    pub text: String,
    /// Sounding: TWS, else TIS.
    pub tws: bool,
    pub scan_words: usize,
    pub reps: usize,
    /// Individual / Amd: the called station answers and the caller acknowledges.
    pub answer: bool,
    pub lqa: bool,
}

impl GenCall {
    fn new(kind: GenKind) -> Self {
        GenCall {
            kind,
            from: "LY2ABC".into(),
            to: "OH2XYZ".into(),
            members: vec![],
            text: String::new(),
            tws: true,
            scan_words: 6,
            reps: 4,
            answer: false,
            lqa: false,
        }
    }
}

fn add_words(v: &mut Vec<u32>, w: &[u32], times: usize) {
    for _ in 0..times {
        v.extend_from_slice(w);
    }
}

/// The transmissions of one call (the call, then its answers), as words.
pub fn call_words(c: &GenCall) -> Vec<Vec<u32>> {
    let mut out = Vec::new();
    let mut w = Vec::new();
    match c.kind {
        GenKind::Sounding => {
            add_words(
                &mut w,
                &address_words(if c.tws { TWS } else { TIS }, &c.from),
                c.reps,
            );
            out.push(w);
        }
        GenKind::Individual | GenKind::Amd | GenKind::AllCall | GenKind::Net => {
            let to = if c.kind == GenKind::AllCall {
                "@?@"
            } else {
                c.to.as_str()
            };
            add_words(&mut w, &address_words(TO, to), c.scan_words);
            if c.lqa {
                w.push(lqa_word(2, 24, 1));
            }
            if c.kind == GenKind::Amd {
                add_words(&mut w, &amd_words(&c.text), 1);
            }
            add_words(
                &mut w,
                &address_words(if c.kind == GenKind::AllCall { TWS } else { TIS }, &c.from),
                1,
            );
            out.push(w);
            if c.kind == GenKind::Net {
                for m in &c.members {
                    let mut r = Vec::new();
                    add_words(&mut r, &address_words(TO, &c.from), 2);
                    add_words(&mut r, &address_words(TIS, m), 1);
                    out.push(r);
                }
                let mut k = Vec::new();
                add_words(&mut k, &address_words(TO, &c.to), 2);
                add_words(&mut k, &address_words(TWS, &c.from), 1);
                out.push(k);
            } else if c.answer {
                let (mut r, mut k) = (Vec::new(), Vec::new());
                add_words(&mut r, &address_words(TO, &c.from), 2);
                if c.lqa {
                    r.push(lqa_word(1, 26, 0));
                }
                add_words(&mut r, &address_words(TIS, &c.to), 1);
                out.push(r);
                add_words(&mut k, &address_words(TO, &c.to), 2);
                add_words(&mut k, &address_words(TWS, &c.from), 1);
                out.push(k);
            }
        }
        GenKind::Group => {
            for _ in 0..(c.scan_words / 2).max(1) {
                for m in &c.members {
                    add_words(&mut w, &address_words(THRU, m), 1);
                }
            }
            add_words(&mut w, &address_words(TIS, &c.from), 1);
            out.push(w);
        }
    }
    out
}

/// The test calls: a sounding, an individual call (answered, acknowledged, with LQA), a net call, an AMD message, a
/// group call and a sounding with a long address.
pub fn test_calls() -> Vec<GenCall> {
    let mut v = vec![GenCall::new(GenKind::Sounding)];
    let mut c = GenCall::new(GenKind::Individual);
    c.answer = true;
    c.lqa = true;
    v.push(c);
    let mut c = GenCall::new(GenKind::Net);
    c.from = "K1ABC".into();
    c.to = "HFN".into();
    c.members = vec!["W2XYZ".into(), "VE3ABC".into()];
    v.push(c);
    let mut c = GenCall::new(GenKind::Amd);
    c.from = "G4XYZ".into();
    c.to = "LY2ABC".into();
    c.text = "QSY 14109 USB PSE".into();
    v.push(c);
    let mut c = GenCall::new(GenKind::Group);
    c.from = "EA1ABC".into();
    c.members = vec!["F5XYZ".into(), "I2ABC".into()];
    c.scan_words = 4;
    v.push(c);
    let mut c = GenCall::new(GenKind::Sounding);
    c.from = "DL5ABCDEF".into();
    c.tws = false;
    c.reps = 3;
    v.push(c);
    v
}

/// The calls as one burst of complex baseband at `rate` (the dial at 0 Hz): 8-FSK, continuous phase, 2 ms ramps,
/// `lead` s of silence first and `gap` s between transmissions.
pub fn burst(calls: &[GenCall], rate: f64, lead: f64, gap: f64) -> Vec<Complex32> {
    let mut o = vec![Complex32::default(); (lead * rate) as usize];
    let mut ph = 0.0f64;
    for call in calls {
        for words in call_words(call) {
            let mut bits = Vec::new();
            for w in words {
                bits.extend_from_slice(&word_bits(w));
            }
            let nsym = bits.len() / 3;
            let dur = nsym as f64 / BAUD;
            let n = (dur * rate).round() as usize;
            for i in 0..n {
                let t = i as f64 / rate;
                let sym = ((t * BAUD) as usize).min(nsym - 1);
                let tb = (bits[3 * sym] << 2) | (bits[3 * sym + 1] << 1) | bits[3 * sym + 2];
                let f = TONE0 + TONE_STEP * tone(tb as i32) as f64;
                ph = (ph + 2.0 * PI * f / rate) % (2.0 * PI);
                let edge = (t.min(dur - t) / 0.002).min(1.0);
                let a = 0.5 - 0.5 * (PI * edge).cos();
                o.push(Complex32::new((a * ph.cos()) as f32, (a * ph.sin()) as f32));
            }
            o.extend(std::iter::repeat_n(
                Complex32::default(),
                (gap * rate) as usize,
            ));
        }
    }
    o
}

pub struct AleGen(LoopGen);

impl AleGen {
    pub fn new(opt: &LoopOpt) -> Self {
        AleGen(LoopGen::new(burst(&test_calls(), opt.rate, 0.6, 1.2), opt))
    }
}

impl Generator for AleGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.generate(out);
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(AleReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(AleGen::new(&LoopOpt {
        rate: RATE,
        snr_db: Some(20.0),
        amp: 0.3,
        gap_sec: 3.0,
        ..LoopOpt::default()
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::{abuse, run};

    #[test]
    fn golay_corrects_three() {
        for d in [0u32, 1, 0x5A5, 0xFFF, 0x123] {
            let c = golay_encode(d);
            assert_eq!(golay_decode(c), (d, Some(0)));
            assert_eq!(golay_decode(c ^ 0x800001 ^ 0x40), (d, Some(3)));
        }
    }

    #[test]
    fn word_round_trip() {
        let w = make_word(TO, b'L', b'Y', b'2');
        let mut b = word_bits(w);
        b[5] ^= 1;
        b[60] ^= 1;
        let d = decode_bits(&b);
        assert!(d.ok);
        assert_eq!((d.typ, d.text().as_str(), d.vote_errs), (TO, "LY2", 2));
    }

    fn calls(snr: f64, cfo: f64, ppm: f64, block: usize) -> Vec<String> {
        let opt = LoopOpt {
            rate: RATE,
            snr_db: Some(snr),
            cfo_hz: cfo,
            ppm,
            amp: 0.3,
            gap_sec: 3.0,
            seed: 11,
        };
        let mut g = AleGen::new(&opt);
        let mut rx = AleReceiver::new();
        let r = run(&mut g, &mut rx, (60.0 * RATE) as usize, block);
        r.decodes.iter().map(|d| d.summary.clone()).collect()
    }

    const WANT: [&str; 11] = [
        "Sounding LY2ABC",
        "Individual LY2ABC -> OH2XYZ",
        "Response OH2XYZ -> LY2ABC",
        "Ack LY2ABC -> OH2XYZ",
        "Individual K1ABC -> HFN",
        "Net response W2XYZ -> K1ABC",
        "Net response VE3ABC -> K1ABC",
        "Net K1ABC -> HFN",
        "Individual G4XYZ -> LY2ABC  AMD: QSY 14109 USB PSE",
        "Group EA1ABC -> F5XYZ, I2ABC",
        "Sounding DL5ABCDEF",
    ];

    fn check(got: &[String]) {
        for w in WANT {
            assert!(got.iter().any(|g| g == w), "missing {w:?} in {got:#?}");
        }
    }

    #[test]
    fn decodes_test_calls() {
        let got = calls(10.0, 0.0, 0.0, 4096);
        check(&got);
    }

    #[test]
    fn low_snr_and_offsets() {
        for (snr, cfo, ppm) in [(0.0, 0.0, 0.0), (6.0, 150.0, 80.0), (6.0, -250.0, -80.0)] {
            check(&calls(snr, cfo, ppm, 4096));
        }
    }

    #[test]
    fn block_sizes() {
        let a = calls(8.0, 30.0, 0.0, 4096);
        assert!(a.len() >= 10);
        assert_eq!(a, calls(8.0, 30.0, 0.0, 37));
        assert_eq!(a, calls(8.0, 30.0, 0.0, 1));
    }

    #[test]
    fn bad_input() {
        abuse(&mut AleReceiver::new(), RATE);
    }
}
