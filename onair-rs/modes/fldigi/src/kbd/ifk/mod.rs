// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! DominoEX and THOR (fldigi's src/dominoex and src/thor), after core/src/hfdig/hfdig_kbd_ifk.cpp.
//!   tones     18 tones fs * ds / symlen apart, one tone per symbol, centred on the audio frequency
//!   IFK+      each symbol moves the tone by 2 + the 4 bit symbol (modulo 18): only the steps matter, not the tuning
//!   DominoEX  the nibbles of the DominoEX varicode, no FEC
//!   THOR      IZ8BLY varicode, K = 7 (K = 15 for THOR 25x4 .. 100) convolutional code, 4 x 4 x depth interleaver
//!   receiver  sliding DFT bank over the tones and nine on each side at 3 or 5 sub-bin offsets, symbol clock from the peak
//!             sharpness at 16 hop phases, the tone step between decisions

use super::dsp::{Bank, ConvEnc, Interleaver, RateConv, Viterbi, decay_avg, fsk_soft_bits};
use super::mfsk::varidec;
use super::tables::{DOMINO_VARICODE, MFSK_VARICODE};
use super::{Engine, EngineOut, Family, KbdConfig, Modulator, TextFilter, TextSrc};
use std::f64::consts::PI;
use std::sync::OnceLock;

#[derive(Clone, Copy)]
struct IfkP {
    thor: bool,
    fs: usize,
    symlen: usize,
    ds: usize,
    depth: usize,
    k15: bool,
}

const fn p(thor: bool, fs: usize, symlen: usize, ds: usize, depth: usize, k15: bool) -> IfkP {
    IfkP {
        thor,
        fs,
        symlen,
        ds,
        depth,
        k15,
    }
}
const DOMINO: [IfkP; 6] = [
    p(false, 8000, 2048, 2, 0, false),
    p(false, 11025, 2048, 2, 0, false),
    p(false, 8000, 1024, 2, 0, false),
    p(false, 11025, 1024, 1, 0, false),
    p(false, 8000, 512, 1, 0, false),
    p(false, 11025, 512, 1, 0, false),
];
const THOR: [IfkP; 10] = [
    p(true, 8000, 2048, 2, 10, false),
    p(true, 11025, 2048, 2, 10, false),
    p(true, 8000, 1024, 2, 10, false),
    p(true, 11025, 1024, 1, 10, false),
    p(true, 8000, 512, 1, 10, false),
    p(true, 11025, 512, 1, 10, false),
    p(true, 8000, 320, 4, 50, true),
    p(true, 8000, 160, 1, 50, true),
    p(true, 8000, 160, 2, 50, true),
    p(true, 8000, 80, 1, 50, true),
];
const TONES: usize = 18;
const K7A: u32 = 0x6d;
const K7B: u32 = 0x4f;
const K15A: u32 = 0o44735;
const K15B: u32 = 0o63057;

fn params(c: &KbdConfig) -> IfkP {
    if c.family == Family::Thor {
        THOR[c.variant.min(9)]
    } else {
        DOMINO[c.variant.min(5)]
    }
}

fn code(p: &IfkP) -> (u32, u32, u32) {
    if p.k15 {
        (15, K15A, K15B)
    } else {
        (7, K7A, K7B)
    }
}

/// DominoEX: the nibbles of a character as one key (last nibble lowest), -1 when none.
fn domino_decode(key: u32) -> i32 {
    static TAB: OnceLock<Vec<i16>> = OnceLock::new();
    let t = TAB.get_or_init(|| {
        let mut t = vec![-1i16; 4096];
        for (c, n) in DOMINO_VARICODE.iter().enumerate() {
            let mut len = 1;
            while len < 3 && n[len] & 8 != 0 {
                len += 1;
            }
            let mut k = 0u32;
            for i in 0..len {
                k |= (n[len - 1 - i] as u32) << (4 * i);
            }
            t[k as usize] = c as i16;
        }
        t
    });
    if key < 4096 {
        t[key as usize] as i32
    } else {
        -1
    }
}

pub struct IfkMod {
    p: IfkP,
    enc: ConvEnc,
    inl: Interleaver,
    rs: Option<RateConv>,
    spacing: f64,
    f0: f64,
    ph: f64,
    bitsh: u32,
    bitstate: usize,
    prev_tone: usize,
    pending: Vec<f32>,
}

impl IfkMod {
    pub fn new(c: &KbdConfig, centre: f64) -> Self {
        let p = params(c);
        let (k, a, b) = code(&p);
        let spacing = (p.fs * p.ds) as f64 / p.symlen as f64;
        let mut m = IfkMod {
            p,
            enc: ConvEnc::new(k, a, b),
            inl: Interleaver::new(4, p.depth.max(1), true),
            rs: (p.fs != 8000).then(|| RateConv::new(p.fs as f64, 8000.0)),
            spacing,
            f0: centre - TONES as f64 * spacing / 2.0,
            ph: 0.0,
            bitsh: 0,
            bitstate: 0,
            prev_tone: 0,
            pending: Vec::new(),
        };
        if p.thor {
            let data = m.enc.encode(0);
            for _ in 0..1400 {
                for i in 0..2 {
                    m.bitsh = (m.bitsh << 1) | ((data >> i) & 1);
                    m.bitstate += 1;
                    if m.bitstate == 4 {
                        m.inl.bits(&mut m.bitsh);
                        m.bitstate = 0;
                        m.bitsh = 0;
                    }
                }
            }
            m.enc.reset();
            for _ in 0..16 {
                m.send_symbol(0);
            }
        }
        m.send_char(0);
        for c in [13, 2, 13] {
            m.send_char(c);
        }
        m
    }
    fn send_char(&mut self, c: u32) {
        let c = (c & 255) as usize;
        if !self.p.thor {
            let n = DOMINO_VARICODE[c];
            self.send_symbol(n[0] as usize);
            for &ni in &n[1..] {
                if ni & 8 != 0 {
                    self.send_symbol(ni as usize);
                } else {
                    break;
                }
            }
            return;
        }
        for b in MFSK_VARICODE[c].bytes() {
            let data = self.enc.encode((b - b'0') as u32);
            for i in 0..2 {
                self.bitsh = (self.bitsh << 1) | ((data >> i) & 1);
                self.bitstate += 1;
                if self.bitstate == 4 {
                    self.inl.bits(&mut self.bitsh);
                    self.send_symbol(self.bitsh as usize);
                    self.bitstate = 0;
                    self.bitsh = 0;
                }
            }
        }
    }
    fn send_symbol(&mut self, sym: usize) {
        self.prev_tone = (self.prev_tone + 2 + sym) % TONES;
        let w =
            2.0 * PI * (self.f0 + (self.prev_tone as f64 + 0.5) * self.spacing) / self.p.fs as f64;
        for _ in 0..self.p.symlen {
            self.pending.push(self.ph.cos() as f32);
            self.ph += w;
            if self.ph > 2.0 * PI {
                self.ph -= 2.0 * PI;
            }
        }
    }
}

impl Modulator for IfkMod {
    fn next(&mut self, out: &mut Vec<f32>, src: &mut TextSrc) {
        if self.pending.is_empty() {
            let c = src.next_char();
            self.send_char(c);
        }
        let v = std::mem::take(&mut self.pending);
        match self.rs.as_mut() {
            Some(r) => r.process(&v, out),
            None => out.extend_from_slice(&v),
        }
    }
}

const HOPS: usize = 16;
const EXTRA: usize = 9;
const LOCK_RATIO: f64 = 4.0;
const SOFT_GAIN: f64 = 32.0;
const SNR_CAP: f64 = 0.1;
const LOCK_CONF: i32 = 40;

pub struct IfkEngine {
    p: IfkP,
    st: EngineOut,
    spacing: f64,
    centre: f64,
    ratio: f64,
    paths: usize,
    hop: usize,
    m: usize,
    count: usize,
    prev_pos: i64,
    symcounter: u8,
    conf: i32,
    nib: usize,
    hop_idx: u64,
    next_dec: u64,
    rs: Option<RateConv>,
    tmp: Vec<f32>,
    ph: Vec<f32>,
    bank: Bank,
    inl: Interleaver,
    vit: Viterbi,
    pair: [u8; 2],
    symbuf: [u8; 4],
    shreg: u32,
    sig2: f64,
    amp2: f64,
    ref_pos: i64,
    tf: TextFilter,
}

mod engine;
