// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Single-tone HF serial modems: MIL-STD-188-110A/C fixed-frequency serial tone (75 to 4800 bit/s) and STANAG 4285
//! (75 to 3600 bit/s), with the STANAG 5066 D_PDU framing that often rides on them (port of
//! core/src/hfutil/hfu_serial.cpp). Written from the published documents (MIL-STD-188-110C section 5.3.2; STANAG 4285
//! Annexes A and E; the D_PDU layout as read by Wireshark's packet-s5066dts.c). Nothing is decrypted.
//!
//! Input: complex baseband at 24 kHz with the 1800 Hz sub-carrier at +1800 Hz (upper sideband of the dial). It is mixed
//! down, root-raised-cosine filtered and taken at two samples a symbol (4800 Hz); a fractionally spaced decision
//! feedback equaliser follows the channel on the known symbols (preamble, probes, references). The work runs every
//! 50 ms of input, so the output does not depend on how the input is cut.

use crate::common::clean;
use onair_core::Complex32;
use std::collections::VecDeque;
use std::f64::consts::PI;

type C = Complex32;

pub const BASE_RATE: f64 = 24_000.0;
const CARRIER: f64 = 1800.0;
/// 24 kHz to 4800 Hz, two samples per symbol.
const DECIM: usize = 5;
/// Decimated samples between runs of the decoder.
const HOP: usize = 240;
const EOM: u32 = 0x4B65_A5B2;
const SOM: u32 = 0x0387_3C3C;

fn tribit(t: i32) -> C {
    let a = (t & 7) as f64 * PI / 4.0;
    C::new(a.cos() as f32, a.sin() as f32)
}

/// Root raised cosine at 24 kHz, 10 samples per symbol, roll-off 0.35, 12 symbols long, unit energy.
fn rrc() -> Vec<f32> {
    let (sps, half, b) = (10i32, 60i32, 0.35f64);
    let mut h = Vec::new();
    let mut e = 0.0;
    for i in -half..=half {
        let t = i as f64 / sps as f64;
        let v = if i == 0 {
            1.0 - b + 4.0 * b / PI
        } else if ((4.0 * b * t).abs() - 1.0).abs() < 1e-9 {
            b / 2f64.sqrt()
                * ((1.0 + 2.0 / PI) * (PI / (4.0 * b)).sin()
                    + (1.0 - 2.0 / PI) * (PI / (4.0 * b)).cos())
        } else {
            ((PI * t * (1.0 - b)).sin() + 4.0 * b * t * (PI * t * (1.0 + b)).cos())
                / (PI * t * (1.0 - 16.0 * b * b * t * t))
        };
        h.push(v);
        e += v * v;
    }
    h.iter().map(|v| (v / e.sqrt()) as f32).collect()
}

fn par(v: u32) -> u32 {
    v.count_ones() & 1
}

// ---- MIL-STD-188-110 tables ----
const SYNC_SCR: [i32; 32] = [
    7, 4, 3, 0, 5, 1, 5, 0, 2, 2, 1, 1, 5, 7, 4, 3, 5, 0, 2, 6, 2, 1, 6, 2, 0, 0, 5, 0, 5, 2, 6, 6,
];
const PRE: [[i32; 8]; 8] = [
    [0, 0, 0, 0, 0, 0, 0, 0],
    [0, 4, 0, 4, 0, 4, 0, 4],
    [0, 0, 4, 4, 0, 0, 4, 4],
    [0, 4, 4, 0, 0, 4, 4, 0],
    [0, 0, 0, 0, 4, 4, 4, 4],
    [0, 4, 0, 4, 4, 0, 4, 0],
    [0, 0, 4, 4, 4, 4, 0, 0],
    [0, 4, 4, 0, 4, 0, 0, 4],
];
const FIXED: [i32; 9] = [0, 1, 3, 0, 1, 3, 1, 2, 0];
fn pre_tribit(ch: i32, k: usize) -> i32 {
    PRE[(ch & 7) as usize][k & 7]
}
/// A 1 is put above the two-bit value (the worked example 23 -> 5, 5, 7).
fn count_sym(two: usize) -> i32 {
    4 + (two & 3) as i32
}

#[derive(Clone, Copy, Debug)]
struct Mil110Mode {
    bps: i32,
    d1s: i32,
    d2s: i32,
    d1l: i32,
    d2l: i32,
    bits_per_sym: usize,
    u: usize,
    k: usize,
    rep: usize,
}

const MIL: [Mil110Mode; 7] = [
    Mil110Mode {
        bps: 4800,
        d1s: 7,
        d2s: 6,
        d1l: -1,
        d2l: -1,
        bits_per_sym: 3,
        u: 32,
        k: 16,
        rep: 1,
    },
    Mil110Mode {
        bps: 2400,
        d1s: 6,
        d2s: 4,
        d1l: 4,
        d2l: 4,
        bits_per_sym: 3,
        u: 32,
        k: 16,
        rep: 1,
    },
    Mil110Mode {
        bps: 1200,
        d1s: 6,
        d2s: 5,
        d1l: 4,
        d2l: 5,
        bits_per_sym: 2,
        u: 20,
        k: 20,
        rep: 1,
    },
    Mil110Mode {
        bps: 600,
        d1s: 6,
        d2s: 6,
        d1l: 4,
        d2l: 6,
        bits_per_sym: 1,
        u: 20,
        k: 20,
        rep: 1,
    },
    Mil110Mode {
        bps: 300,
        d1s: 6,
        d2s: 7,
        d1l: 4,
        d2l: 7,
        bits_per_sym: 1,
        u: 20,
        k: 20,
        rep: 2,
    },
    Mil110Mode {
        bps: 150,
        d1s: 7,
        d2s: 4,
        d1l: 5,
        d2l: 4,
        bits_per_sym: 1,
        u: 20,
        k: 20,
        rep: 4,
    },
    Mil110Mode {
        bps: 75,
        d1s: 7,
        d2s: 5,
        d1l: 5,
        d2l: 5,
        bits_per_sym: 2,
        u: 32,
        k: 0,
        rep: 1,
    },
];

fn find_mode(d1: i32, d2: i32) -> Option<(Mil110Mode, bool)> {
    for m in MIL {
        if m.d1s == d1 && m.d2s == d2 {
            return Some((m, false));
        }
        if m.d1l == d1 && m.d2l == d2 {
            return Some((m, true));
        }
    }
    None
}

fn intl_dims(bps: i32, lng: bool) -> (usize, usize) {
    match bps {
        2400 => (40, if lng { 576 } else { 72 }),
        1200 => (40, if lng { 288 } else { 36 }),
        75 => (if lng { 20 } else { 10 }, if lng { 36 } else { 9 }),
        _ => (40, if lng { 144 } else { 18 }),
    }
}

/// Scrambler of the 110 data phase: 12 stages, x^12 + x^6 + x^4 + x + 1, eight shifts per symbol, period 160.
#[derive(Clone)]
struct Scr110 {
    r: u32,
    n: i32,
}
impl Scr110 {
    fn new() -> Self {
        Scr110 { r: 0xBAD, n: 0 }
    }
    fn next(&mut self) -> i32 {
        if self.n == 160 {
            self.r = 0xBAD;
            self.n = 0;
        }
        for _ in 0..8 {
            let fb = (self.r >> 11) & 1;
            self.r = ((self.r << 1) & 0xFFF) | fb;
            if fb != 0 {
                self.r ^= (1 << 1) | (1 << 4) | (1 << 6);
            }
        }
        self.n += 1;
        (self.r & 7) as i32
    }
}

// ---- STANAG 4285 ----
fn sync4285() -> Vec<i32> {
    let mut r: u32 = 0b11010;
    (0..80)
        .map(|_| {
            let s = (r & 1) as i32;
            let fb = (r ^ (r >> 2)) & 1;
            r = (r >> 1) | (fb << 4);
            s
        })
        .collect()
}
fn scr4285() -> Vec<i32> {
    let mut r: u32 = 0x1FF;
    (0..176)
        .map(|_| {
            let s = (r & 7) as i32;
            for _ in 0..3 {
                let fb = (r ^ (r >> 4)) & 1;
                r = (r >> 1) | (fb << 8);
            }
            s
        })
        .collect()
}
/// Data (true) or reference (false), of the 176 scrambled symbols: 32 data + 16 reference three times, then 32 data.
fn is_data4285(k: usize) -> bool {
    if k < 144 { k % 48 < 32 } else { true }
}
const K3BIT4285: [i32; 8] = [1, 0, 2, 3, 6, 7, 5, 4];

#[derive(Clone, Copy, Debug)]
struct Prof4285 {
    bps: i32,
    coded: bool,
    j: usize,
    rep: usize,
    phy_bits: usize,
    name: &'static str,
}

const P4285: [Prof4285; 15] = [
    Prof4285 {
        bps: 2400,
        coded: true,
        j: 4,
        rep: 1,
        phy_bits: 3,
        name: "2400 bit/s coded (8-PSK), short",
    },
    Prof4285 {
        bps: 1200,
        coded: true,
        j: 2,
        rep: 1,
        phy_bits: 2,
        name: "1200 bit/s coded (QPSK), short",
    },
    Prof4285 {
        bps: 600,
        coded: true,
        j: 1,
        rep: 1,
        phy_bits: 1,
        name: "600 bit/s coded, short",
    },
    Prof4285 {
        bps: 300,
        coded: true,
        j: 1,
        rep: 2,
        phy_bits: 1,
        name: "300 bit/s coded, short",
    },
    Prof4285 {
        bps: 150,
        coded: true,
        j: 1,
        rep: 4,
        phy_bits: 1,
        name: "150 bit/s coded, short",
    },
    Prof4285 {
        bps: 75,
        coded: true,
        j: 1,
        rep: 8,
        phy_bits: 1,
        name: "75 bit/s coded, short",
    },
    Prof4285 {
        bps: 3600,
        coded: false,
        j: 0,
        rep: 1,
        phy_bits: 3,
        name: "3600 bit/s uncoded",
    },
    Prof4285 {
        bps: 2400,
        coded: false,
        j: 0,
        rep: 1,
        phy_bits: 2,
        name: "2400 bit/s uncoded",
    },
    Prof4285 {
        bps: 1200,
        coded: false,
        j: 0,
        rep: 1,
        phy_bits: 1,
        name: "1200 bit/s uncoded",
    },
    Prof4285 {
        bps: 2400,
        coded: true,
        j: 48,
        rep: 1,
        phy_bits: 3,
        name: "2400 bit/s coded (8-PSK), long",
    },
    Prof4285 {
        bps: 1200,
        coded: true,
        j: 24,
        rep: 1,
        phy_bits: 2,
        name: "1200 bit/s coded (QPSK), long",
    },
    Prof4285 {
        bps: 600,
        coded: true,
        j: 12,
        rep: 1,
        phy_bits: 1,
        name: "600 bit/s coded, long",
    },
    Prof4285 {
        bps: 300,
        coded: true,
        j: 12,
        rep: 2,
        phy_bits: 1,
        name: "300 bit/s coded, long",
    },
    Prof4285 {
        bps: 150,
        coded: true,
        j: 12,
        rep: 4,
        phy_bits: 1,
        name: "150 bit/s coded, long",
    },
    Prof4285 {
        bps: 75,
        coded: true,
        j: 12,
        rep: 8,
        phy_bits: 1,
        name: "75 bit/s coded, long",
    },
];

/// The forced-profile choices: "auto", then the profiles by name.
pub fn profile_names_4285() -> Vec<&'static str> {
    let mut v = vec!["auto"];
    v.extend(P4285.iter().map(|p| p.name));
    v
}

/// Convolutional (de)interleaver of Annex E: 32 rows.
#[derive(Clone, Default)]
struct Delay4285 {
    rows: Vec<VecDeque<f32>>,
}
impl Delay4285 {
    fn new(j: usize) -> Self {
        Delay4285 {
            rows: (0..32)
                .map(|r| VecDeque::from(vec![0.0; j * (31 - r)]))
                .collect(),
        }
    }
    fn cycle(&mut self, inp: &[f32; 32], out: &mut [f32; 32]) {
        for r in 0..32 {
            let q = &mut self.rows[r];
            q.push_back(inp[r]);
            out[r] = q.pop_front().unwrap_or(0.0);
        }
    }
}

// ---- Viterbi: K = 7, rate 1/2 (133, 171 octal, T1 first), streaming. Soft values: positive favours 0. ----
#[derive(Clone)]
pub struct Viterbi {
    m: [f32; 64],
    dec: Vec<u64>,
    emitted: usize,
}

impl Default for Viterbi {
    fn default() -> Self {
        Viterbi {
            m: [0.0; 64],
            dec: Vec::new(),
            emitted: 0,
        }
    }
}

impl Viterbi {
    pub fn push(&mut self, a: f32, b: f32) {
        let (a, b) = (
            if a.is_finite() {
                a.clamp(-1e6, 1e6)
            } else {
                0.0
            },
            if b.is_finite() {
                b.clamp(-1e6, 1e6)
            } else {
                0.0
            },
        );
        let mut n = [-1e30f32; 64];
        let mut d = 0u64;
        for s in 0..64u32 {
            for bit in 0..2u32 {
                let reg = (bit << 6) | s;
                let t1 = par(reg & 0b1011011);
                let t2 = par(reg & 0b1111001);
                let add = (if t1 != 0 { -a } else { a }) + (if t2 != 0 { -b } else { b });
                let v = self.m[s as usize] + add;
                let ns = (reg >> 1) as usize;
                if v > n[ns] {
                    n[ns] = v;
                    if s & 1 != 0 {
                        d |= 1 << ns;
                    } else {
                        d &= !(1 << ns);
                    }
                }
            }
        }
        let best = n.iter().cloned().fold(-1e30f32, f32::max);
        for i in 0..64 {
            self.m[i] = n[i] - best;
        }
        self.dec.push(d);
    }

    fn best_state(&self) -> usize {
        let mut b = 0;
        for i in 1..64 {
            if self.m[i] > self.m[b] {
                b = i;
            }
        }
        b
    }

    fn trace(&mut self, keep: usize, out: &mut Vec<u8>) {
        let end = self.dec.len();
        let mut tmp = vec![0u8; end - self.emitted];
        let mut s = self.best_state();
        for step in (self.emitted + 1..=end).rev() {
            tmp[step - 1 - self.emitted] = ((s >> 5) & 1) as u8;
            let bit0 = ((self.dec[step - 1] >> s) & 1) as usize;
            s = ((s << 1) & 63) | bit0;
        }
        out.extend_from_slice(&tmp[..keep]);
        self.emitted += keep;
    }

    /// The bits that are decided (decision depth 96 steps).
    pub fn take(&mut self, out: &mut Vec<u8>) {
        while self.dec.len() - self.emitted > 96 + 48 {
            self.trace(48, out);
            if self.emitted > 4096 {
                self.dec.drain(..self.emitted);
                self.emitted = 0;
            }
        }
    }

    /// Everything left, from the best end state.
    pub fn flush(&mut self, out: &mut Vec<u8>) {
        if self.dec.len() > self.emitted {
            let n = self.dec.len() - self.emitted;
            self.trace(n, out);
        }
    }
}

#[derive(Clone, Copy, Default)]
struct Enc(u32);
impl Enc {
    fn bit(&mut self, b: u8) -> (u8, u8) {
        self.0 = (self.0 >> 1) | ((b as u32) << 6);
        (par(self.0 & 0b1011011) as u8, par(self.0 & 0b1111001) as u8)
    }
}

// ---- STANAG 5066 D_PDU ----
#[derive(Clone, Debug, PartialEq)]
pub struct D5066 {
    pub typ: i32,
    pub type_name: &'static str,
    pub eot: i32,
    pub src: String,
    pub dst: String,
    pub header_bytes: usize,
    pub payload: usize,
    pub data_crc_ok: bool,
    /// The first bytes of a C_PDU segment, hex.
    pub hex: String,
}

pub fn d5066_type_name(t: i32) -> &'static str {
    match t {
        0 => "DATA_ONLY",
        1 => "ACK_ONLY",
        2 => "DATA_ACK",
        3 => "RESET_WIN_RESYNC",
        4 => "EXP_DATA_ONLY",
        5 => "EXP_ACK_ONLY",
        6 => "MANAGEMENT",
        7 => "NON_ARQ_DATA",
        8 => "EXP_NON_ARQ_DATA",
        15 => "WARNING",
        _ => "reserved",
    }
}

pub fn crc5066_header(p: &[u8]) -> u16 {
    let mut c: u16 = 0;
    for &b in p {
        c ^= b as u16;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0x9299
            } else {
                c >> 1
            };
        }
    }
    c
}

pub fn crc5066_data(p: &[u8]) -> u32 {
    let mut c: u32 = 0;
    for &b in p {
        c ^= b as u32;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0xF3A4_E550
            } else {
                c >> 1
            };
        }
    }
    c
}

/// Finds D_PDUs in a stream of bits (each byte sent least significant bit first).
#[derive(Default, Clone)]
pub struct Parser5066 {
    buf: Vec<u8>,
    window: u32,
    want: i32,
    started: bool,
}

impl Parser5066 {
    pub fn push_bit(&mut self, b: u8, out: &mut Vec<D5066>) {
        self.window = (self.window >> 1) | (((b & 1) as u32) << 15);
        if !self.started {
            self.want = -1;
            self.started = true;
        }
        if self.want < 0 {
            if self.window & 0xFFFF == 0xEB90 {
                self.want = 8;
                self.buf.clear();
                self.buf.extend_from_slice(&[0x90, 0xEB]);
            }
            return;
        }
        self.want -= 1;
        if self.want == 0 {
            self.buf.push(((self.window >> 8) & 0xFF) as u8);
            self.want = 8;
            if self.buf.len() > 1200 {
                self.buf.clear();
                self.want = -1;
                return;
            }
            self.try_parse(out);
        }
    }

    fn try_parse(&mut self, out: &mut Vec<D5066>) {
        let b = &self.buf;
        if b.len() < 6 {
            return;
        }
        let hs = (b[5] & 0x1F) as usize;
        let asz = (b[5] >> 5) as usize;
        let hdr_end = hs + asz + 2;
        if hs < 4 {
            self.want = -1;
            return;
        }
        if hdr_end > b.len() {
            return;
        }
        let c = crc5066_header(&b[2..hs + asz]);
        let got = b[hs + asz] as u16 | ((b[hs + asz + 1] as u16) << 8);
        if c != got {
            self.want = -1;
            self.buf.clear();
            return;
        }
        let typ = (b[2] >> 4) as i32;
        let addr = crate::common::hex(&b[6..6 + asz]);
        let half = addr.len() / 2;
        let mut seg = 0usize;
        if matches!(typ, 0 | 2 | 4 | 7 | 8) {
            if 6 + asz + 1 >= b.len() {
                return;
            }
            seg = (((b[6 + asz] & 3) as usize) << 8) | b[7 + asz] as usize;
        }
        let total = hdr_end + if seg > 0 { seg + 4 } else { 0 };
        if b.len() < total {
            return;
        }
        let mut d = D5066 {
            typ,
            type_name: d5066_type_name(typ),
            eot: b[4] as i32,
            src: addr[half..].to_string(),
            dst: addr[..half].to_string(),
            header_bytes: hdr_end,
            payload: seg,
            data_crc_ok: false,
            hex: String::new(),
        };
        if seg > 0 {
            let p = &b[hdr_end..hdr_end + seg];
            let got32 = u32::from_le_bytes([
                b[hdr_end + seg],
                b[hdr_end + seg + 1],
                b[hdr_end + seg + 2],
                b[hdr_end + seg + 3],
            ]);
            d.data_crc_ok = crc5066_data(p) == got32;
            d.hex = crate::common::hex(&p[..seg.min(32)]);
        }
        out.push(d);
        self.want = -1;
        self.buf.clear();
    }
}

/// Payload bytes as a STANAG 5066 NON_ARQ_DATA D_PDU (for tests).
pub fn make_5066_non_arq(payload: &[u8], src: u16, dst: u16) -> Vec<u8> {
    let (asz, hs) = (4usize, 12usize);
    let mut o = vec![0x90, 0xEB, 7 << 4, 0, 60, ((asz << 5) | hs) as u8];
    o.extend_from_slice(&[(dst >> 8) as u8, dst as u8, (src >> 8) as u8, src as u8]);
    let seg = payload.len().min(1023);
    o.push(((seg >> 8) & 3) as u8);
    o.push(seg as u8);
    while o.len() < hs + asz {
        o.push(0);
    }
    let c = crc5066_header(&o[2..hs + asz]);
    o.push(c as u8);
    o.push((c >> 8) as u8);
    o.extend_from_slice(&payload[..seg]);
    o.extend_from_slice(&crc5066_data(&payload[..seg]).to_le_bytes());
    o
}

// ---- Generator ----
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SerialStd {
    Mil110,
    Stanag4285,
}

#[derive(Clone, Debug)]
pub struct SerialGenCfg {
    pub std: SerialStd,
    /// 110: 75 .. 4800; 4285: 75 .. 3600 (see `coded`).
    pub bps: i32,
    pub long_intl: bool,
    /// 4285 only: false = the uncoded 1200 / 2400 / 3600 formats.
    pub coded: bool,
    pub lead_sec: f64,
    pub tail_sec: f64,
}

impl SerialGenCfg {
    pub fn new(std: SerialStd, bps: i32) -> Self {
        SerialGenCfg {
            std,
            bps,
            long_intl: false,
            coded: true,
            lead_sec: 0.05,
            tail_sec: 0.05,
        }
    }
}

fn bits_to_sym110(ch: &[u8], m: &Mil110Mode) -> Vec<i32> {
    const G8: [i32; 8] = [0, 1, 3, 2, 7, 6, 4, 5];
    const G4: [i32; 4] = [0, 1, 3, 2];
    ch.chunks_exact(m.bits_per_sym)
        .map(|c| match m.bits_per_sym {
            3 => G8[(c[0] * 4 + c[1] * 2 + c[2]) as usize],
            2 => G4[(c[0] * 2 + c[1]) as usize] * 2,
            _ => c[0] as i32 * 4,
        })
        .collect()
}

/// 75 bit/s: channel symbol (0 .. 3) to 32 tribits, normal or exceptional set.
fn sym75(val: usize, excep: bool) -> [i32; 32] {
    const N: [[i32; 4]; 4] = [[0, 0, 0, 0], [0, 4, 0, 4], [0, 0, 4, 4], [0, 4, 4, 0]];
    const E: [[i32; 8]; 4] = [
        [0, 0, 0, 0, 4, 4, 4, 4],
        [0, 4, 0, 4, 4, 0, 4, 0],
        [0, 0, 4, 4, 4, 4, 0, 0],
        [0, 4, 4, 0, 4, 0, 0, 4],
    ];
    let mut o = [0; 32];
    for (i, v) in o.iter_mut().enumerate() {
        *v = if excep {
            E[val & 3][i & 7]
        } else {
            N[val & 3][i & 3]
        };
    }
    o
}

fn interleave_110(coded: &[u8], rows: usize, cols: usize, bps: i32) -> Vec<u8> {
    let block = rows * cols;
    let (row_step, col_dec) = if bps == 75 { (7, 7) } else { (9, 17) };
    let mut ch = vec![0u8; coded.len()];
    for b in 0..coded.len() / block {
        let mut mat = vec![0u8; block];
        let (mut row, mut col, mut cnt) = (0, 0, 0);
        for i in 0..block {
            mat[row * cols + col] = coded[b * block + i];
            row = (row + row_step) % rows;
            cnt += 1;
            if cnt == rows {
                cnt = 0;
                row = 0;
                col += 1;
            }
        }
        let (mut row, mut col, mut col_start) = (0, 0, 0);
        for i in 0..block {
            ch[b * block + i] = mat[row * cols + col];
            row += 1;
            col = (col + cols - (col_dec % cols)) % cols;
            if row == rows {
                row = 0;
                col_start += 1;
                col = col_start % cols;
            }
        }
    }
    ch
}

fn deinterleave_110(soft: &[f32], rows: usize, cols: usize, bps: i32) -> Vec<f32> {
    let block = rows * cols;
    let (row_step, col_dec) = if bps == 75 { (7, 7) } else { (9, 17) };
    let mut mat = vec![0f32; block];
    let (mut row, mut col, mut col_start) = (0, 0, 0);
    for &v in soft.iter().take(block) {
        mat[row * cols + col] = v;
        row += 1;
        col = (col + cols - (col_dec % cols)) % cols;
        if row == rows {
            row = 0;
            col_start += 1;
            col = col_start % cols;
        }
    }
    let mut coded = vec![0f32; block];
    let (mut row, mut col, mut cnt) = (0, 0, 0);
    for c in coded.iter_mut() {
        *c = mat[row * cols + col];
        row = (row + row_step) % rows;
        cnt += 1;
        if cnt == rows {
            cnt = 0;
            row = 0;
            col += 1;
        }
    }
    coded
}

/// The 15 x 32 symbol preamble segments of a 110 transmission, `count` down to 0.
fn preamble110(d1: i32, d2: i32, segs: usize) -> Vec<i32> {
    let mut syms = Vec::new();
    for s in (0..segs).rev() {
        let seq = [
            0,
            1,
            3,
            0,
            1,
            3,
            1,
            2,
            0,
            d1,
            d2,
            count_sym(s >> 4),
            count_sym(s >> 2),
            count_sym(s),
            0,
        ];
        let mut idx = 0;
        for &q in &seq {
            for k in 0..32 {
                syms.push((pre_tribit(q, k) + SYNC_SCR[idx % 32]) % 8);
                idx += 1;
            }
        }
    }
    syms
}

/// A test transmission (24 kHz complex, no noise; nothing is transmitted).
pub fn gen_serial(c: &SerialGenCfg, data_bits: &[u8]) -> Vec<C> {
    let mut syms: Vec<i32> = Vec::new();
    if c.std == SerialStd::Mil110 {
        let Some(m) = MIL.iter().find(|m| m.bps == c.bps).copied() else {
            return Vec::new();
        };
        let long = c.long_intl && c.bps != 4800;
        let mut bits = data_bits.to_vec();
        for i in (0..32).rev() {
            bits.push(((EOM >> i) & 1) as u8);
        }
        bits.extend(std::iter::repeat_n(0, 144));
        let mut coded = Vec::new();
        if c.bps == 4800 {
            coded = bits;
        } else {
            let mut e = Enc::default();
            for &b in &bits {
                let (t1, t2) = e.bit(b);
                for _ in 0..m.rep {
                    coded.push(t1);
                    coded.push(t2);
                }
            }
        }
        let ch = if c.bps != 4800 {
            let (rows, cols) = intl_dims(c.bps, long);
            while coded.len() % (rows * cols) != 0 {
                coded.push(0);
            }
            interleave_110(&coded, rows, cols, c.bps)
        } else {
            coded
        };
        let (d1, d2) = if long { (m.d1l, m.d2l) } else { (m.d1s, m.d2s) };
        syms = preamble110(d1, d2, if long { 24 } else { 3 });
        let mut scr = Scr110::new();
        let ch_syms = bits_to_sym110(&ch, &m);
        if c.bps == 75 {
            let excep_every = if long { 360 } else { 45 };
            for (i, &v) in ch_syms.iter().enumerate() {
                let t = sym75((v / 2) as usize, (i + 1) % excep_every == 0);
                for tk in t {
                    syms.push((tk + scr.next()) % 8);
                }
            }
        } else {
            let cyc = m.u + m.k;
            let block_syms = if long { 11520 } else { 1440 };
            let cyc_per_block = block_syms / cyc;
            let mut pos = 0;
            let mut cyc_idx = 0;
            while pos < ch_syms.len() {
                for _ in 0..m.u {
                    let v = ch_syms.get(pos).copied().unwrap_or(0);
                    pos += 1;
                    syms.push((v + scr.next()) % 8);
                }
                let from_end = cyc_per_block - 1 - cyc_idx % cyc_per_block;
                let pat = if from_end == 1 {
                    d1
                } else if from_end == 0 {
                    d2
                } else {
                    -1
                };
                for k in 0..m.k {
                    let v = if pat >= 0 && k < 16 {
                        pre_tribit(pat, k)
                    } else {
                        0
                    };
                    syms.push((v + scr.next()) % 8);
                }
                cyc_idx += 1;
            }
        }
    } else {
        let sy = sync4285();
        let scr = scr4285();
        let Some(p) = P4285
            .iter()
            .find(|q| {
                q.bps == c.bps && q.coded == c.coded && (!c.coded || (q.j >= 12) == c.long_intl)
            })
            .copied()
        else {
            return Vec::new();
        };
        let mut msg: Vec<u8> = Vec::new();
        if c.coded {
            for i in (0..32).rev() {
                msg.push(((SOM >> i) & 1) as u8);
            }
        }
        msg.extend_from_slice(data_bits);
        let tx = if c.coded {
            for i in (0..32).rev() {
                msg.push(((EOM >> i) & 1) as u8);
            }
            msg.extend(std::iter::repeat_n(0, 32 * 32 * p.j + 200));
            let mut e = Enc::default();
            let mut coded = Vec::new();
            for &b in &msg {
                let (t1, t2) = e.bit(b);
                for _ in 0..p.rep {
                    coded.push(t1);
                    coded.push(t2);
                }
            }
            while coded.len() % 32 != 0 {
                coded.push(0);
            }
            // each input bit n goes to row 9n mod 32, delayed j * row cycles
            let mut rows: Vec<VecDeque<u8>> = (0..32)
                .map(|r| VecDeque::from(vec![0u8; p.j * r]))
                .collect();
            let mut tx = Vec::new();
            for n in (0..coded.len()).step_by(32) {
                let mut cyc = [0u8; 32];
                for i in 0..32 {
                    let r = (i * 9) % 32;
                    rows[r].push_back(coded[n + i]);
                    cyc[r] = rows[r].pop_front().unwrap_or(0);
                }
                for (r, &v) in cyc.iter().enumerate() {
                    if p.phy_bits == 3 && r % 4 == 3 {
                        continue;
                    }
                    tx.push(v);
                }
            }
            tx
        } else {
            msg
        };
        let mut pos = 0;
        while pos < tx.len() {
            for &s in &sy {
                syms.push(s * 4);
            }
            for (k, &sc) in scr.iter().enumerate() {
                let mut v = 0;
                if is_data4285(k) {
                    let mut bit = || {
                        let b = tx.get(pos).copied().unwrap_or(0) as usize;
                        pos += 1;
                        b
                    };
                    v = match p.phy_bits {
                        1 => bit() as i32 * 4,
                        2 => {
                            let (b0, b1) = (bit(), bit());
                            [0, 2, 6, 4][b0 * 2 + b1]
                        }
                        _ => {
                            let (b0, b1, b2) = (bit(), bit(), bit());
                            K3BIT4285[b0 * 4 + b1 * 2 + b2]
                        }
                    };
                }
                syms.push((v + sc) % 8);
            }
        }
    }
    let h = rrc();
    let sps = 10;
    let mut bb = vec![C::default(); (c.lead_sec * BASE_RATE) as usize];
    let base = bb.len();
    bb.resize(base + syms.len() * sps + h.len(), C::default());
    for (k, &s) in syms.iter().enumerate() {
        let v = tribit(s);
        for (i, &hv) in h.iter().enumerate() {
            bb[base + k * sps + i] += v * hv;
        }
    }
    bb.extend(std::iter::repeat_n(
        C::default(),
        (c.tail_sec * BASE_RATE) as usize,
    ));
    let mut ph = 0.0f64;
    let step = 2.0 * PI * CARRIER / BASE_RATE;
    for v in bb.iter_mut() {
        *v *= C::new(ph.cos() as f32, ph.sin() as f32);
        ph = (ph + step) % (2.0 * PI);
    }
    bb
}

// ---- Receiver ----
/// What the receiver found since the last `take`.
#[derive(Default, Debug)]
pub struct SerialOut {
    /// Decoded user bits as text (printable characters, the rest as [XX]).
    pub text: String,
    pub events: Vec<String>,
    pub pdus: Vec<D5066>,
    /// Whole messages (start to end of message), as text.
    pub messages: Vec<(String, String)>,
}

#[derive(Clone, Debug, Default)]
pub struct SerialStatus {
    /// 0 searching, 1 signal found, 2 decoding.
    pub state: i32,
    pub cfo_hz: f64,
    pub snr_db: f64,
    pub mode: String,
    pub frames: u64,
    pub blocks: u64,
    pub bits_out: u64,
}

/// Bits to text, held back by 32 bits so that an end-of-message word never reaches the text.
#[derive(Default)]
struct BitText {
    hold: VecDeque<u8>,
    cur: u8,
    nbits: u32,
    msg: String,
    stopped: bool,
}

const NF: usize = 33;
const NB: usize = 12;

#[derive(Clone)]
struct Hyp {
    p: Prof4285,
    d: Delay4285,
    v: Viterbi,
    partial: Vec<f32>,
    reg: u32,
    som_seen: bool,
    rep: Vec<f32>,
    pend: VecDeque<(f32, f32)>,
    enc: u32,
    agree: f64,
    cmp: f64,
}

enum Pre {
    Fail,
    Wait,
    Ok,
}

pub struct SerialRx {
    std: SerialStd,
    force: i32,
    h: Vec<f32>,
    xfir: Vec<C>,
    xpos: usize,
    dcount: usize,
    ph: f64,
    x: Vec<C>,
    since_pump: usize,
    cursor: usize,
    st: SerialStatus,
    total_in: u64,
    // equaliser
    w: [C; NF],
    b: [C; NB],
    hist: [C; NB],
    eq_sigma2: f64,
    ph_eq: f64,
    nu: f64,
    // decode state: 0 search, 2 110 data, 3 4285 tracking
    mode: i32,
    pos: usize,
    cfo_rad: f64,
    cfo_phase: f64,
    // 110
    m: Mil110Mode,
    long_intl: bool,
    scr: Scr110,
    cyc_idx: usize,
    vit: Viterbi,
    d1: i32,
    d2: i32,
    soft_ch: Vec<f32>,
    eom_reg: u32,
    bad_blocks: i32,
    set_count: usize,
    eom_hit: bool,
    known288: Vec<C>,
    // 4285
    scr4: Vec<i32>,
    known80: Vec<C>,
    hyps: Vec<Hyp>,
    locked: i32,
    som_ever: bool,
    frame_missed: i32,
    // output
    p5066: Parser5066,
    bt: BitText,
    out: SerialOut,
}

impl SerialRx {
    pub fn new(std: SerialStd) -> Self {
        let sy = sync4285();
        let known80 = sy.iter().map(|&s| tribit(s * 4)).collect();
        let mut known288 = Vec::new();
        let mut idx = 0;
        for &q in &FIXED {
            for k in 0..32 {
                known288.push(tribit(pre_tribit(q, k) + SYNC_SCR[idx % 32]));
                idx += 1;
            }
        }
        let h = rrc();
        SerialRx {
            std,
            force: -1,
            xfir: vec![C::default(); h.len()],
            h,
            xpos: 0,
            dcount: 0,
            ph: 0.0,
            x: Vec::new(),
            since_pump: 0,
            cursor: 0,
            st: SerialStatus::default(),
            total_in: 0,
            w: [C::default(); NF],
            b: [C::default(); NB],
            hist: [C::default(); NB],
            eq_sigma2: 0.1,
            ph_eq: 0.0,
            nu: 0.0,
            mode: 0,
            pos: 0,
            cfo_rad: 0.0,
            cfo_phase: 0.0,
            m: MIL[3],
            long_intl: false,
            scr: Scr110::new(),
            cyc_idx: 0,
            vit: Viterbi::default(),
            d1: 0,
            d2: 0,
            soft_ch: Vec::new(),
            eom_reg: 0,
            bad_blocks: 0,
            set_count: 0,
            eom_hit: false,
            known288,
            scr4: scr4285(),
            known80,
            hyps: Vec::new(),
            locked: -1,
            som_ever: false,
            frame_missed: 0,
            p5066: Parser5066::default(),
            bt: BitText::default(),
            out: SerialOut::default(),
        }
    }

    pub fn reset(&mut self) {
        let (s, f) = (self.std, self.force);
        *self = SerialRx::new(s);
        self.force = f;
    }

    /// STANAG 4285 has no rate signalling: -1 tries every rate and interleaver and follows the one whose code fits;
    /// 0 .. 14: one of the profiles (`profile_names_4285` without "auto").
    pub fn force_profile(&mut self, p: i32) {
        self.force = if (0..15).contains(&p) { p } else { -1 };
        self.reset();
    }
    pub fn forced(&self) -> i32 {
        self.force
    }

    pub fn status(&self) -> &SerialStatus {
        &self.st
    }

    pub fn take(&mut self) -> SerialOut {
        std::mem::take(&mut self.out)
    }

    fn event(&mut self, s: String) {
        if self.out.events.len() < 200 {
            self.out.events.push(s);
        }
    }

    // ---- output of bits ----
    fn start_message(&mut self) {
        self.bt = BitText::default();
        self.p5066 = Parser5066::default();
    }

    fn emit_bit(&mut self, bit: u8) {
        self.st.bits_out += 1;
        if self.bt.stopped {
            return;
        }
        self.bt.hold.push_back(bit);
        if self.bt.hold.len() > 32 {
            let b = self.bt.hold.pop_front().unwrap_or(0);
            self.byte_bit(b);
        }
    }

    fn byte_bit(&mut self, b: u8) {
        let mut pdus = Vec::new();
        self.p5066.push_bit(b, &mut pdus);
        for d in pdus {
            if self.out.pdus.len() < 100 {
                self.out.pdus.push(d);
            }
        }
        self.bt.cur |= b << self.bt.nbits;
        self.bt.nbits += 1;
        if self.bt.nbits == 8 {
            let c = self.bt.cur;
            self.bt.cur = 0;
            self.bt.nbits = 0;
            let t = if (0x20..0x7F).contains(&c) || c == b'\n' || c == b'\r' {
                (c as char).to_string()
            } else {
                format!("[{c:02X}]")
            };
            if self.out.text.len() < 20000 {
                self.out.text.push_str(&t);
            }
            if self.bt.msg.len() < 4000 {
                self.bt.msg.push_str(&t);
            }
        }
    }

    /// End of message. `keep`: how many of the held bits are data (the rest is the end-of-message word); the
    /// message goes out as one item and the bits stop until the next start.
    fn end_message(&mut self, why: &str, keep: usize) {
        if self.bt.stopped {
            return;
        }
        let held: Vec<u8> = self.bt.hold.drain(..).collect();
        for b in held.into_iter().take(keep) {
            self.byte_bit(b);
        }
        self.bt.stopped = true;
        let m = std::mem::take(&mut self.bt.msg);
        if !m.is_empty() && self.out.messages.len() < 50 {
            self.out.messages.push((why.to_string(), m));
        }
    }

    // ---- equaliser ----
    fn eq_reset(&mut self) {
        self.w = [C::default(); NF];
        self.w[NF / 2] = C::new(1.0, 0.0);
        self.b = [C::default(); NB];
        self.hist = [C::default(); NB];
        self.ph_eq = 0.0;
        self.nu = 0.0;
    }

    fn eq_out(&self, p: usize, win: &mut [C; NF]) -> C {
        let mut out = C::default();
        let tp = self.cfo_phase + self.cfo_rad * (p as f64 - (NF / 2) as f64);
        let step = C::new(self.cfo_rad.cos() as f32, self.cfo_rad.sin() as f32).conj();
        let mut rot = C::new(tp.cos() as f32, tp.sin() as f32);
        for i in 0..NF {
            let idx = p + NF / 2 - i;
            win[i] = self.x[idx] * rot;
            rot *= step;
            out += self.w[i] * win[i];
        }
        out
    }

    /// One symbol through the equaliser at x[p]; trains on `known` when given and `update`.
    fn eq_step(&mut self, p: usize, known: Option<C>, update: bool) -> C {
        let mut win = [C::default(); NF];
        let mut y = self.eq_out(p, &mut win);
        for i in 0..NB {
            y -= self.b[i] * self.hist[i];
        }
        let rot = C::new(self.ph_eq.cos() as f32, -self.ph_eq.sin() as f32);
        let yr = y * rot;
        let dec = known.unwrap_or(yr);
        if update && known.is_some() {
            let e = (dec - yr) * rot.conj();
            let mut pw = 1e-6f64;
            for v in &win {
                pw += v.norm_sqr() as f64;
            }
            for v in &self.hist {
                pw += v.norm_sqr() as f64;
            }
            let mu = (0.25 / pw) as f32;
            for i in 0..NF {
                self.w[i] += e * win[i].conj() * mu;
            }
            for i in 0..NB {
                self.b[i] -= e * self.hist[i].conj() * mu;
            }
            let pe = (yr * dec.conj()).arg() as f64;
            self.nu = (self.nu + 0.0008 * pe).clamp(-0.02, 0.02);
            self.ph_eq += self.nu + 0.05 * pe;
            self.eq_sigma2 = 0.995 * self.eq_sigma2 + 0.005 * (dec - yr).norm_sqr() as f64;
        } else {
            self.ph_eq += self.nu;
        }
        self.ph_eq %= 2.0 * PI;
        // a non-finite equaliser (absurd input) starts over
        if !self
            .w
            .iter()
            .chain(self.b.iter())
            .all(|v| v.re.is_finite() && v.im.is_finite())
            || !self.eq_sigma2.is_finite()
        {
            self.eq_reset();
            self.eq_sigma2 = 0.1;
        }
        for i in (1..NB).rev() {
            self.hist[i] = self.hist[i - 1];
        }
        self.hist[0] = dec * rot.conj();
        yr
    }

    fn fits(&self, p: usize) -> bool {
        p > NF / 2 && p + NF / 2 + 2 < self.x.len()
    }

    // ---- 110: search ----
    fn corr110(&self, p: usize) -> (f64, f64) {
        const NBLK: usize = 36;
        let mut bl = [C::default(); NBLK];
        let (mut acc, mut en) = (0f64, 0f64);
        for (blk, blv) in bl.iter_mut().enumerate() {
            let mut s = C::default();
            for k in 0..8 {
                let v = self.x[p + 2 * (blk * 8 + k)];
                s += v * self.known288[blk * 8 + k].conj();
                en += v.norm_sqr() as f64;
            }
            *blv = s;
            acc += s.norm() as f64;
        }
        let mut d = C::default();
        for i in 0..NBLK - 1 {
            d += bl[i + 1] * bl[i].conj();
        }
        (acc / (en * 288.0 + 1e-18).sqrt(), d.arg() as f64 / 16.0)
    }

    fn search110(&mut self) -> bool {
        const SPAN: usize = 576;
        while self.cursor + SPAN + 80 < self.x.len() {
            let (m0, _) = self.corr110(self.cursor);
            if m0 > 0.55 {
                // the whole search window and the rest of the segment must be here (the same result for any block size)
                if self.cursor + 30 + SPAN + 80 >= self.x.len() {
                    return false;
                }
                let (mut best_p, mut best_m) = (self.cursor, m0);
                for i in 1..30 {
                    let (mi, _) = self.corr110(self.cursor + i);
                    if mi > best_m {
                        best_m = mi;
                        best_p = self.cursor + i;
                    }
                }
                if best_p + 960 + 80 > self.x.len() {
                    return false;
                }
                let (_, cfo) = self.corr110(best_p);
                match self.start_preamble(best_p, cfo) {
                    Pre::Ok => return true,
                    Pre::Wait => return false,
                    Pre::Fail => {
                        self.cursor = best_p + 960;
                        continue;
                    }
                }
            }
            self.cursor += 1;
        }
        false
    }

    fn train_known(&mut self, p: usize, syms: &[C]) -> bool {
        for (k, &r) in syms.iter().enumerate() {
            let c = p + 2 * k;
            if !self.fits(c) {
                return false;
            }
            self.eq_step(c, Some(r), true);
        }
        true
    }

    fn start_preamble(&mut self, p: usize, cfo: f64) -> Pre {
        self.cfo_rad = -cfo;
        self.cfo_phase = 0.0;
        self.eq_reset();
        let known = self.known288.clone();
        for _ in 0..4 {
            self.hist = [C::default(); NB];
            self.ph_eq = 0.0;
            self.nu = 0.0;
            if !self.train_known(p, &known) {
                return Pre::Fail;
            }
        }
        // the variable part: D1, D2, C1..C3
        let q0 = p + 2 * 288;
        let mut dec = [0i32; 6];
        for (sym, dv) in dec.iter_mut().enumerate() {
            let mut y = [C::default(); 32];
            for (k, yk) in y.iter_mut().enumerate() {
                let c = q0 + 2 * (32 * sym + k);
                if !self.fits(c) {
                    return Pre::Fail;
                }
                *yk = self.eq_step(c, None, false);
            }
            let (mut best, mut bi) = (-1e30f64, 0);
            for ch in 0..8 {
                let mut a = C::default();
                for (k, yk) in y.iter().enumerate() {
                    a += *yk
                        * tribit(pre_tribit(ch, k) + SYNC_SCR[(288 + 32 * sym + k) % 32]).conj();
                }
                if a.re as f64 > best {
                    best = a.re as f64;
                    bi = ch;
                }
            }
            *dv = bi;
        }
        let count = ((dec[2] & 3) * 16 + (dec[3] & 3) * 4 + (dec[4] & 3)) as usize;
        let Some((md, lng)) = find_mode(dec[0], dec[1]) else {
            return Pre::Fail;
        };
        if dec[2] < 4 || dec[3] < 4 || dec[4] < 4 {
            return Pre::Fail;
        }
        if count > 23 || (!lng && count > 2) {
            return Pre::Fail;
        }
        let after = p + 960 * (count + 1);
        if after + 2 * NF + 4 >= self.x.len() {
            // the rest of the preamble is not here yet: try again from the start later
            return Pre::Wait;
        }
        self.m = md;
        self.long_intl = lng;
        self.d1 = dec[0];
        self.d2 = dec[1];
        // refine the channel on what is left of the preamble (every symbol is now known)
        let mut pos = p + 2 * 288;
        for qq in 9..15 {
            let ch = match qq {
                9 => self.d1,
                10 => self.d2,
                14 => 0,
                _ => dec[qq - 9],
            };
            for k in 0..32 {
                let r = tribit(pre_tribit(ch, k) + SYNC_SCR[(qq * 32 + k) % 32]);
                self.eq_step(pos, Some(r), true);
                pos += 2;
            }
        }
        if count > 0 {
            let rest = preamble110(self.d1, self.d2, count);
            let known: Vec<C> = rest.iter().map(|&s| tribit(s)).collect();
            if !self.train_known(pos, &known) {
                return Pre::Fail;
            }
        }
        self.pos = after;
        self.begin_data();
        Pre::Ok
    }

    fn begin_data(&mut self) {
        let msg = format!(
            "{} bit/s, {} interleaver",
            self.m.bps,
            if self.m.bps == 4800 {
                "no"
            } else if self.long_intl {
                "long (4.8 s)"
            } else {
                "short (0.6 s)"
            }
        );
        self.event(format!("110 sync: {msg}"));
        self.st.mode = msg;
        self.st.state = 2;
        self.st.frames += 1;
        self.scr = Scr110::new();
        self.cyc_idx = 0;
        self.soft_ch.clear();
        self.vit = Viterbi::default();
        self.eom_reg = 0;
        self.bad_blocks = 0;
        self.set_count = 0;
        self.eom_hit = false;
        self.start_message();
        self.mode = 2;
    }

    fn deinterleave_and_decode(&mut self) {
        if self.m.bps == 4800 {
            let c = std::mem::take(&mut self.soft_ch);
            self.feed_viterbi(&c);
            return;
        }
        let (rows, cols) = intl_dims(self.m.bps, self.long_intl);
        let block = rows * cols;
        while self.soft_ch.len() >= block {
            let coded = deinterleave_110(&self.soft_ch[..block], rows, cols, self.m.bps);
            self.soft_ch.drain(..block);
            self.feed_viterbi(&coded);
            self.st.blocks += 1;
        }
    }

    fn feed_viterbi(&mut self, coded: &[f32]) {
        if self.m.bps == 4800 {
            for &v in coded {
                self.output_bit((v < 0.0) as u8);
            }
            return;
        }
        let rep = self.m.rep;
        for c in coded.chunks_exact(2 * rep) {
            let (mut a, mut b) = (0f32, 0f32);
            for r in 0..rep {
                a += c[2 * r];
                b += c[2 * r + 1];
            }
            self.vit.push(a, b);
        }
        let mut o = Vec::new();
        self.vit.take(&mut o);
        for b in o {
            self.output_bit(b);
        }
    }

    fn output_bit(&mut self, b: u8) {
        self.emit_bit(b);
        self.eom_reg = (self.eom_reg << 1) | b as u32;
        if self.eom_reg == EOM && !self.eom_hit {
            self.eom_hit = true;
            let k = self.bt.hold.len().saturating_sub(32);
            self.end_message("end of message", k);
        }
    }

    fn llr8(y: C, s2: f64, map: &[i32; 8]) -> [f32; 3] {
        let mut mx0 = [-1e30f64; 3];
        let mut mx1 = [-1e30f64; 3];
        for (b, &sym) in map.iter().enumerate() {
            let t = tribit(sym);
            let m1 = (y.re * t.re + y.im * t.im) as f64 / s2;
            for i in 0..3 {
                if (b >> (2 - i)) & 1 != 0 {
                    mx1[i] = mx1[i].max(m1);
                } else {
                    mx0[i] = mx0[i].max(m1);
                }
            }
        }
        [
            (mx0[0] - mx1[0]) as f32,
            (mx0[1] - mx1[1]) as f32,
            (mx0[2] - mx1[2]) as f32,
        ]
    }

    fn soft_for(phy_bits: usize, y: C, s2: f64, map8: &[i32; 8], ll: &mut Vec<f32>) {
        match phy_bits {
            1 => ll.push((y.re as f64 / s2) as f32),
            2 => {
                // symbols 0, 2, 6, 4 for dibit 00, 01, 10, 11
                let (re, im) = ((y.re as f64 / s2) as f32, (y.im as f64 / s2) as f32);
                let m = [re, im, -re, -im];
                ll.push(m[0].max(m[1]) - m[3].max(m[2]));
                ll.push(m[0].max(m[3]) - m[1].max(m[2]));
            }
            _ => ll.extend_from_slice(&Self::llr8(y, s2, map8)),
        }
    }

    fn data110(&mut self) {
        if self.m.bps == 75 {
            self.data75();
            return;
        }
        const G8: [i32; 8] = [0, 1, 3, 2, 7, 6, 4, 5];
        let m = self.m;
        let cyc = m.u + m.k;
        let block_syms = if self.long_intl { 11520 } else { 1440 };
        let cyc_per_block = block_syms / cyc;
        while self.pos + NF / 2 + 2 + 2 * cyc < self.x.len() {
            for _ in 0..m.u {
                let s = self.scr.next();
                let y = self.eq_step(self.pos, None, false) * tribit(s).conj();
                // decision-directed: the nearest allowed constellation point goes to the feedback
                let step_const = match m.bits_per_sym {
                    1 => 4,
                    2 => 2,
                    _ => 1,
                };
                let (mut nearest, mut bm) = (0, -1e30f32);
                for t in (0..8).step_by(step_const) {
                    let v = (y * tribit(t).conj()).re;
                    if v > bm {
                        bm = v;
                        nearest = t;
                    }
                }
                let rot = C::new(self.ph_eq.cos() as f32, self.ph_eq.sin() as f32);
                self.hist[0] = tribit(nearest + s) * rot;
                let s2 = self.eq_sigma2.max(0.005);
                let mut ll = Vec::with_capacity(3);
                Self::soft_for(m.bits_per_sym, y, s2, &G8, &mut ll);
                self.soft_ch.extend_from_slice(&ll);
                self.pos += 2;
            }
            let k_in_block = self.cyc_idx % cyc_per_block;
            let from_end = cyc_per_block - 1 - k_in_block;
            let pat = if from_end == 1 {
                self.d1
            } else if from_end == 0 {
                self.d2
            } else {
                -1
            };
            let mut err = 0f64;
            for k in 0..m.k {
                let s = self.scr.next();
                let v = if pat >= 0 && k < 16 {
                    pre_tribit(pat, k)
                } else {
                    0
                };
                let r = tribit(v + s);
                let y = self.eq_step(self.pos, Some(r), true);
                err += (y - r).norm_sqr() as f64;
                self.pos += 2;
            }
            self.cyc_idx += 1;
            if err / m.k.max(1) as f64 > 0.9 {
                self.bad_blocks += 1;
                if self.bad_blocks > 25 {
                    self.lost("signal lost (probes no longer fit)");
                    return;
                }
            } else {
                self.bad_blocks = 0;
            }
            if k_in_block == cyc_per_block - 1 || m.bps == 4800 {
                self.deinterleave_and_decode();
            }
            if self.eom_hit {
                self.eom_hit = false;
                self.event("end of message".into());
                self.finish110();
                return;
            }
        }
    }

    fn data75(&mut self) {
        let excep_every = if self.long_intl { 360 } else { 45 };
        while self.pos + NF / 2 + 2 + 64 < self.x.len() {
            let mut y = [C::default(); 32];
            let mut s = [0i32; 32];
            for k in 0..32 {
                s[k] = self.scr.next();
                y[k] = self.eq_step(self.pos, None, false) * tribit(s[k]).conj();
                self.pos += 2;
            }
            self.set_count += 1;
            let ex = self.set_count.is_multiple_of(excep_every);
            let mut e = [0f64; 4];
            for (v, ev) in e.iter_mut().enumerate() {
                let t = sym75(v, ex);
                let mut a = C::default();
                for k in 0..32 {
                    a += y[k] * tribit(t[k]).conj();
                }
                *ev = a.norm_sqr() as f64;
            }
            let mut b0 = 0;
            for v in 1..4 {
                if e[v] > e[b0] {
                    b0 = v;
                }
            }
            let t = sym75(b0, ex);
            self.hist[0] = tribit(t[31] + s[31]);
            // channel symbols: value v carries Gray bits (00, 01, 11, 10)
            const BITS_OF: [usize; 4] = [0, 1, 3, 2];
            for bit in 0..2 {
                let (mut m0, mut m1) = (-1e30f64, -1e30f64);
                for v in 0..4 {
                    let two = BITS_OF[v];
                    let bv = if bit == 0 { (two >> 1) & 1 } else { two & 1 };
                    if bv != 0 {
                        m1 = m1.max(e[v]);
                    } else {
                        m0 = m0.max(e[v]);
                    }
                }
                // scaled to the noise, as the other rates (the C++ used a fixed 1e-3)
                let s2 = self.eq_sigma2.max(0.005) * 32.0;
                self.soft_ch.push(((m0 - m1) / (32.0 * s2)) as f32);
            }
            if self.set_count.is_multiple_of(excep_every) {
                self.deinterleave_and_decode();
            }
            if self.eom_hit {
                self.eom_hit = false;
                self.event("end of message".into());
                self.finish110();
                return;
            }
        }
    }

    fn finish110(&mut self) {
        let mut o = Vec::new();
        self.vit.flush(&mut o);
        for b in o {
            self.output_bit(b);
        }
        self.end_message("end of message", 0);
        self.event("transmission ended".into());
        self.mode = 0;
        self.cursor = self.pos;
        self.st.state = 0;
    }

    fn lost(&mut self, why: &str) {
        self.event(why.into());
        if self.std == SerialStd::Mil110 {
            let mut o = Vec::new();
            self.vit.flush(&mut o);
            for b in o {
                self.output_bit(b);
            }
        }
        // the held bits are real data here
        self.end_message(why, 32);
        self.mode = 0;
        self.cursor = self.pos;
        self.st.state = 0;
    }

    // ---- 4285 ----
    fn corr4285(&self, p: usize) -> (f64, f64) {
        const NBLK: usize = 10;
        let mut bl = [C::default(); NBLK];
        let (mut acc, mut en) = (0f64, 0f64);
        for (blk, blv) in bl.iter_mut().enumerate() {
            let mut s = C::default();
            for k in 0..8 {
                let v = self.x[p + 2 * (blk * 8 + k)];
                s += v * self.known80[blk * 8 + k].conj();
                en += v.norm_sqr() as f64;
            }
            *blv = s;
            acc += s.norm() as f64;
        }
        let mut d = C::default();
        for i in 0..NBLK - 1 {
            d += bl[i + 1] * bl[i].conj();
        }
        (
            acc / (en * 8.0 + 1e-18).sqrt() / (NBLK as f64).sqrt(),
            d.arg() as f64 / 16.0,
        )
    }

    fn hyp_start(&mut self) {
        self.hyps.clear();
        for (i, p) in P4285.iter().enumerate() {
            if self.force >= 0 && i as i32 != self.force {
                continue;
            }
            self.hyps.push(Hyp {
                p: *p,
                d: if p.coded {
                    Delay4285::new(p.j)
                } else {
                    Delay4285::default()
                },
                v: Viterbi::default(),
                partial: Vec::new(),
                reg: 0,
                som_seen: false,
                rep: Vec::new(),
                pend: VecDeque::new(),
                enc: 0,
                agree: 0.0,
                cmp: 0.0,
            });
        }
        if self.force >= 0 && !self.hyps.is_empty() {
            self.locked = 0;
            self.st.mode = self.hyps[0].p.name.into();
            self.st.state = 2;
            self.start_message();
        }
    }

    fn push_hyp(&mut self, hi: usize, ll: &[f32]) {
        let is_locked = self.locked == hi as i32;
        let mut emit: Vec<u8> = Vec::new();
        let mut evs: Vec<String> = Vec::new();
        let mut lock_now = false;
        let mut eom = false;
        let mut som_blocks = 0;
        {
            let locked_any = self.locked >= 0;
            let h = &mut self.hyps[hi];
            if !h.p.coded {
                for &v in ll {
                    let b = (v < 0.0) as u8;
                    h.reg = (h.reg << 1) | b as u32;
                    if is_locked {
                        emit.push(b);
                    }
                }
            } else {
                let per_cycle = if h.p.phy_bits == 3 { 24 } else { 32 };
                for &v in ll {
                    h.partial.push(v);
                    if h.partial.len() < per_cycle {
                        continue;
                    }
                    let mut inp = [0f32; 32];
                    let mut idx = 0;
                    for (r, iv) in inp.iter_mut().enumerate() {
                        if h.p.phy_bits == 3 && r % 4 == 3 {
                            *iv = 0.0;
                        } else {
                            *iv = h.partial[idx];
                            idx += 1;
                        }
                    }
                    h.partial.clear();
                    let mut out = [0f32; 32];
                    h.d.cycle(&inp, &mut out);
                    // row order to coded bit order: bit n read from row 9n mod 32
                    for n in 0..32 {
                        h.rep.push(out[(n * 9) % 32]);
                    }
                    let rep = h.p.rep;
                    let mut used = 0;
                    while h.rep.len() - used >= 2 * rep {
                        let (mut a, mut b) = (0f32, 0f32);
                        for r in 0..rep {
                            a += h.rep[used + 2 * r];
                            b += h.rep[used + 2 * r + 1];
                        }
                        used += 2 * rep;
                        h.v.push(a, b);
                        if h.pend.len() < 100_000 {
                            h.pend.push_back((a, b));
                        }
                    }
                    h.rep.drain(..used);
                    let mut o = Vec::new();
                    h.v.take(&mut o);
                    for b2 in o {
                        if let Some(pr) = h.pend.pop_front() {
                            h.enc = (h.enc >> 1) | ((b2 as u32) << 6);
                            let t1 = par(h.enc & 0b1011011);
                            let t2 = par(h.enc & 0b1111001);
                            if pr.0 != 0.0 {
                                h.cmp += 1.0;
                                if (t1 == 0) == (pr.0 > 0.0) {
                                    h.agree += 1.0;
                                }
                            }
                            if pr.1 != 0.0 {
                                h.cmp += 1.0;
                                if (t2 == 0) == (pr.1 > 0.0) {
                                    h.agree += 1.0;
                                }
                            }
                            if h.cmp > 20000.0 {
                                h.cmp *= 0.5;
                                h.agree *= 0.5;
                            }
                        }
                        h.reg = (h.reg << 1) | b2 as u32;
                        if h.reg == SOM {
                            if !h.som_seen && !locked_any && !lock_now {
                                lock_now = true;
                                evs.push(format!("4285: {} (start of message found)", h.p.name));
                            }
                            h.som_seen = true;
                            som_blocks += 1;
                            continue;
                        }
                        if (is_locked || lock_now) && !eom {
                            if h.reg == EOM {
                                evs.push("4285: end of message".into());
                                h.som_seen = false;
                                eom = true;
                                break;
                            }
                            emit.push(b2);
                        }
                    }
                }
            }
        }
        if som_blocks > 0 {
            self.som_ever = true;
            self.st.blocks += som_blocks;
        }
        if lock_now {
            self.locked = hi as i32;
            self.st.mode = self.hyps[hi].p.name.into();
            self.st.state = 2;
            self.start_message();
            // the bits after the start-of-message word (none came before it in this cycle)
        }
        for e in evs {
            self.event(e);
        }
        for b in emit {
            self.emit_bit(b);
        }
        if eom {
            // the held bits: one data bit, then 31 bits of the end-of-message word
            let k = self.bt.hold.len().saturating_sub(31);
            self.end_message("end of message", k);
            self.som_ever = true;
            self.locked = -1;
        }
    }

    fn track4285(&mut self) {
        while self.pos + NF / 2 + 2 + 2 * 256 < self.x.len() {
            // refine the frame start with the sync (+/- 1 sample)
            let (mut best, mut bo) = (-1f64, 0i64);
            for o in -1i64..=1 {
                let p = (self.pos as i64 + o).max(0) as usize;
                let (c, _) = self.corr4285(p);
                if c > best {
                    best = c;
                    bo = o;
                }
            }
            if best < 0.35 {
                self.frame_missed += 1;
                if self.frame_missed > 8 {
                    self.lost("4285: sync lost");
                    self.locked = -1;
                    return;
                }
            } else {
                self.frame_missed = 0;
            }
            self.pos = (self.pos as i64 + bo).max(NF as i64) as usize;
            self.hist = [C::default(); NB];
            let known = self.known80.clone();
            for r in known {
                self.eq_step(self.pos, Some(r), true);
                self.pos += 2;
            }
            let mut y = [C::default(); 176];
            for (k, yk) in y.iter_mut().enumerate() {
                let r = tribit(self.scr4[k]);
                *yk = if is_data4285(k) {
                    self.eq_step(self.pos, None, false) * r.conj()
                } else {
                    self.eq_step(self.pos, Some(r), true) * r.conj()
                };
                self.pos += 2;
            }
            self.st.frames += 1;
            self.process_frame(&y);
        }
    }

    /// A transmission already running when we tune in has no start-of-message pattern: when one rate and interleaver
    /// gives a code that fits clearly better than every other, follow it.
    fn lock_without_som(&mut self) {
        if self.locked >= 0 || self.som_ever || self.force >= 0 || self.hyps.len() < 2 {
            return;
        }
        let (mut bi, mut best, mut second) = (-1i32, 0f64, 0f64);
        for (i, h) in self.hyps.iter().enumerate() {
            if !h.p.coded {
                continue;
            }
            if h.cmp < 3000.0 {
                return;
            }
            let g = h.agree / h.cmp;
            if g > best {
                second = best;
                best = g;
                bi = i as i32;
            } else if g > second {
                second = g;
            }
        }
        let (eb, es) = (1.0 - best, 1.0 - second);
        if bi < 0 || eb > 0.15 || es < 2.5 * eb + 0.03 {
            return;
        }
        self.locked = bi;
        self.st.mode = self.hyps[bi as usize].p.name.into();
        self.st.state = 2;
        self.start_message();
        let m = format!(
            "4285: {} (running transmission, no start of message seen)",
            self.st.mode
        );
        self.event(m);
    }

    fn process_frame(&mut self, y: &[C; 176]) {
        let (mut ll1, mut ll2, mut ll3) = (Vec::new(), Vec::new(), Vec::new());
        let s2 = self.eq_sigma2.max(0.01);
        for (k, &v) in y.iter().enumerate() {
            if !is_data4285(k) {
                continue;
            }
            Self::soft_for(1, v, s2, &K3BIT4285, &mut ll1);
            Self::soft_for(2, v, s2, &K3BIT4285, &mut ll2);
            Self::soft_for(3, v, s2, &K3BIT4285, &mut ll3);
        }
        for i in 0..self.hyps.len() {
            if self.locked >= 0 && i as i32 != self.locked {
                continue;
            }
            let ll = match self.hyps[i].p.phy_bits {
                1 => &ll1,
                2 => &ll2,
                _ => &ll3,
            };
            let ll = ll.clone();
            self.push_hyp(i, &ll);
        }
        self.lock_without_som();
    }

    fn search4285(&mut self) -> bool {
        const SPAN: usize = 160;
        while self.cursor + 2 * 256 + SPAN + 200 < self.x.len() {
            let (m0, _) = self.corr4285(self.cursor);
            if m0 > 0.6 {
                if self.cursor + 140 + SPAN + 200 >= self.x.len() {
                    return false;
                }
                // the sync sequence has period 31 symbols: take the true peak
                let (mut best_p, mut best_m) = (self.cursor, m0);
                for i in 1..140 {
                    let (mi, _) = self.corr4285(self.cursor + i);
                    if mi > best_m {
                        best_m = mi;
                        best_p = self.cursor + i;
                    }
                }
                if best_p + 512 + SPAN + 200 >= self.x.len() {
                    return false;
                }
                let (c2, _) = self.corr4285(best_p + 512);
                if c2 > 0.5 {
                    let (_, cfo) = self.corr4285(best_p);
                    self.cfo_rad = -cfo;
                    self.cfo_phase = 0.0;
                    self.eq_reset();
                    if best_p < NF / 2 + 1 {
                        // the first frame starts too close to the buffer's start: take the next one
                        self.cursor = best_p + 1;
                        continue;
                    }
                    let known = self.known80.clone();
                    for _ in 0..6 {
                        self.hist = [C::default(); NB];
                        self.ph_eq = 0.0;
                        self.nu = 0.0;
                        if !self.train_known(best_p, &known) {
                            return false;
                        }
                    }
                    self.pos = best_p;
                    self.mode = 3;
                    self.frame_missed = 0;
                    self.som_ever = false;
                    self.locked = -1;
                    self.hyp_start();
                    if self.force < 0 {
                        self.st.state = 1;
                        self.st.mode = "searching for the rate".into();
                    }
                    self.event("4285 frame sync".into());
                    return true;
                }
            }
            self.cursor += 1;
        }
        false
    }

    fn trim(&mut self) {
        let keep = self.cursor.min(self.pos).min(self.x.len());
        let keep = if self.mode == 0 {
            self.cursor.min(self.x.len())
        } else {
            keep
        };
        if keep > 96_000 {
            let drop = keep - 48_000;
            self.x.drain(..drop);
            self.cursor = self.cursor.saturating_sub(drop);
            self.pos = self.pos.saturating_sub(drop);
            // the frequency correction's phase goes on from where the samples are now
            self.cfo_phase = (self.cfo_phase + self.cfo_rad * drop as f64) % (2.0 * PI);
        }
        // a buffer that grows without a decoder using it (bounded memory)
        if self.x.len() > 400_000 {
            let drop = self.x.len() - 200_000;
            self.x.drain(..drop);
            self.cursor = self.cursor.saturating_sub(drop);
            self.pos = self.pos.saturating_sub(drop);
            self.cfo_phase = (self.cfo_phase + self.cfo_rad * drop as f64) % (2.0 * PI);
        }
    }

    fn pump(&mut self) {
        loop {
            if self.mode == 0 {
                let found = if self.std == SerialStd::Mil110 {
                    self.search110()
                } else {
                    self.search4285()
                };
                if !found {
                    self.trim();
                    return;
                }
            }
            if self.mode == 2 {
                self.data110();
                if self.mode == 2 {
                    self.trim();
                    return;
                }
            }
            if self.mode == 3 {
                self.track4285();
                if self.mode == 3 {
                    self.trim();
                    return;
                }
            }
        }
    }

    pub fn push(&mut self, inp: &[C]) {
        let step = 2.0 * PI * CARRIER / BASE_RATE;
        let nt = self.h.len();
        for &v in inp {
            let mix = C::new(self.ph.cos() as f32, -self.ph.sin() as f32);
            self.ph = (self.ph + step) % (2.0 * PI);
            self.xfir[self.xpos] = clean(v) * mix;
            self.xpos = (self.xpos + 1) % nt;
            self.dcount += 1;
            if self.dcount == DECIM {
                self.dcount = 0;
                let mut acc = C::default();
                let mut p = self.xpos;
                for k in 0..nt {
                    acc += self.xfir[p] * self.h[k];
                    p += 1;
                    if p == nt {
                        p = 0;
                    }
                }
                self.x.push(acc);
                self.since_pump += 1;
                if self.since_pump >= HOP {
                    self.since_pump = 0;
                    self.pump();
                }
            }
        }
        self.total_in += inp.len() as u64;
        self.st.cfo_hz = -self.cfo_rad * 4800.0 / (2.0 * PI);
        self.st.snr_db = 10.0 * (1.0 / self.eq_sigma2.max(1e-6)).log10();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn viterbi_round_trip() {
        let bits: Vec<u8> = (0..500).map(|i| ((i * 7 + i / 3) % 5 == 0) as u8).collect();
        let mut e = Enc::default();
        let mut v = Viterbi::default();
        let mut out = Vec::new();
        for (i, &b) in bits.iter().chain([0u8; 10].iter()).enumerate() {
            let (t1, t2) = e.bit(b);
            let a = if t1 == 0 { 1.0 } else { -1.0 };
            let c = if t2 == 0 { 1.0 } else { -1.0 };
            // two channel errors
            let a = if i == 50 || i == 200 { -a } else { a };
            v.push(a, c);
            v.take(&mut out);
        }
        v.flush(&mut out);
        assert_eq!(&out[..500], &bits[..]);
    }

    #[test]
    fn d5066_round_trip() {
        let pdu = make_5066_non_arq(b"HELLO 5066", 0x1234, 0x5678);
        let mut p = Parser5066::default();
        let mut out = Vec::new();
        for _ in 0..20 {
            p.push_bit(1, &mut out);
        }
        for &b in &pdu {
            for i in 0..8 {
                p.push_bit((b >> i) & 1, &mut out);
            }
        }
        assert_eq!(out.len(), 1, "{out:?}");
        let d = &out[0];
        assert_eq!(
            (d.type_name, d.payload, d.data_crc_ok),
            ("NON_ARQ_DATA", 10, true)
        );
        assert_eq!((d.src.as_str(), d.dst.as_str()), ("1234", "5678"));
    }

    #[test]
    fn interleaver_round_trip() {
        for (bps, lng) in [(2400, false), (600, true), (75, false)] {
            let (r, c) = intl_dims(bps, lng);
            let x: Vec<u8> = (0..r * c).map(|i| ((i * 31 + 7) % 3 == 0) as u8).collect();
            let y = interleave_110(&x, r, c, bps);
            let s: Vec<f32> = y.iter().map(|&b| b as f32).collect();
            let z = deinterleave_110(&s, r, c, bps);
            assert!(x.iter().zip(&z).all(|(&a, &b)| a as f32 == b));
        }
    }
}
