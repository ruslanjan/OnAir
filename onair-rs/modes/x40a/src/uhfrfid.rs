// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! UHF RFID, EPC Class-1 Gen-2 / ISO 18000-63 reader commands (port of `core/src/x40/x40_uhfrfid.cpp`). The reader sends
//! pulse-interval encoding: every symbol ends in a low pulse, data-0 is one Tari, data-1 1.5 to 2 Tari. A frame is a
//! delimiter, data-0, RTcal, for Query also TRcal, then the bits. Query, QueryRep, QueryAdjust, ACK, NAK, Select, Req_RN,
//! Read, Write, Kill, Lock and Access are named and their CRCs checked. The tag's backscatter reply is not decoded.

use crate::common::*;
use onair_core::{Generator, ModeId, Receiver};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("uhf_rfid");
pub const RATE: f64 = 2_000_000.0;

const WORK: f64 = 1.0e6;
const NAMES: [&str; 12] = [
    "Query",
    "QueryRep",
    "QueryAdjust",
    "ACK",
    "NAK",
    "Select",
    "Req_RN",
    "Read",
    "Write",
    "Kill",
    "Lock",
    "Access",
];

#[derive(Default)]
pub struct UhfDec {
    dec: Decimator,
    rate: f64,
    n: u64,
    y: f32,
    y_prev: f32,
    hi: f32,
    lo: f32,
    init: bool,
    low: bool,
    fall: f64,
    rise_last: f64,
    last_fall: f64,
    last_rise: f64,
    in_frame: bool,
    cw: bool,
    syms: Vec<f64>,
    ok: u64,
    bad: u64,
    tari: f64,
    rtcal: f64,
    trcal: f64,
    last_cmd: String,
    counts: [u64; 12],
}

fn crc16_ok(b: &[u8]) -> bool {
    let mut c: u16 = 0xFFFF;
    for &x in b {
        let f = ((c >> 15) & 1) as u8 ^ x;
        c <<= 1;
        if f != 0 {
            c ^= 0x1021;
        }
    }
    c == 0x1D0F
}

fn crc5_ok(b: &[u8]) -> bool {
    let mut c: u8 = 0x09;
    for &x in b {
        let f = ((c >> 4) & 1) ^ x;
        c = (c << 1) & 0x1F;
        if f != 0 {
            c ^= 0x09;
        }
    }
    c == 0
}

fn get(b: &[u8], o: usize, n: usize) -> u32 {
    b[o..o + n].iter().fold(0u32, |v, &x| v << 1 | x as u32)
}

/// An EBV pointer from bit `o`: (value, offset after it).
fn ebv(b: &[u8], mut o: usize) -> (usize, usize) {
    let (mut ptr, mut more, mut guard) = (0usize, true, 0);
    while more && o + 8 <= b.len() && guard < 3 {
        guard += 1;
        more = b[o] != 0;
        ptr = ptr << 7 | get(b, o + 1, 7) as usize;
        o += 8;
    }
    (ptr, o)
}

impl UhfDec {
    fn step(&mut self, e: f32, out: &mut Sink) {
        self.n += 1;
        let t = self.n as f64 / self.rate;
        self.y += 0.6 * (e - self.y);
        if !self.init {
            self.init = true;
            self.hi = self.y;
            self.lo = self.y;
        }
        let dh = 1.0 / (0.002 * self.rate) as f32;
        if self.y > self.hi {
            self.hi = self.y;
        } else {
            self.hi -= dh * (self.hi - self.y);
        }
        if self.y < self.lo {
            self.lo = self.y;
        } else {
            self.lo += 0.2 * dh * (self.y - self.lo);
        }
        let mid = 0.5 * (self.hi + self.lo);
        let span = self.hi - self.lo;
        if span > 0.3 * self.hi {
            self.cw = true;
        }
        let was_low = self.low;
        let yp = self.y_prev;
        self.y_prev = self.y;
        if span > 0.3 * self.hi.max(1e-9) {
            if self.y < mid - 0.1 * span {
                self.low = true;
            } else if self.y > mid + 0.1 * span {
                self.low = false;
            }
        } else {
            self.low = false;
        }
        // the middle crossing, interpolated between two samples
        if (yp >= mid) != (self.y >= mid) {
            let d = self.y - yp;
            let tc = if d.abs() > 1e-12 {
                t - (1.0 - ((mid - yp) / d) as f64) / self.rate
            } else {
                t
            };
            if self.y < mid {
                self.last_fall = tc;
            } else {
                self.last_rise = tc;
            }
        }
        if self.low && !was_low {
            self.fall = if self.last_fall > 0.0 {
                self.last_fall
            } else {
                t
            };
        }
        if !self.low && was_low {
            let r = if self.last_rise > self.fall {
                self.last_rise
            } else {
                t
            };
            self.rise(r);
        }
        if self.in_frame && t - self.rise_last > self.frame_gap() {
            self.end_frame(out);
        }
    }

    fn frame_gap(&self) -> f64 {
        if self.syms.len() >= 2 {
            3.5 * self.syms[1]
        } else {
            400e-6
        }
    }

    fn rise(&mut self, t: f64) {
        let pw = t - self.fall;
        if !self.in_frame {
            if pw > 9e-6 && pw < 17e-6 && t - self.rise_last > 40e-6 {
                self.in_frame = true;
                self.syms.clear();
            }
            self.rise_last = t;
            return;
        }
        let len = t - self.rise_last;
        self.rise_last = t;
        if !(2.5e-6..=3.5e-4).contains(&len) {
            self.in_frame = false;
            self.syms.clear();
            return;
        }
        self.syms.push(len);
        if self.syms.len() > 683 {
            self.in_frame = false;
            self.syms.clear();
        }
    }

    fn end_frame(&mut self, out: &mut Sink) {
        self.in_frame = false;
        let s = std::mem::take(&mut self.syms);
        if s.len() < 4 {
            return;
        }
        let (tari, rtcal) = (s[0], s[1]);
        if !(5.5e-6..=28e-6).contains(&tari) || rtcal < 2.35 * tari || rtcal > 3.2 * tari {
            return self.fail(out);
        }
        let mut i0 = 2;
        let mut trcal = 0.0;
        if s[2] > 1.05 * rtcal {
            trcal = s[2];
            i0 = 3;
            if trcal > 3.2 * rtcal {
                return self.fail(out);
            }
        }
        let piv = rtcal * 0.5;
        let mut b = Vec::with_capacity(s.len());
        for &v in &s[i0..] {
            let one = v > piv;
            let bad = if one {
                v < 1.35 * tari || v > 2.2 * tari
            } else {
                v < 0.85 * tari || v > 1.15 * tari
            };
            if bad {
                return self.fail(out);
            }
            b.push(one as u8);
        }
        self.tari = tari;
        self.rtcal = rtcal;
        if trcal > 0.0 {
            self.trcal = trcal;
        }
        self.classify(&b, trcal > 0.0, out);
    }

    fn fail(&mut self, out: &mut Sink) {
        self.bad += 1;
        out.bad();
    }

    fn emit(&mut self, idx: usize, id: String, text: String, out: &mut Sink) {
        self.counts[idx] += 1;
        self.ok += 1;
        self.last_cmd = NAMES[idx].into();
        out.good(0.0, 0.0);
        out.row(NAMES[idx], id, text, to_db(self.y * self.y));
    }

    fn classify(&mut self, b: &[u8], has_trcal: bool, out: &mut Sink) {
        const BK: [&str; 4] = ["Reserved", "EPC", "TID", "User"];
        let n = b.len();
        if n < 4 {
            return self.fail(out);
        }
        let c2 = get(b, 0, 2);
        if n == 4 && c2 == 0 {
            let s = get(b, 2, 2);
            return self.emit(
                1,
                format!("session {s}"),
                format!("QueryRep, session S{s}"),
                out,
            );
        }
        if n == 18 && c2 == 1 {
            let rn = get(b, 2, 16);
            return self.emit(
                3,
                format!("{rn:04X}"),
                format!("ACK of the tag random number RN16 {rn:04X}"),
                out,
            );
        }
        if n == 22 && get(b, 0, 4) == 8 && has_trcal {
            if !crc5_ok(b) {
                return self.fail(out);
            }
            let (dr, m, trext, sel, sess, tgt, q) = (
                b[4],
                get(b, 5, 2),
                b[7],
                get(b, 8, 2),
                get(b, 10, 2),
                b[12],
                get(b, 13, 4),
            );
            const MN: [&str; 4] = ["FM0", "Miller 2", "Miller 4", "Miller 8"];
            const SN: [&str; 4] = ["all", "all", "~SL", "SL"];
            return self.emit(
                0,
                format!("Q={q} S{sess}"),
                format!(
                    "Query: {} slots (Q={q}), session S{sess}, target {}, select {}, tag coding {}{}, DR {}",
                    1u32 << q,
                    if tgt != 0 { 'B' } else { 'A' },
                    SN[sel as usize],
                    MN[m as usize],
                    if trext != 0 { " with pilot tone" } else { "" },
                    if dr != 0 { "64/3" } else { "8" }
                ),
                out,
            );
        }
        if n == 9 && get(b, 0, 4) == 9 {
            let u = get(b, 6, 3);
            let s = get(b, 4, 2);
            let q = match u {
                6 => "+1",
                3 => "-1",
                0 => "unchanged",
                _ => "reserved",
            };
            return self.emit(
                2,
                format!("S{s}"),
                format!("QueryAdjust, session S{s}, Q {q}"),
                out,
            );
        }
        if n == 8 && get(b, 0, 8) == 0xC0 {
            return self.emit(
                4,
                String::new(),
                "NAK: the tag goes back to arbitrate".into(),
                out,
            );
        }
        if n >= 8 {
            let cmd = get(b, 0, 8);
            if cmd == 0xC1 && n == 40 && crc16_ok(b) {
                let rn = get(b, 8, 16);
                return self.emit(
                    6,
                    format!("{rn:04X}"),
                    format!("Req_RN for handle or RN16 {rn:04X}"),
                    out,
                );
            }
            if cmd == 0xC2 && n >= 58 && crc16_ok(b) {
                let (ptr, o) = ebv(b, 10);
                if o + 40 == n {
                    let bank = BK[get(b, 8, 2) as usize];
                    return self.emit(
                        7,
                        format!("{bank} word {ptr}"),
                        format!(
                            "Read {} words from {bank} memory at word {ptr}, handle {:04X}",
                            get(b, o, 8),
                            get(b, o + 8, 16)
                        ),
                        out,
                    );
                }
            }
            if cmd == 0xC3 && n == 8 + 2 + 8 + 16 + 16 + 16 && crc16_ok(b) {
                let bank = BK[get(b, 8, 2) as usize];
                return self.emit(
                    8,
                    bank.into(),
                    format!("Write of one word to {bank} memory"),
                    out,
                );
            }
            if cmd == 0xC4 && n == 8 + 16 + 3 + 16 + 16 && crc16_ok(b) {
                return self.emit(9, String::new(), "Kill (password phase)".into(), out);
            }
            if cmd == 0xC5 && n == 8 + 20 + 16 + 16 && crc16_ok(b) {
                let v = get(b, 8, 20);
                return self.emit(
                    10,
                    format!("{v:05X}"),
                    format!("Lock, mask and action {v:05X}"),
                    out,
                );
            }
            if cmd == 0xC6 && n == 8 + 16 + 16 + 16 && crc16_ok(b) {
                return self.emit(11, String::new(), "Access (password phase)".into(), out);
            }
        }
        if n >= 4 + 3 + 3 + 2 + 8 + 8 + 1 + 16 && get(b, 0, 4) == 10 && crc16_ok(b) {
            let (tgt, act, bank) = (get(b, 4, 3), get(b, 7, 3), get(b, 10, 2));
            let (ptr, o) = ebv(b, 12);
            if o + 8 <= n {
                let len = get(b, o, 8) as usize;
                if o + 8 + len + 1 + 16 == n {
                    const BS: [&str; 4] = ["RFU", "EPC", "TID", "User"];
                    const TG: [&str; 8] = ["S0", "S1", "S2", "S3", "SL", "RFU", "RFU", "RFU"];
                    let m: String = b[o + 8..o + 8 + len.min(96)]
                        .iter()
                        .map(|&x| if x != 0 { '1' } else { '0' })
                        .collect();
                    let bk = BS[bank as usize];
                    return self.emit(
                        5,
                        format!("{bk} bit {ptr}, {len} bits"),
                        format!(
                            "Select {}, action {act}, {bk} memory from bit {ptr}, mask {m}{}",
                            TG[tgt as usize],
                            if b[o + 8 + len] != 0 {
                                ", truncate"
                            } else {
                                ""
                            }
                        ),
                        out,
                    );
                }
            }
        }
        self.fail(out)
    }
}

impl Decoder for UhfDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        let r = fs / d as f64;
        if !self.dec.configure(fs, d, (0.45 * r).min(300_000.0)) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.n = 0;
        self.y = 0.0;
        self.y_prev = 0.0;
        self.hi = 0.0;
        self.lo = 0.0;
        self.init = false;
        self.low = false;
        self.fall = 0.0;
        self.rise_last = 0.0;
        self.last_fall = 0.0;
        self.last_rise = 0.0;
        self.in_frame = false;
        self.cw = false;
        self.syms.clear();
        self.ok = 0;
        self.bad = 0;
        self.tari = 0.0;
        self.rtcal = 0.0;
        self.trcal = 0.0;
        self.last_cmd.clear();
        self.counts = [0; 12];
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            if let Some(a) = self.dec.push(s) {
                self.step(a.norm(), out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.init {
            t.headline = "waiting for data".into();
            return;
        }
        t.headline = if self.ok > 0 {
            format!("{} reader commands, last {}", self.ok, self.last_cmd)
        } else if self.cw {
            "reader carrier, no command yet".into()
        } else {
            "no reader carrier".into()
        };
        t.fact(
            "commands",
            format!(
                "{} decoded, {} failed their CRC or length",
                self.ok, self.bad
            ),
        );
        if self.tari > 0.0 {
            t.fact("Tari (data-0)", format!("{:.2} us", self.tari * 1e6));
        }
        if self.rtcal > 0.0 && self.tari > 0.0 {
            t.fact(
                "RTcal",
                format!(
                    "{:.2} us ({:.2} Tari)",
                    self.rtcal * 1e6,
                    self.rtcal / self.tari
                ),
            );
        }
        if self.trcal > 0.0 {
            t.fact(
                "TRcal",
                format!(
                    "{:.2} us: tag BLF {:.0} kHz (DR 8) or {:.0} kHz (DR 64/3)",
                    self.trcal * 1e6,
                    8.0 / self.trcal / 1e3,
                    64.0 / 3.0 / self.trcal / 1e3
                ),
            );
        }
        let s: Vec<String> = NAMES
            .iter()
            .zip(self.counts.iter())
            .filter(|(_, c)| **c > 0)
            .map(|(n, c)| format!("{n} {c}"))
            .collect();
        if !s.is_empty() {
            t.fact("by command", s.join("  "));
        }
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Decoder,
        RATE,
        Box::<UhfDec>::default(),
    ))
}

// ---- generator: reader commands ----

fn put(b: &mut Vec<u8>, v: u32, n: usize) {
    for i in (0..n).rev() {
        b.push(((v >> i) & 1) as u8);
    }
}
fn add_crc5(b: &mut Vec<u8>) {
    let mut c = 0x09u32;
    for &x in b.iter() {
        let f = ((c >> 4) & 1) ^ x as u32;
        c = (c << 1) & 0x1F;
        if f != 0 {
            c ^= 0x09;
        }
    }
    put(b, c, 5);
}
fn add_crc16(b: &mut Vec<u8>) {
    let mut c = 0xFFFFu32;
    for &x in b.iter() {
        let f = ((c >> 15) & 1) ^ x as u32;
        c = (c << 1) & 0xFFFF;
        if f != 0 {
            c ^= 0x1021;
        }
    }
    put(b, !c & 0xFFFF, 16);
}
pub fn query(q: u32, session: u32, sel: u32, m: u32, trext: u32, target: u32, dr: u32) -> Vec<u8> {
    let mut b = Vec::new();
    for (v, n) in [
        (8, 4),
        (dr, 1),
        (m, 2),
        (trext, 1),
        (sel, 2),
        (session, 2),
        (target, 1),
        (q, 4),
    ] {
        put(&mut b, v, n);
    }
    add_crc5(&mut b);
    b
}
pub fn qrep(session: u32) -> Vec<u8> {
    let mut b = Vec::new();
    put(&mut b, 0, 2);
    put(&mut b, session, 2);
    b
}
pub fn qadj(session: u32, updn: u32) -> Vec<u8> {
    let mut b = Vec::new();
    put(&mut b, 9, 4);
    put(&mut b, session, 2);
    put(&mut b, updn, 3);
    b
}
pub fn ack(rn: u32) -> Vec<u8> {
    let mut b = Vec::new();
    put(&mut b, 1, 2);
    put(&mut b, rn, 16);
    b
}
pub fn nak() -> Vec<u8> {
    let mut b = Vec::new();
    put(&mut b, 0xC0, 8);
    b
}
pub fn req_rn(rn: u32) -> Vec<u8> {
    let mut b = Vec::new();
    put(&mut b, 0xC1, 8);
    put(&mut b, rn, 16);
    add_crc16(&mut b);
    b
}
pub fn read(bank: u32, ptr: u32, count: u32, rn: u32) -> Vec<u8> {
    let mut b = Vec::new();
    for (v, n) in [(0xC2, 8), (bank, 2), (ptr & 0x7F, 8), (count, 8), (rn, 16)] {
        put(&mut b, v, n);
    }
    add_crc16(&mut b);
    b
}
pub fn select(target: u32, action: u32, bank: u32, ptr: u32, mask: &str) -> Vec<u8> {
    let mut b = Vec::new();
    for (v, n) in [
        (10, 4),
        (target, 3),
        (action, 3),
        (bank, 2),
        (ptr & 0x7F, 8),
        (mask.len() as u32, 8),
    ] {
        put(&mut b, v, n);
    }
    b.extend(mask.bytes().map(|c| (c == b'1') as u8));
    b.push(0);
    add_crc16(&mut b);
    b
}

#[derive(Clone, Copy)]
pub struct Uhf {
    pub tari: f64,
    pub one: f64,
    pub pw: f64,
    pub depth: f64,
    pub trcal_rt: f64,
    pub tari_ppm: f64,
}
impl Default for Uhf {
    fn default() -> Self {
        Uhf {
            tari: 12.5e-6,
            one: 1.75,
            pw: 0.45,
            depth: 0.9,
            trcal_rt: 2.0,
            tari_ppm: 0.0,
        }
    }
}

/// A reader sending the commands in order (bool: the frame carries TRcal) with carrier gaps; carrier amplitude 1.
pub fn uhf_reader(u: Uhf, cmds: &[(Vec<u8>, bool)], fs: f64, gap: f64) -> Vec<C32> {
    let k = 1.0 + u.tari_ppm * 1e-6;
    let tt = u.tari * k;
    let pw = u.pw * tt;
    let low = (1.0 - u.depth) as f32;
    let mut seg: Vec<(f64, f32)> = vec![(0.002, 1.0)];
    let sym = |seg: &mut Vec<(f64, f32)>, len: f64| {
        seg.push((len - pw, 1.0));
        seg.push((pw, low));
    };
    for (bits, tr) in cmds {
        seg.push((12.5e-6 * k, low));
        sym(&mut seg, tt);
        let rtcal = tt + u.one * tt;
        sym(&mut seg, rtcal);
        if *tr {
            sym(&mut seg, rtcal * u.trcal_rt);
        }
        for &b in bits {
            sym(&mut seg, if b != 0 { u.one * tt } else { tt });
        }
        seg.push((gap, 1.0));
    }
    seg.push((0.3, 1.0));
    let total: f64 = seg.iter().map(|s| s.0).sum();
    let mut x = vec![C32::new(1.0, 0.0); (total * fs) as usize + 1];
    let a = (1.0 - (-2.0 * PI * 500000.0 / fs).exp()) as f32;
    let mut y = 1f32;
    let (mut i, mut acc) = (0usize, 0f64);
    for (d, l) in seg {
        acc += d;
        let end = x.len().min((acc * fs) as usize);
        while i < end {
            y += a * (l - y);
            x[i] = C32::new(y, 0.0);
            i += 1;
        }
    }
    x
}

pub fn sequence() -> Vec<(Vec<u8>, bool)> {
    vec![
        (query(4, 2, 3, 2, 1, 1, 0), true),
        (ack(0xBEEF), false),
        (qrep(2), false),
        (qadj(1, 6), false),
        (nak(), false),
        (select(4, 0, 1, 32, "1010011100110101"), false),
        (req_rn(0x1234), false),
        (read(3, 5, 4, 0xA5A5), false),
    ]
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(LoopGen::new(
        ID,
        uhf_reader(Uhf::default(), &sequence(), RATE, 0.02),
        0.01,
        7,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    const KINDS: [&str; 8] = [
        "Query",
        "ACK",
        "QueryRep",
        "QueryAdjust",
        "NAK",
        "Select",
        "Req_RN",
        "Read",
    ];

    fn kinds(o: &onair_core::RxOutput) -> Vec<String> {
        o.decodes
            .iter()
            .map(|d| {
                d.fields
                    .iter()
                    .find(|f| f.0 == "kind")
                    .map(|f| f.1.clone())
                    .unwrap_or_default()
            })
            .collect()
    }
    fn all(o: &onair_core::RxOutput) -> bool {
        kinds(o) == KINDS
    }
    fn sigma(cnr: f64, fs: f64) -> f64 {
        (10f64.powf(-cnr / 10.0) * fs / 600e3 / 2.0).sqrt()
    }

    #[test]
    fn content() {
        let o = run(
            receiver().as_mut(),
            &uhf_reader(Uhf::default(), &sequence(), RATE, 0.002),
            4096,
        );
        assert!(all(&o), "{:?}", kinds(&o));
        let s: Vec<&str> = o.decodes.iter().map(|d| d.summary.as_str()).collect();
        assert!(
            s[0].starts_with("Query Q=4 S2:")
                && s[0].contains("Miller 4")
                && s[0].contains("16 slots")
                && s[0].contains("target B")
        );
        assert!(s[1].starts_with("ACK BEEF:"));
        assert!(s[5].contains("1010011100110101") && s[5].contains("from bit 32"));
        assert!(s[6].starts_with("Req_RN 1234:"));
        assert!(s[7].contains("4 words") && s[7].contains("User") && s[7].contains("A5A5"));
        assert!(fact(&o, "Tari (data-0)").starts_with("12.5"));
    }

    #[test]
    fn timing_offsets() {
        for fs in [1.0e6, 2.4e6] {
            for tari in [6.25e-6, 12.5e-6, 25e-6] {
                for one in [1.5, 2.0] {
                    if fs < 2.3e6 && tari < 7e-6 {
                        continue;
                    }
                    let u = Uhf {
                        tari,
                        one,
                        trcal_rt: if tari < 7e-6 { 1.5 } else { 2.5 },
                        depth: 0.85,
                        ..Uhf::default()
                    };
                    let mut rx = X40Rx::new(ID, Kind::Decoder, fs, Box::<UhfDec>::default());
                    let o = run(&mut rx, &uhf_reader(u, &sequence(), fs, 0.002), 4096);
                    assert!(all(&o), "fs {fs} tari {tari} one {one}: {:?}", kinds(&o));
                }
            }
        }
        for ppm in [10000.0, -10000.0] {
            let u = Uhf {
                tari_ppm: ppm,
                ..Uhf::default()
            };
            assert!(
                all(&run(
                    receiver().as_mut(),
                    &uhf_reader(u, &sequence(), RATE, 0.002),
                    4096
                )),
                "{ppm}"
            );
        }
        for off in [80000.0, -80000.0] {
            let mut x = uhf_reader(Uhf::default(), &sequence(), RATE, 0.002);
            let mut ph = 0f64;
            for (i, v) in x.iter_mut().enumerate() {
                // offset plus 20 kHz/s drift
                ph += 2.0 * PI * (off + 20000.0 * i as f64 / RATE) / RATE;
                *v *= C32::new(ph.cos() as f32, ph.sin() as f32);
            }
            assert!(all(&run(receiver().as_mut(), &x, 4096)), "offset {off}");
        }
        // a wrong CRC is not listed
        let mut q = query(3, 0, 0, 0, 0, 0, 0);
        if let Some(l) = q.last_mut() {
            *l ^= 1;
        }
        let mut r = read(1, 0, 2, 7);
        r[20] ^= 1;
        let o = run(
            receiver().as_mut(),
            &uhf_reader(
                Uhf::default(),
                &[(q, true), (r, false), (ack(0x0F0F), false)],
                RATE,
                0.002,
            ),
            4096,
        );
        assert_eq!(kinds(&o), ["ACK"]);
    }

    #[test]
    fn noise_blocks_robust() {
        // CNR 20 dB in 600 kHz (depth 90 %): every command, nothing extra
        for s in 1..=4 {
            let mut x = uhf_reader(Uhf::default(), &sequence(), RATE, 0.002);
            add_noise(&mut x, sigma(20.0, RATE), s);
            assert!(all(&run(receiver().as_mut(), &x, 4096)), "seed {s}");
        }
        let x = uhf_reader(Uhf::default(), &sequence(), RATE, 0.002);
        for b in [1, 37] {
            assert!(all(&run(receiver().as_mut(), &x, b)), "block {b}");
        }
        for k in 0..4u64 {
            let mut x = vec![C32::new((k % 2) as f32, 0.0); (RATE * 3.0) as usize];
            add_noise(&mut x, sigma(20.0, RATE), 50 + k);
            assert!(
                run(receiver().as_mut(), &x, 4096).decodes.is_empty(),
                "false commands {k}"
            );
        }
        robustness(receiver(), RATE);
    }
}
