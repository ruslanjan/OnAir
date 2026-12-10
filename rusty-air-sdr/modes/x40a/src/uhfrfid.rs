// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! UHF RFID, EPC Class-1 Gen-2 / ISO 18000-63 reader commands (port of `core/src/x40/x40_uhfrfid.cpp`). The reader sends
//! pulse-interval encoding: every symbol ends in a low pulse, data-0 is one Tari, data-1 1.5 to 2 Tari. A frame is a
//! delimiter, data-0, RTcal, for Query also TRcal, then the bits. Query, QueryRep, QueryAdjust, ACK, NAK, Select, Req_RN,
//! Read, Write, Kill, Lock and Access are named and their CRCs checked. The tag's backscatter reply is not decoded.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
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

mod classify;
mod generator;
pub use generator::*;

#[cfg(test)]
mod tests;
