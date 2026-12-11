// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RTK radio links carrying RTCM 3 (port of `core/src/x40/x40_rtk.cpp` and `rtk_proto.h`): UHF correction links in
//! transparent mode, GMSK / 2-FSK at 9600 or 19200 bit/s or 4-FSK at 19200 bit/s. The channel is FM-discriminated at about
//! 100 kHz and every combination is tried at once: two baud rates, four sampling phases, 2-level and 4-level slicing (two
//! dibit mappings), and six data codings (NRZ, NRZI, G3RUH descrambled, each in both polarities). Every bit stream feeds an
//! RTCM 3 framer (0xD3, six zero bits, a 10-bit length, CRC-24Q). Receive only.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::collections::{BTreeMap, VecDeque};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("rtk");
pub const RATE: f64 = 100_000.0;

const WORK: f64 = 100_000.0;
const CHAN_CUT: f64 = 13_000.0;
const PHASES: usize = 4;
const RING: usize = 16384;
const VARIANTS: usize = 6;
const PIPES: usize = 4;
const LINKS: usize = PIPES * VARIANTS;
const BAUDS: [f64; 2] = [9600.0, 19200.0];
const CODING: [&str; VARIANTS] = [
    "NRZ",
    "NRZ, inverted",
    "NRZI",
    "NRZI, inverted",
    "G3RUH scrambled",
    "G3RUH scrambled, inverted",
];
const SYS: [&str; 7] = [
    "GPS", "GLONASS", "Galileo", "SBAS", "QZSS", "BeiDou", "NavIC",
];

struct Framer {
    ring: Vec<u8>,
    n: u64,
    sr: u32,
    cand: Vec<u64>,
}

impl Framer {
    fn new() -> Self {
        Framer {
            ring: vec![0; RING],
            n: 0,
            sr: 0,
            cand: Vec::new(),
        }
    }
    fn reset(&mut self) {
        self.ring.fill(0);
        self.n = 0;
        self.sr = 0;
        self.cand.clear();
    }
    /// true and `frame` filled (preamble to CRC) when a frame with a valid CRC ends at this bit
    fn push(&mut self, bit: u8, frame: &mut Vec<u8>) -> bool {
        let m = RING as u64 - 1;
        self.ring[(self.n & m) as usize] = bit;
        self.n += 1;
        self.sr = self.sr << 1 | bit as u32;
        if self.n >= 14 && (self.sr & 0x3FFF) == 0x34C0 && self.cand.len() < 64 {
            self.cand.push(self.n - 14);
        }
        let mut i = 0;
        while i < self.cand.len() {
            let c = self.cand[i];
            if self.n < c + 24 {
                i += 1;
                continue;
            }
            let mut l = 0u64;
            for k in 0..10 {
                l = l << 1 | self.ring[((c + 14 + k) & m) as usize] as u64;
            }
            let total = 8 * (l + 6);
            if l < 2 || total > RING as u64 - 16 {
                self.cand.remove(i);
                continue;
            }
            if self.n < c + total {
                i += 1;
                continue;
            }
            frame.clear();
            frame.resize((l + 6) as usize, 0);
            for k in 0..total {
                if self.ring[((c + k) & m) as usize] != 0 {
                    frame[(k >> 3) as usize] |= 0x80 >> (k & 7);
                }
            }
            let l = l as usize;
            let want =
                (frame[l + 3] as u32) << 16 | (frame[l + 4] as u32) << 8 | frame[l + 5] as u32;
            if crc24q(&frame[..l + 3]) == want {
                let end = c + total;
                self.cand.retain(|&x| x >= end);
                return true;
            }
            self.cand.remove(i);
        }
        false
    }
}

struct Pipe {
    fr: Vec<Framer>,
    prev: u8,
    hist: u32,
}

impl Pipe {
    fn new() -> Self {
        Pipe {
            fr: (0..VARIANTS).map(|_| Framer::new()).collect(),
            prev: 0,
            hist: 0,
        }
    }
    fn reset(&mut self) {
        self.fr.iter_mut().for_each(Framer::reset);
        self.prev = 0;
        self.hist = 0;
    }
    fn bit(&mut self, b: u8, frame: &mut Vec<u8>, found: &mut Vec<(usize, Vec<u8>)>) {
        let nrzi = (b == self.prev) as u8;
        self.prev = b;
        let g = b ^ ((self.hist >> 11) & 1) as u8 ^ ((self.hist >> 16) & 1) as u8;
        self.hist = self.hist << 1 | b as u32;
        let v = [b, 1 - b, nrzi, 1 - nrzi, g, 1 - g];
        for k in 0..VARIANTS {
            if self.fr[k].push(v[k], frame) {
                found.push((k, frame.clone()));
            }
        }
    }
}

struct Chain {
    sps: f64,
    box_n: usize,
    ring: Vec<f32>,
    pos: usize,
    acc: f32,
    mid: f32,
    absd: f32,
    ph: [f64; PHASES],
    /// per phase: 2-level, 4-level A, 4-level B (the 19200 chain has the 2-level pipe only)
    pipe: Vec<Vec<Pipe>>,
}

impl Chain {
    fn new(pipes: usize) -> Self {
        Chain {
            sps: 0.0,
            box_n: 2,
            ring: vec![0.0; 2],
            pos: 0,
            acc: 0.0,
            mid: 0.0,
            absd: 0.0,
            ph: [0.0; PHASES],
            pipe: (0..PHASES)
                .map(|_| (0..pipes).map(|_| Pipe::new()).collect())
                .collect(),
        }
    }
}

struct Rec {
    crc: u32,
    len: usize,
    t: f64,
}

pub struct RtkDec {
    dec: Decimator,
    rate: f64,
    am: f64,
    prev: C32,
    cnt: u64,
    ch: [Chain; 2],
    pw: f32,
    floor: f32,
    snr: f32,
    cfo: f64,
    frames: u64,
    stn: i64,
    has_pos: bool,
    xyz: [f64; 3],
    lat: f64,
    lon: f64,
    h: f64,
    ant_height: f64,
    counts: BTreeMap<u32, u64>,
    recent: VecDeque<Rec>,
    score: [u64; LINKS],
    sats: BTreeMap<String, String>,
    ant: String,
    rcv: String,
    fw: String,
    serial: String,
    frame_buf: Vec<u8>,
    found: Vec<(usize, Vec<u8>)>,
}

impl Default for RtkDec {
    fn default() -> Self {
        RtkDec {
            dec: Decimator::default(),
            rate: 0.0,
            am: 0.0,
            prev: C32::new(1.0, 0.0),
            cnt: 0,
            ch: [Chain::new(3), Chain::new(1)],
            pw: 0.0,
            floor: 1e30,
            snr: 0.0,
            cfo: 0.0,
            frames: 0,
            stn: -1,
            has_pos: false,
            xyz: [0.0; 3],
            lat: 0.0,
            lon: 0.0,
            h: 0.0,
            ant_height: -1.0,
            counts: BTreeMap::new(),
            recent: VecDeque::new(),
            score: [0; LINKS],
            sats: BTreeMap::new(),
            ant: String::new(),
            rcv: String::new(),
            fw: String::new(),
            serial: String::new(),
            frame_buf: Vec::new(),
            found: Vec::new(),
        }
    }
}

fn text(p: &[u8], bits: usize, mut o: usize, n: usize) -> String {
    let mut s = String::new();
    for _ in 0..n {
        if o + 8 > bits {
            break;
        }
        let c = get_bits(p, o, 8) as u8;
        s.push(if (32..127).contains(&c) {
            c as char
        } else {
            '?'
        });
        o += 8;
    }
    s
}

impl Decoder for RtkDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self
            .dec
            .configure(fs, d, CHAN_CUT.min(0.45 * fs / d as f64))
        {
            return false;
        }
        self.rate = self.dec.out_rate();
        if self.rate < 3.0 * BAUDS[1] {
            return false;
        }
        for c in 0..2 {
            let ch = &mut self.ch[c];
            ch.sps = self.rate / BAUDS[c];
            ch.box_n = (ch.sps.round() as usize).max(2);
            ch.ring = vec![0.0; ch.box_n];
        }
        // slow, so that runs of equal symbols inside a frame do not move the thresholds
        self.am = 1.0 / (0.25 * self.rate);
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.prev = C32::new(1.0, 0.0);
        self.cnt = 0;
        for ch in self.ch.iter_mut() {
            ch.ring.fill(0.0);
            ch.pos = 0;
            ch.acc = 0.0;
            ch.mid = 0.0;
            ch.absd = 0.0;
            for p in 0..PHASES {
                ch.ph[p] = ch.sps * p as f64 / PHASES as f64;
                ch.pipe[p].iter_mut().for_each(Pipe::reset);
            }
        }
        self.pw = 0.0;
        self.floor = 1e30;
        self.frames = 0;
        self.stn = -1;
        self.has_pos = false;
        self.counts.clear();
        self.recent.clear();
        self.score = [0; LINKS];
        self.sats.clear();
        self.ant.clear();
        self.rcv.clear();
        self.fw.clear();
        self.serial.clear();
        self.ant_height = -1.0;
        self.snr = 0.0;
        self.cfo = 0.0;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            if let Some(z) = self.dec.push(s) {
                self.sample(z, out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if self.frames == 0 {
            t.headline = if self.cnt > 0 {
                "searching for RTCM 3 frames (preamble 0xD3, length, CRC-24Q)".into()
            } else {
                "waiting for data".into()
            };
            return;
        }
        t.headline = format!(
            "{} RTCM 3 frame(s), station {}{}",
            self.frames,
            self.stn,
            if self.has_pos {
                format!(", at {:.6} {:.6}", self.lat, self.lon)
            } else {
                String::new()
            }
        );
        t.fact(
            "frames",
            format!(
                "{} with a valid CRC-24Q, {} message types",
                self.frames,
                self.counts.len()
            ),
        );
        if let Some(b) = self.best_link() {
            t.fact("link", Self::describe(b));
        }
        t.fact("carrier offset", format!("{:+.0} Hz", self.cfo));
        if self.stn >= 0 {
            t.fact("reference station ID", self.stn.to_string());
        }
        if self.has_pos {
            t.fact(
                "ECEF",
                format!("{:.4} {:.4} {:.4}", self.xyz[0], self.xyz[1], self.xyz[2]),
            );
            t.fact(
                "position",
                format!("{:.8} {:.8}  height {:.3} m", self.lat, self.lon, self.h),
            );
        }
        if self.ant_height >= 0.0 {
            t.fact("antenna height", format!("{:.4} m", self.ant_height));
        }
        if !self.ant.is_empty() {
            t.fact("antenna", self.ant.clone());
        }
        if !self.rcv.is_empty() {
            let mut s = self.rcv.clone();
            if !self.fw.is_empty() {
                s += &format!("  firmware {}", self.fw);
            }
            if !self.serial.is_empty() {
                s += &format!("  serial {}", self.serial);
            }
            t.fact("receiver", s);
        }
        for (k, v) in &self.sats {
            t.fact(k, v.clone());
        }
        for (k, v) in &self.counts {
            t.fact(&format!("type {k}"), format!("{v}  {}", message_name(*k)));
        }
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Decoder,
        RATE,
        Box::<RtkDec>::default(),
    ))
}

mod generator;
mod parse;
mod rtcm;
pub use generator::*;
pub use rtcm::*;

#[cfg(test)]
mod tests;
