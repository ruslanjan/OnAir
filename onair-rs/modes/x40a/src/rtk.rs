// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RTK radio links carrying RTCM 3 (port of `core/src/x40/x40_rtk.cpp` and `rtk_proto.h`): UHF correction links in
//! transparent mode, GMSK / 2-FSK at 9600 or 19200 bit/s or 4-FSK at 19200 bit/s. The channel is FM-discriminated at about
//! 100 kHz and every combination is tried at once: two baud rates, four sampling phases, 2-level and 4-level slicing (two
//! dibit mappings), and six data codings (NRZ, NRZI, G3RUH descrambled, each in both polarities). Every bit stream feeds an
//! RTCM 3 framer (0xD3, six zero bits, a 10-bit length, CRC-24Q). Receive only.

use crate::common::*;
use onair_core::{Generator, ModeId, Receiver};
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

/// CRC-24Q (polynomial 0x1864CFB, init 0).
pub fn crc24q(p: &[u8]) -> u32 {
    let mut c = 0u32;
    for &b in p {
        c ^= (b as u32) << 16;
        for _ in 0..8 {
            c <<= 1;
            if c & 0x100_0000 != 0 {
                c ^= 0x186_4CFB;
            }
        }
    }
    c & 0xFF_FFFF
}

/// What an RTCM 3 message type carries.
pub fn message_name(m: u32) -> String {
    if (1071..=1137).contains(&m) {
        let (s, t) = ((m - 1071) / 10, (m - 1071) % 10);
        if s <= 6 && (1..=7).contains(&t) {
            return format!(
                "{} MSM{}{}",
                SYS[s as usize],
                t,
                if t >= 4 {
                    " observations"
                } else {
                    " observations (low resolution)"
                }
            );
        }
    }
    let s = match m {
        1001 => "GPS L1 observations",
        1002 => "GPS L1 observations (extended)",
        1003 => "GPS L1/L2 observations",
        1004 => "GPS L1/L2 observations (extended)",
        1005 => "Reference station position (ARP)",
        1006 => "Reference station position (ARP) and antenna height",
        1007 => "Antenna descriptor",
        1008 => "Antenna descriptor and serial number",
        1009 => "GLONASS L1 observations",
        1010 => "GLONASS L1 observations (extended)",
        1011 => "GLONASS L1/L2 observations",
        1012 => "GLONASS L1/L2 observations (extended)",
        1013 => "System parameters",
        1019 => "GPS ephemeris",
        1020 => "GLONASS ephemeris",
        1029 => "Text string",
        1033 => "Receiver and antenna descriptors",
        1042 => "BeiDou ephemeris",
        1044 => "QZSS ephemeris",
        1045 => "Galileo F/NAV ephemeris",
        1046 => "Galileo I/NAV ephemeris",
        1230 => "GLONASS code-phase biases",
        4072 => "Vendor message (u-blox proprietary)",
        4001..=4095 => "Vendor message (proprietary)",
        _ => "Other message",
    };
    s.into()
}

fn get_bits(p: &[u8], start: usize, n: usize) -> u64 {
    let mut v = 0u64;
    for i in 0..n {
        let b = start + i;
        let bit = p.get(b >> 3).map_or(0, |x| (x >> (7 - (b & 7))) & 1);
        v = v << 1 | bit as u64;
    }
    v
}

fn get_signed(p: &[u8], start: usize, n: usize) -> i64 {
    let mut v = get_bits(p, start, n);
    if (v >> (n - 1)) & 1 != 0 {
        v |= !0u64 << n;
    }
    v as i64
}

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

impl RtkDec {
    fn sample(&mut self, z: C32, out: &mut Sink) {
        self.cnt += 1;
        let p = z.norm_sqr();
        self.pw += (p - self.pw) * (1.0 / (0.02 * self.rate)) as f32;
        if self.cnt > (0.05 * self.rate) as u64 {
            self.floor = (self.floor * (1.0 + 1e-6)).min(self.pw);
        }
        let y = (z * self.prev.conj()).arg();
        self.prev = z;
        for c in 0..2 {
            let ch = &mut self.ch[c];
            ch.acc += y - ch.ring[ch.pos];
            ch.ring[ch.pos] = y;
            ch.pos += 1;
            if ch.pos == ch.box_n {
                ch.pos = 0;
            }
            let v = ch.acc / ch.box_n as f32;
            ch.mid += (v - ch.mid) * self.am as f32;
            ch.absd += ((v - ch.mid).abs() - ch.absd) * self.am as f32;
            for ph in 0..PHASES {
                let ch = &mut self.ch[c];
                ch.ph[ph] += 1.0;
                if ch.ph[ph] >= ch.sps {
                    ch.ph[ph] -= ch.sps;
                    self.symbol(c, ph, v, out);
                }
            }
        }
    }

    fn symbol(&mut self, c: usize, ph: usize, v: f32, out: &mut Sink) {
        let (m, a) = (self.ch[c].mid, self.ch[c].absd);
        self.emit(c, ph, 0, (v > m) as u8, out);
        if c != 0 {
            return;
        }
        let lvl = if v > m + a {
            3
        } else if v > m {
            1
        } else if v > m - a {
            -1
        } else {
            -3
        };
        let da = match lvl {
            3 => 1,
            1 => 0,
            -1 => 2,
            _ => 3,
        };
        let db = match lvl {
            3 => 3,
            1 => 2,
            -1 => 0,
            _ => 1,
        };
        self.emit(c, ph, 1, da >> 1, out);
        self.emit(c, ph, 1, da & 1, out);
        self.emit(c, ph, 2, db >> 1, out);
        self.emit(c, ph, 2, db & 1, out);
    }

    fn emit(&mut self, c: usize, ph: usize, pipe: usize, bit: u8, out: &mut Sink) {
        let idx = if c == 0 { pipe } else { 3 };
        let mut found = std::mem::take(&mut self.found);
        let mut fb = std::mem::take(&mut self.frame_buf);
        self.ch[c].pipe[ph][if c == 0 { pipe } else { 0 }].bit(bit, &mut fb, &mut found);
        self.frame_buf = fb;
        for (var, f) in found.drain(..) {
            self.on_frame(idx, var, &f, out);
        }
        self.found = found;
    }

    fn describe(id: usize) -> String {
        const KIND: [&str; PIPES] = [
            "2-level (GMSK / 2-FSK) 9600 bit/s",
            "4-FSK 19200 bit/s (9600 baud, mapping A)",
            "4-FSK 19200 bit/s (9600 baud, mapping B)",
            "2-level (GMSK / 2-FSK) 19200 bit/s",
        ];
        format!("{}, {}", KIND[id / VARIANTS], CODING[id % VARIANTS])
    }

    fn best_link(&self) -> Option<usize> {
        let mut best = None;
        let mut bn = 0;
        for (i, &s) in self.score.iter().enumerate() {
            if s > bn {
                bn = s;
                best = Some(i);
            }
        }
        best
    }

    fn on_frame(&mut self, idx: usize, var: usize, f: &[u8], out: &mut Sink) {
        self.score[idx * VARIANTS + var] += 1;
        let t = self.cnt as f64 / self.rate;
        let k = f.len();
        let crc = (f[k - 3] as u32) << 16 | (f[k - 2] as u32) << 8 | f[k - 1] as u32;
        while self.recent.front().is_some_and(|r| t - r.t > 0.3) {
            self.recent.pop_front();
        }
        if self.recent.iter().any(|r| r.crc == crc && r.len == k) {
            return;
        }
        self.recent.push_back(Rec { crc, len: k, t });
        self.frames += 1;
        self.snr = if self.floor > 0.0 && self.floor < 1e29 {
            to_db(self.pw) - to_db(self.floor)
        } else {
            0.0
        };
        self.cfo = self.ch[0].mid as f64 * self.rate / (2.0 * PI);
        self.parse(&f[3..k - 3], k, out);
        out.good(self.snr, self.cfo);
    }

    fn parse(&mut self, p: &[u8], total: usize, out: &mut Sink) {
        if p.len() < 2 {
            return;
        }
        let m = get_bits(p, 0, 12) as u32;
        *self.counts.entry(m).or_insert(0) += 1;
        let mut txt = format!("{}, {} bytes", message_name(m), total);
        let bits = p.len() * 8;
        let with_stn =
            (1001..=1012).contains(&m) || m == 1033 || m == 1029 || (1071..=1137).contains(&m);
        if with_stn && bits >= 24 {
            self.stn = get_bits(p, 12, 12) as i64;
        }
        if (m == 1005 || m == 1006) && bits >= 152 {
            self.xyz = [
                get_signed(p, 34, 38) as f64 * 1e-4,
                get_signed(p, 74, 38) as f64 * 1e-4,
                get_signed(p, 114, 38) as f64 * 1e-4,
            ];
            self.has_pos = true;
            self.geodetic();
            txt += &format!(
                ", ECEF {:.4} {:.4} {:.4}, {:.7} {:.7} {:.2} m",
                self.xyz[0], self.xyz[1], self.xyz[2], self.lat, self.lon, self.h
            );
            if m == 1006 && bits >= 168 {
                self.ant_height = get_bits(p, 152, 16) as f64 * 1e-4;
                txt += &format!(", antenna height {:.4} m", self.ant_height);
            }
        } else if (m == 1007 || m == 1008) && bits >= 32 {
            let mut o = 24;
            let n = get_bits(p, o, 8) as usize;
            o += 8;
            self.ant = text(p, bits, o, n);
            o += n * 8;
            if m == 1008 && o + 16 <= bits {
                o += 8;
                let ns = get_bits(p, o, 8) as usize;
                o += 8;
                self.serial = text(p, bits, o, ns);
            }
            txt += &format!(", {}", self.ant);
        } else if m == 1033 && bits >= 32 {
            let mut o = 24;
            let mut n = get_bits(p, o, 8) as usize;
            o += 8;
            self.ant = text(p, bits, o, n);
            o += n * 8;
            if o + 16 <= bits {
                o += 8;
                n = get_bits(p, o, 8) as usize;
                o += 8;
                let s = text(p, bits, o, n);
                o += n * 8;
                if !s.is_empty() {
                    self.ant += &format!("  serial {s}");
                }
            }
            for k in 0..3 {
                if o + 8 <= bits {
                    n = get_bits(p, o, 8) as usize;
                    o += 8;
                    let s = text(p, bits, o, n);
                    o += n * 8;
                    match k {
                        0 => self.rcv = s,
                        1 => self.fw = s,
                        _ => self.serial = s,
                    }
                }
            }
            txt += &format!(", {}, {}", self.ant, self.rcv);
        } else if (m == 1019 || m == 1020) && bits >= 18 {
            txt += &format!(", satellite {}", get_bits(p, 12, 6));
        } else if (1071..=1137).contains(&m) && (1..=7).contains(&((m - 1071) % 10)) && bits >= 169
        {
            let ns = get_bits(p, 73, 64).count_ones();
            let nsig = get_bits(p, 137, 32).count_ones();
            let s = ((m - 1071) / 10) as usize;
            if s <= 6 {
                self.sats.insert(
                    format!("satellites {}", SYS[s]),
                    format!("{ns} satellites, {nsig} signals (MSM{})", (m - 1071) % 10),
                );
            }
            txt += &format!(", {ns} satellites, {nsig} signals");
        }
        out.row("RTCM3", m.to_string(), txt, to_db(self.pw));
    }

    fn geodetic(&mut self) {
        let [x, y, z] = self.xyz;
        let a = 6378137.0;
        let f = 1.0 / 298.257223563;
        let e2 = f * (2.0 - f);
        let r = x.hypot(y);
        self.lon = y.atan2(x).to_degrees();
        let mut lat = z.atan2(r * (1.0 - e2));
        let mut n = a;
        for _ in 0..6 {
            let s = lat.sin();
            n = a / (1.0 - e2 * s * s).sqrt();
            self.h = r / lat.cos() - n;
            lat = z.atan2(r * (1.0 - e2 * n / (n + self.h)));
        }
        self.lat = lat.to_degrees();
        self.h = if lat.abs() < 1.4 {
            r / lat.cos() - n
        } else {
            z / lat.sin() - n * (1.0 - e2)
        };
    }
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

// ---- generator: a base station sending RTCM 3 ----

#[derive(Default)]
struct BitW(Vec<u8>);
impl BitW {
    fn put(&mut self, v: u64, n: usize) {
        for i in (0..n).rev() {
            self.0.push(((v >> i) & 1) as u8);
        }
    }
    fn put_s(&mut self, v: i64, n: usize) {
        self.put(v as u64 & ((1u64 << n) - 1), n);
    }
    fn bytes(&self) -> Vec<u8> {
        let mut o = vec![0u8; self.0.len().div_ceil(8)];
        for (i, &b) in self.0.iter().enumerate() {
            if b != 0 {
                o[i >> 3] |= 0x80 >> (i & 7);
            }
        }
        o
    }
}

pub fn rtcm_frame(pl: &[u8]) -> Vec<u8> {
    let mut f = vec![0xD3, ((pl.len() >> 8) & 3) as u8, pl.len() as u8];
    f.extend_from_slice(pl);
    let c = crc24q(&f);
    f.extend_from_slice(&[(c >> 16) as u8, (c >> 8) as u8, c as u8]);
    f
}

pub fn ecef(lat: f64, lon: f64, h: f64) -> [f64; 3] {
    let a = 6378137.0;
    let f = 1.0 / 298.257223563;
    let e2 = f * (2.0 - f);
    let (la, lo) = (lat.to_radians(), lon.to_radians());
    let n = a / (1.0 - e2 * la.sin() * la.sin()).sqrt();
    [
        (n + h) * la.cos() * lo.cos(),
        (n + h) * la.cos() * lo.sin(),
        (n * (1.0 - e2) + h) * la.sin(),
    ]
}

pub const BASE: (f64, f64, f64) = (25.2048, 55.2708, 12.5);

pub fn msg1005(stn: u64) -> Vec<u8> {
    let [x, y, z] = ecef(BASE.0, BASE.1, BASE.2);
    let mut w = BitW::default();
    for (v, n) in [
        (1005, 12),
        (stn, 12),
        (0, 6),
        (1, 1),
        (1, 1),
        (1, 1),
        (0, 1),
    ] {
        w.put(v, n);
    }
    w.put_s((x * 1e4).round() as i64, 38);
    w.put(0, 2);
    w.put_s((y * 1e4).round() as i64, 38);
    w.put(0, 2);
    w.put_s((z * 1e4).round() as i64, 38);
    rtcm_frame(&w.bytes())
}

pub fn msm4(ty: u64, stn: u64, sats: usize, sigs: usize) -> Vec<u8> {
    let mut w = BitW::default();
    for (v, n) in [
        (ty, 12),
        (stn, 12),
        (123456, 30),
        (0, 1),
        (0, 3),
        (0, 7),
        (0, 2),
        (0, 2),
        (0, 1),
        (0, 3),
    ] {
        w.put(v, n);
    }
    let sm = (0..sats).fold(0u64, |a, i| a | 1u64 << (63 - 3 * i));
    w.put(sm, 64);
    let gm = (0..sigs).fold(0u64, |a, i| a | 1u64 << (31 - 2 * i));
    w.put(gm, 32);
    for _ in 0..sats * sigs {
        w.put(1, 1);
    }
    for i in 0..160u64 {
        w.put((i * 7) & 1, 1);
    }
    rtcm_frame(&w.bytes())
}

pub fn msg1008(stn: u64) -> Vec<u8> {
    let (a, sn) = ("TRM57971.00", "SN12345");
    let mut w = BitW::default();
    w.put(1008, 12);
    w.put(stn, 12);
    w.put(a.len() as u64, 8);
    a.bytes().for_each(|c| w.put(c as u64, 8));
    w.put(0, 8);
    w.put(sn.len() as u64, 8);
    sn.bytes().for_each(|c| w.put(c as u64, 8));
    rtcm_frame(&w.bytes())
}

#[derive(Clone, Copy, PartialEq)]
pub enum Coding {
    Nrz,
    Nrzi,
    G3ruh,
}

fn coded(d: &[u8], c: Coding) -> Vec<u8> {
    let (mut h, mut prev) = (0u32, 0u8);
    d.iter()
        .map(|&b| match c {
            Coding::Nrz => b,
            Coding::Nrzi => {
                prev = if b != 0 { prev } else { 1 - prev };
                prev
            }
            Coding::G3ruh => {
                let s = b ^ ((h >> 11) & 1) as u8 ^ ((h >> 16) & 1) as u8;
                h = h << 1 | s as u32;
                s
            }
        })
        .collect()
}

/// Random idle, then the four frames (1005, MSM4 GPS, 1008, MSM4 BeiDou) `rounds` times with idle between.
pub fn stream(rounds: usize, idle: usize, seed: u64) -> Vec<u8> {
    let mut r = Rng::new(seed);
    let mut d: Vec<u8> = (0..idle * 2).map(|_| r.bit()).collect();
    for _ in 0..rounds {
        for fr in [
            msg1005(1234),
            msm4(1074, 1234, 5, 2),
            msg1008(1234),
            msm4(1124, 1234, 3, 2),
        ] {
            for b in fr {
                for k in (0..8).rev() {
                    d.push((b >> k) & 1);
                }
            }
        }
        d.extend((0..idle).map(|_| r.bit()));
    }
    if d.len() % 2 == 1 {
        d.push(0);
    }
    d
}

/// FM of the coded bits: 2-level (±1) or 4-level (dibits 01 00 10 11 -> +3 +1 -1 -3), Gaussian pulses of the given BT.
pub fn rtk_signal(
    bits: &[u8],
    c: Coding,
    four: bool,
    baud: f64,
    dev: f64,
    bt: f64,
    off: f64,
    fs: f64,
) -> Vec<C32> {
    let d = coded(bits, c);
    let sym: Vec<f32> = if four {
        d.chunks_exact(2)
            .map(|p| match p[0] * 2 + p[1] {
                1 => 3.0,
                0 => 1.0,
                2 => -1.0,
                _ => -3.0,
            })
            .collect()
    } else {
        d.iter().map(|&b| if b != 0 { 1.0 } else { -1.0 }).collect()
    };
    if sym.is_empty() {
        return Vec::new();
    }
    let n = (sym.len() as f64 * fs / baud) as usize;
    let f: Vec<f32> = (0..n)
        .map(|i| sym[((i as f64 * baud / fs) as usize).min(sym.len() - 1)])
        .collect();
    let sigma = 2f64.ln().sqrt() / (2.0 * PI * bt) * fs / baud;
    let hw = (3.0 * sigma).ceil() as i64;
    let k: Vec<f64> = (-hw..=hw)
        .map(|i| (-0.5 * (i * i) as f64 / (sigma * sigma)).exp())
        .collect();
    let ks: f64 = k.iter().sum();
    let mut m = FmMod::default();
    (0..n as i64)
        .map(|i| {
            let mut a = 0.0;
            for j in -hw..=hw {
                let q = i + j;
                if q >= 0 && q < n as i64 {
                    a += f[q as usize] as f64 * k[(j + hw) as usize];
                }
            }
            m.step(off + dev * a / ks, fs)
        })
        .collect()
}

pub fn generator() -> Box<dyn Generator> {
    let bits = stream(1, 3000, 9);
    Box::new(LoopGen::new(
        ID,
        rtk_signal(&bits, Coding::G3ruh, false, 9600.0, 2400.0, 0.5, 0.0, RATE),
        0.01,
        9,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    #[test]
    fn crc_check_value() {
        assert_eq!(crc24q(b"123456789"), 0xCDE703);
        let f = msg1005(1);
        assert_eq!(crc24q(&f), 0);
        assert_eq!(f.len(), 25);
    }

    fn check(what: &str, o: &onair_core::RxOutput) {
        assert_eq!(fact_num(o, "frames"), 12.0, "{what}: {}", status_text(o));
        assert_eq!(o.decodes.len(), 12, "{what}");
        for ty in ["1005", "1074", "1008", "1124"] {
            assert_eq!(fact_num(o, &format!("type {ty}")), 3.0, "{what} {ty}");
        }
        assert_eq!(fact_num(o, "reference station ID"), 1234.0, "{what}");
        let e = ecef(BASE.0, BASE.1, BASE.2);
        let v: Vec<f64> = fact(o, "ECEF")
            .split_whitespace()
            .filter_map(|s| s.parse().ok())
            .collect();
        assert_eq!(v.len(), 3, "{what}");
        let dist = ((v[0] - e[0]).powi(2) + (v[1] - e[1]).powi(2) + (v[2] - e[2]).powi(2)).sqrt();
        assert!(dist < 1.0, "{what}: {dist}");
        let p: Vec<f64> = fact(o, "position")
            .split_whitespace()
            .filter_map(|s| s.parse().ok())
            .collect();
        assert!(
            (p[0] - BASE.0).abs() < 2e-5
                && (p[1] - BASE.1).abs() < 2e-5
                && (p[2] - BASE.2).abs() < 1.0,
            "{what}: {p:?}"
        );
        assert!(
            fact(o, "satellites GPS").starts_with("5 satellites, 2 signals"),
            "{what}"
        );
        assert!(
            fact(o, "satellites BeiDou").starts_with("3 satellites, 2 signals"),
            "{what}"
        );
        assert!(fact(o, "antenna").contains("TRM57971.00"), "{what}");
    }

    #[test]
    fn links() {
        let cases = [
            (
                "GMSK 9600 NRZ",
                9600.0,
                2400.0,
                0.5,
                0.0,
                Coding::Nrz,
                false,
                "9600 bit/s, NRZ",
            ),
            (
                "GMSK 9600 G3RUH",
                9600.0,
                2400.0,
                0.5,
                0.0,
                Coding::G3ruh,
                false,
                "G3RUH",
            ),
            (
                "GMSK 9600 NRZI +1.5 kHz",
                9600.0,
                2400.0,
                0.5,
                1500.0,
                Coding::Nrzi,
                false,
                "NRZI",
            ),
            (
                "2-FSK 19200 NRZ",
                19200.0,
                4800.0,
                0.5,
                0.0,
                Coding::Nrz,
                false,
                "19200",
            ),
            (
                "4-FSK 19200 NRZ",
                9600.0,
                1200.0,
                1.0,
                0.0,
                Coding::Nrz,
                true,
                "4-FSK",
            ),
            (
                "4-FSK 19200 G3RUH -1 kHz",
                9600.0,
                1200.0,
                1.0,
                -1000.0,
                Coding::G3ruh,
                true,
                "4-FSK",
            ),
        ];
        for (what, baud, dev, bt, off, c, four, link) in cases {
            let idle = (baud * if four { 2.0 } else { 1.0 } * 0.35) as usize;
            let mut x = rtk_signal(&stream(3, idle, 12345), c, four, baud, dev, bt, off, RATE);
            // 0.002 per part at unit amplitude: SNR about 51 dB in the 100 kHz working band
            add_noise(&mut x, 0.002, 7);
            let o = run(receiver().as_mut(), &x, 4096);
            check(what, &o);
            assert!(
                fact(&o, "link").contains(link),
                "{what}: {}",
                fact(&o, "link")
            );
            if off != 0.0 {
                assert!(
                    (fact_num(&o, "carrier offset") - off).abs() < 300.0,
                    "{what}"
                );
            }
        }
    }

    #[test]
    fn noise_threshold_blocks_robust() {
        // SNR 15 dB in the 13 kHz channel (sigma per part for unit power over the 100 kHz working rate)
        let sigma = (10f64.powf(-1.5) * RATE / 26e3 / 2.0).sqrt();
        let x0 = rtk_signal(
            &stream(3, 3360, 12345),
            Coding::G3ruh,
            false,
            9600.0,
            2400.0,
            0.5,
            700.0,
            RATE,
        );
        let mut x = x0.clone();
        add_noise(&mut x, sigma, 3);
        let o = run(receiver().as_mut(), &x, 4096);
        assert_eq!(o.decodes.len(), 12, "15 dB: {}", status_text(&o));
        let want: Vec<String> = run(receiver().as_mut(), &x0, 4096)
            .decodes
            .iter()
            .map(|d| d.summary.clone())
            .collect();
        for b in [1, 37] {
            let got: Vec<String> = run(receiver().as_mut(), &x0, b)
                .decodes
                .iter()
                .map(|d| d.summary.clone())
                .collect();
            assert_eq!(got, want, "block {b}");
        }
        let mut n = vec![C32::new(0.0, 0.0); (RATE * 4.0) as usize];
        add_noise(&mut n, 1.0, 11);
        let o = run(receiver().as_mut(), &n, 4096);
        assert!(o.decodes.is_empty());
        assert!(fact(&o, "frames").is_empty());
        robustness(receiver(), RATE);
    }
}
