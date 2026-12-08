// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The OGN tracker radio protocol (the FLARM air format with its own sync word and an LDPC code): 868.2 and 868.4 MHz,
//! 100 kchip/s Manchester 2-FSK, sync 0x0AF3656C (chips AA66 55A5 9699 965A), a 26 byte packet: 20 bytes of data (the
//! position words scrambled with TEA) and 6 bytes of (208,160) LDPC parity. Packet layout and value coding follow OGN-Tracker
//! (Pawel Jalocha) as carried in SoftRF (ogn.h), GPL-3.0; the LDPC tables are copied (`ogn_ldpc`). Receive only.

use super::ogn_ldpc::{PARITY_CHECK, PARITY_GEN};
use super::{Dec, Facts, Sink};
use crate::util::lowpass;
use onair_core::{Complex32, TableOut};
use onair_dsp::{ComplexFir, Resampler};
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::sync::LazyLock;

fn rd32(p: &[u8]) -> u32 {
    u32::from_le_bytes([p[0], p[1], p[2], p[3]])
}
fn wr32(p: &mut [u8], v: u32) {
    p[..4].copy_from_slice(&v.to_le_bytes());
}
fn tea(d: &mut [u32], enc: bool) {
    const LOOPS: u32 = 8;
    const DELTA: u32 = 0x9e3779b9;
    let (mut a, mut b) = (d[0], d[1]);
    if enc {
        let mut s = 0u32;
        for _ in 0..LOOPS {
            s = s.wrapping_add(DELTA);
            a = a.wrapping_add((b << 4) ^ b.wrapping_add(s) ^ (b >> 5));
            b = b.wrapping_add((a << 4) ^ a.wrapping_add(s) ^ (a >> 5));
        }
    } else {
        let mut s = DELTA.wrapping_mul(LOOPS);
        for _ in 0..LOOPS {
            b = b.wrapping_sub((a << 4) ^ a.wrapping_add(s) ^ (a >> 5));
            a = a.wrapping_sub((b << 4) ^ b.wrapping_add(s) ^ (b >> 5));
            s = s.wrapping_sub(DELTA);
        }
    }
    d[0] = a;
    d[1] = b;
}
/// The floating formats: two range bits over `mant` bits, step 1, 2, 4, 8.
fn ur(v: u32, mant: u32) -> u32 {
    let r = v >> mant;
    let v = v & ((1 << mant) - 1);
    let b = 1u32 << mant;
    match r {
        0 => v,
        1 => b + 1 + (v << 1),
        2 => 3 * b + 2 + (v << 2),
        _ => 7 * b + 4 + (v << 3),
    }
}
fn sr(v: u32, mant: u32) -> i32 {
    let m = ur(v & ((1 << (mant + 2)) - 1), mant) as i32;
    if (v >> (mant + 2)) & 1 != 0 { -m } else { m }
}
fn chk_byte(row: usize, byte: usize) -> u32 {
    (PARITY_CHECK[row][byte >> 2] >> ((byte & 3) * 8)) & 0xFF
}

/// The transmit-side scrambling (for the generator).
pub fn ogn_whiten(p: &mut [u8; 26]) {
    let mut d = [0u32; 4];
    for (i, v) in d.iter_mut().enumerate() {
        *v = rd32(&p[4 + 4 * i..]);
    }
    tea(&mut d[..2], true);
    tea(&mut d[2..], true);
    for (i, v) in d.iter().enumerate() {
        wr32(&mut p[4 + 4 * i..], *v);
    }
}
/// Failed checks of the (208,160) code.
pub fn ogn_parity_errors(p: &[u8; 26]) -> u32 {
    let mut bad = 0;
    for r in 0..48 {
        let c: u32 = (0..26)
            .map(|b| (p[b] as u32 & chk_byte(r, b)).count_ones())
            .sum();
        bad += c & 1;
    }
    bad
}
/// Writes bytes 20 .. 25 from bytes 0 .. 19.
pub fn ogn_parity(p: &mut [u8; 26]) {
    p[20..].fill(0);
    for r in 0..48 {
        let c: u32 = (0..20)
            .map(|b| (p[b] as u32 & ((PARITY_GEN[r][b >> 2] >> ((b & 3) * 8)) & 0xFF)).count_ones())
            .sum();
        if c & 1 != 0 {
            p[20 + r / 8] |= 1 << (r % 8);
        }
    }
}

static MAPPING: LazyLock<Vec<Vec<usize>>> = LazyLock::new(|| {
    (0..48)
        .map(|r| {
            let mut v = Vec::new();
            for b in 0..26 {
                for k in 0..8 {
                    if (chk_byte(r, b) >> k) & 1 != 0 {
                        v.push(b * 8 + (7 - k));
                    }
                }
            }
            v
        })
        .collect()
});

/// Gallager-style bit flipping on the 208 bits, weakest evidence first. `soft`: > 0 means a one; bits numbered byte by
/// byte, most significant first.
pub fn ogn_repair(p: &mut [u8; 26], soft: &[f32; 208], iters: usize) -> bool {
    let mut b = [0u8; 208];
    for i in 0..208 {
        b[i] = (p[i / 8] >> (7 - i % 8)) & 1;
    }
    for _ in 0..iters {
        let mut fail = [0u32; 208];
        let mut total = 0;
        for r in MAPPING.iter() {
            let par = r.iter().fold(0u8, |a, &k| a ^ b[k]);
            if par != 0 {
                total += 1;
                for &k in r {
                    fail[k] += 1;
                }
            }
        }
        if total == 0 {
            p.fill(0);
            for i in 0..208 {
                p[i / 8] |= b[i] << (7 - i % 8);
            }
            return true;
        }
        let mut best = None;
        let mut best_m = 1e30f32;
        for i in 0..208 {
            if fail[i] >= 2 {
                let m = soft[i].abs() * 0.5 / fail[i] as f32;
                let q = m + if (soft[i] > 0.0) == (b[i] != 0) {
                    0.0
                } else {
                    -1.0
                };
                if q < best_m {
                    best_m = q;
                    best = Some(i);
                }
            }
        }
        if best.is_none() {
            for i in 0..208 {
                if fail[i] > 0 && soft[i].abs() < best_m {
                    best_m = soft[i].abs();
                    best = Some(i);
                }
            }
        }
        let Some(k) = best else { return false };
        b[k] ^= 1;
    }
    false
}

/// A parsed packet.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct OgnPacket {
    pub address: u32,
    pub addr_type: u32,
    pub other: bool,
    pub encrypted: bool,
    pub emergency: bool,
    pub relay: u32,
    pub addr_parity_ok: bool,
    pub lat: f64,
    pub lon: f64,
    pub alt_m: i32,
    pub speed_ms: f32,
    pub heading_deg: f32,
    pub climb_ms: f32,
    pub turn_deg_s: f32,
    pub acft_type: u32,
    pub fix_quality: u32,
    pub second: u32,
    pub stealth: bool,
}

/// Dewhitens a copy; an encrypted packet's position fields are left at zero.
pub fn ogn_parse(p: &[u8; 26]) -> OgnPacket {
    let mut w = [0u32; 5];
    for (i, v) in w.iter_mut().enumerate() {
        *v = rd32(&p[4 * i..]);
    }
    let h = w[0];
    let mut o = OgnPacket {
        address: h & 0xFFFFFF,
        addr_type: (h >> 24) & 3,
        other: (h >> 26) & 1 != 0,
        relay: (h >> 28) & 3,
        encrypted: (h >> 30) & 1 != 0,
        emergency: (h >> 31) & 1 != 0,
        addr_parity_ok: (h & 0x0FFFFFFF).count_ones() & 1 == 0,
        ..OgnPacket::default()
    };
    if o.encrypted {
        return o;
    }
    tea(&mut w[1..3], false);
    tea(&mut w[3..5], false);
    let lat = ((w[1] << 8) as i32) >> 8;
    let lon = ((w[2] << 8) as i32) >> 8;
    o.lat = (lat as f64 * 8.0 + 4.0) * 0.0001 / 60.0;
    o.lon = (lon as f64 * 16.0 + 8.0) * 0.0001 / 60.0;
    o.second = (w[1] >> 24) & 0x3F;
    o.fix_quality = w[1] >> 30;
    o.alt_m = ur(w[3] & 0x3FFF, 12) as i32;
    o.speed_ms = ur((w[3] >> 14) & 0x3FF, 8) as f32 * 0.1;
    o.turn_deg_s = sr((w[3] >> 24) & 0xFF, 5) as f32 * 0.1;
    o.heading_deg = ((((w[4] & 0x3FF) * 3600 + 512) >> 10) as f32) * 0.1;
    o.climb_ms = sr((w[4] >> 10) & 0x1FF, 6) as f32 * 0.1;
    o.stealth = (w[4] >> 19) & 1 != 0;
    o.acft_type = (w[4] >> 20) & 0xF;
    o
}

// ---------------------------------------------------------------- receiver

const SPS: usize = 4;
const CHIPS: usize = 416;
const SYNC: u64 = 0xAA6655A59699965A;
const MAX_SYNC_ERR: u32 = 7;
const CH: [f64; 2] = [868.2e6, 868.4e6];
const NOMINAL: f64 = 868.3e6;
const WORK: f64 = 100e3 * SPS as f64;

#[derive(Clone)]
struct Ph {
    reg: u64,
    ema: f32,
    left: usize,
    inv: bool,
    soft: [f32; CHIPS],
}

struct Chan {
    hz: f64,
    on: bool,
    phase: f64,
    lp: ComplexFir,
    rs: Resampler,
    mix: Vec<Complex32>,
    f1: Vec<Complex32>,
    y: Vec<Complex32>,
    prev: Complex32,
    buf: [f32; SPS],
    n: u64,
    integ: f32,
    ph: Vec<Ph>,
}

impl Chan {
    fn new(fs: f64) -> Chan {
        Chan {
            hz: 0.0,
            on: true,
            phase: 0.0,
            lp: lowpass(fs, 85e3, 140e3),
            rs: Resampler::with_passband(fs, WORK, 0.6),
            mix: Vec::new(),
            f1: Vec::new(),
            y: Vec::new(),
            prev: Complex32::new(1.0, 0.0),
            buf: [0.0; SPS],
            n: 0,
            integ: 0.0,
            ph: vec![
                Ph {
                    reg: 0,
                    ema: 0.0,
                    left: 0,
                    inv: false,
                    soft: [0.0; CHIPS]
                };
                SPS
            ],
        }
    }
}

pub struct Ogn {
    fs: f64,
    freq: f64,
    ch: [Chan; 2],
    packets: u64,
    repaired: u64,
    encrypted: u64,
    syncs: u64,
    seen: BTreeMap<u32, (u32, String)>,
    work_n: u64,
    last_n: u64,
    last_key: [u8; 26],
}

impl Ogn {
    pub fn new(fs: f64) -> Ogn {
        let mut o = Ogn {
            fs,
            freq: NOMINAL,
            ch: [Chan::new(fs), Chan::new(fs)],
            packets: 0,
            repaired: 0,
            encrypted: 0,
            syncs: 0,
            seen: BTreeMap::new(),
            work_n: 0,
            last_n: 0,
            last_key: [0; 26],
        };
        o.place();
        o
    }
    fn place(&mut self) {
        for i in 0..2 {
            self.ch[i].hz = CH[i] - self.freq;
            self.ch[i].on = self.ch[i].hz.abs() + 90e3 < 0.49 * self.fs;
        }
    }
    fn process(&mut self, idx: usize, x: &[Complex32], s: &mut Sink) {
        let c = &mut self.ch[idx];
        c.mix.clear();
        c.mix.extend_from_slice(x);
        crate::util::mix(&mut c.mix, -c.hz, self.fs, &mut c.phase);
        c.lp.process(&c.mix, &mut c.f1);
        c.rs.process(&c.f1, &mut c.y);
        let y = std::mem::take(&mut c.y);
        let scale = 1.0 / (2.0 * PI * 50e3 / WORK) as f32; // +-1 at the nominal deviation
        for &v in &y {
            let c = &mut self.ch[idx];
            let mut f = (v * c.prev.conj()).arg() * scale;
            if !f.is_finite() {
                f = 0.0;
            }
            c.prev = v;
            let k = (c.n % SPS as u64) as usize;
            c.integ += f - c.buf[k];
            c.buf[k] = f;
            c.n += 1;
            let p = (c.n % SPS as u64) as usize;
            let val = c.integ / SPS as f32;
            if idx == 0 || !self.ch[0].on {
                self.work_n += 1;
            }
            self.chip(idx, p, val, s);
        }
        self.ch[idx].y = y;
    }
    fn chip(&mut self, idx: usize, pi: usize, v: f32, s: &mut Sink) {
        let p = &mut self.ch[idx].ph[pi];
        if p.left > 0 {
            p.soft[CHIPS - p.left] = v;
            p.left -= 1;
            if p.left == 0 {
                p.reg = 0;
                let ph = p.clone();
                self.finish(idx, &ph, s);
            }
            return;
        }
        p.ema += (v - p.ema) * (1.0 / 32.0); // the mean of balanced Manchester chips: the carrier offset
        p.reg = (p.reg << 1) | if v > p.ema { 1 } else { 0 };
        let e = (p.reg ^ SYNC).count_ones();
        let ei = 64 - e;
        if e <= MAX_SYNC_ERR || ei <= MAX_SYNC_ERR {
            p.left = CHIPS;
            p.inv = ei < e;
            self.syncs += 1;
            s.energy();
        }
    }
    fn finish(&mut self, idx: usize, p: &Ph, s: &mut Sink) {
        let mut b = [0u8; 26];
        let mut soft = [0f32; 208];
        for i in 0..208 {
            let mut v = p.soft[2 * i + 1] - p.soft[2 * i]; // bit 1 is chips 01
            if p.inv {
                v = -v;
            }
            soft[i] = v;
            if v > 0.0 {
                b[i / 8] |= 1 << (7 - i % 8);
            }
        }
        let mut fixed = false;
        if ogn_parity_errors(&b) > 0 {
            if !ogn_repair(&mut b, &soft, 30) {
                s.bad();
                return;
            }
            fixed = true;
        }
        if self.work_n.saturating_sub(self.last_n) < (0.004 * WORK) as u64 && b == self.last_key {
            return;
        }
        self.last_n = self.work_n;
        self.last_key = b;
        let o = ogn_parse(&b);
        if !o.addr_parity_ok {
            s.bad();
            return;
        }
        self.packets += 1;
        if fixed {
            self.repaired += 1;
        }
        s.good(0.0, 0.0);
        const KTYPE: [&str; 4] = ["random", "ICAO", "FLARM", "OGN"];
        let id = format!("{:06X} {}", o.address, KTYPE[o.addr_type as usize]);
        let ch = if idx == 1 { "868.4" } else { "868.2" };
        const KAC: [&str; 16] = [
            "unknown",
            "glider",
            "tow plane",
            "helicopter",
            "skydiver",
            "drop plane",
            "hang glider",
            "paraglider",
            "powered aircraft",
            "jet",
            "UFO",
            "balloon",
            "airship",
            "UAV",
            "ground support",
            "static",
        ];
        let e = self
            .seen
            .entry((o.addr_type << 24) | o.address)
            .or_insert((0, String::new()));
        e.0 += 1;
        if o.encrypted {
            self.encrypted += 1;
            e.1 = "position encrypted".into();
            s.row(
                "Encrypted",
                &id,
                &format!("{ch} MHz, position encrypted, not read"),
                0.0,
                None,
            );
            return;
        }
        if o.other {
            s.row(
                "Status",
                &id,
                &format!("{ch} MHz, status or information packet"),
                0.0,
                None,
            );
            return;
        }
        let txt = format!(
            "{}, {} m, {:.1} m/s, heading {:.0}, climb {:.1} m/s, relay {}, {} MHz",
            KAC[o.acft_type as usize], o.alt_m, o.speed_ms, o.heading_deg, o.climb_ms, o.relay, ch
        );
        e.1 = format!("{:.5} {:.5}, {}", o.lat, o.lon, txt);
        if self.seen.len() > 2000 {
            self.seen.clear();
        }
        s.row("Position", &id, &txt, 0.0, Some((o.lat, o.lon)));
    }
}

impl Dec for Ogn {
    fn feed(&mut self, x: &[Complex32], s: &mut Sink) {
        for i in 0..2 {
            if self.ch[i].on {
                self.process(i, x, s);
            }
        }
    }
    fn reset(&mut self) {
        self.ch = [Chan::new(self.fs), Chan::new(self.fs)];
        self.place();
    }
    fn set_freq(&mut self, hz: f64) {
        if hz > 0.0 {
            self.freq = hz;
            self.place();
        }
    }
    fn fill(&self, t: &mut Facts) {
        t.headline = if self.packets > 0 {
            format!("{} trackers, {} packets", self.seen.len(), self.packets)
        } else {
            "listening on 868.2 and 868.4 MHz".into()
        };
        let on = |b: bool| if b { "on" } else { "off" };
        t.fact(
            "channels",
            format!(
                "868.2 MHz {}, 868.4 MHz {}",
                on(self.ch[0].on),
                on(self.ch[1].on)
            ),
        );
        t.fact("repaired", self.repaired.to_string());
        t.fact("encrypted positions", format!("{} counted", self.encrypted));
    }
    fn tables(&self, out: &mut Vec<TableOut>) {
        out.push(TableOut {
            key: "trackers".into(),
            title: "Trackers".into(),
            columns: vec!["address".into(), "packets".into(), "last".into()],
            rows: self
                .seen
                .iter()
                .map(|(k, v)| {
                    vec![
                        format!("{:06X}", k & 0xFFFFFF),
                        v.0.to_string(),
                        v.1.clone(),
                    ]
                })
                .collect(),
        });
    }
}

// ---------------------------------------------------------------- test signal

/// A position packet, whitened and with its parity.
pub fn ogn_packet(addr: u32, acft: u32, lat: f64, lon: f64, alt_m: u32) -> [u8; 26] {
    let mut p = [0u8; 26];
    let mut h = addr | (3 << 24);
    if (h & 0x0FFFFFFF).count_ones() & 1 != 0 {
        h ^= 0x08000000;
    }
    let la = ((lat * 600000.0).round() as i32) >> 3;
    let lo = ((lon * 600000.0).round() as i32) >> 4;
    let w = [
        h,
        (la as u32 & 0xFFFFFF) | (12 << 24),
        lo as u32 & 0xFFFFFF,
        alt_m | (123 << 14),
        512 | (acft << 20),
    ];
    for (i, v) in w.iter().enumerate() {
        wr32(&mut p[4 * i..], *v);
    }
    ogn_whiten(&mut p);
    ogn_parity(&mut p);
    p
}

/// Manchester chips of a packet (bit 1 is chips 01).
pub fn ogn_chips(p: &[u8; 26], preamble: usize) -> Vec<u8> {
    let mut c = Vec::new();
    let mut man = |b: u8| {
        c.push(b ^ 1);
        c.push(b);
    };
    for i in 0..preamble {
        man((i & 1) as u8);
    }
    let s = 0x0AF3656Cu32;
    for i in (0..32).rev() {
        man(((s >> i) & 1) as u8);
    }
    for v in p {
        for i in (0..8).rev() {
            man((v >> i) & 1);
        }
    }
    c
}

/// Two-level FM chips at `chip_rate`, +-dev.
pub fn append_fsk(
    out: &mut Vec<Complex32>,
    chips: &[u8],
    chip_rate: f64,
    fs: f64,
    dev: f64,
    ph: &mut f64,
    ppm: f64,
) {
    let spc = fs / chip_rate * (1.0 + ppm * 1e-6);
    let mut acc = 0.0;
    let mut i = 0;
    while i < chips.len() {
        *ph += 2.0 * PI * if chips[i] != 0 { dev } else { -dev } / fs;
        out.push(Complex32::new(ph.cos() as f32, ph.sin() as f32));
        acc += 1.0;
        if acc >= spc {
            acc -= spc;
            i += 1;
        }
    }
}

/// Packets one after the other, moved to `chan_hz`.
pub fn ogn_scene(fs: f64, chan_hz: f64, pk: &[[u8; 26]], ppm: f64, gap: f64) -> Vec<Complex32> {
    let mut x = vec![Complex32::default(); (fs * 0.01) as usize];
    let mut ph = 0.0;
    for p in pk {
        append_fsk(&mut x, &ogn_chips(p, 8), 100e3, fs, 50e3, &mut ph, ppm);
        x.resize(x.len() + (fs * gap) as usize, Complex32::default());
    }
    let mut p0 = 0.0;
    crate::util::mix(&mut x, chan_hz, fs, &mut p0);
    x
}
