// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Pieces shared by the Meteomodem M10 / M20 decoders and the DFM decoder: the M10 checksum, the NTC thermistor, the
//! differential Manchester line code with its sync, GPS week repair, and a sync search over a hard symbol stream.
//!
//! Sources (facts only): rs1729/RS demod/mod/m10m20mod.c (frame layout, update_checkM10, the sync symbols),
//! oe5hpm/dxlAPRS src/sondeudp.c (the M10 sync word 0x649F20).

use super::bits::Fix;

/// A 16-bit linear checksum (rs1729 update_checkM10).
pub fn m10_update(c: u16, b: u8) -> u16 {
    let ci = i32::from(c);
    let c1 = ci & 0xFF;
    let mut bb = i32::from(b);
    bb = ((bb >> 1) | ((bb & 1) << 7)) & 0xFF;
    bb ^= (bb >> 2) & 0xFF;
    let t6 = (ci & 1) ^ ((ci >> 2) & 1) ^ ((ci >> 4) & 1);
    let t7 = ((ci >> 1) & 1) ^ ((ci >> 3) & 1) ^ ((ci >> 5) & 1);
    let t = (ci & 0x3F) | (t6 << 6) | (t7 << 7);
    let mut s = (ci >> 7) & 0xFF;
    s ^= (s >> 2) & 0xFF;
    let c0 = bb ^ t ^ s;
    (((c1 << 8) | c0) & 0xFFFF) as u16
}

pub fn m10_check(msg: &[u8]) -> u16 {
    msg.iter().fold(0, |c, &b| m10_update(c, b))
}

/// Length byte first, then msg[0..len-2] (the M20 block check).
pub fn m10_block_check(len: usize, msg: &[u8]) -> u16 {
    let mut cs = m10_update(0, len as u8);
    for &b in msg.iter().take(len.saturating_sub(2)) {
        cs = m10_update(cs, b);
    }
    cs
}

/// rs1729: a week above 4000 is garbage; below 1304 is a 10-bit roll-over; roll forward while before 2018.
pub fn fix_trimble_week(week: i32) -> i32 {
    if !(0..=4000).contains(&week) {
        return -1;
    }
    let mut w = week;
    if w < 1304 {
        w += 1024;
    }
    while w < 2000 {
        w += 1024;
    }
    w
}

pub fn gps_to_unix_leap(week: i32, tow: f64, leap: f64) -> f64 {
    super::geo::GPS_EPOCH_UNIX + 604800.0 * f64::from(week) + tow - leap
}

pub fn unix_to_gps_leap(unix: f64, leap: f64) -> (i32, f64) {
    let g = unix - super::geo::GPS_EPOCH_UNIX + leap;
    let w = (g / 604800.0).floor();
    (w as i32, g - w * 604800.0)
}

/// 1/T = p0 + p1 ln R + p2 ln^2 R + p3 ln^3 R. Below -270 when R <= 0.
pub fn steinhart_temp(r: f64, p: &[f64; 4]) -> f64 {
    if !(r > 0.0) {
        return -300.0;
    }
    let l = r.ln();
    1.0 / (p[0] + l * (p[1] + l * (p[2] + l * p[3]))) - 273.15
}

pub fn steinhart_resistance(temp_c: f64, p: &[f64; 4]) -> f64 {
    let inv_t = 1.0 / (temp_c + 273.15);
    let mut l = 10e3f64.ln();
    for _ in 0..60 {
        let f = p[0] + l * (p[1] + l * (p[2] + l * p[3])) - inv_t;
        let df = p[1] + l * (2.0 * p[2] + l * 3.0 * p[3]);
        let st = f / df;
        l -= st;
        if st.abs() < 1e-12 {
            break;
        }
    }
    l.exp()
}

/// rs1729 m10m20mod.c get_Temp: Shibaura PB5-41E thermistor.
pub const M10_POLY: [f64; 4] = [
    1.07303516e-03,
    2.41296733e-04,
    2.26744154e-06,
    6.52855181e-08,
];
const M10_RS: [f64; 3] = [12.1e3, 36.5e3, 475.0e3];
const M10_RP: [f64; 3] = [1e20, 330.0e3, 2000.0e3];

/// Temperature of a 12-bit ADC value in one of three ranges.
pub fn m10_ntc_temp(scale: i32, adc: i32) -> Option<f64> {
    if !(0..=2).contains(&scale) || adc <= 0 || adc >= 4095 {
        return None;
    }
    let s = scale as usize;
    let x = (4095.0 - f64::from(adc)) / f64::from(adc);
    let den = x - M10_RS[s] / M10_RP[s];
    if !(den > 0.0) {
        return None;
    }
    let t = steinhart_temp(M10_RS[s] / den, &M10_POLY);
    (-120.0..=60.0).contains(&t).then_some(t)
}

/// Inverse: (scale, adc).
pub fn m10_ntc_adc(temp_c: f64) -> Option<(i32, i32)> {
    let r = steinhart_resistance(temp_c, &M10_POLY);
    for sc in 0..3 {
        let x = M10_RS[sc] / r + M10_RS[sc] / M10_RP[sc];
        let a = 4095.0 / (1.0 + x);
        if a > 300.0 && a < 3800.0 {
            return Some((sc as i32, a.round() as i32));
        }
    }
    None
}

/// 2 symbols per bit at 9600 symbols/s: a level change at every bit boundary, a 1 has a second change in the middle.
pub const DM_SYNC: &str = "11001100110011001010011001001100";

pub fn word32(s: &str) -> u32 {
    s.bytes().fold(0, |w, c| (w << 1) | u32::from(c == b'1'))
}

pub struct DmWriter {
    pub out: Vec<u8>,
    level: u8,
}

impl Default for DmWriter {
    fn default() -> Self {
        Self::new()
    }
}

impl DmWriter {
    pub fn new() -> DmWriter {
        DmWriter {
            out: Vec::new(),
            level: 0,
        }
    }
    pub fn bit(&mut self, b: u8) {
        self.level ^= 1;
        self.out.push(self.level);
        if b & 1 == 1 {
            self.level ^= 1;
        }
        self.out.push(self.level);
    }
    pub fn byte(&mut self, v: u8) {
        for i in (0..8).rev() {
            self.bit((v >> i) & 1);
        }
    }
    pub fn sync(&mut self) {
        if self.level != 0 {
            self.bit(0);
        }
        self.out
            .extend(DM_SYNC.bytes().map(|c| u8::from(c == b'1')));
        self.level = 0;
    }
}

/// One sync found in the stream.
#[derive(Clone, Copy, Debug)]
pub struct Cand {
    pub start: u64,
    pub err: u32,
    pub inv: bool,
    pub need: usize,
    pub checked: bool,
}

const MAX_PEND: usize = 64;

/// A 32-symbol sync search over a hard symbol stream (either polarity), keeping the symbols the candidates need.
pub struct SyncSearch {
    word: u32,
    max_err: u32,
    pub buf: Vec<u8>,
    pub base: u64,
    pub total: u64,
    reg: u64,
    pub good_end: u64,
    pub pend: Vec<Cand>,
}

impl SyncSearch {
    pub fn new(word: u32, max_err: u32) -> SyncSearch {
        SyncSearch {
            word,
            max_err,
            buf: Vec::new(),
            base: 0,
            total: 0,
            reg: 0,
            good_end: 0,
            pend: Vec::new(),
        }
    }
    pub fn reset(&mut self) {
        self.buf.clear();
        self.pend.clear();
        self.base = 0;
        self.total = 0;
        self.reg = 0;
        self.good_end = 0;
    }
    /// Append symbols and note sync candidates.
    pub fn feed(&mut self, sym: &[u8]) {
        for &s in sym {
            let s = s & 1;
            self.buf.push(s);
            self.reg = (self.reg << 1) | u64::from(s);
            self.total += 1;
            if self.total < 32 {
                continue;
            }
            let en = (self.reg as u32 ^ self.word).count_ones();
            let ei = 32 - en;
            let err = en.min(ei);
            if err > self.max_err {
                continue;
            }
            let start = self.total - 32;
            if start < self.good_end {
                continue;
            }
            let mut merged = false;
            for c in self.pend.iter_mut() {
                if c.checked {
                    continue;
                }
                if c.start.abs_diff(start) <= 8 {
                    if err < c.err {
                        c.start = start;
                        c.err = err;
                        c.inv = ei < en;
                    }
                    merged = true;
                    break;
                }
            }
            if !merged {
                if self.pend.len() >= MAX_PEND {
                    self.pend.remove(0);
                }
                self.pend.push(Cand {
                    start,
                    err,
                    inv: ei < en,
                    need: 0,
                    checked: false,
                });
            }
        }
    }
    /// Drop symbols no candidate needs.
    pub fn trim(&mut self) {
        let mut keep = self.total.saturating_sub(96);
        for c in &self.pend {
            keep = keep.min(c.start);
        }
        keep = keep.max(self.total.saturating_sub(1 << 16));
        if keep > self.base + 8192 {
            let n = ((keep - self.base) as usize).min(self.buf.len());
            self.buf.drain(..n);
            self.base += n as u64;
            self.pend.retain(|c| c.start >= self.base);
        }
    }
    /// The symbol at absolute index `i`, if kept.
    pub fn at(&self, i: u64) -> Option<u8> {
        if i < self.base {
            return None;
        }
        self.buf.get((i - self.base) as usize).copied()
    }
    /// `n` bytes of diff-Manchester code from symbol `first` (bit = the two symbols differ).
    pub fn dm_bytes(&self, first: u64, n: usize) -> Option<Vec<u8>> {
        if first < self.base || first + n as u64 * 16 > self.base + self.buf.len() as u64 {
            return None;
        }
        let o = (first - self.base) as usize;
        Some(
            (0..n)
                .map(|i| {
                    (0..8).fold(0u8, |v, j| {
                        let a = o + i * 16 + j * 2;
                        (v << 1) | (self.buf[a] ^ self.buf[a + 1])
                    })
                })
                .collect(),
        )
    }
}

/// What an M10-family frame type adds to the shared decoder.
pub trait DmSpec: Send {
    const TYPE: &'static str;
    const RATE: f64;
    /// Total frame length from the first two bytes, 0 to reject.
    fn frame_length(b0: u8, b1: u8) -> usize;
    /// A complete frame: Some(fix) when the checksum is right.
    fn parse(f: &[u8]) -> Option<Fix>;
}

pub struct DmDecoder<S: DmSpec> {
    ss: SyncSearch,
    _s: std::marker::PhantomData<S>,
}

impl<S: DmSpec> Default for DmDecoder<S> {
    fn default() -> Self {
        Self::new()
    }
}

impl<S: DmSpec> DmDecoder<S> {
    pub fn new() -> Self {
        DmDecoder {
            ss: SyncSearch::new(word32(DM_SYNC), 4),
            _s: std::marker::PhantomData,
        }
    }
}

impl<S: DmSpec> super::bits::BitDecoder for DmDecoder<S> {
    fn typ(&self) -> &'static str {
        S::TYPE
    }
    fn symbol_rate(&self) -> f64 {
        S::RATE
    }
    fn reset(&mut self) {
        self.ss.reset();
    }
    fn push(&mut self, sym: &[u8], _soft: Option<&[f32]>, _t: f64, out: &mut Vec<Fix>) {
        self.ss.feed(sym);
        if !self.ss.pend.is_empty() {
            let mut pend = std::mem::take(&mut self.ss.pend);
            pend.sort_by_key(|c| c.start);
            let mut keep = Vec::new();
            for mut c in pend {
                if c.start < self.ss.good_end {
                    continue;
                }
                if !c.checked {
                    if self.ss.total < c.start + 32 + 32 + 8 {
                        keep.push(c);
                        continue;
                    }
                    let Some(hd) = self.ss.dm_bytes(c.start + 32, 2) else {
                        continue;
                    };
                    c.need = S::frame_length(hd[0], hd[1]);
                    if c.need < 2 {
                        continue;
                    }
                    c.checked = true;
                }
                if self.ss.total < c.start + 32 + c.need as u64 * 16 {
                    keep.push(c);
                    continue;
                }
                let Some(fr) = self.ss.dm_bytes(c.start + 32, c.need) else {
                    continue;
                };
                match S::parse(&fr) {
                    Some(fx) => {
                        out.push(fx);
                        self.ss.good_end = c.start + 32 + c.need as u64 * 16;
                    }
                    None => {
                        let mut bad = Fix::new(S::TYPE);
                        bad.crc_ok = false;
                        out.push(bad);
                    }
                }
            }
            self.ss.pend = keep;
        }
        self.ss.trim();
    }
}

/// FNV-1a of a text (for serial numbers that do not fit a type's format).
pub fn fnv(s: &str) -> u32 {
    s.bytes().fold(2166136261u32, |h, c| {
        (h ^ u32::from(c)).wrapping_mul(16777619)
    })
}

pub fn clamp16(v: f64) -> u16 {
    v.round().clamp(-32768.0, 32767.0) as i16 as u16
}

pub fn heading(ve: f64, vn: f64) -> f64 {
    let h = ve.atan2(vn).to_degrees();
    if h < 0.0 { h + 360.0 } else { h }
}

/// Plausible position.
pub fn pos_ok(lat: f64, lon: f64, alt: f64) -> bool {
    lat.abs() <= 90.0
        && lon.abs() <= 180.0
        && !(lat == 0.0 && lon == 0.0)
        && alt > -1000.0
        && alt < 100000.0
}
