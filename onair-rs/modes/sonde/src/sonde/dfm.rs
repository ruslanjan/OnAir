// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Graw DFM-06, DFM-09, DFM-17: frame builder, symbol builder and decoder.
//!
//! Facts from rs1729/RS demod/mod/dfm09mod.c (cross-checked with einergehtnochrein/ra-firmware src/dfm/dfmgps.c):
//! 2500 symbols/s Manchester (pair 10 = 0, 01 = 1; DFM-06 the opposite), 1250 bit/s. A frame is 280 bits: header 0x45CF,
//! a configuration block of 7 Hamming(8,4) codewords and two data blocks of 13, each block interleaved (bit j of codeword i at
//! L*j+i). Data block: 48 bits and a 4-bit id (0..8). Position mode from id 0: 2 (ellipsoid height + geoid difference in id 5),
//! 3 and 4 (mean sea level). Id 8: date, time and the number of satellites. Configuration: 4-bit channel and a 24 bit float;
//! channels 0..4 are the thermistor measurement (Epcos B57540G0502 polyfit), the battery in channel 5, the serial number in the
//! last channel (two 16 bit halves for DFM-09/17, 6 hex digits for DFM-06).
//! Not in the sources: humidity and pressure of the DFM-09P / 17P, burst / kill timers.

use super::bits::*;
use super::dm::{SyncSearch, fnv, steinhart_resistance, steinhart_temp, word32};
use super::geo;

const HEADER: u32 = 0x45CF;
const FRAME_BITS: usize = 280;
const FRAME_SYMS: u64 = 560;
const RAW_HEADER: &str = "10011010100110010101101001010101";
const CONF_AT: usize = 16;
const DAT1_AT: usize = 72;
const DAT2_AT: usize = 176;
const DFM_POLY: [f64; 4] = [
    1.09698417e-03,
    2.39564629e-04,
    2.48821437e-06,
    5.84354921e-08,
];

/// Hamming(8,4): codeword d0 d1 d2 d3 p0 p1 p2 p3 (d0 first), nibble bit 3 = d0.
pub fn hamming84_encode(n: u8) -> u8 {
    let (d0, d1, d2, d3) = ((n >> 3) & 1, (n >> 2) & 1, (n >> 1) & 1, n & 1);
    let (p0, p1, p2, p3) = (d1 ^ d2 ^ d3, d0 ^ d2 ^ d3, d0 ^ d1 ^ d3, d0 ^ d1 ^ d2);
    (d0 << 7) | (d1 << 6) | (d2 << 5) | (d3 << 4) | (p0 << 3) | (p1 << 2) | (p2 << 1) | p3
}

/// (nibble, 0 clean / 1 corrected / -1 not correctable).
pub fn hamming84_decode(code: u8) -> (u8, i32) {
    const H: [[u8; 8]; 4] = [
        [0, 1, 1, 1, 1, 0, 0, 0],
        [1, 0, 1, 1, 0, 1, 0, 0],
        [1, 1, 0, 1, 0, 0, 1, 0],
        [1, 1, 1, 0, 0, 0, 0, 1],
    ];
    const HE: [u8; 8] = [0x7, 0xB, 0xD, 0xE, 0x8, 0x4, 0x2, 0x1];
    let mut c = [0u8; 8];
    for j in 0..8 {
        c[j] = (code >> (7 - j)) & 1;
    }
    let mut syn = 0u8;
    for row in &H {
        let mut s = 0;
        for j in 0..8 {
            s ^= row[j] & c[j];
        }
        syn = (syn << 1) | s;
    }
    let mut ret = 0;
    if syn != 0 {
        ret = -1;
        if let Some(j) = HE.iter().position(|&h| h == syn) {
            c[j] ^= 1;
            ret = 1;
        }
    }
    ((c[0] << 3) | (c[1] << 2) | (c[2] << 1) | c[3], ret)
}

fn get_bits(b: &[u8], n: usize) -> u32 {
    b.iter()
        .take(n)
        .fold(0u32, |v, &x| (v << 1) | u32::from(x & 1))
}
fn put_bits(b: &mut [u8], at: usize, n: usize, v: u64) {
    for i in 0..n {
        if let Some(x) = b.get_mut(at + i) {
            *x = ((v >> (n - 1 - i)) & 1) as u8;
        }
    }
}

fn fl24(d: u32) -> f32 {
    (d & 0xFFFFF) as f32 / (1u32 << ((d >> 20) & 0xF)) as f32
}

#[derive(Default, Clone)]
struct State {
    cfgchk24: [bool; 9],
    meas24: [f32; 9],
    nul_ch: u32,
    max_ch: u32,
    sn_ch: u32,
    ch_xbit: u32,
    ch_x: [u32; 2],
    sn_x: u32,
    sn6: u32,
    sn: u32,
    sonde_typ: u32,
    ptu_out: u32,
    cfgchk: bool,
    sensor_p: bool,
    rf: f64,
    status0: f64,
    serial: String,
    posmode: i32,
    frnr: i32,
    nsv: i32,
    sek: f64,
    lat: f64,
    lon: f64,
    alt: f64,
    hori_v: f64,
    dir: f64,
    vert_v: f64,
    dmsl: f64,
    have_dmsl: bool,
    date: [i64; 5],
    ts: [f64; 9],
    have: [bool; 9],
}

pub struct Dfm {
    ss: SyncSearch,
    st: State,
    corrected: i32,
    first_t: f64,
    inv: bool,
}

impl Default for Dfm {
    fn default() -> Self {
        Self::new()
    }
}

impl Dfm {
    pub fn new() -> Dfm {
        Dfm {
            ss: SyncSearch::new(word32(RAW_HEADER), 4),
            st: State {
                posmode: -1,
                nsv: -1,
                rf: 220e3,
                ..State::default()
            },
            corrected: 0,
            first_t: -1.0,
            inv: false,
        }
    }

    fn subtype(&self) -> &'static str {
        let s = &self.st;
        let dfm17_0xa = s.sn >= 23_000_000 && self.inv;
        match s.sonde_typ & 0xF {
            0x6 => "DFM-06",
            0x7 | 0x8 => {
                if s.sn6 != 0 {
                    "DFM-06P"
                } else {
                    "PS-15"
                }
            }
            0xA => {
                if dfm17_0xa {
                    "DFM-17"
                } else {
                    "DFM-09"
                }
            }
            0xB => "DFM-17",
            0xC => {
                if s.sensor_p {
                    "DFM-09P"
                } else {
                    "DFM-17"
                }
            }
            0xD => "DFM-17P",
            _ => "DFM",
        }
    }

    fn frame(&mut self, start: u64, inv: bool, t: f64, out: &mut Vec<Fix>) -> bool {
        let mut bits = [0u8; FRAME_BITS];
        let mut viol = 0;
        let iv = u8::from(inv);
        for k in 0..FRAME_BITS {
            let (Some(a), Some(b)) = (
                self.ss.at(start + 2 * k as u64),
                self.ss.at(start + 2 * k as u64 + 1),
            ) else {
                return false;
            };
            let (a, b) = (a ^ iv, b ^ iv);
            viol += i32::from(a == b);
            bits[k] = b;
        }
        if (get_bits(&bits, 16) ^ HEADER).count_ones() > 3 || viol > 40 {
            return false;
        }
        self.inv = inv;
        let ts = start as f64 / FRAME_SYMS as f64;
        let at = [CONF_AT, DAT1_AT, DAT2_AT];
        let l = [7usize, 13, 13];
        let mut ecn = [0i32; 3];
        let mut good = [true; 3];
        let mut nib = [[0u8; 52]; 3];
        for p in 0..3 {
            for i in 0..l[p] {
                let mut cw = 0u8;
                for j in 0..8 {
                    cw = (cw << 1) | bits[at[p] + l[p] * j + i];
                }
                let (nb, r) = hamming84_decode(cw);
                if r < 0 {
                    good[p] = false;
                }
                if r > 0 {
                    ecn[p] += 1;
                }
                for j in 0..4 {
                    nib[p][i * 4 + j] = (nb >> (3 - j)) & 1;
                }
            }
            if ecn[p] > 4 {
                good[p] = false;
            }
        }
        if !good.iter().all(|&g| g) {
            out.push(Fix::new("DFM"));
        }
        if !good.iter().any(|&g| g) {
            return false;
        }
        if self.first_t < 0.0 {
            self.first_t = t;
        }
        for p in 0..3 {
            if good[p] {
                self.corrected += ecn[p];
            }
        }
        if good[0] {
            self.conf_out(&nib[0], ecn[0]);
        }
        for p in 1..3 {
            if !good[p] {
                continue;
            }
            let id = get_bits(&nib[p][48..], 4) as usize;
            if id <= 8 {
                self.st.ts[id] = ts;
                self.st.have[id] = true;
            }
            if self.dat_out(&nib[p]) == 8
                && let Some(fx) = self.make_fix(t)
            {
                out.push(fx);
            }
        }
        true
    }

    fn conf_out(&mut self, cb: &[u8], ec: i32) {
        let inv = self.inv;
        let s = &mut self.st;
        let conf_id = get_bits(cb, 4);
        if conf_id > 4 && get_bits(&cb[8..], 20) == 0 {
            s.nul_ch = get_bits(cb, 8);
        }
        let dfm6typ = (s.nul_ch & 0xF0) == 0x50 && (s.nul_ch & 0x0F) != 0;
        fn reset_cfg(s: &mut State) {
            s.cfgchk24 = [false; 9];
            s.cfgchk = false;
            s.ptu_out = 0;
            s.serial.clear();
        }
        if dfm6typ {
            s.ptu_out = 6;
        }
        if dfm6typ && (s.sonde_typ & 0xF) > 6 {
            s.sonde_typ = 0;
            s.max_ch = conf_id;
            reset_cfg(s);
        }
        if conf_id > 5 && conf_id > s.max_ch && ec == 0 && get_bits(&cb[4..], 4) == 0xC {
            s.max_ch = conf_id;
        }
        if conf_id > 5 && (conf_id == (s.nul_ch >> 4) + 1 || conf_id == s.max_ch) {
            let sn2 = get_bits(cb, 8);
            let sn_ch = (sn2 >> 4) & 0xF;
            if (s.nul_ch & 0x58) == 0x58 {
                let sn6 = get_bits(&cb[4..], 24);
                if sn6 == s.sn6 && sn6 != 0 {
                    s.sonde_typ = 0x100 | sn_ch;
                    s.ptu_out = 6;
                    s.serial = format!("{:06X}", s.sn6);
                } else {
                    s.sonde_typ = 0;
                    reset_cfg(s);
                }
                s.sn6 = sn6;
            } else if (sn2 & 0xF) == 0xC || (sn2 & 0xF) == 0 {
                let val = get_bits(&cb[8..], 20);
                let hl = (val & 0xF) as usize;
                if hl < 2 {
                    if s.sn_ch != sn_ch {
                        s.ch_xbit = 0;
                        s.ch_x = [0, 0];
                        reset_cfg(s);
                    }
                    s.sn_ch = sn_ch;
                    s.ch_x[hl] = (val >> 4) & 0xFFFF;
                    s.ch_xbit |= 1 << hl;
                    if s.ch_xbit == 3 {
                        let sn = (s.ch_x[0] << 16) | s.ch_x[1];
                        if sn == s.sn_x || s.sn_x == 0 {
                            s.sonde_typ = 0x100 | sn_ch;
                            s.sn = sn;
                            s.ptu_out = if (0xA..=0xD).contains(&sn_ch) {
                                sn_ch
                            } else {
                                0
                            };
                            if s.sn6 == 0 || (s.sonde_typ & 0xF) >= 0xA {
                                s.serial = s.sn.to_string();
                            }
                        } else {
                            s.sonde_typ = 0;
                            reset_cfg(s);
                        }
                        s.sn_x = sn;
                        s.ch_xbit = 0;
                    }
                }
            }
        }
        let dfm17_0xa = s.sn >= 23_000_000 && inv;
        if conf_id <= 8 && ec == 0 {
            let c = conf_id as usize;
            s.cfgchk24[c] = true;
            s.meas24[c] = fl24(get_bits(&cb[4..], 24));
            s.cfgchk = false;
            if s.ptu_out >= 5 {
                s.cfgchk = s.cfgchk24[..6].iter().all(|&b| b);
            }
            if s.ptu_out >= 7 {
                s.cfgchk = s.cfgchk && s.cfgchk24[6] && s.cfgchk24[7];
            }
            if s.ptu_out >= 8 {
                s.cfgchk = s.cfgchk && s.cfgchk24[8];
            }
        }
        s.sensor_p = false;
        s.rf = 220e3;
        if s.cfgchk {
            if s.ptu_out >= 0xD || (s.ptu_out >= 0xC && s.meas24[6] < 220e3) {
                s.sensor_p = true;
            }
            if ((s.ptu_out == 0xB || s.ptu_out == 0xC) && !s.sensor_p) || s.ptu_out >= 0xD {
                s.rf = 332e3;
            }
            if s.ptu_out == 0xA && !s.sensor_p && dfm17_0xa {
                s.rf = 332e3;
            }
            if s.ptu_out == 6 && (s.sonde_typ & 0xF) == 8 {
                s.sensor_p = true;
            }
            if s.ptu_out >= 0xA {
                let ofs = if s.sensor_p { 2 } else { 0 };
                if conf_id == 5 + ofs {
                    s.status0 = f64::from(get_bits(&cb[8..], 16)) / 1000.0;
                }
            } else {
                s.status0 = 0.0;
            }
        }
    }

    fn dat_out(&mut self, b: &[u8]) -> u32 {
        let s = &mut self.st;
        let id = get_bits(&b[48..], 4);
        let g = |at: usize, n: usize| get_bits(&b[at..], n);
        let i16v = |at: usize| f64::from(g(at, 16) as u16 as i16);
        let u16v = |at: usize| f64::from(g(at, 16));
        let i32v = |at: usize| f64::from(g(at, 32) as i32);
        if id == 0 {
            let mode = g(16, 8) as i32;
            s.posmode = if mode > 1 && mode < 5 { mode } else { -1 };
            s.frnr = g(24, 8) as i32;
        }
        if s.posmode <= 2 {
            match id {
                1 => s.sek = f64::from(g(32, 16)) / 1000.0,
                2 => {
                    s.lat = i32v(0) / 1e7;
                    s.hori_v = i16v(32) / 100.0;
                }
                3 => {
                    s.lon = i32v(0) / 1e7;
                    s.dir = u16v(32) / 100.0;
                }
                4 => {
                    s.alt = i32v(0) / 100.0;
                    s.vert_v = i16v(32) / 100.0;
                }
                5 => {
                    s.dmsl = i16v(0) / 100.0;
                    s.have_dmsl = true;
                }
                _ => {}
            }
        } else {
            match id {
                0 => {
                    s.sek = f64::from(g(0, 16)) / 1000.0;
                    s.hori_v = i16v(32) / 100.0;
                }
                1 => {
                    s.lat = i32v(0) / 1e7;
                    s.dir = u16v(32) / 100.0;
                }
                2 => {
                    s.lon = i32v(0) / 1e7;
                    s.vert_v = i16v(32) / 100.0;
                }
                3 => s.alt = i32v(0) / 100.0,
                _ => {}
            }
        }
        if id == 8 {
            s.date = [
                i64::from(g(0, 12)),
                i64::from(g(12, 4)),
                i64::from(g(16, 5)),
                i64::from(g(21, 5)),
                i64::from(g(26, 6)),
            ];
            s.nsv = g(32, 8) as i32;
        }
        id
    }

    fn make_fix(&mut self, t: f64) -> Option<Fix> {
        let s = &self.st;
        for id in [0usize, 1, 2, 3, 4, 8] {
            let d = s.ts[8] - s.ts[id];
            if !s.have[id] || !(0.0..6.0).contains(&d) {
                return None;
            }
        }
        if s.serial.is_empty() && self.first_t >= 0.0 && t - self.first_t < 15.0 {
            return None;
        }
        let mut fx = Fix::new("DFM");
        fx.subtype = self.subtype().into();
        fx.serial = s.serial.clone();
        fx.frame = i64::from(s.frnr);
        fx.crc_ok = true;
        fx.corrected = self.corrected;
        if s.lat.abs() <= 90.0
            && s.lon.abs() <= 180.0
            && !(s.lat == 0.0 && s.lon == 0.0)
            && s.alt > -1000.0
            && s.alt < 100000.0
        {
            let alt = s.alt
                + if s.posmode <= 2 && s.have_dmsl {
                    s.dmsl
                } else {
                    0.0
                };
            fx.pos = Some((s.lat, s.lon, alt));
            fx.vel = Some((s.vert_v, s.hori_v, s.dir));
            fx.sats = s.nsv;
        }
        let [y, mo, d, hh, mi] = s.date;
        if (2000..2100).contains(&y)
            && (1..=12).contains(&mo)
            && (1..=31).contains(&d)
            && hh < 24
            && mi < 60
            && s.sek < 61.0
        {
            fx.time = Some(geo::civil_to_unix(y, mo, d, hh, mi, s.sek));
        }
        if s.cfgchk && s.ptu_out != 0 {
            let p = s.sensor_p;
            let f = f64::from(s.meas24[if p { 1 } else { 0 }]);
            let f1 = f64::from(s.meas24[if p { 5 } else { 3 }]);
            let f2 = f64::from(s.meas24[if p { 6 } else { 4 }]);
            if f * f1 * f2 > 0.0 {
                let g = f2 / s.rf;
                let tc = steinhart_temp((f - f1) / g, &DFM_POLY);
                if tc > -120.0 && tc < 80.0 {
                    fx.temp_c = Some(tc);
                }
            }
        }
        if s.ptu_out >= 0xA && s.status0 > 0.5 && s.status0 < 20.0 {
            fx.battery_v = Some(s.status0);
        }
        self.corrected = 0;
        Some(fx)
    }
}

impl BitDecoder for Dfm {
    fn typ(&self) -> &'static str {
        "DFM"
    }
    fn symbol_rate(&self) -> f64 {
        2500.0
    }
    fn narrow(&self) -> bool {
        true
    }
    fn reset(&mut self) {
        *self = Dfm::new();
    }
    fn push(&mut self, sym: &[u8], _soft: Option<&[f32]>, t: f64, out: &mut Vec<Fix>) {
        self.ss.feed(sym);
        if !self.ss.pend.is_empty() {
            let mut pend = std::mem::take(&mut self.ss.pend);
            pend.sort_by_key(|c| c.start);
            let mut keep = Vec::new();
            for c in pend {
                if c.start < self.ss.good_end {
                    continue;
                }
                if self.ss.total < c.start + FRAME_SYMS {
                    keep.push(c);
                    continue;
                }
                if self.frame(c.start, c.inv, t, out) {
                    self.ss.good_end = c.start + FRAME_SYMS;
                }
            }
            self.ss.pend = keep;
        }
        self.ss.trim();
    }
}

// ---------------------------------------------------------------- builder

struct Variant {
    id: i32,
    sn_ch: u32,
    nch: i64,
    mode: u32,
    rf: f64,
    rs: f64,
}

fn variant_of(v: i32) -> Variant {
    match v {
        6 => Variant {
            id: 6,
            sn_ch: 6,
            nch: 7,
            mode: 2,
            rf: 220e3,
            rs: 10e3,
        },
        17 => Variant {
            id: 17,
            sn_ch: 0xB,
            nch: 12,
            mode: 3,
            rf: 332e3,
            rs: 20e3,
        },
        _ => Variant {
            id: 9,
            sn_ch: 0xA,
            nch: 11,
            mode: 2,
            rf: 220e3,
            rs: 20e3,
        },
    }
}

/// The serial number a DFM test frame carries for `s` (the decoder reports it in decimal, DFM-06 in hex).
pub fn serial_number(s: &str, variant: i32) -> u32 {
    if variant == 6 {
        if !s.is_empty()
            && s.len() <= 6
            && let Ok(v) = u32::from_str_radix(s, 16)
            && v != 0
        {
            return v;
        }
    } else if !s.is_empty()
        && s.len() <= 9
        && s.bytes().all(|c| c.is_ascii_digit())
        && let Ok(v) = s.parse::<u32>()
        && v != 0
    {
        return v;
    }
    let h = fnv(s);
    if variant == 6 {
        0x100000 + (h & 0x7FFFFF)
    } else {
        20_000_000 + h % 9_000_000
    }
}

fn pack_meas(f: f64, dfm06: bool) -> u32 {
    let f = f.max(0.0);
    if dfm06 {
        ((f / 16.0).round().min(65535.0) as u32) << 4
    } else {
        f.round().min(1048575.0) as u32
    }
}

fn conf_bits(v: &Variant, t: &Truth, ch: u32, cycle: i64, b: &mut [u8]) {
    let is6 = v.id == 6;
    let g = 2.0;
    let r = steinhart_resistance(t.temp_c.clamp(-110.0, 60.0), &DFM_POLY);
    let val = match ch {
        0 => pack_meas(g * (r + v.rs), is6),
        1 => 0x012340,
        2 => 0x023450,
        3 => pack_meas(g * v.rs, is6),
        4 => pack_meas(g * v.rf, is6),
        5 if is6 => 0xA00000,
        _ if is6 => {
            put_bits(b, 0, 4, u64::from(ch));
            put_bits(b, 4, 24, u64::from(serial_number(&t.serial, 6) & 0xFFFFFF));
            return;
        }
        5 => {
            let mv = if t.battery_v > 0.5 {
                t.battery_v * 1000.0
            } else {
                3000.0
            };
            (mv.round().min(65535.0) as u32) << 4
        }
        6 => 2500 << 4,
        7 => ((t.unix_time.max(0.0) as u32 & 0xFFFF) | 1) << 4,
        c if c == v.sn_ch => {
            let sn = serial_number(&t.serial, v.id);
            let hl = (cycle & 1) as u32;
            let half = if hl == 0 { sn >> 16 } else { sn & 0xFFFF };
            put_bits(b, 0, 4, u64::from(ch));
            put_bits(b, 4, 4, 0xC);
            put_bits(b, 8, 16, u64::from(half));
            put_bits(b, 24, 4, u64::from(hl));
            return;
        }
        c => 0x055555 + c * 0x1111,
    };
    put_bits(b, 0, 4, u64::from(ch));
    put_bits(b, 4, 24, u64::from(val & 0xFFFFFF));
}

fn dat_bits(v: &Variant, t: &Truth, id: u32, b: &mut [u8]) {
    let ut = if t.unix_time > 0.0 {
        t.unix_time
    } else {
        1767225600.0
    };
    let days = (ut / 86400.0).floor();
    let (y, mo, d) = geo::civil_from_days(days as i64);
    let rem = ut - days * 86400.0;
    let hh = (rem / 3600.0) as u64;
    let mi = ((rem - hh as f64 * 3600.0) / 60.0) as u64;
    let ss = rem - hh as f64 * 3600.0 - mi as f64 * 60.0;
    let msek = (ss * 1000.0).round().min(59999.0) as u64;
    let lat = (t.lat * 1e7).round() as i32 as u32 as u64;
    let lon = (t.lon * 1e7).round() as i32 as u32 as u64;
    let s16 = |x: f64| u64::from(x.round().clamp(-32768.0, 32767.0) as i16 as u16);
    let hv = s16(t.h_speed * 100.0);
    let vv = s16(t.v_speed * 100.0);
    let dir = (t.heading_deg.rem_euclid(360.0) * 100.0)
        .round()
        .min(65535.0) as u64;
    let frnr = (ut.floor() as i64 & 0xFF) as u64;
    let dmsl = -20.0;
    put_bits(b, 48, 4, u64::from(id));
    if id == 8 {
        put_bits(b, 0, 12, y as u64);
        put_bits(b, 12, 4, mo as u64);
        put_bits(b, 16, 5, d as u64);
        put_bits(b, 21, 5, hh);
        put_bits(b, 26, 6, mi);
        put_bits(b, 32, 8, t.sats.clamp(0, 255) as u64);
        return;
    }
    if id == 0 {
        put_bits(b, 16, 8, u64::from(v.mode));
        put_bits(b, 24, 8, frnr);
        if v.mode >= 3 {
            put_bits(b, 0, 16, msek);
            put_bits(b, 32, 16, hv);
        }
        return;
    }
    let alt = |a: f64| (a * 100.0).round() as i32 as u32 as u64;
    if v.mode <= 2 {
        let mask: u64 = if t.sats >= 32 {
            0xFFFF_FFFF
        } else {
            (1u64 << t.sats.max(0)) - 1
        };
        match id {
            1 => {
                put_bits(b, 0, 32, mask);
                put_bits(b, 32, 16, msek);
            }
            2 => {
                put_bits(b, 0, 32, lat);
                put_bits(b, 32, 16, hv);
            }
            3 => {
                put_bits(b, 0, 32, lon);
                put_bits(b, 32, 16, dir);
            }
            4 => {
                put_bits(b, 0, 32, alt(t.alt_m - dmsl));
                put_bits(b, 32, 16, vv);
            }
            5 => put_bits(b, 0, 16, s16(dmsl * 100.0)),
            _ => {}
        }
    } else {
        match id {
            1 | 6 => {
                put_bits(b, 0, 32, if id == 1 { lat } else { lon });
                put_bits(b, 32, 16, dir);
            }
            2 => {
                put_bits(b, 0, 32, lon);
                put_bits(b, 32, 16, vv);
            }
            3 => put_bits(b, 0, 32, alt(t.alt_m)),
            5 => {
                put_bits(b, 0, 32, lat);
                put_bits(b, 32, 16, hv);
            }
            7 => {
                put_bits(b, 0, 32, alt(t.alt_m));
                put_bits(b, 32, 16, vv);
            }
            _ => {}
        }
    }
}

fn hamming_block(bits: &[u8], l: usize, out: &mut [u8]) {
    for i in 0..l {
        let cw = hamming84_encode(get_bits(&bits[i * 4..], 4) as u8);
        for j in 0..8 {
            out[l * j + i] = (cw >> (7 - j)) & 1;
        }
    }
}

/// The 280 data bits of frame `t.frame` (variant 6, 9 or 17).
pub fn frame_bits(t: &Truth, variant: i32) -> Vec<u8> {
    let v = variant_of(variant);
    let f = t.frame.max(0);
    let mut bits = vec![0u8; FRAME_BITS];
    put_bits(&mut bits, 0, 16, u64::from(HEADER));
    let mut conf = [0u8; 28];
    conf_bits(&v, t, (f % v.nch) as u32, f / v.nch, &mut conf);
    let mut d1 = [0u8; 52];
    let mut d2 = [0u8; 52];
    dat_bits(&v, t, ((2 * f) % 9) as u32, &mut d1);
    dat_bits(&v, t, ((2 * f + 1) % 9) as u32, &mut d2);
    let mut blk = [0u8; 104];
    hamming_block(&conf, 7, &mut blk);
    bits[CONF_AT..CONF_AT + 56].copy_from_slice(&blk[..56]);
    hamming_block(&d1, 13, &mut blk);
    bits[DAT1_AT..DAT1_AT + 104].copy_from_slice(&blk);
    hamming_block(&d2, 13, &mut blk);
    bits[DAT2_AT..DAT2_AT + 104].copy_from_slice(&blk);
    bits
}

/// On-air symbols of one frame (560 at 2500 symbols/s).
pub fn symbols(t: &Truth, variant: i32) -> Vec<u8> {
    let m1 = variant == 6;
    let mut s = Vec::with_capacity(FRAME_SYMS as usize);
    for b in frame_bits(t, variant) {
        let x = if m1 { b ^ 1 } else { b };
        s.push(x ^ 1);
        s.push(x);
    }
    s
}

/// Frame period: 280 bits at 1250 bit/s, back to back.
pub const FRAME_PERIOD_S: f64 = 280.0 / 1250.0;

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn hamming() {
        for n in 0..16u8 {
            let c = hamming84_encode(n);
            assert_eq!(hamming84_decode(c), (n, 0));
            for k in 0..8 {
                assert_eq!(hamming84_decode(c ^ (1 << k)), (n, 1));
            }
        }
    }
    #[test]
    fn roundtrip_variants() {
        for (var, ser, sub) in [
            (9, "20912345", "DFM-09"),
            (17, "23012345", "DFM-17"),
            (6, "A1B2C3", "DFM-06"),
        ] {
            let mut t = Truth {
                serial: ser.into(),
                lat: 52.2,
                lon: 13.4,
                alt_m: 15000.0,
                v_speed: 5.0,
                h_speed: 8.0,
                heading_deg: 45.0,
                unix_time: 1.8e9,
                temp_c: -50.0,
                ..Truth::default()
            };
            let mut d = Dfm::new();
            let mut out = Vec::new();
            for f in 0..60 {
                t.frame = f;
                d.push(&symbols(&t, var), None, f as f64 * FRAME_PERIOD_S, &mut out);
            }
            let good: Vec<_> = out
                .iter()
                .filter(|f| f.crc_ok && !f.serial.is_empty())
                .collect();
            assert!(good.len() > 5, "{var}: {out:?}");
            let f = good.last().unwrap();
            assert_eq!(f.serial, ser);
            assert_eq!(f.subtype, sub);
            let (la, lo, al) = f.pos.unwrap();
            assert!(
                (la - 52.2).abs() < 1e-6 && (lo - 13.4).abs() < 1e-6 && (al - 15000.0).abs() < 0.02,
                "{al}"
            );
            assert!(
                (f.temp_c.unwrap() + 50.0).abs() < 0.5,
                "{var} {:?}",
                f.temp_c
            );
            assert!((f.time.unwrap() - 1.8e9).abs() < 1.0);
        }
    }
}
