// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Chinese GTH family (HT03G-1U / GTH3 / GTH6, and the CF-06-AH frame of the same layout) and the Lockheed Martin LMS6-1680
//! (Sippican MK2A telemetry).
//!
//! GTH: 2400 baud GFSK, 109 byte frames: preamble AA x5, sync 2D D4 63, 101 data bytes, bits LSB first, CRC-16 (reflected 0x1021,
//! start 0) over the 97 bytes after the sync, GPS position as little endian 32 bit floats in radians. CF-06-AH: marked by AA AA
//! at bytes 10 and 11, a CRC-16 (0x1021 MSB first) over bytes 12..51, int32 position. Facts from zilog80's RS (cf06ht03mod.c).
//! LMS6-1680: UART 8N1 at 9616 baud, GPS subframe 24 52 54 with a CRC-16 (0x1021, start 0) over the frame before it; facts from
//! rs1729/RS mk2a/mk2a_lms1680.c. Validated on simulated frames only.

use super::bits::*;
use super::extra::{uart, utc_today};

const FRAME_LEN: usize = 109;
const OFS: usize = 5;
const HEAD: [u8; 8] = [0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0x2D, 0xD4, 0x63];
const DATA_BITS: usize = (FRAME_LEN - 8) * 8;

fn gth_crc(d: &[u8]) -> u16 {
    let mut r: u32 = 0;
    for &b in d {
        r ^= u32::from(b);
        for _ in 0..8 {
            r = if r & 1 != 0 {
                (r >> 1) ^ 0x8408
            } else {
                r >> 1
            };
        }
    }
    r as u16
}

/// CRC-16 0x1021, start 0, MSB first (CF-06 and LMS6).
pub fn crc_xmodem(d: &[u8]) -> u16 {
    let mut r: u32 = 0;
    for &b in d {
        r ^= u32::from(b) << 8;
        for _ in 0..8 {
            r = if r & 0x8000 != 0 {
                ((r << 1) ^ 0x1021) & 0xFFFF
            } else {
                (r << 1) & 0xFFFF
            };
        }
    }
    r as u16
}

fn header_word() -> u64 {
    HEAD.iter().fold(0u64, |w, &h| {
        (0..8).fold(w, |w, b| (w << 1) | u64::from((h >> b) & 1))
    })
}

fn cf06_parse(p: &[u8]) -> Option<Fix> {
    if u16be(p, 47) != crc_xmodem(&p[7..47]) {
        return None;
    }
    let sn = (0..4).fold(0u32, |s, j| s * 100 + u32::from(p[7 + j] % 100));
    let tow = u32le(p, 11);
    if sn == 0 || tow >= 604_800_000 {
        return None;
    }
    let i32v = |i| f64::from(u32le(p, i) as i32);
    let i16v = |i| f64::from(u16le(p, i) as i16);
    let (lon, lat, alt) = (i32v(15) / 1e7, i32v(19) / 1e7, i32v(23) / 1e3);
    if !(lat.abs() <= 90.0) || !(lon.abs() <= 180.0) {
        return None;
    }
    let (ve, vn, vu) = (i16v(27) / 100.0, i16v(29) / 100.0, -i16v(31) / 100.0);
    let sod = (f64::from(tow) / 1000.0 - 18.0).rem_euclid(86400.0);
    let mut o = Fix::new("GTH");
    o.subtype = "CF-06AH".into();
    o.serial = format!("CF06-{sn:08}");
    o.frame = i64::from(p[45]);
    o.crc_ok = true;
    o.pos = Some((lat, lon, alt));
    o.vel = Some((vu, ve.hypot(vn), super::dm::heading(ve, vn)));
    o.time = Some(utc_today(0.0, 0.0, sod));
    Some(o)
}

/// A whole 109 byte frame (preamble, sync, data). Some when the CRC is right.
pub fn gth_parse(f: &[u8]) -> Option<Fix> {
    if f.len() < FRAME_LEN {
        return None;
    }
    let p = &f[OFS..];
    if p[5] == 0xAA && p[6] == 0xAA {
        return cf06_parse(p);
    }
    if u16le(p, 100) != gth_crc(&p[3..100]) {
        return None;
    }
    let sn = u32be(p, 7);
    let frnr = u16be(p, 97);
    if frnr == 0 && sn == 0 {
        return None;
    }
    let hh = p[12] & 0x1F;
    let mm = p[13] & 0x3F;
    let ss = f64::from(u16::from(p[14]) | (u16::from(p[13] & 0xC0) << 2)) / 10.0;
    let lon = f64::from(f32le(p, 16)).to_degrees();
    let lat = f64::from(f32le(p, 20)).to_degrees();
    let alt = f64::from(u32le(p, 24) as i32) / 10.0;
    if !(lat.abs() <= 90.0) || !(lon.abs() <= 180.0) || hh > 23 || mm > 59 || ss >= 61.0 {
        return None;
    }
    let i16v = |i| f64::from(u16le(p, i) as i16);
    let (vn, ve, vu) = (i16v(28) / 100.0, i16v(30) / 100.0, i16v(32) / 100.0);
    let mut o = Fix::new("GTH");
    o.subtype = "GTH".into();
    o.serial = format!("GTH-{sn:08X}");
    o.frame = i64::from(frnr);
    o.crc_ok = true;
    o.pos = Some((lat, lon, alt));
    o.vel = Some((vu, ve.hypot(vn), super::dm::heading(ve, vn)));
    o.time = Some(utc_today(f64::from(hh), f64::from(mm), ss));
    let t = i16v(84) / 100.0;
    let rh = i16v(88) / 100.0;
    let pr = f64::from(u24le(p, 90)) / 100.0;
    if t > -273.0 && t < 100.0 {
        o.temp_c = Some(t);
    }
    if rh > -0.5 && rh <= 100.5 {
        o.humidity = Some(rh);
    }
    if pr > 0.0 && pr < 2000.0 {
        o.pressure_hpa = Some(pr);
    }
    Some(o)
}

pub struct Gth {
    hdr: u64,
    word: u64,
    run: bool,
    inv: bool,
    bits: Vec<u8>,
}

impl Default for Gth {
    fn default() -> Self {
        Self::new()
    }
}

impl Gth {
    pub fn new() -> Gth {
        Gth {
            hdr: 0,
            word: header_word(),
            run: false,
            inv: false,
            bits: Vec::with_capacity(DATA_BITS),
        }
    }
}

impl BitDecoder for Gth {
    fn typ(&self) -> &'static str {
        "GTH"
    }
    fn symbol_rate(&self) -> f64 {
        2400.0
    }
    fn midpoint(&self) -> bool {
        true
    }
    fn reset(&mut self) {
        self.hdr = 0;
        self.run = false;
        self.bits.clear();
    }
    fn push(&mut self, sym: &[u8], _soft: Option<&[f32]>, _t: f64, out: &mut Vec<Fix>) {
        for &s in sym {
            if !self.run {
                self.hdr = (self.hdr << 1) | u64::from(s & 1);
                // the last 32 bits (AA 2D D4 63) decide: the preamble is short
                let v = (self.hdr ^ self.word) & 0xFFFF_FFFF;
                if v.count_ones() <= 3 {
                    self.run = true;
                    self.inv = false;
                    self.bits.clear();
                } else if (!v & 0xFFFF_FFFF).count_ones() <= 3 {
                    self.run = true;
                    self.inv = true;
                    self.bits.clear();
                }
                continue;
            }
            self.bits.push((s & 1) ^ u8::from(self.inv));
            if self.bits.len() == DATA_BITS {
                self.run = false;
                self.hdr = 0;
                let mut f = [0u8; FRAME_LEN];
                f[..8].copy_from_slice(&HEAD);
                for (i, &b) in self.bits.iter().enumerate() {
                    f[8 + i / 8] |= b << (i % 8);
                }
                if let Some(o) = gth_parse(&f) {
                    out.push(o);
                }
            }
        }
    }
}

pub fn gth_frame(t: &Truth, frame: u16, sn: u32) -> Vec<u8> {
    let mut f = vec![0u8; FRAME_LEN];
    f[..8].copy_from_slice(&HEAD);
    let p = &mut f[OFS..];
    // pseudo-random fill of the fields not decoded (a real frame has no long runs of equal bits)
    let mut x = 0x9E37_79B9u32 ^ u32::from(frame).wrapping_mul(2654435761) ^ sn;
    for b in p.iter_mut().take(100).skip(3) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        *b = (x >> 8) as u8;
    }
    p[3] = 0x7F;
    p[4] = 0xFF;
    p[5] = 0xFF;
    p[6] = 0xEE;
    put_be(p, 7, sn.into(), 4);
    let s = t.unix_time.max(0.0).floor() as i64;
    let tenths = ((t.unix_time - s as f64 + (s % 60) as f64) * 10.0).round() as i64;
    p[12] = (s % 86400 / 3600) as u8;
    p[13] = ((s % 3600 / 60) | ((tenths >> 8) << 6)) as u8;
    p[14] = tenths as u8;
    put_f32le(p, 16, t.lon.to_radians() as f32);
    put_f32le(p, 20, t.lat.to_radians() as f32);
    put_le(p, 24, (t.alt_m * 10.0).round() as i32 as u32 as u64, 4);
    let hd = t.heading_deg.to_radians();
    for (k, v) in [t.h_speed * hd.cos(), t.h_speed * hd.sin(), t.v_speed]
        .iter()
        .enumerate()
    {
        put_le(p, 28 + 2 * k, super::dm::clamp16(v * 100.0).into(), 2);
    }
    put_le(p, 84, super::dm::clamp16(t.temp_c * 100.0).into(), 2);
    put_le(p, 88, super::dm::clamp16(t.humidity * 100.0).into(), 2);
    put_le(p, 90, (t.pressure_hpa * 100.0).round().max(0.0) as u64, 3);
    put_be(p, 97, frame.into(), 2);
    let c = gth_crc(&p[3..100]);
    put_le(p, 100, c.into(), 2);
    f
}

pub fn gth_symbols(frame: &[u8]) -> Vec<u8> {
    let mut s: Vec<u8> = frame
        .iter()
        .flat_map(|&b| (0..8).map(move |i| (b >> i) & 1))
        .collect();
    s.extend((0..8).map(|i| (i & 1) as u8));
    s
}

// ---------------------------------------------------------------- LMS6-1680

const LMS_BAUD: f64 = 9616.0;
const LMS_B60: f64 = 11930464.0 / 90.0;
const P_ID: usize = 4;
const P_FRAME: usize = 6;
const P_TOW: usize = 10;
const P_LAT: usize = 0x12;
const P_LON: usize = 0x16;
const P_ALT: usize = 0x1A;
const P_VE: usize = 0x1E;
const P_VN: usize = 0x21;
const P_VU: usize = 0x24;
const P_FULLID: usize = 0x32;

fn s24be(p: &[u8], i: usize) -> f64 {
    let mut v = u24be(p, i) as i32;
    if v & 0x80_0000 != 0 {
        v -= 0x100_0000;
    }
    f64::from(v)
}

pub struct Lms6 {
    bit_idx: u32,
    byte: u8,
    stream: Vec<u8>,
    full_id: u32,
}

impl Default for Lms6 {
    fn default() -> Self {
        Self::new()
    }
}

impl Lms6 {
    pub fn new() -> Lms6 {
        Lms6 {
            bit_idx: 0,
            byte: 0,
            stream: Vec::with_capacity(512),
            full_id: 0,
        }
    }
    fn on_byte(&mut self, b: u8, out: &mut Vec<Fix>) {
        self.stream.push(b);
        if self.stream.len() > 512 {
            let n = self.stream.len() - 400;
            self.stream.drain(..n);
        }
        let n = self.stream.len();
        // a subframe that ends here: 24 xx 54 (GPS) or 4D (met / config), its CRC-16 in the last two bytes
        if n < 42 {
            return;
        }
        let got = u16be(&self.stream, n - 2);
        for i in 0..n - 40 {
            if self.stream[i] != 0x24 || !matches!(self.stream[i + 2], 0x54 | 0x4D) {
                continue;
            }
            if crc_xmodem(&self.stream[i..n - 2]) != got {
                continue;
            }
            let f = self.stream[i..].to_vec();
            if f[2] == 0x4D {
                if f.len() >= P_FULLID + 4 && f[P_ID..P_ID + 2] == f[P_FULLID..P_FULLID + 2] {
                    self.full_id =
                        (u32::from(u16be(&f, P_FULLID + 2)) << 16) | u32::from(u16be(&f, P_ID));
                }
                self.stream.clear();
                return;
            }
            let sid = u32::from(u16be(&f, P_ID));
            if self.full_id == 0 || self.full_id & 0xFFFF != sid {
                self.full_id = sid;
            }
            let mut o = Fix::new("LMS6");
            o.subtype = "LMS6-1680".into();
            o.crc_ok = true;
            o.frame = i64::from(u16be(&f, P_FRAME));
            o.serial = self.full_id.to_string();
            let lat = f64::from(u32be(&f, P_LAT) as i32) / LMS_B60;
            let lon = f64::from(u32be(&f, P_LON) as i32) / LMS_B60;
            let alt = f64::from(u32be(&f, P_ALT) as i32) / 1000.0;
            if lat.abs() <= 90.0
                && lon.abs() <= 180.0
                && !(lat == 0.0 && lon == 0.0)
                && alt > -500.0
                && alt < 65000.0
            {
                o.pos = Some((lat, lon, alt));
            }
            let (ve, vn, vu) = (
                s24be(&f, P_VE) / 1000.0,
                s24be(&f, P_VN) / 1000.0,
                s24be(&f, P_VU) / 1000.0,
            );
            o.vel = Some((vu, ve.hypot(vn), super::dm::heading(ve, vn)));
            // GPS time of week only (no date on this subframe): shown as the time of day, on the nearest day
            let tow = u32be(&f, P_TOW);
            if tow < 604_800_000 {
                o.time = Some(utc_today(
                    0.0,
                    0.0,
                    f64::from(tow % 86_400_000) / 1000.0 - 18.0,
                ));
            }
            out.push(o);
            self.stream.clear();
            return;
        }
    }
}

impl BitDecoder for Lms6 {
    fn typ(&self) -> &'static str {
        "LMS6"
    }
    fn symbol_rate(&self) -> f64 {
        LMS_BAUD
    }
    fn reset(&mut self) {
        self.bit_idx = 0;
        self.stream.clear();
    }
    fn push(&mut self, sym: &[u8], _soft: Option<&[f32]>, _t: f64, out: &mut Vec<Fix>) {
        for &s in sym {
            let s = s & 1;
            match self.bit_idx {
                0 => {
                    if s == 0 {
                        self.bit_idx = 1;
                        self.byte = 0;
                    }
                }
                1..=8 => {
                    self.byte |= s << (self.bit_idx - 1);
                    self.bit_idx += 1;
                }
                _ => {
                    self.bit_idx = 0;
                    if s == 1 {
                        self.on_byte(self.byte, out);
                    }
                }
            }
        }
    }
}

fn lms_id(s: &str) -> u32 {
    let t = s.split_once('-').map_or(s, |(_, b)| b);
    t.parse::<u32>().unwrap_or_else(|_| super::dm::fnv(s))
}

/// A GPS subframe (176 bytes with its CRC).
pub fn lms6_frame(t: &Truth) -> Vec<u8> {
    let mut f = vec![0u8; 176];
    f[0] = 0x24;
    f[1] = 0x52;
    f[2] = 0x54;
    put_be(&mut f, P_ID, u64::from(lms_id(&t.serial) & 0xFFFF), 2);
    put_be(&mut f, P_FRAME, (t.frame & 0xFFFF) as u64, 2);
    let gps = t.unix_time + 18.0;
    let tow = (3.0 * 86400.0 + gps.rem_euclid(86400.0)) * 1000.0;
    put_be(&mut f, P_TOW, tow.round() as u64, 4);
    put_be(
        &mut f,
        P_LAT,
        (t.lat * LMS_B60).round() as i32 as u32 as u64,
        4,
    );
    put_be(
        &mut f,
        P_LON,
        (t.lon * LMS_B60).round() as i32 as u32 as u64,
        4,
    );
    put_be(
        &mut f,
        P_ALT,
        (t.alt_m * 1000.0).round() as i32 as u32 as u64,
        4,
    );
    let hd = t.heading_deg.to_radians();
    for (p, v) in [
        (P_VE, t.h_speed * hd.sin()),
        (P_VN, t.h_speed * hd.cos()),
        (P_VU, t.v_speed),
    ] {
        put_be(
            &mut f,
            p,
            ((v * 1000.0).round() as i32 as u32 & 0xFF_FFFF).into(),
            3,
        );
    }
    let c = crc_xmodem(&f[..174]);
    put_be(&mut f, 174, c.into(), 2);
    f
}

/// A met / config subframe (64 bytes with its CRC) that carries the full 32 bit id.
pub fn lms6_met_frame(t: &Truth) -> Vec<u8> {
    let mut f = vec![0u8; 64];
    f[0] = 0x24;
    f[1] = 0x52;
    f[2] = 0x4D;
    let id = lms_id(&t.serial);
    put_be(&mut f, P_ID, u64::from(id & 0xFFFF), 2);
    put_be(&mut f, P_FULLID, u64::from(id & 0xFFFF), 2);
    put_be(&mut f, P_FULLID + 2, u64::from(id >> 16), 2);
    let c = crc_xmodem(&f[..62]);
    put_be(&mut f, 62, c.into(), 2);
    f
}

/// UART bits: 4 x CA, then the subframe.
pub fn lms6_symbols(frame: &[u8]) -> Vec<u8> {
    let mut s = Vec::new();
    for _ in 0..4 {
        uart(&mut s, 0xCA);
    }
    for &b in frame {
        uart(&mut s, b);
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    fn truth() -> Truth {
        Truth {
            lat: 31.2,
            lon: 121.5,
            alt_m: 7000.0,
            v_speed: 5.5,
            h_speed: 9.0,
            heading_deg: 270.0,
            unix_time: 1.8e9 + 4000.5,
            temp_c: -20.5,
            humidity: 60.0,
            pressure_hpa: 400.0,
            serial: "LMS-12345".into(),
            frame: 7,
            ..Truth::default()
        }
    }
    #[test]
    fn gth_roundtrip() {
        let t = truth();
        let mut d = Gth::new();
        let mut out = Vec::new();
        let s = gth_symbols(&gth_frame(&t, 77, 0x1234ABCD));
        let inv: Vec<u8> = s.iter().map(|b| b ^ 1).collect();
        d.push(&s, None, 0.0, &mut out);
        d.push(&inv, None, 1.0, &mut out);
        assert_eq!(out.len(), 2);
        let f = &out[1];
        assert_eq!(f.serial, "GTH-1234ABCD");
        assert!((f.pos.unwrap().0 - 31.2).abs() < 1e-4);
        assert!((f.temp_c.unwrap() + 20.5).abs() < 0.01);
        assert!(
            (f.time.unwrap().rem_euclid(86400.0) - t.unix_time.rem_euclid(86400.0)).abs() < 0.11
        );
    }
    #[test]
    fn lms6_roundtrip() {
        let t = truth();
        let mut d = Lms6::new();
        let mut out = Vec::new();
        d.push(&lms6_symbols(&lms6_frame(&t)), None, 0.0, &mut out);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].serial, "12345");
        let mut t2 = t.clone();
        t2.serial = "LMS6-77668800".into();
        d.push(&lms6_symbols(&lms6_met_frame(&t2)), None, 0.0, &mut out);
        d.push(&lms6_symbols(&lms6_frame(&t2)), None, 0.0, &mut out);
        assert_eq!(out.len(), 2);
        let f = &out[1];
        assert_eq!(f.serial, "77668800");
        let (la, lo, al) = f.pos.unwrap();
        assert!(
            (la - 31.2).abs() < 1e-5 && (lo - 121.5).abs() < 1e-5 && (al - 7000.0).abs() < 0.01,
            "{la} {lo} {al}"
        );
        assert!((f.vel.unwrap().0 - 5.5).abs() < 0.01);
        assert!(
            (f.time.unwrap().rem_euclid(86400.0) - t.unix_time.rem_euclid(86400.0)).abs() < 0.01
        );
    }
}
