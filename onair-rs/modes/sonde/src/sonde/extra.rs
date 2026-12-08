// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Decoders and frame builders for iMet-1 / iMet-4 (Bell 202 AFSK, UART), iMet-54 (4800 baud UART, Hamming(8,4) with a block
//! interleaver, soft decisions), Meisei iMS-100 (biphase-S, BCH(46,34)) and MRZ (MP3-H1, Manchester).
//! Protocol knowledge from zilog80's RS demodulators (github.com/rs1729/RS, GPL-3.0); the code is our own.
//! Validated on simulated signals only.

use super::bits::*;
use super::geo;

/// Unix seconds now.
pub fn now_unix() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

/// A UTC time of day (the sonde sends no date) on the nearest day to now.
pub fn utc_today(h: f64, m: f64, s: f64) -> f64 {
    let now = now_unix().floor();
    let day = now - now.rem_euclid(86400.0);
    let mut t = day + h * 3600.0 + m * 60.0 + s;
    if t - now > 43200.0 {
        t -= 86400.0;
    } else if now - t > 43200.0 {
        t += 86400.0;
    }
    t
}

pub fn uart(s: &mut Vec<u8>, b: u8) {
    s.push(0);
    s.extend((0..8).map(|i| (b >> i) & 1));
    s.push(1);
}

// ---------------------------------------------------------------- iMet-1 / iMet-4

fn imet_crc(d: &[u8]) -> u16 {
    let mut c: u16 = 0x1D0F;
    for &b in d {
        c ^= u16::from(b) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x1021
            } else {
                c << 1
            };
        }
    }
    c
}

#[derive(PartialEq, Clone, Copy)]
enum UState {
    Hunt,
    Start,
    Data,
    Stop,
}

pub struct Imet {
    state: UState,
    ones: u32,
    bit: u32,
    byte: u8,
    buf: [u8; 64],
    pos: usize,
    fix: Fix,
    have_fix: bool,
}

impl Default for Imet {
    fn default() -> Self {
        Self::new()
    }
}

impl Imet {
    pub fn new() -> Imet {
        Imet {
            state: UState::Hunt,
            ones: 0,
            bit: 0,
            byte: 0,
            buf: [0; 64],
            pos: 0,
            fix: Fix::new("iMet"),
            have_fix: false,
        }
    }
    fn abort(&mut self, out: &mut Vec<Fix>) {
        self.flush(out);
        self.state = UState::Hunt;
        self.pos = 0;
    }
    fn flush(&mut self, out: &mut Vec<Fix>) {
        if !self.have_fix {
            return;
        }
        self.have_fix = false;
        let mut f = std::mem::replace(&mut self.fix, Fix::new("iMet"));
        f.crc_ok = true;
        f.subtype = "iMet-1/4".into();
        out.push(f);
    }
    fn step(&mut self, s: u8, out: &mut Vec<Fix>) {
        match self.state {
            UState::Hunt | UState::Start => {
                if s != 0 {
                    self.ones += 1;
                    return;
                }
                if self.state == UState::Hunt && self.ones < 4 {
                    self.ones = 0;
                    return;
                }
                self.ones = 0;
                self.state = UState::Data;
                self.bit = 0;
                self.byte = 0;
            }
            UState::Data => {
                self.byte |= s << self.bit;
                self.bit += 1;
                if self.bit == 8 {
                    self.state = UState::Stop;
                }
            }
            UState::Stop => {
                self.state = UState::Start;
                self.ones = 0;
                if s == 0 {
                    self.abort(out);
                } else {
                    self.on_byte(self.byte, out);
                }
            }
        }
    }
    fn on_byte(&mut self, b: u8, out: &mut Vec<Fix>) {
        if self.pos == 0 && b != 0x01 {
            self.abort(out);
            return;
        }
        if self.pos >= self.buf.len() {
            self.abort(out);
            return;
        }
        self.buf[self.pos] = b;
        self.pos += 1;
        if self.pos < 2 {
            return;
        }
        let need = match self.buf[1] {
            0x01 => 14,
            0x02 => 18,
            0x04 => 20,
            0x05 => 30,
            0x03 => {
                if self.pos < 3 {
                    return;
                }
                let n = self.buf[2] as usize + 5;
                if n > self.buf.len() {
                    self.abort(out);
                    return;
                }
                n
            }
            _ => {
                self.abort(out);
                return;
            }
        };
        if self.pos < need {
            return;
        }
        self.pos = 0;
        if imet_crc(&self.buf[..need - 2]) != u16be(&self.buf, need - 2) {
            self.abort(out);
            return;
        }
        let b = self.buf;
        match b[1] {
            0x01 | 0x04 => {
                self.fix.frame = i64::from(u16le(&b, 2));
                self.fix.pressure_hpa = Some(f64::from(u24le(&b, 4)) / 100.0);
                self.fix.temp_c = Some(f64::from(u16le(&b, 7) as i16) / 100.0);
                self.fix.humidity = Some(f64::from(u16le(&b, 9)) / 100.0);
                self.fix.battery_v = Some(f64::from(b[11]) / 10.0);
            }
            0x02 | 0x05 => {
                let lat = f64::from(f32le(&b, 2));
                let lon = f64::from(f32le(&b, 6));
                let alt = f64::from(u16le(&b, 10)) - 5000.0;
                self.fix.sats = i32::from(b[12]);
                if self.fix.sats > 0 && lat.abs() <= 90.0 && lon.abs() <= 180.0 {
                    self.fix.pos = Some((lat, lon, alt));
                }
                let mut tp = 13;
                if b[1] == 0x05 {
                    let ve = f64::from(f32le(&b, 13));
                    let vn = f64::from(f32le(&b, 17));
                    let vu = f64::from(f32le(&b, 21));
                    if ve.is_finite() && vn.is_finite() && vu.is_finite() {
                        self.fix.vel = Some((vu, ve.hypot(vn), super::dm::heading(ve, vn)));
                    }
                    tp = 25;
                }
                if b[tp] < 24 && b[tp + 1] < 60 && b[tp + 2] < 61 {
                    self.fix.time = Some(utc_today(
                        f64::from(b[tp]),
                        f64::from(b[tp + 1]),
                        f64::from(b[tp + 2]),
                    ));
                }
                self.have_fix = true;
                self.flush(out);
            }
            _ => {}
        }
    }
}

impl BitDecoder for Imet {
    fn typ(&self) -> &'static str {
        "iMet"
    }
    fn symbol_rate(&self) -> f64 {
        1200.0
    }
    fn afsk(&self) -> bool {
        true
    }
    fn reset(&mut self) {
        self.state = UState::Hunt;
        self.ones = 0;
        self.pos = 0;
        self.have_fix = false;
    }
    fn push(&mut self, sym: &[u8], _soft: Option<&[f32]>, _t: f64, out: &mut Vec<Fix>) {
        for &s in sym {
            self.step(s & 1, out);
        }
    }
}

fn imet_packet(bits: &mut Vec<u8>, mut p: Vec<u8>) {
    let c = imet_crc(&p);
    p.push((c >> 8) as u8);
    p.push(c as u8);
    for b in p {
        uart(bits, b);
    }
}

/// UART bits (1200 bit/s) of one second of iMet packets: PTU and GPS.
pub fn imet_bits(t: &Truth) -> Vec<u8> {
    let mut b = vec![1u8; 40];
    let mut ptu = vec![0u8; 12];
    ptu[0] = 1;
    ptu[1] = 1;
    put_le(&mut ptu, 2, t.frame as u64, 2);
    put_le(&mut ptu, 4, (t.pressure_hpa * 100.0).round() as u64, 3);
    put_le(
        &mut ptu,
        7,
        (t.temp_c * 100.0).round() as i16 as u16 as u64,
        2,
    );
    put_le(&mut ptu, 9, (t.humidity * 100.0).round() as u64, 2);
    ptu[11] = (t.battery_v * 10.0).round() as u8;
    imet_packet(&mut b, ptu);
    b.extend([1u8; 8]);
    let mut g = vec![0u8; 16];
    g[0] = 1;
    g[1] = 2;
    put_f32le(&mut g, 2, t.lat as f32);
    put_f32le(&mut g, 6, t.lon as f32);
    put_le(
        &mut g,
        10,
        (t.alt_m + 5000.0).round().clamp(0.0, 65535.0) as u64,
        2,
    );
    g[12] = t.sats.clamp(0, 255) as u8;
    let s = t.unix_time.max(0.0) as i64;
    g[13] = (s / 3600 % 24) as u8;
    g[14] = (s / 60 % 60) as u8;
    g[15] = (s % 60) as u8;
    imet_packet(&mut b, g);
    b.extend([1u8; 8]);
    b
}

// ---------------------------------------------------------------- MRZ (MP3-H1)

pub fn mrz_crc(d: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &b in d {
        c ^= u16::from(b);
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0xA001
            } else {
                c >> 1
            };
        }
    }
    c
}

/// A 51 byte MRZ frame (f[0..3] = AA BF 35). None when the CRC is wrong.
pub fn mrz_parse(f: &[u8]) -> Option<Fix> {
    if f.len() < 51 {
        return None;
    }
    let ll = u16le(f, 30) == 0xFFFF;
    let crc_len = if ll { 42 } else { 45 };
    if mrz_crc(&f[3..3 + crc_len]) != u16le(f, 3 + crc_len) {
        return None;
    }
    let mut o = Fix::new("MRZ");
    o.subtype = if ll { "MRZ-N1 (lat/lon)" } else { "MRZ-N1" }.into();
    o.crc_ok = true;
    o.frame = i64::from(f[3] & 15);
    let (h, m, s) = (f[4], f[5], f[6]);
    if h < 24 && m < 60 && s < 61 {
        o.time = Some(utc_today(f64::from(h), f64::from(m), f64::from(s)));
    }
    let i16v = |i| f64::from(u16le(f, i) as i16);
    let i32v = |i| f64::from(u32le(f, i) as i32);
    let (t, rh);
    if ll {
        let (lat, lon, alt) = (i32v(7) * 1e-6, i32v(11) * 1e-6, i32v(15) * 0.01);
        if lat.abs() <= 90.0 && lon.abs() <= 180.0 {
            o.pos = Some((lat, lon, alt));
        }
        o.vel = Some((0.0, i16v(19) / 100.0, f64::from(u16le(f, 21)) / 100.0));
        o.sats = i32::from(f[23]);
        t = i16v(26) / 100.0;
        rh = i16v(28) / 100.0;
    } else {
        let (x, y, z) = (i32v(8) * 0.01, i32v(12) * 0.01, i32v(16) * 0.01);
        if x.hypot(y) > 1e5 {
            let (lat, lon, alt) = geo::ecef_to_lla(x, y, z);
            o.pos = Some((lat, lon, alt));
            let (e, n, u) = geo::ecef_vel_to_enu(
                lat,
                lon,
                i16v(20) / 100.0,
                i16v(22) / 100.0,
                i16v(24) / 100.0,
            );
            o.vel = Some((u, e.hypot(n), super::dm::heading(e, n)));
        }
        o.sats = i32::from(f[26]);
        t = i16v(29) / 100.0;
        rh = i16v(31) / 100.0;
    }
    if t > -120.0 && t < 80.0 {
        o.temp_c = Some(t);
    }
    if (0.0..=100.0).contains(&rh) {
        o.humidity = Some(rh);
    }
    Some(o)
}

const MRZ_PAT: u64 = 0x99999999999AA & ((1 << 44) - 1);
const MRZ_MASK: u64 = (1 << 44) - 1;

pub struct Mrz {
    sync: u64,
    bits: Vec<u8>,
    run: bool,
    inv: bool,
    phase: usize,
    pair: [u8; 2],
    soft_pair: [f32; 2],
    cfg_c: Option<u32>,
    cfg_d: Option<u32>,
    last: i64,
    /// NTC and ADC calibration words of config sub-frames 0..5, and which of them arrived.
    cal: [f32; 6],
    cal_seen: u32,
    cfg_t: f64,
    t_push: f64,
}

impl Default for Mrz {
    fn default() -> Self {
        Self::new()
    }
}

impl Mrz {
    pub fn new() -> Mrz {
        Mrz {
            sync: 0,
            bits: Vec::with_capacity(400),
            run: false,
            inv: false,
            phase: 0,
            pair: [0; 2],
            soft_pair: [0.0; 2],
            cfg_c: None,
            cfg_d: None,
            last: -1,
            cal: [0.0; 6],
            cal_seen: 0,
            cfg_t: 0.0,
            t_push: 0.0,
        }
    }

    fn step(&mut self, s: u8, v: f32, soft: bool, out: &mut Vec<Fix>) {
        if !self.run {
            self.sync = (self.sync << 1) | u64::from(s & 1);
            let x = self.sync & MRZ_MASK;
            let d = x ^ MRZ_PAT;
            let di = x ^ MRZ_PAT ^ MRZ_MASK;
            let m = if d.count_ones() <= 3 && (d & 0xFF).count_ones() <= 1 {
                Some(false)
            } else if di.count_ones() <= 3 && (di & 0xFF).count_ones() <= 1 {
                Some(true)
            } else {
                None
            };
            if let Some(inv) = m {
                self.inv = inv;
                self.run = true;
                self.phase = 0;
                self.bits.clear();
            }
            return;
        }
        self.pair[self.phase] = if self.inv { (s & 1) ^ 1 } else { s & 1 };
        self.soft_pair[self.phase] = if self.inv { -v } else { v };
        self.phase += 1;
        if self.phase == 2 {
            self.phase = 0;
            let b = if soft {
                u8::from(self.soft_pair[0] - self.soft_pair[1] > 0.0)
            } else {
                self.pair[0]
            };
            self.bits.push(b);
            if self.bits.len() == 394 {
                self.frame(out);
            }
        }
    }

    fn frame(&mut self, out: &mut Vec<Fix>) {
        self.run = false;
        let mut f = [0u8; 51];
        f[0] = 0xAA;
        f[1] = 0xBC;
        for (i, &b) in self.bits.iter().enumerate() {
            let p = i + 14;
            f[p / 8] |= b << (7 - p % 8);
        }
        let Some(mut o) = mrz_parse(&f) else {
            return;
        };
        let ll = u16le(&f, 30) == 0xFFFF;
        let sub = f[3] & 15;
        let cfg_at = if ll { 41 } else { 44 };
        if sub == 0xC {
            self.cfg_c = Some(u32le(&f, cfg_at));
        }
        if sub == 0xD {
            self.cfg_d = Some(u32le(&f, cfg_at));
        }
        if sub == 0xC || sub == 0xD {
            self.cfg_t = self.t_push;
        }
        // MRZ-N1: the T word some sondes send is empty; the temperature then comes from the calibrated ADC reading and the NTC and
        // ADC polynomials of config sub-frames 0 to 5 (get_ptu() in mp3h1mod.c, zilog80's RS / radiosonde_auto_rx, GPL-3.0)
        let ofs: usize = if ll { 3 } else { 0 };
        if sub < 6 {
            self.cal[sub as usize] = f32le(&f, 44 - ofs);
            self.cal_seen |= 1 << sub;
        }
        if o.temp_c.is_none() && self.cal_seen == 0x3F {
            let c: Vec<f64> = self.cal.iter().map(|&x| f64::from(x)).collect();
            let adc = f64::from(u32le(&f, 35 - ofs)) / 100.0;
            let poly = adc * adc * c[3] + adc * c[4] + c[5];
            let rt = 100000.0 * poly / (32767.0 - poly);
            if rt > 0.0 && c[0] > 0.0 {
                let t = c[1] / (rt / c[0]).ln() - c[2] - 273.15;
                if t > -120.0 && t < 80.0 {
                    o.temp_c = Some(t);
                }
            }
        }
        match (self.cfg_c, self.cfg_d) {
            (Some(c), Some(d)) => o.serial = format!("MRZ-{c}-{d}"),
            _ => o.serial.clear(),
        }
        // a frame goes out 6 times: report one
        if o.frame == self.last {
            return;
        }
        self.last = o.frame;
        out.push(o);
    }
}

impl BitDecoder for Mrz {
    fn typ(&self) -> &'static str {
        "MRZ"
    }
    fn symbol_rate(&self) -> f64 {
        2400.0
    }
    fn narrow(&self) -> bool {
        true
    }
    fn midpoint(&self) -> bool {
        true
    }
    fn wants_soft(&self) -> bool {
        true
    }
    fn reset(&mut self) {
        // the serial (config sub-frames C and D) is kept over pauses, for 5 minutes of stream time
        self.sync = 0;
        self.bits.clear();
        self.run = false;
        self.last = -1;
    }
    fn push(&mut self, sym: &[u8], soft: Option<&[f32]>, t: f64, out: &mut Vec<Fix>) {
        if self.cfg_c.is_some() && (t < self.cfg_t || t - self.cfg_t > 300.0) {
            self.cfg_c = None;
            self.cfg_d = None;
        }
        self.t_push = t;
        match soft {
            Some(v) if v.len() == sym.len() => {
                for (&s, &x) in sym.iter().zip(v) {
                    self.step(s, x, true, out);
                }
            }
            _ => {
                for &s in sym {
                    self.step(s, 0.0, false, out);
                }
            }
        }
    }
}

/// Test-signal calibration of the MRZ NTC (10 kOhm at 25 C, B = 3450 K): R0, B, offset, and an ADC polynomial (identity).
pub const MRZ_TEST_CAL: [f32; 6] = [0.094_324_31, 3450.0, 0.0, 0.0, 1.0, 0.0];

/// A 51 byte MRZ frame of sub-frame `sub`. With `empty_t` the T word is empty (0x8000) and the temperature is sent as a
/// calibrated ADC reading (the MRZ-N1 case the receiver must handle); sub-frames 0..5 then carry MRZ_TEST_CAL.
pub fn mrz_frame(t: &Truth, sub: u8, lat_lon: bool, empty_t: bool) -> Vec<u8> {
    let mut f = vec![0u8; 51];
    f[0] = 0xAA;
    f[1] = 0xBF;
    f[2] = 0x35;
    f[3] = sub & 15;
    let s = t.unix_time.max(0.0) as i64;
    f[4] = (s / 3600 % 24) as u8;
    f[5] = (s / 60 % 60) as u8;
    f[6] = (s % 60) as u8;
    let tw = if empty_t {
        0x8000
    } else {
        (t.temp_c * 100.0).round() as i16 as u16
    };
    let rh = (t.humidity * 100.0).round() as i16 as u16;
    let cfg: u32 = match sub & 15 {
        0xC => 11223,
        0xD => 4455,
        k if k < 6 && empty_t => MRZ_TEST_CAL[k as usize].to_bits(),
        _ => 0,
    };
    // the ADC reading of the temperature (cal: rt = R0 exp(B / T), poly = 32767 rt / (1e5 + rt), adc = poly)
    let tk = t.temp_c + 273.15;
    let rt = f64::from(MRZ_TEST_CAL[0]) * (f64::from(MRZ_TEST_CAL[1]) / tk).exp();
    let adc = (32767.0 * rt / (1e5 + rt) * 100.0).round() as u64;
    let ofs = if lat_lon { 3 } else { 0 };
    if lat_lon {
        put_le(&mut f, 7, (t.lat * 1e6).round() as i32 as u32 as u64, 4);
        put_le(&mut f, 11, (t.lon * 1e6).round() as i32 as u32 as u64, 4);
        put_le(
            &mut f,
            15,
            (t.alt_m * 100.0).round() as i32 as u32 as u64,
            4,
        );
        put_le(&mut f, 19, (t.h_speed * 100.0).round() as u16 as u64, 2);
        put_le(&mut f, 21, (t.heading_deg * 100.0).round() as u16 as u64, 2);
        f[23] = t.sats.clamp(0, 255) as u8;
        put_le(&mut f, 26, tw.into(), 2);
        put_le(&mut f, 28, rh.into(), 2);
        f[30] = 0xFF;
        f[31] = 0xFF;
    } else {
        let (x, y, z) = geo::lla_to_ecef(t.lat, t.lon, t.alt_m);
        put_le(&mut f, 8, (x * 100.0).round() as i32 as u32 as u64, 4);
        put_le(&mut f, 12, (y * 100.0).round() as i32 as u32 as u64, 4);
        put_le(&mut f, 16, (z * 100.0).round() as i32 as u32 as u64, 4);
        let hd = t.heading_deg.to_radians();
        let (vx, vy, vz) = geo::enu_vel_to_ecef(
            t.lat,
            t.lon,
            t.h_speed * hd.sin(),
            t.h_speed * hd.cos(),
            t.v_speed,
        );
        for (k, v) in [vx, vy, vz].iter().enumerate() {
            put_le(&mut f, 20 + 2 * k, super::dm::clamp16(v * 100.0).into(), 2);
        }
        f[26] = t.sats.clamp(0, 255) as u8;
        put_le(&mut f, 29, tw.into(), 2);
        put_le(&mut f, 31, rh.into(), 2);
    }
    if empty_t {
        put_le(&mut f, 35 - ofs, adc, 4);
    }
    put_le(&mut f, 44 - ofs, cfg.into(), 4);
    let crc_len = if lat_lon { 42 } else { 45 };
    let c = mrz_crc(&f[3..3 + crc_len]);
    put_le(&mut f, 3 + crc_len, c.into(), 2);
    f
}

/// Manchester symbols (1 -> 10) of a frame sent 6 times, each with a 3 byte AA preamble.
pub fn mrz_symbols(frame: &[u8]) -> Vec<u8> {
    let mut s = Vec::new();
    let mut put = |v: u8| {
        for i in (0..8).rev() {
            let b = (v >> i) & 1;
            s.push(b);
            s.push(b ^ 1);
        }
    };
    for _ in 0..6 {
        for _ in 0..3 {
            put(0xAA);
        }
        for &b in &frame[1..] {
            put(b);
        }
    }
    s
}

// ---------------------------------------------------------------- iMet-54

fn ham_enc_nib(n: u8) -> u8 {
    let (m0, m1, m2, m3) = (n & 1, (n >> 1) & 1, (n >> 2) & 1, (n >> 3) & 1);
    let c = [
        m0 ^ m1 ^ m3,
        m0 ^ m2 ^ m3,
        m0,
        m1 ^ m2 ^ m3,
        m1,
        m2,
        m3,
        m0 ^ m1 ^ m2,
    ];
    c.iter().enumerate().fold(0, |v, (i, &b)| v | (b << i))
}

/// Low 16 bits of the two check accumulators (only those are compared).
fn imet54_crc(f: &[u8]) -> (u32, u32) {
    let (mut c0, mut c1): (u32, u32) = (0x48EB, 0x1ACA);
    let (mut a0, mut a1) = (0u32, 0u32);
    let mut n: usize = 104;
    for _ in 0..108 {
        for b in 0..8 {
            if (n < 100 || (n > 101 && n < 106)) && (f[n] >> b) & 1 != 0 {
                a0 ^= c0;
                a1 ^= c1;
            }
            let (mut x0, mut x1) = (c0, c1);
            let top = c1 & 0x8000 != 0;
            if top {
                x0 ^= 0x0EDB;
                x1 ^= 0x8260;
            }
            x0 = ((x0 << 1) | u32::from(top)) & 0xFFFF;
            x1 = ((x1 << 1) | u32::from((c1 ^ c0) & 0x8000 != 0)) & 0xFFFF;
            c0 = x0;
            c1 = x1;
        }
        if n % 4 == 3 {
            n = n.saturating_sub(7);
        } else {
            n += 1;
        }
    }
    (a0 & 0xFFFF, a1 & 0xFFFF)
}

pub fn imet54_parse(f: &[u8]) -> Option<Fix> {
    if f.len() < 108 {
        return None;
    }
    let (a0, a1) = imet54_crc(f);
    let x0 = a0 ^ u32::from(u16be(f, 100)) ^ 0x5000;
    let x1 = a1 ^ u32::from(u16be(f, 106)) ^ 0x1DAD;
    if x1 != 0 || x0 & 0xF000 != 0 {
        return None;
    }
    let mut o = Fix::new("iMet-54");
    o.subtype = "iMet-54".into();
    o.crc_ok = true;
    o.serial = format!("iMet54-{}", u32be(f, 0));
    let tv = u32be(f, 4) as i32;
    let hms = tv / 1000;
    let (h, m, s) = (hms / 10000, hms / 100 % 100, hms % 100);
    if (0..24).contains(&h) && (0..60).contains(&m) && (0..61).contains(&s) {
        o.time = Some(utc_today(
            f64::from(h),
            f64::from(m),
            f64::from(s) + f64::from(tv % 1000) / 1000.0,
        ));
    }
    let g = |v: i32| {
        let dd = f64::from(v) / 1e6;
        let d = dd.trunc();
        d + (dd - d) * 100.0 / 60.0
    };
    let (lat, lon) = (g(u32be(f, 8) as i32), g(u32be(f, 12) as i32));
    let alt = f64::from(u32be(f, 16) as i32) / 10.0;
    if lat.abs() <= 90.0 && lon.abs() <= 180.0 && alt > -500.0 {
        o.pos = Some((lat, lon, alt));
    }
    let tw = u32be(f, 0x1C);
    let t = f64::from(f32::from_bits(tw));
    if tw != 0x4E6E6B28 && t > -120.0 && t < 80.0 {
        o.temp_c = Some(t);
    }
    Some(o)
}

fn imet54_header() -> u64 {
    [0x00u8, 0xAA, 0x24, 0x24].iter().fold(0u64, |mut v, &x| {
        v <<= 1;
        for i in 0..8 {
            v = (v << 1) | u64::from((x >> i) & 1);
        }
        (v << 1) | 1
    })
}

const CHASE: usize = 6;

pub struct Imet54 {
    hdr: u64,
    pat: u64,
    run: bool,
    inv: bool,
    bits: Vec<f32>,
    realign: bool,
    cw: [u8; 16],
}

impl Default for Imet54 {
    fn default() -> Self {
        Self::new()
    }
}

impl Imet54 {
    pub fn new() -> Imet54 {
        let mut cw = [0u8; 16];
        for (k, c) in cw.iter_mut().enumerate() {
            *c = ham_enc_nib(k as u8);
        }
        Imet54 {
            hdr: 0,
            pat: imet54_header(),
            run: false,
            inv: false,
            bits: Vec::with_capacity(2200),
            realign: false,
            cw,
        }
    }
    fn step(&mut self, s: u8, v: f32, out: &mut Vec<Fix>) {
        if !self.run {
            self.hdr = (self.hdr << 1) | u64::from(s & 1);
            let m = (1u64 << 40) - 1;
            let hv = self.hdr & m;
            if (hv ^ self.pat).count_ones() <= 3 {
                self.inv = false;
            } else if (hv ^ self.pat ^ m).count_ones() <= 3 {
                self.inv = true;
            } else {
                return;
            }
            self.run = true;
            self.bits.clear();
            return;
        }
        self.bits.push(if self.inv { -v } else { v });
        if self.bits.len() == 219 * 10 + if self.realign { 8 } else { 0 } {
            self.frame(out);
        }
    }
    fn frame(&mut self, out: &mut Vec<Fix>) {
        self.run = false;
        let bits = &self.bits;
        let fit = |p: usize| {
            if p + 9 < bits.len() {
                bits[p + 9] - bits[p]
            } else {
                -1e30
            }
        };
        let mut d = Vec::with_capacity(1760);
        let mut pos = 0usize;
        for byte in 0..219 {
            if pos + 10 > bits.len() {
                break;
            }
            if self.realign && byte > 0 {
                let f0 = fit(pos);
                let fm = if pos > 0 { fit(pos - 1) } else { -1e30 };
                let fp = fit(pos + 1);
                if fm > f0 + 1.5 && fm >= fp {
                    pos -= 1;
                } else if fp > f0 + 1.5 {
                    pos += 1;
                }
            }
            if pos + 10 > bits.len() {
                break;
            }
            d.extend_from_slice(&bits[pos + 1..pos + 9]);
            pos += 10;
        }
        if d.len() < 24 + 1728 {
            return;
        }
        let mut de = vec![0f32; 1728];
        for n in (0..1728).step_by(64) {
            for i in 0..8 {
                for j in 0..8 {
                    de[n + 8 * j + i] = d[24 + n + 8 * i + j];
                }
            }
        }
        let mut best = [0u8; 216];
        let mut second = [0u8; 216];
        let mut margin = [0f32; 216];
        let mut corr = 0;
        for i in 0..216 {
            let x = &de[i * 8..i * 8 + 8];
            let (mut m1, mut m2, mut k1, mut k2) =
                (f32::NEG_INFINITY, f32::NEG_INFINITY, 0usize, 0usize);
            let hard = (0..8).fold(0u8, |h, b| h | (u8::from(x[b] > 0.0) << b));
            for k in 0..16 {
                let c: f32 = (0..8)
                    .map(|b| {
                        if (self.cw[k] >> b) & 1 == 1 {
                            x[b]
                        } else {
                            -x[b]
                        }
                    })
                    .sum();
                if c > m1 {
                    m2 = m1;
                    k2 = k1;
                    m1 = c;
                    k1 = k;
                } else if c > m2 {
                    m2 = c;
                    k2 = k;
                }
            }
            best[i] = k1 as u8;
            second[i] = k2 as u8;
            margin[i] = if (m1 - m2).is_finite() { m1 - m2 } else { 0.0 };
            if self.cw[k1] != hard {
                corr += 1;
            }
        }
        let mut order: Vec<usize> = (0..216).collect();
        order.sort_by(|&a, &b| margin[a].total_cmp(&margin[b]));
        let idx = &order[..CHASE];
        let mut f = [0u8; 108];
        for flips in 0u32..(1 << CHASE) {
            f.fill(0);
            for i in 0..216 {
                let mut nib = best[i];
                for (k, &ix) in idx.iter().enumerate() {
                    if (flips >> k) & 1 == 1 && ix == i {
                        nib = second[i];
                    }
                }
                f[i / 2] = (f[i / 2] << 4) | nib;
            }
            if let Some(mut o) = imet54_parse(&f) {
                o.corrected = corr + flips.count_ones() as i32;
                out.push(o);
                return;
            }
        }
    }
}

impl BitDecoder for Imet54 {
    fn typ(&self) -> &'static str {
        "iMet-54"
    }
    fn symbol_rate(&self) -> f64 {
        4800.0
    }
    fn narrow(&self) -> bool {
        true
    }
    fn midpoint(&self) -> bool {
        true
    }
    fn wants_soft(&self) -> bool {
        true
    }
    fn reset(&mut self) {
        self.hdr = 0;
        self.run = false;
        self.bits.clear();
    }
    fn push(&mut self, sym: &[u8], soft: Option<&[f32]>, _t: f64, out: &mut Vec<Fix>) {
        match soft {
            Some(v) if v.len() == sym.len() => {
                self.realign = true;
                for (&s, &x) in sym.iter().zip(v) {
                    self.step(s, x, out);
                }
            }
            _ => {
                self.realign = false;
                for &s in sym {
                    self.step(s, if s & 1 == 1 { 1.0 } else { -1.0 }, out);
                }
            }
        }
    }
}

pub fn imet54_frame(t: &Truth, serial: u32) -> Vec<u8> {
    let mut f = vec![0u8; 108];
    put_be(&mut f, 0, serial.into(), 4);
    let s = t.unix_time.max(0.0) as i64;
    put_be(
        &mut f,
        4,
        ((s / 3600 % 24) * 10_000_000 + (s / 60 % 60) * 100_000 + (s % 60) * 1000) as u64,
        4,
    );
    let g = |d: f64| {
        let dd = d.trunc();
        (dd * 1e6 + (d - dd) * 60.0 * 1e4).round() as i32 as u32 as u64
    };
    put_be(&mut f, 8, g(t.lat), 4);
    put_be(&mut f, 12, g(t.lon), 4);
    put_be(&mut f, 16, (t.alt_m * 10.0).round() as i32 as u32 as u64, 4);
    put_be(&mut f, 0x1C, (t.temp_c as f32).to_bits().into(), 4);
    let (a0, a1) = imet54_crc(&f);
    put_be(&mut f, 100, ((a0 ^ 0x5000) & 0xFFFF).into(), 2);
    put_be(&mut f, 106, ((a1 ^ 0x1DAD) & 0xFFFF).into(), 2);
    f
}

pub fn imet54_symbols(frame: &[u8]) -> Vec<u8> {
    let mut s = Vec::new();
    for _ in 0..10 {
        uart(&mut s, 0x00);
        uart(&mut s, 0xAA);
    }
    for b in [0x24, 0x24, 0x24, 0x24, 0x42] {
        uart(&mut s, b);
    }
    let c: Vec<u8> = frame
        .iter()
        .flat_map(|&b| [ham_enc_nib(b >> 4), ham_enc_nib(b & 15)])
        .collect();
    let mut d = vec![0u8; 1728];
    for (i, &cw) in c.iter().enumerate().take(216) {
        for b in 0..8 {
            d[i * 8 + b] = (cw >> b) & 1;
        }
    }
    let mut inl = vec![0u8; 1728];
    for n in (0..1728).step_by(64) {
        for i in 0..8 {
            for j in 0..8 {
                inl[n + 8 * i + j] = d[n + 8 * j + i];
            }
        }
    }
    for ch in inl.chunks(8) {
        s.push(0);
        s.extend_from_slice(ch);
        s.push(1);
    }
    // idle after the frame (the receiver reads a few symbols past the end when it realigns the bytes)
    s.extend([1u8; 16]);
    s
}

// ---------------------------------------------------------------- Meisei iMS-100

const MEISEI_GEN: u64 = (1 << 12) | (1 << 10) | (1 << 8) | (1 << 5) | (1 << 4) | (1 << 3) | 1;
const SYNC0: u64 = 0b101010101011010100101011001101001100101011001101;
const SYNC1: u64 = 0b110011001101001101001101010100101010110010101010;

fn meisei_rem(cw: u64) -> u32 {
    let mut r = cw;
    for i in (12..=45).rev() {
        if (r >> i) & 1 == 1 {
            r ^= MEISEI_GEN << (i - 12);
        }
    }
    (r & 0xFFF) as u32
}

pub struct Meisei {
    hdr: u64,
    run: bool,
    raw: Vec<u8>,
    which: u8,
    inv: bool,
    syn: [u32; 46],
    cfg: [f32; 64],
    sn: i64,
    cnt: i64,
    ms: i64,
    hh: i64,
    mm: i64,
    date: i64,
    cfg_t: f64,
    t_push: f64,
    pos: Option<(f64, f64, f64)>,
    v_h: f64,
    v_d: f64,
    v_u: f64,
}

impl Default for Meisei {
    fn default() -> Self {
        Self::new()
    }
}

impl Meisei {
    pub fn new() -> Meisei {
        let mut syn = [0u32; 46];
        for (i, s) in syn.iter_mut().enumerate() {
            *s = meisei_rem(1 << i);
        }
        Meisei {
            hdr: 0,
            run: false,
            raw: Vec::with_capacity(560),
            which: 0,
            inv: false,
            syn,
            cfg: [0.0; 64],
            sn: 0,
            cnt: -1,
            ms: -1,
            hh: -1,
            mm: -1,
            date: -1,
            cfg_t: 0.0,
            t_push: 0.0,
            pos: None,
            v_h: 0.0,
            v_d: 0.0,
            v_u: 0.0,
        }
    }
    fn fix_cw(&self, cw: &mut u64) -> Option<i32> {
        let s = meisei_rem(*cw);
        if s == 0 {
            return Some(0);
        }
        if let Some(i) = self.syn.iter().position(|&x| x == s) {
            *cw ^= 1 << i;
            return Some(1);
        }
        for i in 0..46 {
            for j in i + 1..46 {
                if self.syn[i] ^ self.syn[j] == s {
                    *cw ^= (1 << i) | (1 << j);
                    return Some(2);
                }
            }
        }
        None
    }
    fn step(&mut self, s: u8, out: &mut Vec<Fix>) {
        if !self.run {
            self.hdr = (self.hdr << 1) | u64::from(s & 1);
            let m = (1u64 << 48) - 1;
            let v = self.hdr & m;
            let (w, inv) = if (v ^ SYNC0).count_ones() <= 3 {
                (0, false)
            } else if (v ^ SYNC1).count_ones() <= 3 {
                (1, false)
            } else if (v ^ SYNC0 ^ m).count_ones() <= 3 {
                (0, true)
            } else if (v ^ SYNC1 ^ m).count_ones() <= 3 {
                (1, true)
            } else {
                return;
            };
            self.which = w;
            self.inv = inv;
            self.run = true;
            self.raw.clear();
            return;
        }
        self.raw.push(s & 1);
        if self.raw.len() == 552 {
            self.sub(out);
        }
    }
    fn sub(&mut self, out: &mut Vec<Fix>) {
        self.run = false;
        // biphase-S: bit = 1 when the two symbols are equal (either polarity)
        let bit = |b: usize| u64::from(self.raw[b * 2] == self.raw[b * 2 + 1]);
        let mut blk = [0u64; 6];
        let mut corr = 0;
        for (b, bl) in blk.iter_mut().enumerate() {
            let mut cw = (0..46).fold(0u64, |c, i| (c << 1) | bit(b * 46 + i));
            match self.fix_cw(&mut cw) {
                Some(c) => corr += c,
                None => return,
            }
            *bl = cw;
        }
        let word = |k: usize| ((blk[k / 2] >> if k % 2 == 1 { 13 } else { 30 }) & 0xFFFF) as u32;
        for k in 0..12 {
            let pb = ((blk[k / 2] >> if k % 2 == 1 { 12 } else { 29 }) & 1) as u32;
            if pb != u32::from(word(k).count_ones() % 2 == 0) {
                return;
            }
        }
        if self.which == 0 {
            self.cnt = i64::from(word(0));
            let w = (word(3) << 16) | word(2);
            let fl = f32::from_bits(
                ((w & 0xFF00_0000) >> 1 & 0x7F80_0000)
                    | ((w & 0x0080_0000) << 8)
                    | (w & 0x007F_FFFF),
            ) / 4.0;
            self.cfg[(self.cnt & 63) as usize] = fl;
            if self.cnt & 1 == 0 {
                self.ms = i64::from(word(10));
                self.hh = i64::from(word(11) >> 8);
                self.mm = i64::from(word(11) & 0xFF);
            }
            if self.cnt & 15 == 0 && fl > 0.0 && fl < 1e9 {
                self.sn = fl.round() as i64;
                self.cfg_t = self.t_push;
            }
        } else if self.cnt & 1 == 0 {
            self.date = i64::from(word(0));
            let nmea = |r: u32| {
                let deg = r / 1_000_000;
                f64::from(deg) + f64::from(r - deg * 1_000_000) / 1.0e4 / 60.0
            };
            let lat = nmea((word(1) << 16) | word(2));
            let lon = nmea((word(3) << 16) | word(4));
            let alt = f64::from((word(5) << 8) | (word(6) >> 8)) / 100.0;
            self.pos = Some((lat, lon, alt));
            self.v_d = f64::from(word(9)) / 100.0;
            self.v_h = f64::from(word(10)) / 194.384;
        } else {
            let vu = word(1) as u16 as i16;
            self.v_u = f64::from(vu) / 19.4384;
        }
        if self.which == 1
            && self.cnt & 1 == 0
            && self.sn > 0
            && self.ms >= 0
            && self.hh >= 0
            && let Some((lat, lon, alt)) = self.pos
        {
            let mut o = Fix::new("iMS-100");
            o.subtype = "iMS-100".into();
            o.crc_ok = true;
            o.corrected = corr;
            o.serial = self.sn.to_string();
            o.frame = self.cnt;
            o.pos = Some((lat, lon, alt));
            o.vel = Some((self.v_u, self.v_h, self.v_d));
            if self.date >= 0 {
                let (d, mo, yd) = (self.date / 1000, self.date / 10 % 100, self.date % 10);
                let (ny, _, _) = geo::civil_from_days((now_unix() / 86400.0).floor() as i64);
                let y = ny - ny % 10 + yd;
                if (1..=12).contains(&mo) && (1..=31).contains(&d) && self.hh < 24 && self.mm < 60 {
                    o.time = Some(geo::civil_to_unix(
                        y,
                        mo,
                        d,
                        self.hh,
                        self.mm,
                        self.ms as f64 / 1000.0,
                    ));
                }
            }
            out.push(o);
        }
    }
}

impl BitDecoder for Meisei {
    fn typ(&self) -> &'static str {
        "iMS-100"
    }
    fn symbol_rate(&self) -> f64 {
        2400.0
    }
    fn narrow(&self) -> bool {
        true
    }
    fn reset(&mut self) {
        self.hdr = 0;
        self.run = false;
    }
    fn push(&mut self, sym: &[u8], _soft: Option<&[f32]>, t: f64, out: &mut Vec<Fix>) {
        if self.sn > 0 && (t < self.cfg_t || t - self.cfg_t > 300.0) {
            self.cfg = [0.0; 64];
            self.sn = 0;
        }
        self.t_push = t;
        for &s in sym {
            self.step(s, out);
        }
    }
}

fn ims_block(w0: u32, w1: u32) -> u64 {
    let par = |w: u32| u64::from(w.count_ones().is_multiple_of(2));
    let msg = (u64::from(w0) << 18) | (par(w0) << 17) | (u64::from(w1) << 1) | par(w1);
    (msg << 12) | u64::from(meisei_rem(msg << 12))
}

fn ims_sub(s: &mut Vec<u8>, sync: u64, w: &[u32; 12]) {
    for i in (0..48).rev() {
        s.push(((sync >> i) & 1) as u8);
    }
    for b in 0..6 {
        let cw = ims_block(w[b * 2], w[b * 2 + 1]);
        for i in (0..46).rev() {
            let bit = (cw >> i) & 1;
            let first = s.last().map_or(1, |&x| x ^ 1);
            s.push(first);
            s.push(if bit == 1 { first } else { first ^ 1 });
        }
    }
}

fn ims_from_float(f: f32) -> u32 {
    let v = (f * 4.0).to_bits();
    ((v & 0x7F80_0000) << 1) | ((v & 0x8000_0000) >> 8) | (v & 0x007F_FFFF)
}

/// Symbols of one iMS-100 frame pair (counter `cnt`): sub-frame A (counter, config, time) and B (date, position, velocity).
pub fn meisei_symbols(t: &Truth, cnt: u32, serial: u32) -> Vec<u8> {
    let mut s = Vec::new();
    let us = t.unix_time.max(0.0).floor() as i64;
    let (y, mo, d) = geo::civil_from_days(us.div_euclid(86400));
    let r = us.rem_euclid(86400);
    let (hh, mi, ss) = (r / 3600, r / 60 % 60, r % 60);
    let mut a = [0u32; 12];
    let mut b = [0u32; 12];
    a[0] = cnt & 0xFFFF;
    let cfg = ims_from_float(if cnt & 15 == 0 { serial as f32 } else { 0.0 });
    a[2] = cfg & 0xFFFF;
    a[3] = cfg >> 16;
    a[10] = (ss * 1000) as u32;
    a[11] = ((hh << 8) | mi) as u32;
    a[7] = 0xC1;
    b[7] = 0xC1;
    let nm = |d: f64| {
        let dd = d.trunc();
        (dd * 1e6 + (d - dd) * 60.0 * 1e4).round().max(0.0) as u32
    };
    let (lat, lon) = (nm(t.lat), nm(t.lon));
    b[0] = (d * 1000 + mo * 10 + y % 10) as u32;
    b[1] = lat >> 16;
    b[2] = lat & 0xFFFF;
    b[3] = lon >> 16;
    b[4] = lon & 0xFFFF;
    let a24 = (t.alt_m * 100.0).round().max(0.0) as u32;
    b[5] = (a24 >> 8) & 0xFFFF;
    b[6] = (a24 & 0xFF) << 8;
    b[9] = (t.heading_deg * 100.0).round() as u32 & 0xFFFF;
    b[10] = (t.h_speed * 194.384).round() as u32 & 0xFFFF;
    ims_sub(&mut s, SYNC0, &a);
    ims_sub(&mut s, SYNC1, &b);
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    fn truth() -> Truth {
        Truth {
            serial: "x".into(),
            frame: 12,
            lat: 35.5,
            lon: 139.25,
            alt_m: 9876.5,
            h_speed: 7.0,
            heading_deg: 123.0,
            unix_time: 1.8e9 + 3723.0,
            temp_c: -33.25,
            humidity: 55.5,
            pressure_hpa: 300.0,
            ..Truth::default()
        }
    }
    fn tod(t: f64) -> f64 {
        t.rem_euclid(86400.0)
    }
    #[test]
    fn imet_uart() {
        let t = truth();
        let mut d = Imet::new();
        let mut out = Vec::new();
        d.push(&imet_bits(&t), None, 0.0, &mut out);
        assert_eq!(out.len(), 1);
        let f = &out[0];
        assert!((f.temp_c.unwrap() + 33.25).abs() < 0.01);
        assert!((f.pos.unwrap().0 - 35.5).abs() < 1e-4);
        assert_eq!(tod(f.time.unwrap()), tod(t.unix_time));
    }
    #[test]
    fn mrz_frames_and_empty_t() {
        let t = truth();
        for ll in [false, true] {
            let mut d = Mrz::new();
            let mut out = Vec::new();
            for sub in [0u8, 1, 2, 3, 4, 5, 0xC, 0xD, 7] {
                let s = mrz_symbols(&mrz_frame(&t, sub, ll, true));
                let inv: Vec<u8> = s.iter().map(|x| x ^ 1).collect();
                d.push(
                    if sub % 2 == 0 { &s } else { &inv },
                    None,
                    out.len() as f64,
                    &mut out,
                );
            }
            assert_eq!(out.len(), 9, "{ll}");
            let f = out.last().unwrap();
            assert_eq!(f.serial, "MRZ-11223-4455");
            let (la, lo, al) = f.pos.unwrap();
            assert!(
                (la - 35.5).abs() < 1e-5
                    && (lo - 139.25).abs() < 1e-5
                    && (al - 9876.5).abs() < 0.05
            );
            // the T word is empty: the temperature comes from the calibrated ADC reading
            assert!((f.temp_c.unwrap() + 33.25).abs() < 0.05, "{:?}", f.temp_c);
            assert!(out[0].temp_c.is_none());
        }
        let mut f = mrz_frame(&t, 1, false, false);
        assert!((mrz_parse(&f).unwrap().temp_c.unwrap() + 33.25).abs() < 1e-9);
        f[20] ^= 1;
        assert!(mrz_parse(&f).is_none());
    }
    #[test]
    fn imet54_soft_and_hard() {
        let t = truth();
        let fr = imet54_frame(&t, 100123);
        assert!(imet54_parse(&fr).is_some());
        let mut s = imet54_symbols(&fr);
        {
            let mut d = Imet54::new();
            let mut out = Vec::new();
            d.push(&s, None, 0.0, &mut out);
            assert_eq!(out.len(), 1, "clean");
        }
        // two errors in one codeword region: the chase search repairs
        for k in [600usize, 601, 1500] {
            s[k] ^= 1;
        }
        let mut d = Imet54::new();
        let mut out = Vec::new();
        d.push(&s, None, 0.0, &mut out);
        assert_eq!(out.len(), 1);
        let f = &out[0];
        assert_eq!(f.serial, "iMet54-100123");
        assert!((f.pos.unwrap().0 - 35.5).abs() < 2e-5);
        assert!((f.temp_c.unwrap() + 33.25).abs() < 0.01);
        s.extend([1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0]);
        let soft: Vec<f32> = s.iter().map(|&b| if b == 1 { 0.8 } else { -0.8 }).collect();
        let inv: Vec<u8> = s.iter().map(|b| b ^ 1).collect();
        let isoft: Vec<f32> = soft.iter().map(|v| -v).collect();
        let mut out = Vec::new();
        d.push(&inv, Some(&isoft), 0.0, &mut out);
        assert_eq!(out.len(), 1);
        let mut bad = fr.clone();
        bad[20] ^= 0x10;
        assert!(imet54_parse(&bad).is_none());
    }
    #[test]
    fn meisei() {
        let t = truth();
        let mut d = Meisei::new();
        let mut out = Vec::new();
        for cnt in 0..4u32 {
            let mut s = meisei_symbols(&t, cnt * 2, 12345);
            s[200] ^= 1;
            s[700] ^= 1;
            d.push(&s, None, f64::from(cnt), &mut out);
        }
        assert_eq!(out.len(), 4);
        let f = &out[3];
        assert_eq!(f.serial, "12345");
        let (la, lo, al) = f.pos.unwrap();
        assert!(
            (la - 35.5).abs() < 1e-5 && (lo - 139.25).abs() < 1e-5 && (al - 9876.5).abs() < 0.01
        );
        assert_eq!(tod(f.time.unwrap()), tod(t.unix_time));
    }
}
