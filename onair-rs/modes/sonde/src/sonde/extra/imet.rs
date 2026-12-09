// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Decoders and frame builders for iMet-1 / iMet-4 (Bell 202 AFSK, UART), iMet-54 (4800 baud UART, Hamming(8,4) with a block
// interleaver, soft decisions), Meisei iMS-100 (biphase-S, BCH(46,34)) and MRZ (MP3-H1, Manchester).
// Protocol knowledge from zilog80's RS demodulators (github.com/rs1729/RS, GPL-3.0); the code is our own.
// Validated on simulated signals only.

use super::*;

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

pub(super) fn imet_crc(d: &[u8]) -> u16 {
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
    pub(super) fn abort(&mut self, out: &mut Vec<Fix>) {
        self.flush(out);
        self.state = UState::Hunt;
        self.pos = 0;
    }
    pub(super) fn flush(&mut self, out: &mut Vec<Fix>) {
        if !self.have_fix {
            return;
        }
        self.have_fix = false;
        let mut f = std::mem::replace(&mut self.fix, Fix::new("iMet"));
        f.crc_ok = true;
        f.subtype = "iMet-1/4".into();
        out.push(f);
    }
    pub(super) fn step(&mut self, s: u8, out: &mut Vec<Fix>) {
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
    pub(super) fn on_byte(&mut self, b: u8, out: &mut Vec<Fix>) {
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
                        self.fix.vel = Some((vu, ve.hypot(vn), super::super::dm::heading(ve, vn)));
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

pub(super) fn imet_packet(bits: &mut Vec<u8>, mut p: Vec<u8>) {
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
            o.vel = Some((u, e.hypot(n), super::super::dm::heading(e, n)));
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

    pub(super) fn step(&mut self, s: u8, v: f32, soft: bool, out: &mut Vec<Fix>) {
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

    pub(super) fn frame(&mut self, out: &mut Vec<Fix>) {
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
