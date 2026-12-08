// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Vaisala RS41: frame decoder from hard symbols, and the frame builder for the test signal.
//! Facts (frame layout, whitening mask, CRC, RS code, field positions, temperature / humidity formulas) are from rs1729/RS
//! (demod/mod/rs41mod.c, rs41/rs41ptu.c, demod/mod/bch_ecc_mod.c).
//!
//! On air: 4800 bit/s GFSK, a 320 bit preamble of alternating bits, then the frame, each byte LSB first, every byte XORed with a
//! 64 byte mask. 320 byte frame (518 when byte 0x38 is 0xF0): header 8, RS parity 2 x 24, frame type, blocks (id, length, data,
//! CRC-16 LE). Two interleaved RS(255,231) codewords: even data bytes from 0x38 form codeword 1, odd ones codeword 2.

use super::bits::*;
use super::{geo, rs};

pub const FRAME_LEN: usize = 320;
pub const FRAME_LEN_EXT: usize = 518;
pub const CAL_FRAMES: usize = 51;

pub const MASK: [u8; 64] = [
    0x96, 0x83, 0x3E, 0x51, 0xB1, 0x49, 0x08, 0x98, 0x32, 0x05, 0x59, 0x0E, 0xF9, 0x44, 0xC6, 0x26,
    0x21, 0x60, 0xC2, 0xEA, 0x79, 0x5D, 0x6D, 0xA1, 0x54, 0x69, 0x47, 0x0C, 0xDC, 0xE8, 0x5C, 0xF1,
    0xF7, 0x76, 0x82, 0x7F, 0x07, 0x99, 0xA2, 0x2C, 0x93, 0x7C, 0x30, 0x63, 0xF5, 0x10, 0x2E, 0x61,
    0xD0, 0xBC, 0xB4, 0xB6, 0x06, 0xAA, 0xF4, 0x23, 0x78, 0x6E, 0x3B, 0xAE, 0xBF, 0x7B, 0x4C, 0xC1,
];
const HEADER: [u8; 8] = [0x86, 0x35, 0xF4, 0x40, 0x93, 0xDF, 0x1A, 0x60];

/// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF).
pub fn crc16(p: &[u8]) -> u16 {
    let mut rem: u32 = 0xFFFF;
    for &b in p {
        rem ^= u32::from(b) << 8;
        for _ in 0..8 {
            rem = if rem & 0x8000 != 0 {
                ((rem << 1) ^ 0x1021) & 0xFFFF
            } else {
                (rem << 1) & 0xFFFF
            };
        }
    }
    rem as u16
}

const OF_RF1: usize = 61;
const OF_RF2: usize = 65;
const OF_CO1: usize = 77;
const OF_CALT1: usize = 89;
const OF_CALH: usize = 117;

struct TCal {
    rf1: f64,
    rf2: f64,
    co: [f64; 3],
    ca: [f64; 3],
    cal_h0: f64,
}

fn read_cal(c: &[u8]) -> TCal {
    let f = |i| f64::from(f32le(c, i));
    TCal {
        rf1: f(OF_RF1),
        rf2: f(OF_RF2),
        co: [f(OF_CO1), f(OF_CO1 + 4), f(OF_CO1 + 8)],
        ca: [f(OF_CALT1), f(OF_CALT1 + 4), f(OF_CALT1 + 8)],
        cal_h0: f(OF_CALH),
    }
}

// rs41mod.c get_T
fn calc_t(k: &TCal, f: f64, f1: f64, f2: f64) -> Option<f64> {
    if !(f1 > 0.0 && f2 > f1 && f > 0.0) || !(k.rf2 > k.rf1) {
        return None;
    }
    let g = (f2 - f1) / (k.rf2 - k.rf1);
    let rb = (f1 * k.rf2 - f2 * k.rf1) / (f2 - f1);
    let rc = f / g - rb;
    let r = rc * k.ca[0];
    let t = (k.co[0] + k.co[1] * r + k.co[2] * r * r + k.ca[1]) * (1.0 + k.ca[2]);
    (t.is_finite() && t > -150.0 && t < 100.0).then_some(t)
}

const RH_A0: f64 = 7.5;
const RH_T1: f64 = -20.0;
const RH_T2: f64 = -40.0;

// rs41mod.c get_RHemp
fn calc_rh(k: &TCal, f: f64, f1: f64, f2: f64, t: f64) -> Option<f64> {
    if !(f2 > f1) || !(k.cal_h0 > 1.0) || !(f1 > 0.0) {
        return None;
    }
    let a1 = 350.0 / k.cal_h0;
    let fh = (f - f1) / (f2 - f1);
    let mut rh = 100.0 * (a1 * fh - RH_A0) - t / 5.5;
    if t < RH_T1 {
        rh *= 1.0 + (RH_T1 - t) / 100.0;
    }
    if t < RH_T2 {
        rh *= 1.0 + (RH_T2 - t) / 120.0;
    }
    let rh = rh.clamp(0.0, 100.0);
    rh.is_finite().then_some(rh)
}

fn header_bits() -> u64 {
    let mut v = 0u64;
    for i in 0..8 {
        let b = HEADER[i] ^ MASK[i];
        for k in 0..8 {
            v = (v << 1) | u64::from((b >> k) & 1);
        }
    }
    v
}

pub struct Rs41 {
    sr: u64,
    hdr: u64,
    collecting: bool,
    inverted: bool,
    bit_count: usize,
    want_bits: usize,
    cur: u8,
    frame: Vec<u8>,
    last_time: f64,
    serial: String,
    cal: Vec<u8>,
    chk: [bool; CAL_FRAMES],
    cal_done: usize,
    freq_hz: f64,
    kill_s: Option<i32>,
    sgp: bool,
}

impl Default for Rs41 {
    fn default() -> Self {
        Self::new()
    }
}

impl Rs41 {
    pub fn new() -> Rs41 {
        Rs41 {
            sr: 0,
            hdr: header_bits(),
            collecting: false,
            inverted: false,
            bit_count: 0,
            want_bits: 0,
            cur: 0,
            frame: vec![0; FRAME_LEN_EXT],
            last_time: -1.0,
            serial: String::new(),
            cal: vec![0; CAL_FRAMES * 16],
            chk: [false; CAL_FRAMES],
            cal_done: 0,
            freq_hz: 0.0,
            kill_s: None,
            sgp: false,
        }
    }

    fn clear_cal(&mut self) {
        self.cal.fill(0);
        self.chk = [false; CAL_FRAMES];
        self.cal_done = 0;
        self.freq_hz = 0.0;
        self.kill_s = None;
        self.sgp = false;
    }

    /// A de-whitened frame (320 or 518 bytes). None when the header does not match.
    pub fn decode_frame(&mut self, f: &mut [u8]) -> Option<Fix> {
        let len = f.len();
        if (len != FRAME_LEN && len != FRAME_LEN_EXT) || f[..8] != HEADER {
            return None;
        }
        let mut fix = Fix::new("RS41");
        let k = (len - 56) / 2;
        let mut corrected = 0;
        let mut rs_fail = false;
        let mut cw = vec![0u8; 24 + k];
        for w in 0..2 {
            cw[..24].copy_from_slice(&f[8 + 24 * w..32 + 24 * w]);
            for i in 0..k {
                cw[24 + i] = f[56 + 2 * i + w];
            }
            match rs::decode(&mut cw, 24) {
                None => rs_fail = true,
                Some(r) => {
                    if r > 0 {
                        corrected += r;
                        f[8 + 24 * w..32 + 24 * w].copy_from_slice(&cw[..24]);
                        for i in 0..k {
                            f[56 + 2 * i + w] = cw[24 + i];
                        }
                    }
                }
            }
        }
        fix.corrected = corrected as i32;
        let (mut st, mut ptu, mut g1, mut g3) = (None, None, None, None);
        let (mut st_len, mut good, mut bad) = (0, 0, 0);
        let mut pos = 0x39;
        while pos + 4 <= len {
            let id = f[pos];
            let bl = f[pos + 1] as usize;
            if !(0x76..=0x8F).contains(&id) {
                break;
            }
            if pos + 4 + bl > len {
                bad += 1;
                break;
            }
            if u16le(f, pos + 2 + bl) != crc16(&f[pos + 2..pos + 2 + bl]) {
                bad += 1;
                pos += bl + 4;
                continue;
            }
            good += 1;
            match id {
                0x79 => {
                    st = Some(pos + 2);
                    st_len = bl;
                }
                0x7A => ptu = Some(pos + 2),
                0x7C if bl >= 6 => g1 = Some(pos + 2),
                0x7B if bl >= 21 => g3 = Some(pos + 2),
                _ => {}
            }
            pos += bl + 4;
        }
        fix.crc_ok = st.is_some() && st_len >= 40 && bad == 0 && good >= 3 && !rs_fail;
        if !fix.crc_ok {
            return Some(fix);
        }
        let st = st.unwrap_or(0);
        let s = &f[st..st + 40];
        fix.frame = i64::from(u16le(s, 0));
        let ser: String = s[2..10]
            .iter()
            .filter(|&&c| (32..127).contains(&c))
            .map(|&c| c as char)
            .collect::<String>()
            .trim_end()
            .to_string();
        fix.battery_v = Some(f64::from(s[10]) / 10.0);
        if ser != self.serial {
            self.clear_cal();
            self.serial = ser.clone();
        }
        fix.serial = ser;
        let calfr = s[23] as usize;
        if calfr < CAL_FRAMES && !self.chk[calfr] {
            self.cal[calfr * 16..calfr * 16 + 16].copy_from_slice(&s[24..40]);
            self.chk[calfr] = true;
            self.cal_done += 1;
            if calfr == 0 {
                // 400 MHz + 40 kHz * byte 3 + the top two bits of byte 2 in 10 kHz steps
                self.freq_hz =
                    (400000.0 + 40.0 * f64::from(self.cal[3]) + 10.0 * f64::from(self.cal[2] >> 6))
                        * 1000.0;
            }
            if calfr == 2 {
                let kt = u16le(&self.cal, 32 + 7);
                self.kill_s = (kt != 0xFFFF).then_some(i32::from(kt));
            }
            if calfr == 0x21 {
                self.sgp = self.cal[0x21F] == b'P';
            }
        }
        fix.burst_kill_s = self.kill_s;
        fix.subtype = if self.sgp { "RS41-SGP" } else { "RS41-SG" }.into();
        if let Some(g) = g1 {
            let week = u16le(f, g);
            let tow = u32le(f, g + 2);
            if week > 0 && tow < 604_800_000 {
                fix.time = Some(geo::gps_to_unix(i32::from(week), f64::from(tow) / 1000.0));
            }
        }
        if let Some(g) = g3 {
            let x = f64::from(u32le(f, g) as i32) / 100.0;
            let y = f64::from(u32le(f, g + 4) as i32) / 100.0;
            let z = f64::from(u32le(f, g + 8) as i32) / 100.0;
            let r = (x * x + y * y + z * z).sqrt();
            fix.sats = i32::from(f[g + 18]);
            if r > 6.3e6 && r < 6.5e6 {
                let (lat, lon, alt) = geo::ecef_to_lla(x, y, z);
                fix.pos = Some((lat, lon, alt));
                let vx = f64::from(u16le(f, g + 12) as i16) / 100.0;
                let vy = f64::from(u16le(f, g + 14) as i16) / 100.0;
                let vz = f64::from(u16le(f, g + 16) as i16) / 100.0;
                let (e, n, u) = geo::ecef_vel_to_enu(lat, lon, vx, vy, vz);
                let mut h = e.atan2(n).to_degrees();
                if h < 0.0 {
                    h += 360.0;
                }
                fix.vel = Some((u, e.hypot(n), h));
            }
        }
        if let Some(p) = ptu
            && self.chk[3]
            && self.chk[4]
            && self.chk[5]
            && self.chk[6]
        {
            let m: Vec<f64> = (0..12).map(|i| f64::from(u24le(f, p + 3 * i))).collect();
            let k2 = read_cal(&self.cal);
            if let Some(t) = calc_t(&k2, m[0], m[1], m[2]) {
                fix.temp_c = Some(t);
                if self.chk[7] {
                    fix.humidity = calc_rh(&k2, m[3], m[4], m[5], t);
                }
            }
        }
        if self.cal_done < CAL_FRAMES {
            fix.note = format!("calibrating {}/{}", self.cal_done, CAL_FRAMES);
        }
        Some(fix)
    }
}

impl BitDecoder for Rs41 {
    fn typ(&self) -> &'static str {
        "RS41"
    }
    fn symbol_rate(&self) -> f64 {
        4800.0
    }
    fn narrow(&self) -> bool {
        true
    }
    fn announced_hz(&self) -> f64 {
        self.freq_hz
    }
    fn reset(&mut self) {
        self.sr = 0;
        self.collecting = false;
        self.bit_count = 0;
        self.last_time = -1.0;
    }
    fn push(&mut self, sym: &[u8], _soft: Option<&[f32]>, t: f64, out: &mut Vec<Fix>) {
        let dt = 1.0 / 4800.0;
        if self.last_time >= 0.0 && t - self.last_time > 4.0 * dt {
            self.collecting = false;
            self.sr = 0;
        }
        self.last_time = t + sym.len() as f64 * dt;
        for &s in sym {
            let bit = s & 1;
            self.sr = (self.sr << 1) | u64::from(bit);
            if !self.collecting {
                let dn = (self.sr ^ self.hdr).count_ones();
                let di = (self.sr ^ !self.hdr).count_ones();
                if dn <= 1 || di <= 1 {
                    self.collecting = true;
                    self.inverted = di < dn;
                    self.bit_count = 0;
                    self.cur = 0;
                    self.want_bits = (FRAME_LEN - 8) * 8;
                    self.frame[..8].copy_from_slice(&HEADER);
                }
                continue;
            }
            let b = if self.inverted { bit ^ 1 } else { bit };
            self.cur |= b << (self.bit_count & 7);
            self.bit_count += 1;
            if self.bit_count & 7 == 0 {
                let idx = 8 + (self.bit_count >> 3) - 1;
                self.frame[idx] = self.cur ^ MASK[idx & 63];
                self.cur = 0;
                if idx == 0x38 && self.frame[0x38] == 0xF0 {
                    self.want_bits = (FRAME_LEN_EXT - 8) * 8;
                }
            }
            if self.bit_count == self.want_bits {
                self.collecting = false;
                self.sr = 0;
                let len = 8 + (self.bit_count >> 3);
                let mut fr = self.frame[..len].to_vec();
                if let Some(fx) = self.decode_frame(&mut fr) {
                    out.push(fx);
                }
            }
        }
    }
}

// ---------------------------------------------------------------- test signal side

/// Calibration data (51 subframes of 16 bytes) of a made-up sonde: realistic structure, not a real sonde's numbers.
pub fn make_cal(freq_hz: f64, kill_s: Option<i32>) -> Vec<u8> {
    let mut c = vec![0u8; CAL_FRAMES * 16];
    let steps = ((freq_hz / 1000.0 - 400000.0) / 10.0).round() as i64;
    c[2] = ((steps & 3) << 6) as u8;
    c[3] = (steps >> 2) as u8;
    let kt = kill_s.map_or(0xFFFF, |k| k.clamp(0, 0xFFFE));
    put_le(&mut c, 32 + 7, kt as u64, 2);
    put_f32le(&mut c, OF_RF1, 750.0);
    put_f32le(&mut c, OF_RF2, 1100.0);
    put_f32le(&mut c, OF_CO1, -245.38665);
    put_f32le(&mut c, OF_CO1 + 4, 0.234_898_63);
    put_f32le(&mut c, OF_CO1 + 8, 1.047_909e-5);
    put_f32le(&mut c, OF_CALT1, 1.0);
    put_f32le(&mut c, OF_CALH, 42.0);
    c
}

const TF1: u32 = 132630;
const TF2: u32 = 193349;
const HF1: u32 = 464547;
const HF2: u32 = 532098;

/// 24 bit counts of the PTU packet for a temperature and humidity (inverse of the receiver's formulas).
pub fn ptu_counts(cal: &[u8], temp_c: f64, rh: f64) -> [u32; 12] {
    let k = read_cal(cal);
    let mut m = [0u32; 12];
    let target = temp_c / (1.0 + k.ca[2]) - k.ca[1] - k.co[0];
    let mut r = target / k.co[1];
    for _ in 0..20 {
        r -= (k.co[1] * r + k.co[2] * r * r - target) / (k.co[1] + 2.0 * k.co[2] * r);
    }
    let rc = r / k.ca[0];
    let g = f64::from(TF2 - TF1) / (k.rf2 - k.rf1);
    let rb = (f64::from(TF1) * k.rf2 - f64::from(TF2) * k.rf1) / f64::from(TF2 - TF1);
    m[0] = (g * (rc + rb)).round() as u32;
    m[1] = TF1;
    m[2] = TF2;
    let mut fac = 1.0;
    if temp_c < RH_T1 {
        fac *= 1.0 + (RH_T1 - temp_c) / 100.0;
    }
    if temp_c < RH_T2 {
        fac *= 1.0 + (RH_T2 - temp_c) / 120.0;
    }
    let raw = rh / fac;
    let a1 = 350.0 / k.cal_h0;
    let fh = ((raw + temp_c / 5.5) / 100.0 + RH_A0) / a1;
    m[3] = (f64::from(HF1) + fh * f64::from(HF2 - HF1)).round() as u32;
    m[4] = HF1;
    m[5] = HF2;
    m[6] = m[0];
    m[7] = TF1;
    m[8] = TF2;
    m
}

/// A normal 320 byte frame (not whitened, with RS parity and block CRCs) carrying calibration subframe `sub`.
pub fn frame(t: &Truth, cal: &[u8], sub: usize) -> Vec<u8> {
    let mut f = vec![0u8; FRAME_LEN];
    f[..8].copy_from_slice(&HEADER);
    f[0x38] = 0x0F;
    fn block(f: &mut [u8], pos: usize, id: u8, len: u8) {
        f[pos] = id;
        f[pos + 1] = len;
    }
    fn seal(f: &mut [u8], pos: usize) {
        let len = f[pos + 1] as usize;
        let c = crc16(&f[pos + 2..pos + 2 + len]);
        put_le(f, pos + 2 + len, u64::from(c), 2);
    }
    let sub = sub % CAL_FRAMES;
    block(&mut f, 0x39, 0x79, 0x28);
    let d = 0x3B;
    put_le(&mut f, d, t.frame as u64, 2);
    let ser = t.serial.as_bytes();
    for i in 0..8 {
        f[d + 2 + i] = ser.get(i).copied().unwrap_or(b' ');
    }
    f[d + 10] = (t.battery_v.clamp(0.0, 25.0) * 10.0).round() as u8;
    let mid = [
        0x00, 0x00, 0x03, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x2f, 0x00, 0x07, 0x32,
    ];
    f[d + 11..d + 23].copy_from_slice(&mid);
    f[d + 23] = sub as u8;
    f[d + 24..d + 40].copy_from_slice(&cal[sub * 16..sub * 16 + 16]);
    seal(&mut f, 0x39);
    block(&mut f, 0x65, 0x7A, 42);
    let m = ptu_counts(cal, t.temp_c, t.humidity);
    for (i, v) in m.iter().enumerate() {
        put_le(&mut f, 0x67 + 3 * i, u64::from(*v), 3);
    }
    seal(&mut f, 0x65);
    block(&mut f, 0x93, 0x7C, 30);
    let (week, tow) = geo::unix_to_gps(t.unix_time);
    put_le(&mut f, 0x95, week as u64, 2);
    put_le(&mut f, 0x97, (tow * 1000.0).round() as u64, 4);
    for i in 0..12 {
        if (i as i32) < t.sats {
            f[0x9B + 2 * i] = (1 + 2 * i) as u8;
            f[0x9C + 2 * i] = (0xB0 + i) as u8;
        } else {
            f[0x9B + 2 * i] = 0xFF;
        }
    }
    seal(&mut f, 0x93);
    block(&mut f, 0xB5, 0x7D, 89);
    seal(&mut f, 0xB5);
    block(&mut f, 0x112, 0x7B, 21);
    let (x, y, z) = geo::lla_to_ecef(t.lat, t.lon, t.alt_m);
    let hd = t.heading_deg.to_radians();
    let (vx, vy, vz) = geo::enu_vel_to_ecef(
        t.lat,
        t.lon,
        t.h_speed * hd.sin(),
        t.h_speed * hd.cos(),
        t.v_speed,
    );
    for (a, v) in [x, y, z].iter().enumerate() {
        put_le(
            &mut f,
            0x114 + 4 * a,
            (v * 100.0).round() as i32 as u32 as u64,
            4,
        );
    }
    for (a, v) in [vx, vy, vz].iter().enumerate() {
        let q = (v * 100.0).round().clamp(-32767.0, 32767.0) as i16;
        put_le(&mut f, 0x120 + 2 * a, q as u16 as u64, 2);
    }
    f[0x126] = t.sats.clamp(0, 255) as u8;
    f[0x127] = 0x04;
    f[0x128] = 0x10;
    seal(&mut f, 0x112);
    block(&mut f, 0x12B, 0x76, 17);
    seal(&mut f, 0x12B);
    let k = (FRAME_LEN - 56) / 2;
    for w in 0..2 {
        let data: Vec<u8> = (0..k).map(|i| f[56 + 2 * i + w]).collect();
        let mut par = [0u8; 24];
        rs::parity(&data, &mut par);
        f[8 + 24 * w..32 + 24 * w].copy_from_slice(&par);
    }
    f
}

/// On-air bits of a frame: optional preamble, then the whitened bytes LSB first.
pub fn symbols(frame: &[u8], preamble: bool) -> Vec<u8> {
    let mut s = Vec::with_capacity(frame.len() * 8 + 320);
    if preamble {
        s.extend((0..320).map(|i| (i & 1) as u8));
    }
    for (i, &b) in frame.iter().enumerate() {
        let b = b ^ MASK[i & 63];
        s.extend((0..8).map(|k| (b >> k) & 1));
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn frame_roundtrip_with_errors() {
        let t = Truth {
            serial: "S1234567".into(),
            frame: 77,
            lat: 54.7,
            lon: 25.3,
            alt_m: 12345.0,
            v_speed: 5.2,
            h_speed: 10.0,
            heading_deg: 90.0,
            unix_time: 1.8e9,
            temp_c: -45.0,
            humidity: 20.0,
            ..Truth::default()
        };
        let cal = make_cal(403.0e6, Some(9000));
        let mut d = Rs41::new();
        let mut out = Vec::new();
        for sub in 0..10 {
            let mut s = symbols(&frame(&t, &cal, sub), true);
            // a few bit errors (RS corrects them)
            for k in 0..8 {
                let i = 400 + k * 251;
                s[i] ^= 1;
            }
            d.push(&s, None, sub as f64, &mut out);
        }
        assert_eq!(out.len(), 10);
        let f = out.last().unwrap();
        assert!(f.crc_ok);
        assert_eq!(f.serial, "S1234567");
        let (la, lo, al) = f.pos.unwrap();
        assert!((la - 54.7).abs() < 1e-5 && (lo - 25.3).abs() < 1e-5 && (al - 12345.0).abs() < 0.1);
        assert!((f.temp_c.unwrap() + 45.0).abs() < 0.1);
        assert!((f.humidity.unwrap() - 20.0).abs() < 0.5);
        assert!((f.vel.unwrap().0 - 5.2).abs() < 0.05);
        assert!((f.time.unwrap() - 1.8e9).abs() < 0.01);
        assert_eq!(d.announced_hz(), 403.0e6);
        assert_eq!(f.burst_kill_s, Some(9000));
    }
}
