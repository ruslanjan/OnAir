// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Vaisala RS92: frame decoder and builder. Facts from rs1729/RS demod/mod/rs92mod.c.
//! 4800 symbols/s Manchester (2400 bit/s), bytes framed as UART (start 0, 8 data bits LSB first, stop 1), 240 byte frame:
//! header 2A x5 10, blocks (id, length in 16 bit words, data, CRC-16) from 6, RS(255,231) parity of bytes 6..216 at 216.
//! The RS92 sends raw GPS pseudoranges: a position needs the satellites' ephemeris, which is not ported (as in the C++).

use super::bits::*;
use super::{geo, rs, rs41::crc16};

pub const FRAME_LEN: usize = 240;
pub const CAL_FRAMES: usize = 32;
const HEADER: [u8; 6] = [0x2A, 0x2A, 0x2A, 0x2A, 0x2A, 0x10];
const HEADER_SYMS: usize = 120;

fn uart_symbols(bytes: &[u8]) -> Vec<u8> {
    let mut s = Vec::with_capacity(bytes.len() * 20);
    for &b in bytes {
        let mut bits = [0u8; 10];
        for k in 0..8 {
            bits[1 + k] = (b >> k) & 1;
        }
        bits[9] = 1;
        for x in bits {
            s.push(x ^ 1);
            s.push(x);
        }
    }
    s
}

pub struct Rs92 {
    hist: u128,
    pat: u128,
    mask: u128,
    collecting: bool,
    inverted: bool,
    raw: Vec<u8>,
    last_time: f64,
    chk: [bool; CAL_FRAMES],
    cal_done: usize,
    freq_hz: f64,
    serial: String,
}

impl Default for Rs92 {
    fn default() -> Self {
        Self::new()
    }
}

impl Rs92 {
    pub fn new() -> Rs92 {
        let h = uart_symbols(&HEADER);
        let pat = h.iter().fold(0u128, |v, &b| (v << 1) | u128::from(b));
        Rs92 {
            hist: 0,
            pat,
            mask: (1u128 << HEADER_SYMS) - 1,
            collecting: false,
            inverted: false,
            raw: Vec::new(),
            last_time: -1.0,
            chk: [false; CAL_FRAMES],
            cal_done: 0,
            freq_hz: 0.0,
            serial: String::new(),
        }
    }

    /// A 240 byte frame as sent. None when the header does not match.
    pub fn decode_frame(&mut self, f: &mut [u8]) -> Option<Fix> {
        if f.len() != FRAME_LEN || f[..6] != HEADER {
            return None;
        }
        let mut fix = Fix::new("RS92");
        let mut cw = vec![0u8; 234];
        cw[..24].copy_from_slice(&f[216..240]);
        cw[24..].copy_from_slice(&f[6..216]);
        let r = rs::decode(&mut cw, 24);
        if let Some(n) = r {
            if n > 0 {
                f[216..240].copy_from_slice(&cw[..24]);
                f[6..216].copy_from_slice(&cw[24..]);
            }
            fix.corrected = n as i32;
        }
        let (mut cfg, mut gps) = (None, None);
        let (mut good, mut bad, mut cfg_len, mut gps_len) = (0, 0, 0, 0);
        let mut pos = 6;
        while pos + 4 <= 216 {
            let id = f[pos];
            let bytes = 2 * f[pos + 1] as usize;
            if !(0x65..=0x6F).contains(&id) {
                break;
            }
            if pos + 4 + bytes > 216 {
                bad += 1;
                break;
            }
            if u16le(f, pos + 2 + bytes) == crc16(&f[pos + 2..pos + 2 + bytes]) {
                good += 1;
                if id == 0x65 {
                    cfg = Some(pos + 2);
                    cfg_len = bytes;
                } else if id == 0x67 {
                    gps = Some(pos + 2);
                    gps_len = bytes;
                }
            } else {
                bad += 1;
            }
            pos += bytes + 4;
        }
        let gps_need = 0x62 - 0x48 + 96;
        fix.crc_ok = cfg.is_some()
            && cfg_len >= 32
            && gps.is_some()
            && gps_len >= gps_need
            && bad == 0
            && good >= 3
            && r.is_some();
        if !fix.crc_ok {
            return Some(fix);
        }
        if let Some(c) = cfg {
            let c = &f[c..c + 32];
            fix.frame = i64::from(u16le(c, 0));
            let ser: String = c[4..12]
                .iter()
                .filter(|&&x| (32..127).contains(&x))
                .map(|&x| x as char)
                .collect::<String>()
                .trim_end()
                .to_string();
            if ser != self.serial {
                self.chk = [false; CAL_FRAMES];
                self.cal_done = 0;
                self.freq_hz = 0.0;
                self.serial = ser.clone();
            }
            fix.serial = ser;
            let calfr = c[15] as usize;
            if calfr < CAL_FRAMES && !self.chk[calfr] {
                self.chk[calfr] = true;
                self.cal_done += 1;
                if calfr == 0 {
                    let v = u16le(c, 16 + 2);
                    self.freq_hz = if v > 0 && v <= 1000 {
                        (400000.0 + 10.0 * f64::from(v)) * 1000.0
                    } else {
                        0.0
                    };
                }
            }
        }
        if let Some(g) = gps {
            fix.sats = (0..12)
                .filter(|&i| f[g + 0x56 - 0x48 + i] & 0x0F != 0)
                .count() as i32;
        }
        fix.subtype = if self.freq_hz >= 1.5e9 {
            "RS92-NGP"
        } else {
            "RS92-SGP"
        }
        .into();
        fix.note = if self.cal_done < CAL_FRAMES {
            format!(
                "calibrating {}/{}; no position (needs GPS ephemeris)",
                self.cal_done, CAL_FRAMES
            )
        } else {
            "no position (needs GPS ephemeris)".into()
        };
        Some(fix)
    }
}

impl BitDecoder for Rs92 {
    fn typ(&self) -> &'static str {
        "RS92"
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
        self.collecting = false;
        self.hist = 0;
        self.last_time = -1.0;
        self.raw.clear();
    }
    fn push(&mut self, sym: &[u8], _soft: Option<&[f32]>, t: f64, out: &mut Vec<Fix>) {
        let dt = 1.0 / 4800.0;
        if self.last_time >= 0.0 && t - self.last_time > 4.0 * dt {
            self.collecting = false;
            self.hist = 0;
        }
        self.last_time = t + sym.len() as f64 * dt;
        let want = (FRAME_LEN - 6) * 20;
        for &s in sym {
            let bit = s & 1;
            if !self.collecting {
                self.hist = ((self.hist << 1) | u128::from(bit)) & self.mask;
                let dn = (self.hist ^ self.pat).count_ones() as usize;
                let di = HEADER_SYMS - dn;
                if dn <= 6 || di <= 6 {
                    self.collecting = true;
                    self.inverted = di < dn;
                    self.raw.clear();
                }
                continue;
            }
            self.raw.push(if self.inverted { bit ^ 1 } else { bit });
            if self.raw.len() == want {
                self.collecting = false;
                self.hist = 0;
                let mut f = vec![0u8; FRAME_LEN];
                f[..6].copy_from_slice(&HEADER);
                for by in 0..FRAME_LEN - 6 {
                    let mut v = 0u8;
                    for k in 1..9 {
                        v |= self.raw[by * 20 + 2 * k + 1] << (k - 1);
                    }
                    f[6 + by] = v;
                }
                if let Some(fx) = self.decode_frame(&mut f) {
                    out.push(fx);
                }
            }
        }
    }
}

/// A 240 byte frame with RS parity and block CRCs.
pub fn frame(t: &Truth, freq_hz: f64, sub: usize) -> Vec<u8> {
    let mut f = vec![0u8; FRAME_LEN];
    f[..6].copy_from_slice(&HEADER);
    fn seal(f: &mut [u8], pos: usize) {
        let bytes = 2 * f[pos + 1] as usize;
        let c = crc16(&f[pos + 2..pos + 2 + bytes]);
        put_le(f, pos + 2 + bytes, u64::from(c), 2);
    }
    let sub = sub % CAL_FRAMES;
    f[6] = 0x65;
    f[7] = 0x10;
    let d = 8;
    put_le(&mut f, d, t.frame as u64, 2);
    f[d + 2] = 0x20;
    f[d + 3] = 0x20;
    let ser = t.serial.as_bytes();
    for i in 0..8 {
        f[d + 4 + i] = ser.get(i).copied().unwrap_or(b' ');
    }
    f[d + 13] = 0x61;
    f[d + 15] = sub as u8;
    if sub == 0 {
        let v = ((freq_hz / 1000.0 - 400000.0) / 10.0).round() as i64;
        put_le(&mut f, d + 18, v as u64, 2);
        f[d + 20] = 0xFF;
        f[d + 21] = 0xFF;
        f[d + 22] = 0x01;
    } else {
        for i in 0..16 {
            f[d + 16 + i] = (0x37 * (sub + 1) + 11 * i) as u8;
        }
    }
    seal(&mut f, 6);
    f[0x2A] = 0x69;
    f[0x2B] = 0x0C;
    seal(&mut f, 0x2A);
    f[0x46] = 0x67;
    f[0x47] = 0x3D;
    let (_, tow) = geo::unix_to_gps(t.unix_time);
    put_le(&mut f, 0x48, (tow * 1000.0).round() as u64, 4);
    let mut prn = 0u64;
    for i in 0..12 {
        let p = if i < t.sats { 1 + 2 * i } else { 0 };
        prn |= ((p & 31) as u64) << (5 * i);
    }
    put_le(&mut f, 0x4E, prn, 8);
    for i in 0..12 {
        f[0x56 + i] = if (i as i32) < t.sats { 0x0F } else { 0 };
    }
    seal(&mut f, 0x46);
    f[0xC4] = 0x68;
    f[0xC5] = 5;
    seal(&mut f, 0xC4);
    f[0xD2..0xD8].copy_from_slice(&[0xFF, 0x02, 0x02, 0x00, 0x02, 0x00]);
    let mut par = [0u8; 24];
    rs::parity(&f[6..216], &mut par);
    f[216..240].copy_from_slice(&par);
    f
}

/// On-air symbols: UART framed bytes, Manchester.
pub fn symbols(frame: &[u8]) -> Vec<u8> {
    uart_symbols(frame)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn roundtrip() {
        let t = Truth {
            serial: "P1234567".into(),
            frame: 300,
            unix_time: 1.8e9,
            sats: 7,
            ..Truth::default()
        };
        let mut d = Rs92::new();
        let mut out = Vec::new();
        let mut pre = vec![0u8; 200];
        for (i, p) in pre.iter_mut().enumerate() {
            *p = (i & 1) as u8;
        }
        let mut s = pre.clone();
        let mut fr = symbols(&frame(&t, 405.3e6, 0));
        for k in 0..6 {
            fr[1000 + 300 * k] ^= 1;
        }
        s.extend(fr);
        d.push(&s, None, 0.0, &mut out);
        assert_eq!(out.len(), 1);
        assert!(out[0].crc_ok);
        assert_eq!(out[0].serial, "P1234567");
        assert_eq!(out[0].sats, 7);
        assert_eq!(d.announced_hz(), 405.3e6);
    }
}
