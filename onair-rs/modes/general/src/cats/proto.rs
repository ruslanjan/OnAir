// SPDX-License-Identifier: BSD-2-Clause AND GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// CATS framing and whiskers (port of core/src/cats/cats_proto.cpp and cats_modem.cpp). The LDPC chunk choice and the circulant
// encoder follow libCATS (Cam K. VE3KCN, https://github.com/CamK06/libCATS, BSD-2-Clause: keep this notice, reproduce it in
// binaries; provided "as is" without warranty, see libCATS LICENSE.md); the framing and whisker layout are written from the CATS
// standard and libCATS.

//! CATS packets: whiskers (identification, time, GPS, comment), CRC-16, whitening, LDPC rate 1/2 in chunks (TC128 .. TM8192), the
//! 32-bit block interleaver, the frame (preamble, sync word, length), the 2-FSK modulator and the demodulator with its hard and soft
//! (LDPC) decoders.

use super::{ldpc, tables};
use onair_core::Complex32;
use std::f64::consts::PI;

pub const BAUD: f64 = 9600.0;
pub const DEVIATION_HZ: f64 = 4800.0;
pub const MAX_LEN: usize = 8191;

/// A decoded packet: the fields of the whiskers that matter on a balloon track.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Packet {
    pub has_id: bool,
    pub callsign: String,
    pub ssid: u8,
    pub icon: u16,
    pub has_time: bool,
    pub unix_time: u64,
    pub has_gps: bool,
    pub lat: f64,
    pub lon: f64,
    pub alt_m: f32,
    pub err_m: u8,
    pub heading_deg: f64,
    pub speed_mps: f32,
    pub comment: String,
    pub whiskers: u32,
    /// The whisker bytes (CRC checked).
    pub raw: Vec<u8>,
}

struct Code {
    n: usize,
    k: usize,
    circ: usize,
    m: &'static [u64],
    id: usize,
}

fn pick_code(len: usize) -> Code {
    if len >= 512 {
        Code {
            n: 8192,
            k: 4096,
            circ: 2048 / 4,
            m: &tables::TM8192_MATRIX,
            id: 4,
        }
    } else if len >= 128 {
        Code {
            n: 2048,
            k: 1024,
            circ: 512 / 4,
            m: &tables::TM2048_MATRIX,
            id: 3,
        }
    } else if len >= 32 {
        Code {
            n: 512,
            k: 256,
            circ: 512 / 8,
            m: &tables::TC512_MATRIX,
            id: 2,
        }
    } else if len >= 16 {
        Code {
            n: 256,
            k: 128,
            circ: 256 / 8,
            m: &tables::TC256_MATRIX,
            id: 1,
        }
    } else {
        Code {
            n: 128,
            k: 64,
            circ: 128 / 8,
            m: &tables::TC128_MATRIX,
            id: 0,
        }
    }
}

fn get_bit(d: &[u8], i: usize) -> bool {
    (d[i / 8] >> (7 - i % 8)) & 1 != 0
}

fn encode_chunk(data: &[u8], c: &Code) -> Vec<u8> {
    let par_bits = c.n - c.k;
    let row_len = par_bits / 64;
    let mut parity = vec![0u8; par_bits / 8];
    for off in 0..c.circ {
        for crow in 0..c.k / c.circ {
            if get_bit(data, crow * c.circ + off) {
                for idx in 0..row_len {
                    let w = c.m[crow * row_len + idx];
                    for j in 0..8 {
                        parity[idx * 8 + j] ^= (w >> ((7 - j) * 8)) as u8;
                    }
                }
            }
        }
        for block in 0..par_bits / c.circ {
            let pb = &mut parity[block * c.circ / 8..(block + 1) * c.circ / 8];
            let mut carry = pb[0] >> 7;
            for x in (0..pb.len()).rev() {
                let cc = pb[x] >> 7;
                pb[x] = (pb[x] << 1) | carry;
                carry = cc;
            }
        }
    }
    parity
}

fn whiten(d: &mut [u8]) {
    let mut s: u16 = 0xE9CF;
    for x in d.iter_mut() {
        let mut b = 0u8;
        for k in (0..8).rev() {
            b |= ((s & 1) as u8) << k;
            let lsb = s & 1 != 0;
            s >>= 1;
            if lsb {
                s ^= 0xB400;
            }
        }
        *x ^= b;
    }
}

/// 32-bit block interleaver: out bit k = in bit (i + 32 j), i outer.
fn interleave(d: &[u8], inverse: bool) -> Vec<u8> {
    let nb = d.len() * 8;
    let mut o = vec![0u8; d.len()];
    let mut k = 0;
    for i in 0..32 {
        let mut j = i;
        while j < nb {
            let (src, dst) = if inverse { (k, j) } else { (j, k) };
            if get_bit(d, src) {
                o[dst / 8] |= 0x80 >> (dst % 8);
            }
            j += 32;
            k += 1;
        }
    }
    o
}

/// CRC-16 (reflected 0x8408, start 0xFFFF, inverted).
pub fn crc16(p: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &x in p {
        c ^= u16::from(x);
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0x8408
            } else {
                c >> 1
            };
        }
    }
    !c
}

pub fn float_to_half(v: f32) -> u16 {
    let f = v.to_bits();
    let sign = ((f >> 16) & 0x8000) as u16;
    let exp = ((f >> 23) & 0xFF) as i32 - 127 + 15;
    let mut man = f & 0x7F_FFFF;
    if exp >= 31 {
        return sign | 0x7BFF; // the largest finite half
    }
    if exp <= 0 {
        if exp < -10 {
            return sign;
        }
        man |= 0x80_0000;
        let sh = (14 - exp) as u32;
        return sign | ((man >> sh) + ((man >> (sh - 1)) & 1)) as u16;
    }
    let mut h = u32::from(sign) | ((exp as u32) << 10) | (man >> 13);
    if man & 0x1000 != 0 {
        h += 1;
    }
    h as u16
}

pub fn half_to_float(h: u16) -> f32 {
    let e = i32::from((h >> 10) & 0x1F);
    let m = i32::from(h & 0x3FF);
    let v = match e {
        0 => m as f32 * 2f32.powi(-24),
        31 => {
            if m != 0 {
                f32::NAN
            } else {
                f32::INFINITY
            }
        }
        _ => (m | 0x400) as f32 * 2f32.powi(e - 25),
    };
    if h & 0x8000 != 0 { -v } else { v }
}

/// Builds the whiskers of a packet.
#[derive(Default)]
pub struct Builder {
    pub semi: Vec<u8>,
}

impl Builder {
    fn room(&self, n: usize) -> bool {
        self.semi.len() + n <= MAX_LEN - 2
    }
    pub fn add_id(&mut self, call: &str, ssid: u8, icon: u16) -> bool {
        if call.is_empty() || call.len() > 252 || !self.room(5 + call.len()) {
            return false;
        }
        self.semi.extend_from_slice(&[0, (3 + call.len()) as u8]);
        self.semi.extend_from_slice(&icon.to_le_bytes());
        self.semi.extend_from_slice(call.as_bytes());
        self.semi.push(ssid);
        true
    }
    pub fn add_time(&mut self, t: u64) -> bool {
        if !self.room(7) {
            return false;
        }
        self.semi.extend_from_slice(&[1, 5]);
        self.semi.extend_from_slice(&t.to_le_bytes()[..5]);
        true
    }
    pub fn add_gps(
        &mut self,
        lat: f64,
        lon: f64,
        alt_m: f64,
        err_m: u8,
        heading_deg: f64,
        speed_mps: f64,
    ) -> bool {
        if !self.room(16) {
            return false;
        }
        self.semi.extend_from_slice(&[2, 14]);
        self.semi.extend_from_slice(
            &((lat * 2_147_483_648.0 / 90.0).round() as i64 as i32).to_le_bytes(),
        );
        self.semi.extend_from_slice(
            &((lon * 2_147_483_648.0 / 180.0).round() as i64 as i32).to_le_bytes(),
        );
        self.semi
            .extend_from_slice(&float_to_half(alt_m as f32).to_le_bytes());
        self.semi.push(err_m);
        self.semi
            .push((heading_deg * 128.0 / 180.0).round() as i64 as u8);
        self.semi
            .extend_from_slice(&float_to_half(speed_mps as f32).to_le_bytes());
        true
    }
    pub fn add_comment(&mut self, text: &str) -> bool {
        for c in text.as_bytes().chunks(255) {
            if !self.room(2 + c.len()) {
                return false;
            }
            self.semi.extend_from_slice(&[3, c.len() as u8]);
            self.semi.extend_from_slice(c);
        }
        true
    }
}

pub fn encode_body(semi: &[u8]) -> Vec<u8> {
    let mut d = semi.to_vec();
    let crc = crc16(&d);
    d.extend_from_slice(&crc.to_le_bytes());
    whiten(&mut d);
    let len = d.len();
    let mut out = d.clone();
    let mut i = 0;
    while i < len {
        let c = pick_code(len - i);
        let dl = c.k / 8;
        let mut chunk = vec![0xAAu8; dl];
        let n = (len - i).min(dl);
        chunk[..n].copy_from_slice(&d[i..i + n]);
        out.extend(encode_chunk(&chunk, &c));
        i += dl;
    }
    out.extend_from_slice(&(len as u16).to_le_bytes());
    interleave(&out, false)
}

pub fn encode_frame(semi: &[u8]) -> Vec<u8> {
    let mut f = vec![0x55, 0x55, 0x55, 0x55, 0xAB, 0xCD, 0xEF, 0x12];
    let b = encode_body(semi);
    f.extend_from_slice(&(b.len() as u16).to_le_bytes());
    f.extend(b);
    f
}

pub fn parse_whiskers(p: &[u8], o: &mut Packet) -> bool {
    let mut comment = Vec::new();
    o.raw = p.to_vec();
    let mut i = 0;
    while i + 2 <= p.len() {
        let (typ, len) = (p[i], usize::from(p[i + 1]));
        if i + 2 + len > p.len() {
            return false;
        }
        let w = &p[i + 2..i + 2 + len];
        o.whiskers += 1;
        match typ {
            0 if len >= 3 && !o.has_id => {
                o.has_id = true;
                o.icon = u16::from_le_bytes([w[0], w[1]]);
                o.callsign = String::from_utf8_lossy(&w[2..len - 1]).into_owned();
                o.ssid = w[len - 1];
            }
            1 if len >= 5 && !o.has_time => {
                o.has_time = true;
                o.unix_time = (0..5).fold(0u64, |t, k| t | u64::from(w[k]) << (8 * k));
            }
            2 if len >= 14 && !o.has_gps => {
                o.has_gps = true;
                o.lat = f64::from(i32::from_le_bytes([w[0], w[1], w[2], w[3]])) * 90.0
                    / 2_147_483_648.0;
                o.lon = f64::from(i32::from_le_bytes([w[4], w[5], w[6], w[7]])) * 180.0
                    / 2_147_483_648.0;
                o.alt_m = half_to_float(u16::from_le_bytes([w[8], w[9]]));
                o.err_m = w[10];
                o.heading_deg = f64::from(w[11]) * 180.0 / 128.0;
                o.speed_mps = half_to_float(u16::from_le_bytes([w[12], w[13]]));
            }
            3 => comment.extend_from_slice(w),
            _ => {}
        }
        i += 2 + len;
    }
    o.comment = String::from_utf8_lossy(&comment).into_owned();
    true
}

/// Hard decision: the data bytes only (no parity used); the CRC decides.
pub fn decode_body(body: &[u8]) -> Option<Packet> {
    if body.len() <= 4 {
        return None;
    }
    let mut d = interleave(body, true);
    let len = usize::from(u16::from_le_bytes([d[d.len() - 2], d[d.len() - 1]]));
    if len < 3 || len >= d.len() {
        return None;
    }
    d.truncate(len);
    whiten(&mut d);
    let want = u16::from_le_bytes([d[len - 2], d[len - 1]]);
    if crc16(&d[..len - 2]) != want {
        return None;
    }
    let mut out = Packet::default();
    parse_whiskers(&d[..len - 2], &mut out).then_some(out)
}

mod soft;
pub use soft::*;

#[cfg(test)]
mod tests;
