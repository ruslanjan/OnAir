// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAAL beacon, ported from `core/src/kaal/kaal_beacon.cpp`: the station identity frame (callsign, position, grid, power, text up to 100
//! characters) and its side channel: BPSK 1000 sym/s, RRC 0.35, +4500 Hz from the voice channel, a rate 1/4 K = 7 convolutional code
//! (171 133 165 117 octal), a 64-symbol sync word in front. Header-only frames carry 170 bits (CRC-16), full frames add the text (CRC-32).

use num_complex::{Complex32, Complex64};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const HEADER_BITS: usize = 170;
pub const MAX_TEXT: usize = 100;
pub const OFFSET_HZ: f64 = 4500.0;
pub const SYM_RATE: f64 = 1000.0;
/// 39 characters coded base 40 (as in the C++; code 39 has no character and decodes as `?`).
const ALPHABET: &[u8; 39] = b" 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ/-";
const GRID_BITS: usize = 25;
const HDR_FIELD_BITS: usize = 4 + 4 + 48 + 24 + 25 + 8 + 8 + GRID_BITS + 8;
const CODE_G: [u32; 4] = [0o171, 0o133, 0o165, 0o117];
const K: usize = 7;
const SYNC_LEN: usize = 64;
const SLICE_BETA: f64 = 0.35;
const SLICE_SPAN: usize = 8;
const SYNC_HDR: u64 = 0xdec9_5176_68db_6b8b;
const SYNC_FULL: u64 = 0x936d_ae59_fb6c_4644;

#[derive(Clone, Debug, PartialEq)]
pub struct BeaconFields {
    pub callsign: String,
    pub grid: String,
    pub lat: f64,
    pub lon: f64,
    pub power_dbm: f64,
    pub link_quality: u8,
    pub version: u8,
    pub frame_type: u8,
}

impl Default for BeaconFields {
    fn default() -> Self {
        BeaconFields {
            callsign: String::new(),
            grid: String::new(),
            lat: 0.0,
            lon: 0.0,
            power_dbm: 0.0,
            link_quality: 0,
            version: 1,
            frame_type: 1,
        }
    }
}

fn crc16_bits(bits: &[u8]) -> u16 {
    let mut crc: u32 = 0xFFFF;
    for &b in bits {
        let top = (crc >> 15) & 1;
        crc = (crc << 1) & 0xFFFF;
        if top ^ u32::from(b & 1) != 0 {
            crc ^= 0x1021;
        }
    }
    crc as u16
}

fn crc32(d: &[u8]) -> u32 {
    let mut c = 0xFFFF_FFFFu32;
    for &b in d {
        c ^= u32::from(b);
        for _ in 0..8 {
            c = (c >> 1) ^ (0xEDB8_8320 & 0u32.wrapping_sub(c & 1));
        }
    }
    !c
}

fn put(out: &mut Vec<u8>, v: u64, n: usize) {
    for i in 0..n {
        out.push(((v >> (n - 1 - i)) & 1) as u8);
    }
}

fn get(b: &[u8], pos: &mut usize, n: usize) -> u64 {
    let mut v = 0u64;
    for i in 0..n {
        v = (v << 1) | u64::from(b.get(*pos + i).copied().unwrap_or(0) & 1);
    }
    *pos += n;
    v
}

fn sgn(v: u64, n: usize) -> i64 {
    if v >= 1 << (n - 1) {
        v as i64 - (1i64 << n)
    } else {
        v as i64
    }
}

fn enc_call(cs: &str) -> Option<u64> {
    if cs.len() > 9 {
        return None;
    }
    let mut s: Vec<u8> = cs.to_ascii_uppercase().into_bytes();
    s.resize(9, b' ');
    let mut v = 0u64;
    for c in s {
        v = v * 40 + ALPHABET.iter().position(|&a| a == c)? as u64;
    }
    Some(v)
}

fn dec_call(mut v: u64) -> String {
    let mut s = [b' '; 9];
    for i in (0..9).rev() {
        s[i] = ALPHABET.get((v % 40) as usize).copied().unwrap_or(b'?');
        v /= 40;
    }
    String::from_utf8_lossy(&s).trim_end().to_string()
}

fn enc_grid(g: &str) -> Option<u64> {
    let b = g.as_bytes();
    if b.len() != 6 {
        return None;
    }
    let f1 = b[0].to_ascii_uppercase().checked_sub(b'A')?;
    let f2 = b[1].to_ascii_uppercase().checked_sub(b'A')?;
    if !b[2].is_ascii_digit() || !b[3].is_ascii_digit() {
        return None;
    }
    let (d1, d2) = (b[2] - b'0', b[3] - b'0');
    let s1 = b[4].to_ascii_lowercase().checked_sub(b'a')?;
    let s2 = b[5].to_ascii_lowercase().checked_sub(b'a')?;
    if f1 >= 18 || f2 >= 18 || s1 >= 24 || s2 >= 24 {
        return None;
    }
    Some(
        ((((u64::from(f1) * 18 + u64::from(f2)) * 10 + u64::from(d1)) * 10 + u64::from(d2)) * 24
            + u64::from(s1))
            * 24
            + u64::from(s2),
    )
}

fn dec_grid(mut v: u64) -> Option<String> {
    let s2 = (v % 24) as u8;
    v /= 24;
    let s1 = (v % 24) as u8;
    v /= 24;
    let d2 = (v % 10) as u8;
    v /= 10;
    let d1 = (v % 10) as u8;
    v /= 10;
    let (f2, f1) = ((v % 18) as u8, v / 18);
    if f1 >= 18 {
        return None;
    }
    Some(
        String::from_utf8_lossy(&[
            b'A' + f1 as u8,
            b'A' + f2,
            b'0' + d1,
            b'0' + d2,
            b'a' + s1,
            b'a' + s2,
        ])
        .into_owned(),
    )
}

/// Header + (when the text is not empty) 8 bits a character + CRC-32, one bit a byte. Empty for unusable fields.
pub fn encode_bits(f: &BeaconFields, text: &str) -> Vec<u8> {
    let text = &text.as_bytes()[..text.len().min(MAX_TEXT)];
    let (Some(call), Some(grid)) = (enc_call(&f.callsign), enc_grid(&f.grid)) else {
        return Vec::new();
    };
    let ft = if !text.is_empty() && f.frame_type == 0 {
        1
    } else {
        f.frame_type
    };
    let mut b = Vec::with_capacity(HEADER_BITS + 8 * text.len() + 32);
    put(&mut b, u64::from(f.version & 15), 4);
    put(&mut b, u64::from(ft & 15), 4);
    put(&mut b, call, 48);
    put(
        &mut b,
        ((f.lat * f64::from(1 << 23) / 90.0).round_ties_even() as i64 as u64) & 0xFF_FFFF,
        24,
    );
    put(
        &mut b,
        ((f.lon * f64::from(1 << 24) / 180.0).round_ties_even() as i64 as u64) & 0x1FF_FFFF,
        25,
    );
    put(
        &mut b,
        ((f.power_dbm + 40.0) * 2.0)
            .round_ties_even()
            .clamp(0.0, 255.0) as u64,
        8,
    );
    put(&mut b, u64::from(f.link_quality), 8);
    put(&mut b, grid, GRID_BITS);
    put(&mut b, text.len() as u64, 8);
    let crc = crc16_bits(&b);
    put(&mut b, u64::from(crc), 16);
    if !text.is_empty() {
        for &c in text {
            put(&mut b, u64::from(c), 8);
        }
        put(&mut b, u64::from(crc32(text)), 32);
    }
    b
}

pub fn decode_bits(bits: &[u8]) -> Option<(BeaconFields, String)> {
    if bits.len() < HEADER_BITS {
        return None;
    }
    let mut p = HDR_FIELD_BITS;
    if u64::from(crc16_bits(&bits[..HDR_FIELD_BITS])) != get(bits, &mut p, 16) {
        return None;
    }
    p = 0;
    let version = get(bits, &mut p, 4) as u8;
    let frame_type = get(bits, &mut p, 4) as u8;
    let callsign = dec_call(get(bits, &mut p, 48));
    let lat = sgn(get(bits, &mut p, 24), 24) as f64 * 90.0 / f64::from(1 << 23);
    let lon = sgn(get(bits, &mut p, 25), 25) as f64 * 180.0 / f64::from(1 << 24);
    let power_dbm = -40.0 + 0.5 * get(bits, &mut p, 8) as f64;
    let link_quality = get(bits, &mut p, 8) as u8;
    let grid = dec_grid(get(bits, &mut p, GRID_BITS))?;
    let n = get(bits, &mut p, 8) as usize;
    p += 16;
    let mut text = String::new();
    if n > 0 {
        if n > MAX_TEXT || bits.len() < p + 8 * n + 32 {
            return None;
        }
        let d: Vec<u8> = (0..n)
            .map(|i| {
                let mut q = p + 8 * i;
                get(bits, &mut q, 8) as u8
            })
            .collect();
        let mut q = p + 8 * n;
        if u64::from(crc32(&d)) != get(bits, &mut q, 32) {
            return None;
        }
        text = String::from_utf8_lossy(&d).into_owned();
    }
    Some((
        BeaconFields {
            callsign,
            grid,
            lat,
            lon,
            power_dbm,
            link_quality,
            version,
            frame_type,
        },
        text,
    ))
}

fn sync_word(full: bool) -> [f64; SYNC_LEN] {
    let w = if full { SYNC_FULL } else { SYNC_HDR };
    std::array::from_fn(|i| if (w >> (63 - i)) & 1 != 0 { 1.0 } else { -1.0 })
}

fn slice_rrc(sps: usize) -> Vec<f64> {
    let l = SLICE_SPAN * sps + 1;
    let b = SLICE_BETA;
    let mut t: Vec<f64> = (0..l)
        .map(|i| {
            let x = (i as f64 - (SLICE_SPAN * sps / 2) as f64) / sps as f64;
            if x.abs() < 1e-9 {
                1.0 - b + 4.0 * b / PI
            } else if (x.abs() - 1.0 / (4.0 * b)).abs() < 1e-9 {
                b / 2f64.sqrt()
                    * ((1.0 + 2.0 / PI) * (PI / (4.0 * b)).sin()
                        + (1.0 - 2.0 / PI) * (PI / (4.0 * b)).cos())
            } else {
                ((PI * x * (1.0 - b)).sin() + 4.0 * b * x * (PI * x * (1.0 + b)).cos())
                    / (PI * x * (1.0 - (4.0 * b * x).powi(2)))
            }
        })
        .collect();
    let e = t.iter().map(|v| v * v).sum::<f64>().sqrt();
    for v in t.iter_mut() {
        *v /= e;
    }
    t
}

/// One frame at `rate` (a multiple of 1000 Hz), unit RMS, already at +4500 Hz. An empty text gives a header-only frame.
pub fn modulate(f: &BeaconFields, text: &str, rate: f64) -> Vec<Complex32> {
    let mut f = f.clone();
    f.frame_type = if text.is_empty() {
        0
    } else if f.frame_type == 0 {
        1
    } else {
        f.frame_type
    };
    let info = encode_bits(&f, text);
    if info.is_empty() {
        return Vec::new();
    }
    let mut syms: Vec<f64> = sync_word(!text.is_empty()).to_vec();
    syms.extend(conv_encode(&info).iter().map(|&c| 1.0 - 2.0 * f64::from(c)));
    let sps = ((rate / SYM_RATE).round() as usize).max(1);
    let h = slice_rrc(sps);
    let n = syms.len() * sps + h.len() - 1;
    let mut bb = vec![0f64; n];
    for (k, s) in syms.iter().enumerate() {
        for (i, t) in h.iter().enumerate() {
            bb[k * sps + i] += s * t;
        }
    }
    let sc = 1.0 / (bb.iter().map(|v| v * v).sum::<f64>() / n as f64).sqrt();
    bb.iter()
        .enumerate()
        .map(|(i, v)| {
            let a = 2.0 * PI * OFFSET_HZ * i as f64 / rate;
            Complex32::new((v * sc * a.cos()) as f32, (v * sc * a.sin()) as f32)
        })
        .collect()
}

mod code;
mod rx;
#[cfg(test)]
mod tests;

pub use code::{conv_encode, viterbi};
pub use rx::SliceRx;
