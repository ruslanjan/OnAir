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

fn body_size(len: usize) -> usize {
    let mut t = len + 2;
    let mut i = 0;
    while i < len {
        let dl = pick_code(len - i).k / 8;
        t += dl;
        i += dl;
    }
    t
}

fn soft_attempt(x: &[f32], l: usize) -> Option<Packet> {
    // body_size rises with len: find the len whose body is l bytes
    let (mut lo, mut hi) = (3usize, l);
    let mut len = 0;
    while lo <= hi {
        let mid = (lo + hi) / 2;
        let b = body_size(mid);
        if b == l {
            len = mid;
            break;
        }
        if b < l {
            lo = mid + 1;
        } else {
            if mid == 0 {
                break;
            }
            hi = mid - 1;
        }
    }
    if len == 0 {
        return None;
    }
    let nb = l * 8;
    if x.len() < nb {
        return None;
    }
    let a = x[..nb].iter().map(|v| f64::from(v.abs())).sum::<f64>() / nb as f64;
    if a.is_nan() || a <= 0.0 {
        return None;
    }
    let v = (x[..nb]
        .iter()
        .map(|v| (f64::from(v.abs()) - a).powi(2))
        .sum::<f64>()
        / nb as f64)
        .max(0.04 * a * a);
    let mut d = vec![0f32; nb]; // deinterleaved LLRs, positive = bit 1
    let mut k = 0;
    for i in 0..32 {
        let mut j = i;
        while j < nb {
            d[j] = (2.0 * a * f64::from(x[k]) / v).clamp(-20.0, 20.0) as f32;
            j += 32;
            k += 1;
        }
    }
    let mut data = vec![0u8; len];
    let mut i = 0;
    while i < len {
        let rem = len - i;
        let c = pick_code(rem);
        let dl = c.k / 8;
        if len + i + dl > l - 2 {
            return None;
        }
        let (_, n_tot) = ldpc::dims(c.id);
        let mut inp = vec![0f32; n_tot];
        for j in 0..dl * 8 {
            inp[j] = if j / 8 < rem {
                d[(i + j / 8) * 8 + j % 8]
            } else if (0xAA >> (7 - j % 8)) & 1 != 0 {
                30.0
            } else {
                -30.0
            };
        }
        for j in 0..dl * 8 {
            inp[dl * 8 + j] = d[(len + i) * 8 + j];
        }
        let (dec, _) = ldpc::decode(c.id, &inp, 60);
        let n = rem.min(dl);
        data[i..i + n].copy_from_slice(&dec[..n]);
        i += dl;
    }
    whiten(&mut data);
    let want = u16::from_le_bytes([data[len - 2], data[len - 1]]);
    if crc16(&data[..len - 2]) != want {
        return None;
    }
    let mut out = Packet::default();
    parse_whiskers(&data[..len - 2], &mut out).then_some(out)
}

/// Soft decoding from the symbol values after the sync word (positive = 1): the length (the weakest length bits flipped in turn)
/// and the body through the LDPC decoders.
pub fn decode_soft(x: &[f32]) -> Option<Packet> {
    if x.len() < 16 + 8 * 5 {
        return None;
    }
    let len_of = |flip: Option<usize>| {
        let mut l = 0usize;
        for b in 0..16 {
            let mut bit = x[b] > 0.0;
            if Some(b) == flip {
                bit = !bit;
            }
            if bit {
                l |= 1 << ((b / 8) * 8 + (7 - b % 8));
            }
        }
        l
    };
    let mut order: Vec<usize> = (0..16).collect();
    order.sort_by(|&a, &b| x[a].abs().total_cmp(&x[b].abs()));
    for t in 0..4 {
        let l = len_of(if t == 0 { None } else { Some(order[t - 1]) });
        if !(5..=MAX_LEN * 2 + 4).contains(&l) || 16 + l * 8 > x.len() {
            continue;
        }
        if let Some(p) = soft_attempt(&x[16..], l) {
            return Some(p);
        }
    }
    None
}

/// 2-FSK at `fs` (bit 1 = upper tone), four symbols of silence after.
pub fn modulate(frame: &[u8], fs: f64, offset_hz: f64) -> Vec<Complex32> {
    let sps = (fs / BAUD).round() as usize;
    let mut iq = Vec::with_capacity(frame.len() * 8 * sps + 4 * sps);
    let mut ph = 0.0f64;
    for b in 0..frame.len() * 8 {
        let bit = get_bit(frame, b);
        let w = 2.0 * PI * (offset_hz + if bit { DEVIATION_HZ } else { -DEVIATION_HZ }) / fs;
        for _ in 0..sps {
            ph = (ph + w).rem_euclid(2.0 * PI);
            iq.push(Complex32::from_polar(1.0, ph as f32));
        }
    }
    iq.extend(std::iter::repeat_n(Complex32::default(), 4 * sps));
    iq
}

/// Finds and decodes the packets in `iq` (each timing phase, the 40-bit preamble tail + sync word; soft decoding when the hard
/// one fails). Returns (sample index, packet), in time order, one per packet.
pub fn demodulate(iq: &[Complex32], fs: f64) -> Vec<(usize, Packet)> {
    let sps = (fs / BAUD).round() as usize;
    if sps < 4 || iq.len() < sps * 100 {
        return Vec::new();
    }
    let mut acc = vec![0f32; iq.len() + 1];
    for i in 1..iq.len() {
        let d = (iq[i] * iq[i - 1].conj()).arg();
        acc[i + 1] = acc[i] + if d.is_finite() { d } else { 0.0 };
    }
    const PAT: u64 = 0x55_ABCD_EF12;
    let mut found: Vec<(usize, Packet)> = Vec::new();
    for off in 0..sps {
        let nsym = (iq.len() - off) / sps;
        if nsym == 0 {
            continue;
        }
        let s: Vec<f32> = (0..nsym)
            .map(|k| acc[off + (k + 1) * sps] - acc[off + k * sps])
            .collect();
        let mean = s.iter().map(|&v| f64::from(v)).sum::<f64>() / nsym as f64;
        let mean = mean as f32; // the carrier offset; the alternating preamble keeps a burst unbiased
        let mut reg = 0u64;
        let byte_at = |q: usize| (0..8).fold(0u8, |b, i| (b << 1) | u8::from(s[q + i] > mean));
        for k in 0..nsym {
            reg = ((reg << 1) | u64::from(s[k] > mean)) & 0xFF_FFFF_FFFF;
            if k + 17 >= nsym {
                continue;
            }
            let diff = reg ^ PAT;
            if diff.count_ones() > 2 {
                continue; // up to 2 wrong bits in the sync word
            }
            let p = k + 1;
            let l = usize::from(byte_at(p)) | (usize::from(byte_at(p + 8)) << 8);
            if (5..=MAX_LEN * 2 + 4).contains(&l) && p + 16 + l * 8 <= nsym {
                let body: Vec<u8> = (0..l).map(|i| byte_at(p + 16 + i * 8)).collect();
                if let Some(pk) = decode_body(&body) {
                    found.push((off + k * sps, pk));
                    continue;
                }
            }
            let x: Vec<f32> = s[p..].iter().map(|&v| v - mean).collect();
            if let Some(pk) = decode_soft(&x) {
                found.push((off + k * sps, pk));
            }
        }
    }
    // the same frame is seen at neighbouring timing phases: one per 10 ms
    let mut uniq: Vec<(usize, Packet)> = Vec::new();
    for f in found {
        if !uniq
            .iter()
            .any(|u| u.0.abs_diff(f.0) < (fs * 0.01) as usize && u.1.callsign == f.1.callsign)
        {
            uniq.push(f);
        }
    }
    uniq.sort_by_key(|u| u.0);
    uniq
}

#[cfg(test)]
mod tests {
    use super::*;

    fn packet(comment: &str) -> Vec<u8> {
        let mut b = Builder::default();
        assert!(b.add_id("TEST", 1, 3));
        assert!(b.add_time(1_767_225_600));
        assert!(b.add_gps(52.25, -1.5, 30123.0, 5, 90.0, 12.5));
        assert!(b.add_comment(comment));
        b.semi
    }

    #[test]
    fn body_round_trip_hard_and_soft() {
        for comment in [
            "x",
            "OnAir test balloon",
            &"long comment ".repeat(20),
            &"very long ".repeat(70),
        ] {
            let semi = packet(comment);
            let body = encode_body(&semi);
            let p = decode_body(&body).expect("hard");
            assert_eq!(p.callsign, "TEST");
            assert_eq!(p.ssid, 1);
            assert_eq!(p.comment, comment);
            assert!((p.lat - 52.25).abs() < 1e-6 && (p.lon + 1.5).abs() < 1e-6);
            assert_eq!(p.alt_m, 30128.0); // half precision
            // soft: the length then the body, with 3 % of the body bits flipped
            let mut bits: Vec<f32> = Vec::new();
            let lb = (body.len() as u16).to_le_bytes();
            for &x in lb.iter().chain(&body) {
                for k in (0..8).rev() {
                    bits.push(if (x >> k) & 1 != 0 { 1.0 } else { -1.0 });
                }
            }
            let mut r = crate::common::Rng::new(3);
            for v in bits[16..].iter_mut() {
                if r.uni() < 0.03 {
                    *v = -*v * 0.3;
                }
            }
            let q = decode_soft(&bits).expect("soft");
            assert_eq!(q, p);
        }
        assert_eq!(half_to_float(float_to_half(12.5)), 12.5);
    }
}
