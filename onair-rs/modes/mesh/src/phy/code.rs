// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The LoRa coding chain (explicit header): whitening, Hamming, diagonal interleaving, Gray mapping, header checksum and payload CRC,
//! and the frame decoder with soft-decision Hamming decoding and a CRC list search.
//!
//! Facts from tapparelj/gr-lora_sdr (EPFL, GPL-3.0): lib/tables.h (whitening), hamming_enc_impl.cc, interleaver_impl.cc,
//! gray_demap_impl.cc, header_impl.cc (header checksum), add_crc_impl.cc (CRC), and the paper "An open-source LoRa physical layer
//! prototype on GNU Radio" (Tapparel et al., 2020); the air time formula and the 16 ms low data rate rule from the Semtech
//! SX1261/2 datasheet (6.1.4) and RadioLib. Port of core/src/mesh/mesh_lora_code.cpp.

/// The LoRa settings of one demodulator or transmitter.
#[derive(Clone, Debug, PartialEq)]
pub struct Params {
    /// Spreading factor 5..=12 (SF5 / SF6 as on the SX126x).
    pub sf: u32,
    /// Bandwidth, Hz.
    pub bw_hz: f64,
    /// Coding rate 5..=8 (4/5 .. 4/8).
    pub cr: u32,
    /// Up-chirps before the sync word.
    pub preamble: u32,
    pub sync_word: u8,
    /// Further sync words tried by the same demodulator.
    pub more_sync: Vec<u8>,
    /// Low data rate optimisation.
    pub ldro: bool,
    pub crc: bool,
    /// Implicit header: no header is sent; the payload length (this value), `cr` and `crc` are agreed beforehand (plain LoRa
    /// links such as ExpressLRS). `None`: explicit header.
    pub implicit_len: Option<usize>,
}

impl Default for Params {
    fn default() -> Self {
        Params {
            sf: 11,
            bw_hz: 250e3,
            cr: 5,
            preamble: 16,
            sync_word: 0x2B,
            more_sync: Vec::new(),
            ldro: false,
            crc: true,
            implicit_len: None,
        }
    }
}

/// Symbol length, seconds.
pub fn symbol_seconds(sf: u32, bw_hz: f64) -> f64 {
    (1u64 << sf.min(12)) as f64 / bw_hz
}

/// RadioLib turns the low data rate optimisation on when a symbol lasts 16 ms or more.
pub fn auto_ldro(sf: u32, bw_hz: f64) -> bool {
    bw_hz > 0.0 && symbol_seconds(sf, bw_hz) >= 0.016 - 1e-9
}

/// SF5 and SF6: two more symbols between the SFD and the data.
pub fn sfd_extra_symbols(sf: u32) -> u32 {
    if sf < 7 { 2 } else { 0 }
}

/// Codewords in the header block (SF5/6: sf at the full rate, else sf - 2 at the reduced rate).
pub fn header_sf_app(sf: u32) -> u32 {
    if sf < 7 { sf } else { sf - 2 }
}

/// FFT bin of sync word symbol 0 (high nibble) or 1 (low nibble): the radios send nibble << 3 as a signed 7-bit value.
pub fn sync_symbol(sync: u8, index: u32, sf: u32) -> u32 {
    let mut v = (((if index == 0 { sync >> 4 } else { sync }) & 0xF) as i32) << 3;
    if v >= 64 {
        v -= 128;
    }
    (v & ((1i32 << sf) - 1)) as u32
}

const fn whitening_table() -> [u8; 255] {
    // the 8-bit LFSR x^8 + x^6 + x^5 + x^4 + 1 started at 0xFF (gr-lora_sdr tables.h)
    let mut t = [0u8; 255];
    let mut r: u8 = 0xFF;
    let mut i = 0;
    while i < 255 {
        t[i] = r;
        let fb = ((r & 0xB8).count_ones() & 1) as u8;
        r = (r << 1) | fb;
        i += 1;
    }
    t
}
const WHITENING: [u8; 255] = whitening_table();

/// Byte `i` of the whitening sequence.
pub fn whitening(i: usize) -> u8 {
    WHITENING[i % 255]
}

/// Hamming codeword of `cr` bits (first bit = bit 0 of the nibble).
pub fn hamming_encode(nib: u8, cr: u32) -> u8 {
    let b0 = nib & 1;
    let b1 = (nib >> 1) & 1;
    let b2 = (nib >> 2) & 1;
    let b3 = (nib >> 3) & 1;
    if cr <= 5 {
        return b0 << 4 | b1 << 3 | b2 << 2 | b3 << 1 | (b0 ^ b1 ^ b2 ^ b3);
    }
    let p0 = b0 ^ b1 ^ b2;
    let p1 = b1 ^ b2 ^ b3;
    let p2 = b0 ^ b1 ^ b3;
    let p3 = b0 ^ b2 ^ b3;
    let full = b0 << 7 | b1 << 6 | b2 << 5 | b3 << 4 | p0 << 3 | p1 << 2 | p2 << 1 | p3;
    full >> (8 - cr.min(8))
}

/// Nearest codeword: (nibble, errors) with errors 0, 1 (corrected; 4/7 and 4/8) or 2 (detected, not corrected).
pub fn hamming_decode(cw: u8, cr: u32) -> (u8, u32) {
    let (mut best, mut best_d, mut ties) = (0u8, 99u32, 0);
    for v in 0..16u8 {
        let d = (hamming_encode(v, cr) ^ cw).count_ones();
        if d < best_d {
            best_d = d;
            best = v;
            ties = 0;
        } else if d == best_d {
            ties += 1;
        }
    }
    if best_d == 0 {
        return (best, 0);
    }
    if cr >= 7 && best_d == 1 && ties == 0 {
        return (best, 1);
    }
    let s = if cr <= 5 { 4 } else { cr - 1 };
    let sys = ((cw >> s) & 1)
        | ((cw >> (s - 1)) & 1) << 1
        | ((cw >> (s - 2)) & 1) << 2
        | ((cw >> (s - 3)) & 1) << 3;
    (sys, 2)
}

/// 5 bit header checksum over the three header nibbles (gr-lora_sdr header_impl.cc).
pub fn header_checksum(n0: u8, n1: u8, n2: u8) -> u8 {
    let b = |n: u8, k: u32| (n >> k) & 1;
    let c4 = b(n0, 3) ^ b(n0, 2) ^ b(n0, 1) ^ b(n0, 0);
    let c3 = b(n0, 3) ^ b(n1, 3) ^ b(n1, 2) ^ b(n1, 1) ^ b(n2, 0);
    let c2 = b(n0, 2) ^ b(n1, 3) ^ b(n1, 0) ^ b(n2, 3) ^ b(n2, 1);
    let c1 = b(n0, 1) ^ b(n1, 2) ^ b(n1, 0) ^ b(n2, 2) ^ b(n2, 1) ^ b(n2, 0);
    let c0 = b(n0, 0) ^ b(n1, 1) ^ b(n2, 3) ^ b(n2, 2) ^ b(n2, 1) ^ b(n2, 0);
    c4 << 4 | c3 << 3 | c2 << 2 | c1 << 1 | c0
}

/// The 16 bits sent after the payload: CRC-16 (0x1021, initial 0) over all but the last two bytes, then XOR with those two
/// (gr-lora_sdr add_crc_impl.cc, as the radios do it).
pub fn payload_crc(p: &[u8]) -> u16 {
    let n = p.len();
    let mut crc: u16 = 0;
    for &b in p.iter().take(n.saturating_sub(2)) {
        let mut v = b;
        for _ in 0..8 {
            if (((crc & 0x8000) >> 8) as u8 ^ (v & 0x80)) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
            v <<= 1;
        }
    }
    if n >= 1 {
        crc ^= p[n - 1] as u16;
    }
    if n >= 2 {
        crc ^= (p[n - 2] as u16) << 8;
    }
    crc
}

pub fn gray(x: u32) -> u32 {
    x ^ (x >> 1)
}

pub fn gray_decode(mut g: u32) -> u32 {
    let mut x = g;
    while g > 0 {
        g >>= 1;
        x ^= g;
    }
    x
}

/// Symbols after the SFD (SX1261/2 datasheet 6.1.4, explicit header).
pub fn data_symbols(sf: u32, cr: u32, ldro: bool, crc: bool, len: usize) -> usize {
    data_symbols_with(sf, cr, ldro, crc, len, false)
}

/// Symbols after the SFD, explicit or implicit header (the implicit header removes 20 bits from the count).
pub fn data_symbols_with(
    sf: u32,
    cr: u32,
    ldro: bool,
    crc: bool,
    len: usize,
    implicit: bool,
) -> usize {
    let de = ldro as i64;
    let num = 8 * len as i64 - 4 * sf as i64 + if sf < 7 { 20 } else { 28 } + 16 * crc as i64
        - if implicit { 20 } else { 0 };
    let den = 4 * (sf as i64 - 2 * de);
    let blocks = if num > 0 && den > 0 {
        (num + den - 1) / den
    } else {
        0
    };
    8 + blocks as usize * cr as usize
}

/// The whole frame, seconds.
pub fn air_seconds(p: &Params, len: usize) -> f64 {
    (p.preamble as f64
        + 4.25
        + sfd_extra_symbols(p.sf) as f64
        + data_symbols_with(p.sf, p.cr, p.ldro, p.crc, len, p.implicit_len.is_some()) as f64)
        * symbol_seconds(p.sf, p.bw_hz)
}

/// One interleaver block: sf_app codewords of cw_len bits -> cw_len symbols.
fn interleave(cw: &[u8], cw_len: u32, sf: u32, sf_app: u32, reduced: bool, out: &mut Vec<u16>) {
    let n = 1u32 << sf;
    for i in 0..cw_len as i32 {
        let mut v = 0u32;
        for j in 0..sf_app as i32 {
            let r = (i - j - 1).rem_euclid(sf_app as i32) as usize;
            let bit = ((cw[r] >> (cw_len as i32 - 1 - i)) & 1) as u32;
            v |= bit << (sf_app as i32 - 1 - j);
        }
        let s = if reduced {
            4 * gray_decode(v) + 1
        } else {
            gray_decode(v) + 1
        };
        out.push((s % n) as u16);
    }
}

/// The data symbols (FFT bins 0..2^sf after the SFD) of a frame. With an implicit header the header nibbles are not sent and
/// the payload starts in the first block. Payloads longer than 255 bytes are cut.
pub fn encode(p: &Params, payload: &[u8]) -> Vec<u16> {
    let payload = &payload[..payload.len().min(255)];
    let (sf, cr) = (p.sf.clamp(5, 12), p.cr.clamp(5, 8));
    let n = payload.len();
    let mut nib: Vec<u8> = Vec::with_capacity(2 * n + 9);
    let n0 = ((n >> 4) & 0xF) as u8;
    let n1 = (n & 0xF) as u8;
    let n2 = (((cr - 4) << 1) as u8) | p.crc as u8;
    let chk = header_checksum(n0, n1, n2);
    if p.implicit_len.is_none() {
        nib.extend_from_slice(&[n0, n1, n2, chk >> 4, chk & 0xF]);
    }
    for (i, &b) in payload.iter().enumerate() {
        let w = b ^ whitening(i);
        nib.push(w & 0xF);
        nib.push(w >> 4);
    }
    if p.crc {
        let c = payload_crc(payload);
        nib.extend_from_slice(&[
            (c & 0xF) as u8,
            ((c >> 4) & 0xF) as u8,
            ((c >> 8) & 0xF) as u8,
            (c >> 12) as u8,
        ]);
    }
    let mut out = Vec::new();
    let mut k = 0;
    let mut cw = [0u8; 12];
    let take = |k: &mut usize| {
        let v = nib.get(*k).copied().unwrap_or(0);
        *k += 1;
        v
    };
    let hs = header_sf_app(sf);
    for c in cw.iter_mut().take(hs as usize) {
        *c = hamming_encode(take(&mut k), 8);
    }
    interleave(&cw, 8, sf, hs, sf >= 7, &mut out);
    let sf_app = if p.ldro { sf - 2 } else { sf };
    while k < nib.len() {
        for c in cw.iter_mut().take(sf_app as usize) {
            *c = hamming_encode(take(&mut k), cr);
        }
        interleave(&cw, cr, sf, sf_app, p.ldro, &mut out);
    }
    out
}

mod decoder;
pub use decoder::*;

#[cfg(test)]
mod tests;
