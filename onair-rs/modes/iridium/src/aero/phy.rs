// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Inmarsat Aero P channel coding: unique word, header, interleaver, rate 1/2 convolutional code, scrambler, SU CRC.
//! The constants follow JAERO (aerol.cpp / aerol.h), the reference decoder for these channels (port of aero_phy.cpp).

/// Unique word, most significant bit first.
pub const UW: u32 = 0xE15A_E893;
pub const UW_BITS: usize = 32;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrameFormat {
    pub bit_rate: u32,
    /// channel bits of the unique word (64 when it is sent on both OQPSK arms)
    pub uw_bits: usize,
    pub header_bits: usize,
    /// bits after the header that are not data (10500: 178)
    pub skip_bits: usize,
    pub coded_bits: usize,
    /// interleaver columns (rows are always 64)
    pub cols: usize,
    pub blocks: usize,
}

impl FrameFormat {
    pub fn total_bits(&self) -> usize {
        self.uw_bits + self.header_bits + self.skip_bits + self.coded_bits
    }
    pub fn block_bits(&self) -> usize {
        64 * self.cols
    }
    pub fn info_bits(&self) -> usize {
        self.coded_bits / 2
    }
    pub fn info_bytes(&self) -> usize {
        self.coded_bits / 16
    }
    pub fn oqpsk(&self) -> bool {
        self.bit_rate == 10500
    }
}

pub const RATES: [u32; 3] = [600, 1200, 10500];

pub fn frame_format(bit_rate: u32) -> Option<FrameFormat> {
    let (uw_bits, skip_bits, coded_bits, cols, blocks) = match bit_rate {
        600 => (32, 0, 1152, 6, 3),
        1200 => (32, 0, 1152, 9, 2),
        10500 => (64, 178, 4992, 78, 1),
        _ => return None,
    };
    Some(FrameFormat {
        bit_rate,
        uw_bits,
        header_bits: 16,
        skip_bits,
        coded_bits,
        cols,
        blocks,
    })
}

pub fn header(format_id: u16, superframe: u16, c1: u16, c2: u16) -> u16 {
    ((format_id & 15) << 12) | ((superframe & 15) << 8) | ((c1 & 15) << 4) | (c2 & 15)
}

/// The additive scrambler sequence (15-bit register, restarted every frame), first `n` bits.
pub fn scrambler(n: usize) -> Vec<u8> {
    let mut s = [1u8, 1, 0, 1, 0, 0, 1, 0, 1, 0, 1, 1, 0, 0, 1];
    let mut v = Vec::with_capacity(n);
    for _ in 0..n {
        let b = s[0] ^ s[14];
        v.push(b);
        s.copy_within(0..14, 1);
        s[0] = b;
    }
    v
}

fn perm() -> ([usize; 64], [usize; 64]) {
    let mut p = [0usize; 64];
    let mut d = [0usize; 64];
    for i in 0..64 {
        p[(i * 27) % 64] = i;
        d[i] = (i * 27) % 64;
    }
    (p, d)
}

pub fn interleave(coded: &[u8], tx: &mut [u8], cols: usize) {
    let (p, _) = perm();
    for i in 0..64 {
        for j in 0..cols {
            tx[i * cols + j] = coded[p[i] + 64 * j];
        }
    }
}

pub fn deinterleave(rx: &[f32], out: &mut [f32], cols: usize) {
    let (_, d) = perm();
    for j in 0..cols {
        for i in 0..64 {
            out[j * 64 + i] = rx[d[i] * cols + j];
        }
    }
}

pub const POLY0: u32 = 109;
pub const POLY1: u32 = 79;

fn parity7(v: u32) -> u8 {
    ((v & 0x7f).count_ones() & 1) as u8
}

#[derive(Default, Clone)]
pub struct ConvEncoder {
    sr: u32,
}

impl ConvEncoder {
    pub fn reset(&mut self) {
        self.sr = 0;
    }
    pub fn encode(&mut self, bit: u8) -> (u8, u8) {
        self.sr = ((self.sr << 1) | (bit as u32 & 1)) & 0x7f;
        (parity7(self.sr & POLY0), parity7(self.sr & POLY1))
    }
}

/// Soft Viterbi decoder (K = 7) that keeps its path metrics from one call to the next. Soft input: positive = 1.
pub struct Viterbi {
    pm: [f32; 64],
    dec: Vec<u64>,
    out: [u8; 128],
}

impl Default for Viterbi {
    fn default() -> Self {
        Self::new()
    }
}

impl Viterbi {
    pub fn new() -> Self {
        let mut out = [0u8; 128];
        for (sr, o) in out.iter_mut().enumerate() {
            *o = parity7(sr as u32 & POLY0) * 2 + parity7(sr as u32 & POLY1);
        }
        Viterbi {
            pm: [0.0; 64],
            dec: Vec::new(),
            out,
        }
    }
    pub fn reset(&mut self) {
        self.pm = [0.0; 64];
    }
    pub fn decode(&mut self, soft: &[f32], bits: &mut [u8]) {
        let n = bits.len().min(soft.len() / 2);
        self.dec.clear();
        self.dec.resize(n, 0);
        let mut nw = [0f32; 64];
        for t in 0..n {
            let (s0, s1) = (soft[2 * t], soft[2 * t + 1]);
            let s0 = if s0.is_finite() { s0 } else { 0.0 };
            let s1 = if s1.is_finite() { s1 } else { 0.0 };
            let bm = [-s0 - s1, -s0 + s1, s0 - s1, s0 + s1];
            let mut d = 0u64;
            let mut best = f32::NEG_INFINITY;
            for ns in 0..64 {
                let m0 = self.pm[ns >> 1] + bm[self.out[ns] as usize];
                let m1 = self.pm[(ns >> 1) | 32] + bm[self.out[64 | ns] as usize];
                let m = if m1 > m0 {
                    d |= 1 << ns;
                    m1
                } else {
                    m0
                };
                nw[ns] = m;
                best = best.max(m);
            }
            for s in 0..64 {
                self.pm[s] = nw[s] - best;
            }
            self.dec[t] = d;
        }
        let mut s = 0usize;
        for k in 1..64 {
            if self.pm[k] > self.pm[s] {
                s = k;
            }
        }
        for t in (0..n).rev() {
            bits[t] = (s & 1) as u8;
            let x = ((self.dec[t] >> s) & 1) as usize;
            s = (s >> 1) | (x << 5);
        }
    }
}

/// CRC-16/X-25 over bytes 0..9 of each 12-byte SU, sent low byte first in bytes 10 and 11.
pub fn crc16(p: &[u8]) -> u16 {
    let mut c: u16 = 0xffff;
    for &b in p {
        c ^= b as u16;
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

pub fn su_crc_ok(su: &[u8]) -> bool {
    if su.len() < 12 {
        return false;
    }
    let rec = u16::from_le_bytes([su[10], su[11]]);
    // an all-zero SU counts as good in JAERO, but it carries nothing: it is skipped by the SU layer
    crc16(&su[..10]) == rec || (rec == 0 && su[..10].iter().all(|&b| b == 0))
}

pub fn su_set_crc(su: &mut [u8]) {
    let c = crc16(&su[..10]).to_le_bytes();
    su[10] = c[0];
    su[11] = c[1];
}

pub fn bytes_to_bits(bytes: &[u8], bits: &mut [u8]) {
    for (i, &b) in bytes.iter().enumerate() {
        for k in 0..8 {
            bits[8 * i + k] = (b >> k) & 1;
        }
    }
}

pub fn bits_to_bytes(bits: &[u8], bytes: &mut [u8]) {
    for (i, b) in bytes.iter_mut().enumerate() {
        *b = (0..8).fold(0u8, |c, k| c | ((bits[8 * i + k] & 1) << k));
    }
}

/// Transmit side: the channel bits of one frame. The encoder runs on from frame to frame.
pub struct FrameEncoder {
    pub fmt: FrameFormat,
    enc: ConvEncoder,
    fill: u32,
}

impl FrameEncoder {
    pub fn new(fmt: FrameFormat) -> Self {
        FrameEncoder {
            fmt,
            enc: ConvEncoder::default(),
            fill: 0x123_4567,
        }
    }
    pub fn frame(&mut self, info: &[u8], header: u16) -> Vec<u8> {
        let f = self.fmt;
        let mut out = Vec::with_capacity(f.total_bits());
        for i in 0..UW_BITS {
            let u = ((UW >> (UW_BITS - 1 - i)) & 1) as u8;
            out.push(u);
            if f.oqpsk() {
                out.push(u);
            }
        }
        for i in (0..16).rev() {
            out.push(((header >> i) & 1) as u8);
        }
        for _ in 0..f.skip_bits {
            self.fill ^= self.fill << 13;
            self.fill ^= self.fill >> 17;
            self.fill ^= self.fill << 5;
            out.push((self.fill & 1) as u8);
        }
        let n = f.info_bits();
        let mut bits = vec![0u8; n];
        let mut buf = info.to_vec();
        buf.resize(f.info_bytes(), 0);
        bytes_to_bits(&buf, &mut bits);
        let scr = scrambler(n);
        let mut coded = vec![0u8; 2 * n];
        for i in 0..n {
            let (c0, c1) = self.enc.encode(bits[i] ^ scr[i]);
            coded[2 * i] = c0;
            coded[2 * i + 1] = c1;
        }
        let mut tx = vec![0u8; f.block_bits()];
        for b in 0..f.blocks {
            interleave(&coded[b * f.block_bits()..], &mut tx, f.cols);
            out.extend_from_slice(&tx);
        }
        out
    }
}

#[derive(Clone, Debug, Default)]
pub struct DecodedFrame {
    pub bit_rate: u32,
    pub header: u16,
    pub bytes: Vec<u8>,
    pub sus_ok: usize,
    pub sus_bad: usize,
    /// decided bits re-encoded against the hard channel bits: the error rate before decoding
    pub channel_ber: f32,
}

pub struct FrameDecoder {
    pub fmt: FrameFormat,
    vit: Viterbi,
    deint: Vec<f32>,
    bits: Vec<u8>,
    scr: Vec<u8>,
}

impl FrameDecoder {
    pub fn new(fmt: FrameFormat) -> Self {
        FrameDecoder {
            fmt,
            vit: Viterbi::new(),
            deint: vec![0.0; fmt.coded_bits],
            bits: vec![0; fmt.info_bits()],
            scr: scrambler(fmt.info_bits()),
        }
    }
    pub fn reset(&mut self) {
        self.vit.reset();
    }
    /// `coded`: coded_bits soft values in channel order (as received, interleaved)
    pub fn decode(&mut self, coded: &[f32], header: u16) -> DecodedFrame {
        let f = self.fmt;
        let mut out = DecodedFrame {
            bit_rate: f.bit_rate,
            header,
            bytes: vec![0; f.info_bytes()],
            ..Default::default()
        };
        if coded.len() < f.coded_bits {
            return out;
        }
        let bb = f.block_bits();
        for b in 0..f.blocks {
            deinterleave(
                &coded[b * bb..(b + 1) * bb],
                &mut self.deint[b * bb..(b + 1) * bb],
                f.cols,
            );
        }
        self.vit.decode(&self.deint, &mut self.bits);
        let mut re = ConvEncoder::default();
        let mut errs = 0;
        for i in 0..f.info_bits() {
            let (c0, c1) = re.encode(self.bits[i]);
            errs += (c0 != (self.deint[2 * i] > 0.0) as u8) as usize
                + (c1 != (self.deint[2 * i + 1] > 0.0) as u8) as usize;
        }
        out.channel_ber = errs as f32 / f.coded_bits as f32;
        for i in 0..f.info_bits() {
            self.bits[i] ^= self.scr[i];
        }
        bits_to_bytes(&self.bits, &mut out.bytes);
        for su in out.bytes.chunks_exact(12) {
            if su_crc_ok(su) {
                out.sus_ok += 1;
            } else {
                out.sus_bad += 1;
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::Noise;

    #[test]
    fn crc_x25() {
        assert_eq!(crc16(b"123456789"), 0x906e);
    }

    #[test]
    fn frames_round_trip_with_noise() {
        let mut nz = Noise::new(3);
        for &r in &RATES {
            let f = frame_format(r).unwrap();
            let mut enc = FrameEncoder::new(f);
            let mut dec = FrameDecoder::new(f);
            for k in 0..3 {
                let mut info: Vec<u8> = (0..f.info_bytes())
                    .map(|i| (i * 7 + k * 13) as u8)
                    .collect();
                for su in info.chunks_exact_mut(12) {
                    su_set_crc(su);
                }
                let bits = enc.frame(&info, header(1, 0, k as u16, 0));
                assert_eq!(bits.len(), f.total_bits());
                let start = f.uw_bits + 16 + f.skip_bits;
                let soft: Vec<f32> = bits[start..]
                    .iter()
                    .map(|&b| if b != 0 { 1.0 } else { -1.0 } + 0.7 * nz.gauss() as f32)
                    .collect();
                let d = dec.decode(&soft, 0);
                // the frame's end is decided from the best state with no bits after it (as the C++): the last SU may fail
                let n = info.len() - 12;
                assert_eq!(d.bytes[..n], info[..n], "rate {r}");
                assert!(d.sus_bad <= 1);
                assert!(
                    d.channel_ber > 0.03 && d.channel_ber < 0.15,
                    "{}",
                    d.channel_ber
                );
            }
        }
    }
}
