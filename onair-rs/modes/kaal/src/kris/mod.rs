// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The shared pieces of the Kris modes (KAAL, KAFT, KAVB, KAIT, KAPP), after `core/src/kris/`: Gray QAM mapping and max-log soft demapping, CRC-16 /
//! CRC-32, Zadoff-Chu sequences, root-raised-cosine taps, xorshift64, and the channel codes of `rust/onair_kris` (LDPC family n = 1920 / 2304 / 7680,
//! K = 7 convolutional code with Viterbi, GF(256) erasure code).

pub mod conv;
pub mod erasure;
pub mod ldpc;

use num_complex::Complex32;

/// Modulation; the value is bits per symbol.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mod {
    Bpsk = 1,
    Qpsk = 2,
    Qam16 = 4,
    Qam64 = 6,
    Qam256 = 8,
    Qam1024 = 10,
}

impl Mod {
    pub fn bits(self) -> usize {
        self as usize
    }
    pub fn name(self) -> &'static str {
        match self {
            Mod::Bpsk => "BPSK",
            Mod::Qpsk => "QPSK",
            Mod::Qam16 => "16-QAM",
            Mod::Qam64 => "64-QAM",
            Mod::Qam256 => "256-QAM",
            Mod::Qam1024 => "1024-QAM",
        }
    }
}

/// LDPC rate index of the family (1/4, 1/3, 1/2, 2/3, 3/4, 5/6, 9/10).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rate {
    R1_4 = 0,
    R1_3 = 1,
    R1_2 = 2,
    R2_3 = 3,
    R3_4 = 4,
    R5_6 = 5,
    R9_10 = 6,
}

impl Rate {
    pub fn name(self) -> &'static str {
        ["1/4", "1/3", "1/2", "2/3", "3/4", "5/6", "9/10"][self as usize]
    }
}

/// Per-axis levels by Gray label (first bit = sign, 0 positive), scaled.
fn axis(m: Mod) -> (usize, Vec<f32>) {
    let b = m.bits();
    let (mm, scale) = if b == 1 {
        (1usize, 1.0f32)
    } else {
        let mm = b / 2;
        let l = (1usize << mm) as f32;
        (mm, 1.0 / (2.0 * (l * l - 1.0) / 3.0).sqrt())
    };
    let l = 1usize << mm;
    let mut level = vec![0f32; l];
    for i in 0..l {
        let gray = i ^ (i >> 1);
        level[gray] = (l as f32 - 1.0 - 2.0 * i as f32) * scale;
    }
    (mm, level)
}

/// Gray mapped, unit average power; a last partial symbol is padded with zero bits. BPSK: bit 0 -> +1.
pub fn qam_map(bits: &[u8], m: Mod) -> Vec<Complex32> {
    let b = m.bits();
    let bpsk = b == 1;
    let (mm, level) = axis(m);
    let n_sym = bits.len().div_ceil(b);
    let bit = |i: usize| -> usize { bits.get(i).map_or(0, |v| usize::from(v & 1)) };
    (0..n_sym)
        .map(|s| {
            let mut li = 0;
            let mut lq = 0;
            for j in 0..mm {
                li = (li << 1) | bit(s * b + j);
            }
            if !bpsk {
                for j in 0..mm {
                    lq = (lq << 1) | bit(s * b + mm + j);
                }
            }
            Complex32::new(level[li], if bpsk { 0.0 } else { level[lq] })
        })
        .collect()
}

/// Per-modulation demapper tables (the levels), so the per-symbol loop does not rebuild them.
pub struct Demapper {
    m: Mod,
    mm: usize,
    level: Vec<f32>,
}

impl Demapper {
    pub fn new(m: Mod) -> Self {
        let (mm, level) = axis(m);
        Demapper { m, mm, level }
    }
    /// Max-log LLRs (positive = bit 0), `sym.len() x bits` values into `llr` (cleared first). `noise_var` = complex noise variance per symbol.
    pub fn demap(&self, sym: &[Complex32], noise_var: f32, llr: &mut Vec<f32>) {
        let b = self.m.bits();
        let bpsk = b == 1;
        let mm = self.mm;
        let inv = 1.0 / noise_var.max(1e-12);
        llr.clear();
        llr.resize(sym.len() * b, 0.0);
        for (s, v) in sym.iter().enumerate() {
            for ax in 0..if bpsk { 1 } else { 2 } {
                let y = if ax == 0 { v.re } else { v.im };
                let y = if y.is_finite() { y } else { 0.0 };
                let mut best0 = [1e30f32; 5];
                let mut best1 = [1e30f32; 5];
                for (lab, &lv) in self.level.iter().enumerate() {
                    let d = y - lv;
                    let d2 = d * d;
                    for j in 0..mm {
                        let t = if (lab >> (mm - 1 - j)) & 1 == 1 {
                            &mut best1[j]
                        } else {
                            &mut best0[j]
                        };
                        if d2 < *t {
                            *t = d2;
                        }
                    }
                }
                for j in 0..mm {
                    llr[s * b + ax * mm + j] = (best1[j] - best0[j]) * inv;
                }
            }
        }
    }
}

/// CRC-16-CCITT, poly 0x1021, init 0xFFFF ("123456789" -> 0x29B1).
pub fn crc16(d: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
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

/// zlib CRC-32 ("123456789" -> 0xCBF43926).
pub fn crc32(d: &[u8]) -> u32 {
    static TAB: OnceLock<[u32; 256]> = OnceLock::new();
    let t = TAB.get_or_init(|| {
        let mut t = [0u32; 256];
        for (i, v) in t.iter_mut().enumerate() {
            let mut c = i as u32;
            for _ in 0..8 {
                c = if c & 1 != 0 {
                    (c >> 1) ^ 0xEDB8_8320
                } else {
                    c >> 1
                };
            }
            *v = c;
        }
        t
    });
    let mut c = 0xFFFF_FFFFu32;
    for &b in d {
        c = t[((c ^ u32::from(b)) & 0xFF) as usize] ^ (c >> 8);
    }
    c ^ 0xFFFF_FFFF
}

use std::sync::OnceLock;

/// Zadoff-Chu: exp(-j pi u n (n + 1) / N) (odd N), exp(-j pi u n^2 / N) (even N).
pub fn zadoff_chu(root: i64, length: usize) -> Vec<Complex32> {
    if length == 0 {
        return Vec::new();
    }
    let n = length as u64;
    let u = root.unsigned_abs();
    let sign = if root < 0 { 1.0 } else { -1.0 };
    (0..n)
        .map(|i| {
            let q = if length & 1 == 1 { i * (i + 1) } else { i * i };
            let t = ((u % (2 * n)) * (q % (2 * n))) % (2 * n);
            let ang = sign * std::f64::consts::PI * t as f64 / n as f64;
            Complex32::new(ang.cos() as f32, ang.sin() as f32)
        })
        .collect()
}

/// Root-raised-cosine pulse, span * sps + 1 taps, unit energy.
pub fn rrc_taps(beta: f32, sps: usize, span: usize) -> Vec<f32> {
    if sps < 1 || span < 1 {
        return Vec::new();
    }
    let len = span * sps + 1;
    let pi = std::f64::consts::PI;
    let b = f64::from(beta);
    let mut h: Vec<f64> = (0..len)
        .map(|i| {
            let t = (i as f64 - 0.5 * (len - 1) as f64) / sps as f64;
            if t.abs() < 1e-9 {
                1.0 - b + 4.0 * b / pi
            } else if b > 0.0 && ((4.0 * b * t).abs() - 1.0).abs() < 1e-9 {
                (b / 2f64.sqrt())
                    * ((1.0 + 2.0 / pi) * (pi / (4.0 * b)).sin()
                        + (1.0 - 2.0 / pi) * (pi / (4.0 * b)).cos())
            } else {
                ((pi * t * (1.0 - b)).sin() + 4.0 * b * t * (pi * t * (1.0 + b)).cos())
                    / (pi * t * (1.0 - (4.0 * b * t) * (4.0 * b * t)))
            }
        })
        .collect();
    let e: f64 = h.iter().map(|v| v * v).sum();
    let norm = 1.0 / e.sqrt();
    for v in h.iter_mut() {
        *v *= norm;
    }
    h.into_iter().map(|v| v as f32).collect()
}

/// xorshift64 (shifts 13, 7, 17).
#[derive(Clone, Copy, Debug)]
pub struct XorShift64 {
    pub s: u64,
}

impl XorShift64 {
    pub fn new(seed: u64) -> Self {
        XorShift64 {
            s: if seed == 0 {
                0x9E37_79B9_7F4A_7C15
            } else {
                seed
            },
        }
    }
    /// The raw generator with this state (the C++ `XorShift64{s}`: no zero-seed substitute).
    pub fn raw(s: u64) -> Self {
        XorShift64 { s }
    }
    #[allow(clippy::should_implement_trait)]
    pub fn next(&mut self) -> u64 {
        let mut x = self.s;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.s = x;
        x
    }
    pub fn below(&mut self, n: u32) -> u32 {
        ((self.next() >> 11) % u64::from(n.max(1))) as u32
    }
}

/// Information bits of LDPC (n, rate), or None.
pub fn ldpc_k(n: usize, r: Rate) -> Option<usize> {
    ldpc::code(n, r as usize).map(|c| c.k)
}

/// info = k bits -> codeword n bits; false for an unsupported code or a wrong length.
pub fn ldpc_encode(n: usize, r: Rate, info: &[u8], cw: &mut [u8]) -> bool {
    match ldpc::code(n, r as usize) {
        Some(c) if info.len() >= c.k && cw.len() >= c.n => c.encode(&info[..c.k], &mut cw[..c.n]),
        _ => false,
    }
}

/// Decode n LLRs (positive = bit 0) into k info bits; iterations used, or -1 when the checks never passed.
pub fn ldpc_decode(n: usize, r: Rate, llr: &[f32], info: &mut [u8], max_iter: i32) -> i32 {
    match ldpc::code(n, r as usize) {
        Some(c) if llr.len() >= c.n && info.len() >= c.k => {
            if llr[..c.n].iter().any(|v| !v.is_finite()) {
                let clean: Vec<f32> = llr[..c.n]
                    .iter()
                    .map(|v| if v.is_finite() { *v } else { 0.0 })
                    .collect();
                return c.decode(&clean, max_iter, &mut info[..c.k]);
            }
            c.decode(&llr[..c.n], max_iter, &mut info[..c.k])
        }
        _ => -1,
    }
}

/// K = 7 convolutional encoder (kind 0 rate 1/2, 1 rate 1/4).
pub fn conv_encode(kind: i32, bits: &[u8], terminate: bool) -> Vec<u8> {
    let Some(n) = conv::coded_len(kind, bits.len(), terminate) else {
        return Vec::new();
    };
    let mut out = vec![0u8; n];
    match conv::encode_into(kind, bits, terminate, &mut out) {
        Some(w) => {
            out.truncate(w);
            out
        }
        None => Vec::new(),
    }
}

/// Soft Viterbi; `llr` in groups of 2 (kind 0) or 4 (kind 1).
pub fn viterbi(kind: i32, llr: &[f32], terminated: bool) -> Vec<u8> {
    let Some(no) = conv::n_out(kind) else {
        return Vec::new();
    };
    let nsym = llr.len() / no;
    if nsym == 0 || (terminated && nsym <= conv::TAIL) {
        return Vec::new();
    }
    let mut out = vec![0u8; nsym];
    let clean: Vec<f32> = llr
        .iter()
        .map(|v| if v.is_finite() { *v } else { 0.0 })
        .collect();
    match conv::decode_into(kind, &clean, nsym, terminated, &mut out) {
        Some(w) => {
            out.truncate(w);
            out
        }
        None => Vec::new(),
    }
}

/// Pack bits (one per byte) MSB first.
pub fn pack_bits(bits: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8; bits.len().div_ceil(8)];
    for (i, &b) in bits.iter().enumerate() {
        if b & 1 != 0 {
            out[i / 8] |= 0x80 >> (i % 8);
        }
    }
    out
}

/// Unpack bytes to bits MSB first.
pub fn unpack_bits(bytes: &[u8]) -> Vec<u8> {
    bytes
        .iter()
        .flat_map(|&b| (0..8).map(move |i| (b >> (7 - i)) & 1))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn checks() {
        assert_eq!(crc16(b"123456789"), 0x29B1);
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        let bits: Vec<u8> = (0..60).map(|i| ((i * 7 + 3) % 5 % 2) as u8).collect();
        for m in [
            Mod::Bpsk,
            Mod::Qpsk,
            Mod::Qam16,
            Mod::Qam64,
            Mod::Qam256,
            Mod::Qam1024,
        ] {
            let s = qam_map(&bits, m);
            let mut llr = Vec::new();
            Demapper::new(m).demap(&s, 0.01, &mut llr);
            for (i, &b) in bits.iter().enumerate() {
                assert_eq!(llr[i] < 0.0, b == 1, "{m:?} bit {i}");
            }
        }
        let k = ldpc_k(2304, Rate::R1_2).unwrap();
        let info: Vec<u8> = (0..k).map(|i| (i % 3 == 0) as u8).collect();
        let mut cw = vec![0u8; 2304];
        assert!(ldpc_encode(2304, Rate::R1_2, &info, &mut cw));
        let llr: Vec<f32> = cw
            .iter()
            .map(|&b| if b == 1 { -2.0 } else { 2.0 })
            .collect();
        let mut out = vec![0u8; k];
        assert!(ldpc_decode(2304, Rate::R1_2, &llr, &mut out, 20) >= 0);
        assert_eq!(out, info);
        let c = conv_encode(0, &bits, true);
        let l: Vec<f32> = c.iter().map(|&b| if b == 1 { -1.0 } else { 1.0 }).collect();
        assert_eq!(viterbi(0, &l, true), bits);
    }
}
