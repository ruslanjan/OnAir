// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-S2 (ETSI EN 302 307-1) building blocks shared by the transmitter, the receiver and the tests: code parameters,
//! the MODCOD table, BB scrambling, the bit interleaver, the constellations and their soft demapper, the PLHEADER and
//! the physical layer scrambling. Port of `core/src/dvbs/dvbs_s2.cpp`; clause numbers refer to EN 302 307 V1.3.1.

use rusty_air_sdr_core::Complex32;
use std::f32::consts::FRAC_1_SQRT_2;
use std::sync::OnceLock;

/// Code rates in the order of the LDPC tables.
pub const RATES: usize = 11;
/// Names of the code rates: index 0 = 1/4 ... 10 = 9/10.
pub const RATE_NAMES: [&str; RATES] = [
    "1/4", "1/3", "2/5", "1/2", "3/5", "2/3", "3/4", "4/5", "5/6", "8/9", "9/10",
];
/// Modulations: 0 QPSK, 1 8PSK, 2 16APSK, 3 32APSK.
pub const MOD_NAMES: [&str; 4] = ["QPSK", "8PSK", "16APSK", "32APSK"];

pub const QPSK: usize = 0;
pub const PSK8: usize = 1;
pub const APSK16: usize = 2;
pub const APSK32: usize = 3;

// table 5a (normal) and 5b (short): kldpc, kbch, t
const NK: [usize; RATES] = [
    16200, 21600, 25920, 32400, 38880, 43200, 48600, 51840, 54000, 57600, 58320,
];
const NKBCH: [usize; RATES] = [
    16008, 21408, 25728, 32208, 38688, 43040, 48408, 51648, 53840, 57472, 58192,
];
const NT: [usize; RATES] = [12, 12, 12, 12, 12, 10, 12, 12, 10, 8, 8];
const SK: [usize; RATES] = [
    3240, 5400, 6480, 7200, 9720, 10800, 11880, 12600, 13320, 14400, 0,
];
const SKBCH: [usize; RATES] = [
    3072, 5232, 6312, 7032, 9552, 10632, 11712, 12432, 13152, 14232, 0,
];

/// (nldpc, kldpc, kbch, t) of a rate and frame size, `None` when there is no such code (short 9/10).
pub fn code_dims(rate: usize, short: bool) -> Option<(usize, usize, usize, usize)> {
    if rate >= RATES {
        return None;
    }
    if short {
        (SK[rate] > 0).then(|| (16200, SK[rate], SKBCH[rate], 12))
    } else {
        Some((64800, NK[rate], NKBCH[rate], NT[rate]))
    }
}

/// The MODCOD of a modulation and rate (1..=28), `None` when there is none.
pub fn modcod(m: usize, rate: usize) -> Option<u8> {
    MODCODS
        .iter()
        .position(|&e| e == (m, rate))
        .map(|i| i as u8 + 1)
}

/// (modulation, rate) of a MODCOD 1..=28.
pub fn modcod_split(mc: u8) -> Option<(usize, usize)> {
    if (1..=28).contains(&mc) {
        Some(MODCODS[mc as usize - 1])
    } else {
        None
    }
}

/// Dimensions of a MODCOD and frame size (tables 5a, 5b, 11).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Dims {
    pub modulation: usize,
    pub rate: usize,
    pub short: bool,
    pub nldpc: usize,
    pub kldpc: usize,
    pub kbch: usize,
    pub t: usize,
    pub bits_per_symbol: usize,
    pub xfec_symbols: usize,
    pub slots: usize,
}

fn frame_symbols_slots(slots: usize, pilots: bool) -> usize {
    90 * (slots + 1)
        + if pilots {
            36 * (slots.saturating_sub(1) / 16)
        } else {
            0
        }
}

/// Es/N0 in dB for quasi error free reception (table 13, normal frames; short frames 0.25 dB more). 99 when there
/// is no such MODCOD.
pub fn qef_esn0(m: usize, rate: usize, short: bool) -> f64 {
    const Q: [[f64; RATES]; 4] = [
        [
            -2.35, -1.24, -0.30, 1.00, 2.23, 3.10, 4.03, 4.68, 5.18, 6.20, 6.42,
        ],
        [
            0.0, 0.0, 0.0, 0.0, 5.50, 6.62, 7.91, 0.0, 9.35, 10.69, 10.98,
        ],
        [
            0.0, 0.0, 0.0, 0.0, 0.0, 8.97, 10.21, 11.03, 11.61, 12.89, 13.13,
        ],
        [
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 12.73, 13.64, 14.28, 15.69, 16.05,
        ],
    ];
    if Dims::new(m, rate, short).is_none() {
        return 99.0;
    }
    Q[m][rate] + if short { 0.25 } else { 0.0 }
}

// ============================================================================ bit interleaver (clause 5.3.3)
/// `cols[j]` = the column that carries label bit j (0 = the MSB of the label).
pub fn interleave_pattern(m: usize, rate: usize) -> [usize; 5] {
    let mut c = [0, 1, 2, 3, 4];
    // 8PSK 3/5: the columns are read in the order 3, 2, 1 (figure 8)
    if m == PSK8 && rate == 4 {
        c[0] = 2;
        c[1] = 1;
        c[2] = 0;
    }
    c
}

/// FECFRAME (n bits) -> bits in symbol order.
pub fn bit_interleave(input: &[u8], m: usize, rate: usize, out: &mut Vec<u8>) {
    out.clear();
    if m == QPSK {
        out.extend_from_slice(input);
        return;
    }
    let bps = m + 2;
    let n = input.len();
    out.resize(n, 0);
    let cols = interleave_pattern(m, rate);
    let r = n / bps;
    for row in 0..r {
        for j in 0..bps {
            out[row * bps + j] = input[cols[j] * r + row];
        }
    }
}

/// LLRs of label bits in symbol order (the whole XFECFRAME) -> LLRs in codeword order.
pub fn bit_deinterleave_llr(input: &[f32], m: usize, rate: usize, out: &mut Vec<f32>) {
    out.clear();
    let n = input.len();
    if m == QPSK {
        out.extend_from_slice(input);
        return;
    }
    let bps = m + 2;
    out.resize(n, 0.0);
    let cols = interleave_pattern(m, rate);
    let r = n / bps;
    for row in 0..r {
        for j in 0..bps {
            out[cols[j] * r + row] = input[row * bps + j];
        }
    }
}

// ============================================================================ constellations (clause 5.4)
fn gamma16(rate: usize) -> f64 {
    match rate {
        5 => 3.15,
        6 => 2.85,
        7 => 2.75,
        8 => 2.70,
        9 => 2.60,
        _ => 2.57,
    }
}

fn gamma32(rate: usize) -> (f64, f64) {
    match rate {
        6 => (2.84, 5.27),
        7 => (2.72, 4.87),
        8 => (2.64, 4.64),
        9 => (2.54, 4.33),
        _ => (2.53, 4.30),
    }
}

fn polar(r: f64, deg: f64) -> Complex32 {
    let a = deg.to_radians();
    Complex32::new((r * a.cos()) as f32, (r * a.sin()) as f32)
}

// label, ring, angle in degrees (figures 11 and 12)
const P16: [(u8, usize, f64); 16] = [
    (0b1100, 0, 45.0),
    (0b1110, 0, 135.0),
    (0b1111, 0, 225.0),
    (0b1101, 0, 315.0),
    (0b0100, 1, 15.0),
    (0b0000, 1, 45.0),
    (0b1000, 1, 75.0),
    (0b1010, 1, 105.0),
    (0b0010, 1, 135.0),
    (0b0110, 1, 165.0),
    (0b0111, 1, 195.0),
    (0b0011, 1, 225.0),
    (0b1011, 1, 255.0),
    (0b1001, 1, 285.0),
    (0b0001, 1, 315.0),
    (0b0101, 1, 345.0),
];

/// The points of a constellation (index = label, bit 0 = MSB first), unit mean energy.
pub fn constellation(m: usize, rate: usize) -> &'static [Complex32] {
    static C: OnceLock<Vec<Vec<Vec<Complex32>>>> = OnceLock::new();
    let all = C.get_or_init(|| {
        (0..4)
            .map(|m| (0..RATES).map(|r| build_constellation(m, r)).collect())
            .collect()
    });
    &all[m.min(3)][rate.min(RATES - 1)]
}

/// Maps bits (after the bit interleaver) to symbols.
pub fn map_bits(bits: &[u8], m: usize, rate: usize, out: &mut Vec<Complex32>) {
    let bps = m + 2;
    let c = constellation(m, rate);
    out.clear();
    out.extend(bits.chunks_exact(bps).map(|g| {
        let l = g.iter().fold(0usize, |a, &b| (a << 1) | (b & 1) as usize);
        c[l]
    }));
}

/// Index of the nearest constellation point.
pub fn nearest(c: &[Complex32], x: Complex32) -> usize {
    let mut best = 0;
    let mut bd = f32::MAX;
    for (i, p) in c.iter().enumerate() {
        let d = (x - p).norm_sqr();
        if d < bd {
            bd = d;
            best = i;
        }
    }
    best
}

// ============================================================================ BB scrambling (clause 5.2.2)
/// The PRBS 1 + X^14 + X^15 of the BB scrambler, as bytes (the first bit the MSB), 64800 bits.
pub fn bb_prbs_bytes() -> &'static [u8] {
    static P: OnceLock<Vec<u8>> = OnceLock::new();
    P.get_or_init(|| {
        let mut s = [0u8; 16];
        let init = b"100101010000000";
        for i in 0..15 {
            s[i + 1] = init[i] - b'0';
        }
        let mut v = vec![0u8; 64800 / 8];
        for i in 0..64800 {
            let fb = s[14] ^ s[15];
            for k in (2..=15).rev() {
                s[k] = s[k - 1];
            }
            s[1] = fb;
            v[i / 8] |= fb << (7 - (i % 8));
        }
        v
    })
}

/// XORs bytes in place with the BB scrambling sequence (it restarts at every BBFRAME).
pub fn bb_scramble_bytes(b: &mut [u8]) {
    for (x, p) in b.iter_mut().zip(bb_prbs_bytes()) {
        *x ^= p;
    }
}

// ============================================================================ PL signalling (clause 5.5.2)
/// The SOF, 26 bits.
pub const SOF: u32 = 0x18D_2E82;

// Generator rows of the (32,6) Reed-Muller code (natural order, as TR 102 376-1 and the open transmitters use it) plus
// the S2X row for b0; rows b0..b6.
const PLS_G: [u32; 7] = [
    0x90AC_2DDD,
    0x5555_5555,
    0x3333_3333,
    0x0F0F_0F0F,
    0x00FF_00FF,
    0x0000_FFFF,
    0xFFFF_FFFF,
];
const PLS_SCRAMBLE: u64 = 0x719D_83C9_5342_2DFA;

/// The PLS code value (0..=127 for DVB-S2): MODCOD << 2 | short << 1 | pilots.
pub fn pls_value(modcod: u8, short: bool, pilots: bool) -> u8 {
    ((modcod & 31) << 2) | ((short as u8) << 1) | pilots as u8
}

/// (MODCOD, short, pilots) of a DVB-S2 PLS code value.
pub fn pls_split(code: u8) -> (u8, bool, bool) {
    ((code >> 2) & 31, (code >> 1) & 1 == 1, code & 1 == 1)
}

/// What a PLS code announces: `Some(true)` a data frame this receiver decodes, `Some(false)` a dummy frame, `None`
/// nothing it knows (reserved MODCODs, short 9/10, DVB-S2X codes).
pub fn pls_kind(code: u8) -> Option<bool> {
    if code >= 128 {
        return None;
    }
    let (mc, sh, _) = pls_split(code);
    if mc == 0 {
        return Some(false);
    }
    let (m, r) = modcod_split(mc)?;
    Dims::new(m, r, sh).map(|_| true)
}

/// PLFRAME length that a PLS code announces (header included), 0 when it announces nothing.
pub fn pls_frame_symbols(code: u8) -> usize {
    match pls_kind(code) {
        None => 0,
        Some(false) => 90 + 36 * 90,
        Some(true) => {
            let (mc, sh, pil) = pls_split(code);
            modcod_split(mc)
                .and_then(|(m, r)| Dims::new(m, r, sh))
                .map_or(0, |d| d.frame_symbols(pil))
        }
    }
}

/// 64 coded and scrambled PLS bits of a code value (bit 63 is sent first).
pub fn pls_code_bits(v: u8) -> u64 {
    let mut c = 0u32;
    for (i, g) in PLS_G.iter().enumerate() {
        if (v >> (7 - i)) & 1 == 1 {
            c ^= g;
        }
    }
    let mut w = 0u64;
    for k in 0..32 {
        let y = ((c >> (31 - k)) & 1) as u64;
        w = (w << 1) | y;
        w = (w << 1) | (y ^ (v & 1) as u64);
    }
    w ^ PLS_SCRAMBLE
}

/// The pi/2 BPSK symbol of header bit `y` at position `j`.
pub fn bpsk(j: usize, y: u8) -> Complex32 {
    let a = (1.0 - 2.0 * (y & 1) as f32) * FRAC_1_SQRT_2;
    if j & 1 == 1 {
        Complex32::new(-a, a)
    } else {
        Complex32::new(a, a)
    }
}

fn pls_symbol(code: u8, k: usize, bit: u8) -> Complex32 {
    let s = bpsk(26 + k, bit);
    if code >= 128 {
        Complex32::new(-s.im, s.re)
    } else {
        s
    }
}

/// The 26 SOF symbols.
pub fn sof_symbols() -> &'static [Complex32; 26] {
    static S: OnceLock<[Complex32; 26]> = OnceLock::new();
    S.get_or_init(|| {
        let mut v = [Complex32::new(0.0, 0.0); 26];
        for (j, s) in v.iter_mut().enumerate() {
            *s = bpsk(j, ((SOF >> (25 - j)) & 1) as u8);
        }
        v
    })
}

/// The 90 header symbols of every PLS code value (DVB-S2X ones included, for correlation).
pub fn headers() -> &'static [[Complex32; 90]] {
    static H: OnceLock<Vec<[Complex32; 90]>> = OnceLock::new();
    H.get_or_init(|| {
        (0..=255u8)
            .map(|code| {
                let mut h = [Complex32::new(0.0, 0.0); 90];
                h[..26].copy_from_slice(sof_symbols());
                let w = pls_code_bits(code);
                for k in 0..64 {
                    h[26 + k] = pls_symbol(code, k, ((w >> (63 - k)) & 1) as u8);
                }
                h
            })
            .collect()
    })
}

/// The 90 PLHEADER symbols.
pub fn pl_header(modcod: u8, short: bool, pilots: bool) -> [Complex32; 90] {
    headers()[pls_value(modcod, short, pilots) as usize]
}

/// Result of a PLS decode.
#[derive(Clone, Copy, Debug, Default)]
pub struct PlsResult {
    pub code: u8,
    /// Correlation of the best code word, 1 = perfect.
    pub score: f32,
    pub second: f32,
}

/// Decodes the PLS from 64 symbols (carrier phase corrected) by correlation with all 256 code words.
pub fn pls_decode(sym: &[Complex32]) -> PlsResult {
    let mut r = PlsResult {
        code: 0,
        score: -1e30,
        second: -1e30,
    };
    if sym.len() < 64 {
        return r;
    }
    for (code, h) in headers().iter().enumerate() {
        let mut s = 0f32;
        for k in 0..64 {
            s += sym[k].re * h[26 + k].re + sym[k].im * h[26 + k].im;
        }
        s /= 64.0;
        if s > r.score {
            r.second = r.score;
            r.score = s;
            r.code = code as u8;
        } else if s > r.second {
            r.second = s;
        }
    }
    r
}

/// Correlation of 64 PLS symbols with one code word (1 = perfect).
pub fn pls_score(sym: &[Complex32], code: u8) -> f32 {
    let h = &headers()[code as usize];
    let mut s = 0f32;
    for k in 0..64.min(sym.len()) {
        s += sym[k].re * h[26 + k].re + sym[k].im * h[26 + k].im;
    }
    s / 64.0
}

/// s * exp(j r pi/2).
#[inline(always)]
pub fn rotate(s: Complex32, r: u8) -> Complex32 {
    match r & 3 {
        0 => s,
        1 => Complex32::new(-s.im, s.re),
        2 => Complex32::new(-s.re, -s.im),
        _ => Complex32::new(s.im, -s.re),
    }
}

/// The pilot symbol (before scrambling).
pub const PILOT: Complex32 = Complex32::new(FRAC_1_SQRT_2, FRAC_1_SQRT_2);

mod demap_n;
pub use demap_n::*;

#[cfg(test)]
mod tests;
