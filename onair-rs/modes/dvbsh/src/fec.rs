// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-SH common channel coding (ETSI EN 302 583 V1.2.1 clauses 5.1 - 5.4), port of `core/src/dvbsh/dvbsh_fec.cpp`:
//! CRC-16, EHEADER, padding and EScrambler, the 3GPP2 turbo code with the puncturing and tail tables 5.2 / 5.3, the
//! turbo interleaver (5.3.3), the bit-wise interleaver with the 126-of-128 rate adaptation (5.4.2) and the time
//! interleaver with its branch delays (5.4.3 with TS 102 584 clause 7.2.3.3).
use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};

/// LTC input of a payload EFRAME (bits).
pub const TC_INPUT: usize = 12282;
/// LTC input of the TDM signalling field (bits).
pub const SIG_INPUT: usize = 1146;
/// Interleaving unit (bits).
pub const IU_BITS: usize = 126;
/// Capacity unit = 16 IU (bits).
pub const CU_BITS: usize = 2016;
/// An OFDM SH frame in CU.
pub const SH_FRAME_CU: usize = 816;
/// An OFDM SH frame in IU (13056 = 272 x 48).
pub const SH_FRAME_IU: usize = SH_FRAME_CU * CU_BITS / IU_BITS;
/// Branches of the time interleaver.
pub const BRANCHES: usize = 48;
/// MPEG-TS packets per EFRAME.
pub const PACKETS: usize = 8;
/// Punct_Pat_ID 0..11.
pub const NUM_PATTERNS: usize = 12;

struct RateInfo {
    name: &'static str,
    rate: f64,
    ntcb: usize,
    nbil: usize,
    data_cu: usize,
    ncw: usize,
    mult: usize,
}

const fn ri(
    name: &'static str,
    rate: f64,
    ntcb: usize,
    nbil: usize,
    data_cu: usize,
    ncw: usize,
    mult: usize,
) -> RateInfo {
    RateInfo {
        name,
        rate,
        ntcb,
        nbil,
        data_cu,
        ncw,
        mult,
    }
}

const RATES: [RateInfo; NUM_PATTERNS] = [
    ri("1/5", 1.0 / 5.0, 61440, 60480, 810, 27, 247),
    ri("2/9", 2.0 / 9.0, 55296, 54432, 810, 30, 245),
    ri("1/4", 1.0 / 4.0, 49152, 48384, 816, 34, 221),
    ri("2/7", 2.0 / 7.0, 43008, 42336, 798, 38, 197),
    ri("1/3", 1.0 / 3.0, 36864, 36288, 810, 45, 185),
    ri("1/3", 1.0 / 3.0, 36864, 36288, 810, 45, 185),
    ri("2/5", 2.0 / 5.0, 30720, 30240, 810, 54, 167),
    ri("2/5", 2.0 / 5.0, 30720, 30240, 810, 54, 167),
    ri("1/2", 1.0 / 2.0, 24576, 24192, 816, 68, 157),
    ri("1/2", 1.0 / 2.0, 24576, 24192, 816, 68, 157),
    ri("2/3", 2.0 / 3.0, 18432, 18144, 810, 90, 125),
    ri("2/3", 2.0 / 3.0, 18432, 18144, 810, 90, 125),
];

/// Table 5.2: per data bit period the six outputs X Y0 Y1 X' Y'0 Y'1 ('1' passed, '0' deleted), the periods in order.
const DATA_PAT: [&str; NUM_PATTERNS] = [
    "111011",
    "101011111011111001111011",
    "111001110011",
    "101001101011101001111001",
    "110010",
    "101001",
    "100000101001001001101001101001001001101001101001001001101001101001001001",
    "110010010010110010110010010010100000110010010010110010110010010010110010",
    "110000100010",
    "100010110000",
    "100000100000100000101001",
    "100000101001100000100000",
];
/// Table 5.3: the six tail periods (the first three clock encoder 1, the last three encoder 2); a digit is the number
/// of copies.
const TAIL_PAT: [&str; NUM_PATTERNS] = [
    "311000311000311000000311000311000311",
    "311000311000211000000211000211000311",
    "211000211000211000000211000211000211",
    "111000211000211000000211000111000111",
    "210000210000210000000210000210000210",
    "201000201000201000000201000201000201",
    "111000111000101000000111000111000101",
    "111000110000111000000111000110000111",
    "110000110000110000000110000110000110",
    "101000101000101000000101000101000101",
    "100000101000101000000100000101000101",
    "101000100000100000000101000100000100",
];

fn valid_pat(pat: usize) -> bool {
    pat < NUM_PATTERNS
}

/// "1/5" ... "2/3".
pub fn rate_name(pat: usize) -> &'static str {
    RATES.get(pat).map_or("?", |r| r.name)
}
/// Nominal code rate.
pub fn code_rate(pat: usize) -> f64 {
    RATES.get(pat).map_or(0.0, |r| r.rate)
}
/// Coded bits at the turbo encoder output for `k` input bits.
pub fn ntcb(pat: usize, k: usize) -> usize {
    if !valid_pat(pat) {
        return 0;
    }
    let d = DATA_PAT[pat].as_bytes();
    let periods = d.len() / 6;
    let per: Vec<usize> = (0..periods)
        .map(|t| d[t * 6..t * 6 + 6].iter().filter(|&&c| c == b'1').count())
        .collect();
    let mut n = (k / periods) * per.iter().sum::<usize>();
    n += per[..k % periods].iter().sum::<usize>();
    n + TAIL_PAT[pat]
        .bytes()
        .map(|c| (c - b'0') as usize)
        .sum::<usize>()
}
/// Bits after the bit-wise interleaver and the 126-of-128 puncturing (payload).
pub fn nbil(pat: usize) -> usize {
    RATES.get(pat).map_or(0, |r| r.nbil)
}
/// DATA part of the OFDM SH frame in CU.
pub fn data_cu(pat: usize) -> usize {
    RATES.get(pat).map_or(0, |r| r.data_cu)
}
/// Code words per OFDM SH frame.
pub fn codewords_per_sh_frame(pat: usize) -> usize {
    RATES.get(pat).map_or(0, |r| r.ncw)
}
/// A code word in IU.
pub fn codeword_iu(pat: usize) -> usize {
    nbil(pat) / IU_BITS
}

// ============================================================================ CRC, PRBS
/// CRC-16 (0x1021, register 0xFFFF, MSB first) over bits (one per byte).
pub fn crc16_bits(bits: &[u8]) -> u16 {
    let mut reg: u32 = 0xFFFF;
    for &b in bits {
        let fb = ((reg >> 15) ^ b as u32) & 1;
        reg = (reg << 1) & 0xFFFF;
        if fb != 0 {
            reg ^= 0x1021;
        }
    }
    reg as u16
}
/// The same over bytes.
pub fn crc16_bytes(b: &[u8]) -> u16 {
    let mut reg: u32 = 0xFFFF;
    for &v in b {
        reg ^= (v as u32) << 8;
        for _ in 0..8 {
            reg = if reg & 0x8000 != 0 {
                ((reg << 1) ^ 0x1021) & 0xFFFF
            } else {
                (reg << 1) & 0xFFFF
            };
        }
    }
    reg as u16
}
/// PRBS 1 + X^14 + X^15 loaded with 100101010000000 (the EScrambler and the SH frame padding).
pub fn prbs_bits(out: &mut [u8]) {
    let mut reg: u32 = 0xA9;
    for o in out.iter_mut() {
        let fb = ((reg >> 13) ^ (reg >> 14)) & 1;
        reg = ((reg << 1) | fb) & 0x7FFF;
        *o = fb as u8;
    }
}
fn eframe_prbs() -> &'static [u8] {
    static P: OnceLock<Vec<u8>> = OnceLock::new();
    P.get_or_init(|| {
        let mut v = vec![0u8; TC_INPUT];
        prbs_bits(&mut v);
        v
    })
}
pub(crate) fn put_bits(b: &mut [u8], pos: &mut usize, v: u32, n: usize) {
    for i in (0..n).rev() {
        b[*pos] = ((v >> i) & 1) as u8;
        *pos += 1;
    }
}
pub(crate) fn get_bits(b: &[u8], pos: usize, n: usize) -> u32 {
    b[pos..pos + n]
        .iter()
        .fold(0u32, |v, &x| (v << 1) | (x & 1) as u32)
}
const HEADER_BITS: usize = 114;
const UP_BITS: usize = (187 + 2) * 8;

// ============================================================================ EFRAME (5.1, 5.2)
/// Builds the 12282-bit scrambled EFRAME from eight 188-byte packets and the CBCOUNTER value.
pub fn build_eframe(pk: &[[u8; 188]; PACKETS], cb: u32, bits: &mut [u8]) {
    let mut pos = 0;
    put_bits(bits, &mut pos, 3, 2); // TIS: MPEG-TS
    put_bits(bits, &mut pos, 188 * 8, 16); // UPL
    put_bits(bits, &mut pos, 12096, 16); // DFL
    put_bits(bits, &mut pos, 0x47, 8); // SYNC
    put_bits(bits, &mut pos, 0, 32); // RFU
    put_bits(bits, &mut pos, cb & 0xFF_FFFF, 24); // CBCOUNTER
    let c = crc16_bits(&bits[..98]);
    put_bits(bits, &mut pos, c as u32, 16);
    for p in pk.iter() {
        for &v in &p[1..188] {
            put_bits(bits, &mut pos, v as u32, 8);
        }
        put_bits(bits, &mut pos, crc16_bytes(&p[1..188]) as u32, 16);
    }
    bits[pos..TC_INPUT].fill(0); // 72 padding bits
    for (b, r) in bits[..TC_INPUT].iter_mut().zip(eframe_prbs()) {
        *b ^= r;
    }
}

/// What a decoded EFRAME held.
#[derive(Clone, Copy, Debug, Default)]
pub struct EframeInfo {
    pub header_ok: bool,
    pub cbcounter: u32,
    pub packets_ok: usize,
    pub pkt_ok: [bool; PACKETS],
}

/// True when the header and every packet CRC check (the turbo decoder's stopping rule).
pub fn eframe_checks(sbits: &[u8]) -> bool {
    let r = eframe_prbs();
    let mut b = [0u8; UP_BITS];
    for i in 0..HEADER_BITS {
        b[i] = (sbits[i] ^ r[i]) & 1;
    }
    if crc16_bits(&b[..98]) as u32 != get_bits(&b, 98, 16) {
        return false;
    }
    for k in 0..PACKETS {
        let base = HEADER_BITS + k * UP_BITS;
        for i in 0..UP_BITS {
            b[i] = (sbits[base + i] ^ r[base + i]) & 1;
        }
        if crc16_bits(&b[..187 * 8]) as u32 != get_bits(&b, 187 * 8, 16) {
            return false;
        }
    }
    true
}

// ============================================================================ turbo code (5.3)
fn cache<K: std::hash::Hash + Eq + Copy, V>(
    m: &'static OnceLock<Mutex<HashMap<K, Arc<V>>>>,
    key: K,
    make: impl FnOnce() -> V,
) -> Arc<V> {
    let lock = m.get_or_init(|| Mutex::new(HashMap::new()));
    let mut g = match lock.lock() {
        Ok(g) => g,
        Err(p) => p.into_inner(),
    };
    g.entry(key).or_insert_with(|| Arc::new(make())).clone()
}

/// The RSC: state = a(k-1) | a(k-2) << 1 | a(k-3) << 2; d = 1 + D2 + D3, n0 = 1 + D + D3, n1 = 1 + D + D2 + D3.
struct Trellis {
    next: [[usize; 2]; 8],
    p0: [[usize; 2]; 8],
    p1: [[usize; 2]; 8],
    tail_u: [usize; 8],
    /// predecessors of each state: (state, input)
    pred: [[(usize, usize); 2]; 8],
}

fn trellis() -> &'static Trellis {
    static T: OnceLock<Trellis> = OnceLock::new();
    T.get_or_init(|| {
        let mut t = Trellis {
            next: [[0; 2]; 8],
            p0: [[0; 2]; 8],
            p1: [[0; 2]; 8],
            tail_u: [0; 8],
            pred: [[(0, 0); 2]; 8],
        };
        for s in 0..8 {
            let (a1, a2, a3) = (s & 1, (s >> 1) & 1, (s >> 2) & 1);
            for u in 0..2 {
                let a = u ^ a2 ^ a3;
                t.next[s][u] = a | (a1 << 1) | (a2 << 2);
                t.p0[s][u] = a ^ a1 ^ a3;
                t.p1[s][u] = a ^ a1 ^ a2 ^ a3;
            }
            t.tail_u[s] = a2 ^ a3;
        }
        let mut cnt = [0usize; 8];
        for s in 0..8 {
            for u in 0..2 {
                let ns = t.next[s][u];
                t.pred[ns][cnt[ns]] = (s, u);
                cnt[ns] += 1;
            }
        }
        t
    })
}

/// Where each transmitted symbol comes from: stream (0 X, 1 Y0, 2 Y1, 3 X', 4 Y'0, 5 Y'1) and period (0..K+2; the
/// tail periods of encoder 1 and of encoder 2 each counted K, K+1, K+2).
type OutputMap = Vec<(u8, u32)>;
type OutputMaps = HashMap<(usize, usize), Arc<OutputMap>>;

fn output_map(k: usize, pat: usize) -> Arc<OutputMap> {
    static C: OnceLock<Mutex<OutputMaps>> = OnceLock::new();
    cache(&C, (k, pat), || {
        let mut m = Vec::new();
        let d = DATA_PAT[pat].as_bytes();
        let periods = d.len() / 6;
        for t in 0..k {
            for o in 0..6 {
                if d[(t % periods) * 6 + o] == b'1' {
                    m.push((o as u8, t as u32));
                }
            }
        }
        let tl = TAIL_PAT[pat].as_bytes();
        for t in 0..6 {
            for o in 0..6 {
                for _ in 0..(tl[t * 6 + o] - b'0') {
                    m.push((o as u8, (k + t % 3) as u32));
                }
            }
        }
        m
    })
}

const NEG: f32 = -1e30;
const NEG_HALF: f32 = NEG * 0.5;

/// max* with a linear correction of ln(1 + e^-|a-b|).
#[inline]
fn maxs(a: f32, b: f32) -> f32 {
    let d = (a - b).abs();
    a.max(b) + (std::f32::consts::LN_2 - 0.3 * d).max(0.0)
}

/// Scratch buffers of the turbo decoder (kept between code words).
#[derive(Default)]
pub struct TurboDecoder {
    l: [Vec<f32>; 6],
    ls2: Vec<f32>,
    la1: Vec<f32>,
    la2: Vec<f32>,
    le1: Vec<f32>,
    le2: Vec<f32>,
    app1: Vec<f32>,
    app2: Vec<f32>,
    alpha: Vec<[f32; 8]>,
}

// ============================================================================ bit-wise interleaver (5.4.2)
/// NTCB coded bits -> NBIL transmitted bits.
pub fn bit_interleave(coded: &[u8], pat: usize, out: &mut Vec<u8>) {
    out.clear();
    if !valid_pat(pat) || coded.len() < RATES[pat].ntcb {
        return;
    }
    let (n, nb, mult) = (RATES[pat].ntcb, RATES[pat].nbil, RATES[pat].mult);
    out.extend((0..nb).map(|i| {
        let w = (i / 126) * 128 + i % 126;
        coded[(mult * w) % n]
    }));
}
/// NBIL LLRs -> NTCB LLRs in encoder order (the punctured 2 of every 128 come back as zeros).
pub fn bit_deinterleave(llr: &[f32], pat: usize, coded: &mut Vec<f32>) {
    coded.clear();
    if !valid_pat(pat) {
        return;
    }
    let (n, nb, mult) = (RATES[pat].ntcb, RATES[pat].nbil, RATES[pat].mult);
    coded.resize(n, 0.0);
    for (i, &v) in llr.iter().take(nb).enumerate() {
        let w = (i / 126) * 128 + i % 126;
        coded[(mult * w) % n] = v;
    }
}
/// EFRAME bits -> NBIL bits (turbo code + bit interleaver + rate adaptation).
pub fn encode_codeword(eframe: &[u8], pat: usize, out: &mut Vec<u8>) {
    let mut coded = Vec::new();
    turbo_encode(&eframe[..TC_INPUT], pat, &mut coded);
    bit_interleave(&coded, pat, out);
}

// ============================================================================ time interleaver
/// The time interleaver profile (TPS / signalling field).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TiConfig {
    /// 1..63, IU.
    pub common_multiplier: u32,
    /// 0..48.
    pub late_taps: u32,
    /// 1..63.
    pub slices: u32,
    /// 0..255 SH frames.
    pub slice_distance: u32,
    /// 0..63 x common_multiplier.
    pub non_late_increment: u32,
}

impl Default for TiConfig {
    fn default() -> Self {
        TiConfig {
            common_multiplier: 1,
            late_taps: 48,
            slices: 1,
            slice_distance: 0,
            non_late_increment: 0,
        }
    }
}

/// Memory (elements) a receiver de-interleaver with these delays holds.
pub fn ti_cells(l: &[usize]) -> usize {
    l.iter().map(|&v| v * IU_BITS).sum()
}

/// Convolutional interleaver on IUs: the transmitter's branch j delays Lmax - L(j) cycles, the receiver's L(j).
#[derive(Clone, Debug, Default)]
pub struct TimeInterleaver<T: Copy + Default> {
    lmax: usize,
    branch: usize,
    depth: Vec<usize>,
    pos: Vec<usize>,
    fifo: Vec<Vec<T>>,
}

mod siso;
pub use siso::*;

#[cfg(test)]
mod tests;
