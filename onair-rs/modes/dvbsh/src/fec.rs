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

/// De-scrambles a decoded EFRAME, checks the CRCs and rebuilds the packets (transport_error_indicator set on the
/// packets whose CRC fails).
pub fn parse_eframe(sbits: &[u8], out: &mut [[u8; 188]; PACKETS]) -> EframeInfo {
    let mut e = EframeInfo::default();
    let b: Vec<u8> = sbits[..TC_INPUT]
        .iter()
        .zip(eframe_prbs())
        .map(|(s, r)| (s ^ r) & 1)
        .collect();
    e.header_ok = crc16_bits(&b[..98]) as u32 == get_bits(&b, 98, 16) && get_bits(&b, 0, 2) == 3;
    e.cbcounter = get_bits(&b, 74, 24);
    let sync = if e.header_ok {
        get_bits(&b, 34, 8) as u8
    } else {
        0x47
    };
    for (k, p) in out.iter_mut().enumerate() {
        let base = HEADER_BITS + k * UP_BITS;
        p[0] = sync;
        for i in 0..187 {
            p[1 + i] = get_bits(&b, base + i * 8, 8) as u8;
        }
        e.pkt_ok[k] = crc16_bytes(&p[1..188]) as u32 == get_bits(&b, base + 187 * 8, 16);
        if e.pkt_ok[k] {
            e.packets_ok += 1;
        } else {
            p[1] |= 0x80;
        }
    }
    e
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

/// Interleaver output addresses: encoder 2 reads d[addr[k]], k = 0..K-1 (K = 12282 or 1146).
pub fn turbo_interleaver(k: usize) -> Arc<Vec<u32>> {
    static C: OnceLock<Mutex<HashMap<usize, Arc<Vec<u32>>>>> = OnceLock::new();
    cache(&C, k, || {
        const T6: [u32; 32] = [
            3, 27, 15, 13, 29, 5, 1, 31, 3, 9, 15, 31, 17, 5, 39, 1, 19, 27, 15, 13, 45, 5, 33, 15,
            13, 9, 15, 31, 17, 5, 15, 33,
        ];
        const T9: [u32; 32] = [
            13, 335, 87, 15, 15, 1, 333, 11, 13, 1, 121, 155, 1, 175, 421, 5, 509, 215, 47, 425,
            295, 229, 427, 83, 409, 387, 193, 57, 501, 313, 489, 391,
        ];
        let mut n = 0u32;
        while (1usize << (n + 5)) < k && n < 20 {
            n += 1;
        }
        let tab = if n == 6 { &T6 } else { &T9 };
        let mut a = Vec::with_capacity(k);
        let mask = (1u32 << n) - 1;
        let mut c: u32 = 0;
        while a.len() < k && c < (1u32 << (n + 5)) {
            let msb = ((c >> 5) + 1) & mask;
            let lsb = (msb.wrapping_mul(tab[(c & 31) as usize])) & mask;
            let mut rev = 0u32;
            for i in 0..5 {
                rev |= ((c >> i) & 1) << (4 - i);
            }
            let addr = (rev << n) | lsb;
            if (addr as usize) < k {
                a.push(addr);
            }
            c += 1;
        }
        a
    })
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

/// One constituent decoder (log-MAP, linear correction). ls: systematic channel LLR (K + 3, the tail included), la:
/// a-priori (K), lp0 / lp1: parities (K + 3). le: extrinsic out (K), app: a-posteriori out (K).
fn siso(
    ls: &[f32],
    la: &[f32],
    lp0: &[f32],
    lp1: &[f32],
    k_len: usize,
    alpha: &mut Vec<[f32; 8]>,
    le: &mut [f32],
    app: &mut [f32],
) {
    let t = trellis();
    let n = k_len + 3;
    alpha.clear();
    alpha.resize(n + 1, [NEG; 8]);
    alpha[0][0] = 0.0;
    let gam = |k: usize, g: &mut [f32; 8]| {
        let lu = ls[k] + if k < k_len { la[k] } else { 0.0 };
        for u in 0..2 {
            for a in 0..2 {
                for b in 0..2 {
                    g[u * 4 + a * 2 + b] = 0.5
                        * ((if u != 0 { -lu } else { lu })
                            + (if a != 0 { -lp0[k] } else { lp0[k] })
                            + (if b != 0 { -lp1[k] } else { lp1[k] }));
                }
            }
        }
    };
    let gi = |s: usize, u: usize| u * 4 + t.p0[s][u] * 2 + t.p1[s][u];
    let mut g = [0f32; 8];
    for k in 0..n {
        gam(k, &mut g);
        let ac = alpha[k];
        let mut an = [NEG; 8];
        if k >= 3 && k < k_len {
            for (ns, a) in an.iter_mut().enumerate() {
                let [(s0, u0), (s1, u1)] = t.pred[ns];
                *a = maxs(ac[s0] + g[gi(s0, u0)], ac[s1] + g[gi(s1, u1)]);
            }
            let r = an[0];
            an.iter_mut().for_each(|v| *v -= r);
        } else {
            for st in 0..8 {
                if ac[st] <= NEG_HALF {
                    continue;
                }
                for u in 0..2 {
                    if k >= k_len && u != t.tail_u[st] {
                        continue;
                    }
                    let ns = t.next[st][u];
                    let v = ac[st] + g[gi(st, u)];
                    an[ns] = if an[ns] <= NEG_HALF {
                        v
                    } else {
                        maxs(an[ns], v)
                    };
                }
            }
            let r = if an[0] > NEG_HALF {
                an[0]
            } else {
                an.iter().copied().fold(NEG, f32::max)
            };
            for v in an.iter_mut() {
                if *v > NEG_HALF {
                    *v -= r;
                }
            }
        }
        alpha[k + 1] = an;
    }
    let mut beta = [NEG; 8];
    beta[0] = 0.0;
    for k in (0..n).rev() {
        let ac = alpha[k];
        gam(k, &mut g);
        let mut m0 = NEG;
        let mut m1 = NEG;
        let mut bn = [NEG; 8];
        let full = k >= 3 && k < k_len && beta.iter().all(|&b| b > NEG_HALF);
        if full {
            let mut b0 = [0f32; 8];
            let mut b1 = [0f32; 8];
            for st in 0..8 {
                b0[st] = beta[t.next[st][0]] + g[gi(st, 0)];
                b1[st] = beta[t.next[st][1]] + g[gi(st, 1)];
                bn[st] = maxs(b0[st], b1[st]);
            }
            m0 = ac[0] + b0[0];
            m1 = ac[0] + b1[0];
            for st in 1..8 {
                m0 = maxs(m0, ac[st] + b0[st]);
                m1 = maxs(m1, ac[st] + b1[st]);
            }
        } else {
            for st in 0..8 {
                for u in 0..2 {
                    if k >= k_len && u != t.tail_u[st] {
                        continue;
                    }
                    let ns = t.next[st][u];
                    if beta[ns] <= NEG_HALF {
                        continue;
                    }
                    let b = beta[ns] + g[gi(st, u)];
                    bn[st] = if bn[st] <= NEG_HALF {
                        b
                    } else {
                        maxs(bn[st], b)
                    };
                    if k < k_len && ac[st] > NEG_HALF {
                        let m = ac[st] + b;
                        if u != 0 {
                            m1 = if m1 <= NEG_HALF { m } else { maxs(m1, m) };
                        } else {
                            m0 = if m0 <= NEG_HALF { m } else { maxs(m0, m) };
                        }
                    }
                }
            }
        }
        let r = if bn[0] > NEG_HALF {
            bn[0]
        } else {
            bn.iter().copied().fold(NEG, f32::max)
        };
        for st in 0..8 {
            beta[st] = if bn[st] > NEG_HALF { bn[st] - r } else { NEG };
        }
        if k < k_len {
            let l = (m0 - m1).clamp(-80.0, 80.0);
            let l = if l.is_finite() { l } else { 0.0 };
            app[k] = l;
            le[k] = l - ls[k] - la[k];
        }
    }
}

/// Encodes `info` (K bits, one per byte) with pattern `pat`: ntcb(pat, K) coded bits in transmission order.
pub fn turbo_encode(info: &[u8], pat: usize, coded: &mut Vec<u8>) {
    let k_len = info.len();
    let t = trellis();
    let addr = turbo_interleaver(k_len);
    let n = k_len + 3;
    let mut out: [Vec<u8>; 6] = Default::default();
    for o in out.iter_mut() {
        o.resize(n, 0);
    }
    let (mut s1, mut s2) = (0usize, 0usize);
    for k in 0..k_len {
        let u = (info[k] & 1) as usize;
        let v = (info[addr[k] as usize] & 1) as usize;
        out[0][k] = u as u8;
        out[1][k] = t.p0[s1][u] as u8;
        out[2][k] = t.p1[s1][u] as u8;
        s1 = t.next[s1][u];
        out[3][k] = v as u8;
        out[4][k] = t.p0[s2][v] as u8;
        out[5][k] = t.p1[s2][v] as u8;
        s2 = t.next[s2][v];
    }
    for k in k_len..n {
        let u = t.tail_u[s1];
        out[0][k] = u as u8;
        out[1][k] = t.p0[s1][u] as u8;
        out[2][k] = t.p1[s1][u] as u8;
        s1 = t.next[s1][u];
        let u = t.tail_u[s2];
        out[3][k] = u as u8;
        out[4][k] = t.p0[s2][u] as u8;
        out[5][k] = t.p1[s2][u] as u8;
        s2 = t.next[s2][u];
    }
    let m = output_map(k_len, pat);
    coded.clear();
    coded.extend(m.iter().map(|&(o, p)| out[o as usize][p as usize]));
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

impl TurboDecoder {
    /// Soft decoding of K info bits. `llr`: ntcb(pat, K) channel LLRs (> 0 bit 0; 0 erased) in the encoder's output
    /// order. Returns the iterations used; stops early when `stop` (on the hard decisions) returns true.
    pub fn decode(
        &mut self,
        llr: &[f32],
        k_len: usize,
        pat: usize,
        max_iter: usize,
        info: &mut Vec<u8>,
        stop: &dyn Fn(&[u8]) -> bool,
    ) -> usize {
        info.clear();
        info.resize(k_len, 0);
        if !valid_pat(pat) || k_len == 0 {
            return 0;
        }
        let addr = turbo_interleaver(k_len);
        let m = output_map(k_len, pat);
        let n = k_len + 3;
        for v in self.l.iter_mut() {
            v.clear();
            v.resize(n, 0.0);
        }
        for (&(o, p), &v) in m.iter().zip(llr.iter()) {
            let v = if v.is_finite() { v } else { 0.0 };
            self.l[o as usize][p as usize] += v; // repeated tail symbols add up
        }
        let z = |v: &mut Vec<f32>, len: usize| {
            v.clear();
            v.resize(len, 0.0);
        };
        z(&mut self.ls2, n);
        z(&mut self.la1, k_len);
        z(&mut self.la2, k_len);
        z(&mut self.le1, k_len);
        z(&mut self.le2, k_len);
        z(&mut self.app1, k_len);
        z(&mut self.app2, k_len);
        for k in 0..k_len {
            self.ls2[k] = self.l[0][addr[k] as usize] + self.l[3][k];
        }
        for k in k_len..n {
            self.ls2[k] = self.l[3][k];
        }
        let max_iter = max_iter.max(1);
        let mut it = 1;
        while it <= max_iter {
            siso(
                &self.l[0],
                &self.la1,
                &self.l[1],
                &self.l[2],
                k_len,
                &mut self.alpha,
                &mut self.le1,
                &mut self.app1,
            );
            for k in 0..k_len {
                self.la2[k] = self.le1[addr[k] as usize];
            }
            siso(
                &self.ls2,
                &self.la2,
                &self.l[4],
                &self.l[5],
                k_len,
                &mut self.alpha,
                &mut self.le2,
                &mut self.app2,
            );
            for k in 0..k_len {
                let a = addr[k] as usize;
                self.la1[a] = self.le2[k];
                self.app1[a] = self.app2[k];
            }
            for k in 0..k_len {
                info[k] = (self.app1[k] < 0.0) as u8;
            }
            if stop(info) {
                break;
            }
            it += 1;
        }
        it.min(max_iter)
    }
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

/// The 48 branch delays L(0..47) from the receiver's point of view, in interleaver cycles (one cycle = 48 IU).
/// `data_cu_per_sh`: 816 for OFDM. None for an invalid parameter set.
pub fn ti_delays(c: &TiConfig, data_cu_per_sh: usize) -> Option<Vec<usize>> {
    let mut l = vec![0usize; BRANCHES];
    if !(1..=63).contains(&c.common_multiplier)
        || c.late_taps > 48
        || !(1..=63).contains(&c.slices)
        || c.slice_distance > 255
        || c.non_late_increment > 63
    {
        return None;
    }
    let cm = c.common_multiplier as usize;
    let lt = c.late_taps as usize;
    for (j, v) in l.iter_mut().enumerate().take(lt) {
        *v = j * cm;
    }
    if lt == 48 {
        return Some(l);
    }
    let non_late = if lt == 0 {
        c.slices as usize
    } else {
        c.slices as usize - 1
    };
    if non_late == 0 || !(48 - lt).is_multiple_of(non_late) {
        return None;
    }
    let per_slice = (48 - lt) / non_late;
    let late_slices = c.slices as usize - non_late;
    let slice_offset = data_cu_per_sh / 3 * c.slice_distance as usize;
    for s in 0..non_late {
        for i in 0..per_slice {
            l[lt + s * per_slice + i] =
                (s + late_slices) * slice_offset + i * cm * c.non_late_increment as usize;
        }
    }
    Some(l)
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

impl<T: Copy + Default> TimeInterleaver<T> {
    pub fn configure(&mut self, l: &[usize], receiver: bool) {
        self.lmax = l.iter().copied().max().unwrap_or(0);
        self.depth = (0..BRANCHES)
            .map(|j| {
                let v = l.get(j).copied().unwrap_or(0);
                if receiver { v } else { self.lmax - v }
            })
            .collect();
        self.fifo = self
            .depth
            .iter()
            .map(|&d| vec![T::default(); d * IU_BITS])
            .collect();
        self.pos = vec![0; BRANCHES];
        self.branch = 0;
    }
    pub fn lmax(&self) -> usize {
        self.lmax
    }
    pub fn set_branch(&mut self, b: usize) {
        self.branch = b % BRANCHES;
    }
    /// One IU in, one IU out.
    pub fn process(&mut self, inp: &[T], out: &mut [T]) {
        if self.depth.len() != BRANCHES {
            out[..IU_BITS].copy_from_slice(&inp[..IU_BITS]);
            return;
        }
        let j = self.branch;
        self.branch = (self.branch + 1) % BRANCHES;
        let d = self.depth[j];
        if d == 0 {
            out[..IU_BITS].copy_from_slice(&inp[..IU_BITS]);
            return;
        }
        let at = self.pos[j] * IU_BITS;
        let cell = &mut self.fifo[j][at..at + IU_BITS];
        out[..IU_BITS].copy_from_slice(cell);
        cell.copy_from_slice(&inp[..IU_BITS]);
        self.pos[j] = (self.pos[j] + 1) % d;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tables_agree() {
        for p in 0..NUM_PATTERNS {
            assert_eq!(ntcb(p, TC_INPUT), RATES[p].ntcb, "pattern {p}");
            assert_eq!(nbil(p) % IU_BITS, 0);
            assert!(codewords_per_sh_frame(p) * nbil(p) <= SH_FRAME_CU * CU_BITS);
            assert_eq!(
                codewords_per_sh_frame(p) * nbil(p),
                data_cu(p) * CU_BITS,
                "pattern {p}"
            );
        }
        assert_eq!(turbo_interleaver(TC_INPUT).len(), TC_INPUT);
        assert_eq!(turbo_interleaver(SIG_INPUT).len(), SIG_INPUT);
        let mut a: Vec<u32> = turbo_interleaver(TC_INPUT).to_vec();
        a.sort();
        assert!(a.iter().enumerate().all(|(i, &v)| v as usize == i));
    }

    #[test]
    fn turbo_roundtrip_with_noise() {
        let mut s: u32 = 12345;
        let mut rnd = || {
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            s
        };
        let pk = [[0x47u8; 188]; PACKETS].map(|mut p| {
            for v in p[1..].iter_mut() {
                *v = rnd() as u8;
            }
            p
        });
        let mut ef = vec![0u8; TC_INPUT];
        build_eframe(&pk, 5, &mut ef);
        assert!(eframe_checks(&ef));
        for pat in [0usize, 4, 8, 10] {
            let mut cw = Vec::new();
            encode_codeword(&ef, pat, &mut cw);
            assert_eq!(cw.len(), nbil(pat));
            // BPSK at a moderate SNR
            let sigma = 0.6f32;
            let llr: Vec<f32> = cw
                .iter()
                .map(|&b| {
                    let x = if b != 0 { -1.0 } else { 1.0 };
                    let u1 = (rnd() as f32 + 1.0) / 4294967296.0;
                    let u2 = rnd() as f32 / 4294967296.0;
                    let n = (-2.0 * u1.ln()).sqrt() * (std::f32::consts::TAU * u2).cos();
                    2.0 * (x + sigma * n) / (sigma * sigma)
                })
                .collect();
            let mut coded = Vec::new();
            bit_deinterleave(&llr, pat, &mut coded);
            let mut dec = TurboDecoder::default();
            let mut info = Vec::new();
            dec.decode(&coded, TC_INPUT, pat, 8, &mut info, &|b| eframe_checks(b));
            let mut out = [[0u8; 188]; PACKETS];
            let e = parse_eframe(&info, &mut out);
            assert!(e.header_ok && e.packets_ok == PACKETS, "pattern {pat}");
            assert_eq!(e.cbcounter, 5);
            assert_eq!(out, pk);
        }
    }

    #[test]
    fn interleaver_delays() {
        let l = ti_delays(&TiConfig::default(), SH_FRAME_CU).unwrap();
        assert_eq!(l[47], 47);
        let c = TiConfig {
            common_multiplier: 2,
            late_taps: 24,
            slices: 3,
            slice_distance: 1,
            non_late_increment: 1,
        };
        let l = ti_delays(&c, SH_FRAME_CU).unwrap();
        assert_eq!(l[24], 272);
        assert!(ti_delays(&TiConfig { slices: 0, ..c }, SH_FRAME_CU).is_none());
        let mut tx = TimeInterleaver::<u8>::default();
        let mut rx = TimeInterleaver::<u8>::default();
        let l = ti_delays(
            &TiConfig {
                common_multiplier: 2,
                ..Default::default()
            },
            SH_FRAME_CU,
        )
        .unwrap();
        tx.configure(&l, false);
        rx.configure(&l, true);
        let total = 48 * tx.lmax();
        let mut a = [0u8; IU_BITS];
        let mut b = [0u8; IU_BITS];
        let mut c2 = [0u8; IU_BITS];
        for n in 0..total + 200 {
            a.fill((n % 251) as u8);
            tx.process(&a, &mut b);
            rx.process(&b, &mut c2);
            if n >= total {
                assert_eq!(c2[0] as usize, (n - total) % 251);
            }
        }
    }
}
