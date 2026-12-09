// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DRM channel coding (ES 201 980 clause 7): energy dispersal, the bit and cell interleavers, the constellations and the multilevel coding with the
//! punctured rate 1/6 convolutional code (encoder for the generator, soft decoder with iterations over the levels for the receiver).
//! Bits are one per byte (0 or 1), most significant first.
use crate::tables::{PUNCT, TAIL_PUNCT};
use num_complex::Complex32;
use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};

/// Clause 7.2.2: the energy dispersal sequence, P(X) = X^9 + X^5 + 1, all ones at the start.
pub fn prbs(n: usize) -> Vec<u8> {
    let mut r: u32 = 0x1FF;
    (0..n)
        .map(|_| {
            let o = ((r >> 8) ^ (r >> 4)) & 1;
            r = ((r << 1) | o) & 0x1FF;
            o as u8
        })
        .collect()
}

/// XOR `u` with the energy dispersal sequence.
pub fn scramble(u: &mut [u8]) {
    let p = prbs(u.len());
    for (a, b) in u.iter_mut().zip(p) {
        *a ^= b;
    }
}

/// Clauses 7.3.3 and 7.6: the permutation Pi(i), i < xin, for the multiplier t (13 and 21 for bits, 5 for the MSC cells). Cached.
pub fn interleave_perm(xin: usize, t: u64) -> Arc<Vec<usize>> {
    type Cache = Mutex<HashMap<(usize, u64), Arc<Vec<usize>>>>;
    static CACHE: OnceLock<Cache> = OnceLock::new();
    let m = CACHE.get_or_init(|| Mutex::new(HashMap::new()));
    let mut g = m.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(p) = g.get(&(xin, t)) {
        return p.clone();
    }
    let mut pi = vec![0usize; xin.max(1)];
    let mut s = 1u64;
    while s < xin as u64 {
        s <<= 1;
    }
    let q = (s / 4).saturating_sub(1);
    for i in 1..xin {
        let mut v = (t * pi[i - 1] as u64 + q) % s;
        while v >= xin as u64 {
            v = (t * v + q) % s;
        }
        pi[i] = v as usize;
    }
    let p = Arc::new(pi);
    if g.len() > 256 {
        g.clear();
    }
    g.insert((xin, t), p.clone());
    p
}

/// Constellation scale: 1/sqrt 2, 1/sqrt 10, 1/sqrt 42 for 1, 2, 3 levels (4, 16, 64-QAM).
pub fn qam_norm(levels: usize) -> f32 {
    match levels {
        1 => std::f32::consts::FRAC_1_SQRT_2,
        2 => 0.316_227_77,
        _ => 0.154_303_35,
    }
}

/// Odd integer amplitude of one rail (clause 7.4).
pub fn rail_value(levels: usize, b: &[u8]) -> i32 {
    let mut idx = 0i32;
    for (l, &x) in b.iter().take(levels).enumerate() {
        idx += (x as i32 & 1) << l;
    }
    ((1 << levels) - 1) - 2 * idx
}

/// Map `2 * levels` bits (i0 i1 i2 q0 q1 q2) to a cell.
pub fn qam_map(levels: usize, b: &[u8]) -> Complex32 {
    let a = qam_norm(levels);
    Complex32::new(
        a * rail_value(levels, &b[..levels]) as f32,
        a * rail_value(levels, &b[levels..2 * levels]) as f32,
    )
}

// ---- convolutional mother code: rate 1/6, K = 7, octal 133 171 145 133 171 145

fn gen_mask(octal: u32) -> u32 {
    (0..7)
        .filter(|t| (octal >> (6 - t)) & 1 == 1)
        .fold(0, |m, t| m | (1 << t))
}

fn gens() -> [u32; 3] {
    [gen_mask(0o133), gen_mask(0o171), gen_mask(0o145)]
}

fn parity(v: u32) -> u32 {
    v.count_ones() & 1
}

/// Encode n bits to (n + 6) * 6 outputs (terminated).
pub fn conv_encode(input: &[u8], out: &mut Vec<u8>) {
    let g = gens();
    out.clear();
    let mut s = 0u32;
    for i in 0..input.len() + 6 {
        let u = if i < input.len() {
            (input[i] & 1) as u32
        } else {
            0
        };
        let w = u | (s << 1);
        for j in 0..6 {
            out.push(parity(w & g[j % 3]) as u8);
        }
        s = ((s << 1) | u) & 63;
    }
}

struct Trellis {
    br: [[u8; 2]; 64],
}

fn trellis() -> &'static Trellis {
    static T: OnceLock<Trellis> = OnceLock::new();
    T.get_or_init(|| {
        let g = gens();
        let mut br = [[0u8; 2]; 64];
        for (ns, row) in br.iter_mut().enumerate() {
            for (b, v) in row.iter_mut().enumerate() {
                let s = (ns as u32 >> 1) | ((b as u32) << 5);
                let u = ns as u32 & 1;
                let w = u | (s << 1);
                *v = (parity(w & g[0]) | (parity(w & g[1]) << 1) | (parity(w & g[2]) << 2)) as u8;
            }
        }
        Trellis { br }
    })
}

/// Terminated soft Viterbi decoder: soft[(n + 6) * 6] (positive favours 0, 0 = erased) -> n bits.
pub fn viterbi_decode(soft: &[f32], n: usize, out: &mut [u8], dec: &mut Vec<u64>) {
    let t = trellis();
    let steps = n + 6;
    dec.clear();
    dec.resize(steps, 0);
    let mut pm = [-1e30f32; 64];
    pm[0] = 0.0;
    let mut npm = [0f32; 64];
    for (i, d) in dec.iter_mut().enumerate() {
        let sf = &soft[i * 6..i * 6 + 6];
        let (s0, s1, s2) = (sf[0] + sf[3], sf[1] + sf[4], sf[2] + sf[5]);
        let mut bm = [0f32; 8];
        for (o, v) in bm.iter_mut().enumerate() {
            *v = (if o & 1 != 0 { -s0 } else { s0 })
                + (if o & 2 != 0 { -s1 } else { s1 })
                + (if o & 4 != 0 { -s2 } else { s2 });
        }
        let mut dd = 0u64;
        let mut top = -1e30f32;
        for ns in 0..64 {
            let c0 = pm[ns >> 1] + bm[t.br[ns][0] as usize];
            let c1 = pm[(ns >> 1) | 32] + bm[t.br[ns][1] as usize];
            npm[ns] = if c1 > c0 {
                dd |= 1 << ns;
                c1
            } else {
                c0
            };
            top = top.max(npm[ns]);
        }
        *d = dd;
        if !top.is_finite() {
            top = 0.0;
        }
        for ns in 0..64 {
            pm[ns] = if npm[ns].is_finite() {
                npm[ns] - top
            } else {
                -1e30
            };
        }
    }
    let mut st = 0u32;
    for i in (0..steps).rev() {
        if i < n {
            out[i] = (st & 1) as u8;
        }
        let b = ((dec[i] >> st) & 1) as u32;
        st = (st >> 1) | (b << 5);
    }
}

// ---- multilevel coding

/// Information bits of a part and level (clause 7.3.1.1): M_p,1 = 2 N1 R_p, M_p,2 = RX_p floor((2 N2 - 12) / RY_p).
pub fn mlc_bits_a(n1: usize, rx: i32, ry: i32) -> usize {
    if n1 > 0 {
        (2 * n1 as i64 * rx as i64 / ry as i64) as usize
    } else {
        0
    }
}
pub fn mlc_bits_b(n2: usize, rx: i32, ry: i32) -> usize {
    let v = (2 * n2 as i64 - 12).max(0) / ry as i64;
    (rx as i64 * v) as usize
}

/// Parameters of one multilevel coded channel (FAC, SDC or MSC multiplex frame).
#[derive(Clone, Copy, Debug)]
pub struct MlcParams {
    pub levels: usize,
    pub rx_a: [i32; 3],
    pub ry_a: [i32; 3],
    pub rx_b: [i32; 3],
    pub ry_b: [i32; 3],
    /// Cells in part A.
    pub n1: usize,
    /// Cells in part B (tail included).
    pub n2: usize,
    /// FAC: one part, the tail is punctured with the data pattern.
    pub fac: bool,
}

impl Default for MlcParams {
    fn default() -> Self {
        MlcParams {
            levels: 1,
            rx_a: [1; 3],
            ry_a: [2; 3],
            rx_b: [1; 3],
            ry_b: [2; 3],
            n1: 0,
            n2: 0,
            fac: false,
        }
    }
}

fn find_pattern(rx: i32, ry: i32) -> Option<&'static (i32, i32, usize, [[u8; 8]; 6])> {
    PUNCT.iter().find(|p| p.0 == rx && p.1 == ry)
}

fn bit_intl_t(levels: usize, level: usize) -> u64 {
    match (levels, level) {
        (3, 0) => 0,
        (3, 1) => 13,
        (3, _) => 21,
        (2, 0) => 13,
        (2, _) => 21,
        _ => 21,
    }
}

/// A multilevel code.
pub struct MlcCode {
    p: MlcParams,
    m1: [usize; 3],
    m2: [usize; 3],
    map: [Vec<u32>; 3],
    perm_a: [Option<Arc<Vec<usize>>>; 3],
    perm_b: [Option<Arc<Vec<usize>>>; 3],
    l1: usize,
    l2: usize,
}

mod mlc_code;
