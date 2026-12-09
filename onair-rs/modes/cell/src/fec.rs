// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The channel coding of the LTE / NB-IoT / NR broadcast channels (3GPP TS 36.212, 38.211 5.2.1), written from the
//! specifications: CRCs, the Gold sequence, the tail-biting convolutional code with its rate matching and a wrap-around
//! Viterbi decoder, and the turbo code with its rate matching and a max-log-MAP decoder. Bits are u8 0/1; soft values
//! are LLRs, positive = bit 0 more likely.

pub type Bits = Vec<u8>;
/// A check of a decoded block (a CRC), for early stopping.
pub type Check<'a> = &'a dyn Fn(&[u8]) -> bool;

pub const CRC24A: u32 = 0x864CFB;
pub const CRC24B: u32 = 0x800063;
pub const CRC16: u32 = 0x1021;
pub const CRC8: u32 = 0x9B;
pub const CRC24C: u32 = 0xB2B117;

pub const SUBBLOCK_PERM: [usize; 32] = [
    0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30, 1, 17, 9, 25, 5, 21, 13, 29, 3, 19,
    11, 27, 7, 23, 15, 31,
];
pub const SUBBLOCK_PERM_CONV: [usize; 32] = [
    1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31, 0, 16, 8, 24, 4, 20, 12, 28, 2, 18,
    10, 26, 6, 22, 14, 30,
];

/// CRC (36.212 5.1.1), MSB first: the parity of `a`.
pub fn crc(a: &[u8], poly: u32, len: u32) -> u32 {
    let top = 1u32 << (len - 1);
    let mask = if len == 32 {
        u32::MAX
    } else {
        (1u32 << len) - 1
    };
    let mut r = 0u32;
    for &b in a {
        let fb = ((r & top) != 0) ^ (b & 1 != 0);
        r = (r << 1) & mask;
        if fb {
            r ^= poly;
        }
    }
    r & mask
}

pub fn append_crc(b: &mut Bits, poly: u32, len: u32, xor_mask: u32) {
    let p = crc(b, poly, len) ^ xor_mask;
    for i in (0..len).rev() {
        b.push(((p >> i) & 1) as u8);
    }
}

pub fn check_crc(b: &[u8], poly: u32, len: u32, xor_mask: u32) -> bool {
    let len_u = len as usize;
    if b.len() < len_u {
        return false;
    }
    let n = b.len() - len_u;
    let p = b[n..].iter().fold(0u32, |p, &x| (p << 1) | (x & 1) as u32);
    (crc(&b[..n], poly, len) ^ xor_mask) == p
}

/// Gold sequence c(n) of 36.211 7.2 / 38.211 5.2.1, n = 0 .. len-1.
pub fn gold(cinit: u32, len: usize) -> Bits {
    const NC: usize = 1600;
    let n = len + NC + 31;
    let mut x1 = vec![0u8; n];
    let mut x2 = vec![0u8; n];
    x1[0] = 1;
    for i in 0..31 {
        x2[i] = ((cinit >> i) & 1) as u8;
    }
    for i in 0..n - 31 {
        x1[i + 31] = x1[i + 3] ^ x1[i];
        x2[i + 31] = x2[i + 3] ^ x2[i + 2] ^ x2[i + 1] ^ x2[i];
    }
    (0..len).map(|i| x1[i + NC] ^ x2[i + NC]).collect()
}

#[inline]
fn par(v: u32) -> u8 {
    (v.count_ones() & 1) as u8
}

/// Tail-biting convolutional code, rate 1/3, K = 7, G = 133, 171, 165 (octal): out is d0, d1, d2 of K bits each.
pub fn conv_encode(inp: &[u8]) -> Bits {
    let k = inp.len();
    let mut out = vec![0u8; 3 * k];
    let mut reg = 0u32;
    for j in 0..6.min(k) {
        reg |= ((inp[k - 1 - j] & 1) as u32) << (5 - j);
    }
    for i in 0..k {
        let w = (((inp[i] & 1) as u32) << 6) | reg;
        out[i] = par(w & 0o133);
        out[k + i] = par(w & 0o171);
        out[2 * k + i] = par(w & 0o165);
        reg = w >> 1;
    }
    out
}

/// The 32-column sub-block interleaver: v index -> d index (negative: a dummy bit).
fn subblock_map(d: usize, turbo_stream2: bool, perm: &[usize; 32]) -> Vec<i64> {
    let r = d.div_ceil(32);
    let kpi = 32 * r;
    let nd = (kpi - d) as i64;
    (0..kpi)
        .map(|k| {
            let y = if turbo_stream2 {
                (SUBBLOCK_PERM[k / r] + 32 * (k % r) + 1) % kpi
            } else {
                (k % r) * 32 + perm[k / r]
            };
            y as i64 - nd
        })
        .collect()
}

fn conv_buffer(k: usize) -> Vec<i64> {
    let m = subblock_map(k, false, &SUBBLOCK_PERM_CONV);
    let mut w = Vec::with_capacity(3 * m.len());
    for s in 0..3 {
        for &v in &m {
            w.push(if v < 0 { -1 } else { (s * k) as i64 + v });
        }
    }
    w
}

pub fn conv_rate_match(d: &[u8], e_len: usize) -> Bits {
    let k = d.len() / 3;
    let w = conv_buffer(k);
    let mut e = Vec::with_capacity(e_len);
    let mut j = 0;
    while e.len() < e_len && !w.is_empty() {
        let p = w[j % w.len()];
        if p >= 0 {
            e.push(d[p as usize]);
        }
        j += 1;
    }
    e
}

pub fn conv_rate_recover(e: &[f32], k: usize) -> Vec<f32> {
    let w = conv_buffer(k);
    let mut d = vec![0f32; 3 * k];
    let mut j = 0;
    let mut i = 0;
    while i < e.len() && !w.is_empty() {
        let p = w[j % w.len()];
        if p >= 0 {
            d[p as usize] += e[i];
            i += 1;
        }
        j += 1;
    }
    d
}

/// Wrap-around Viterbi decoder of the tail-biting code; llr holds d0, d1, d2 of K values each.
pub fn viterbi_tb(llr: &[f32], k: usize) -> Bits {
    if k == 0 || llr.len() < 3 * k {
        return Vec::new();
    }
    let n = 3 * k;
    let mut pm = [0f32; 64];
    let mut dec = vec![0u8; n * 64];
    for t in 0..n {
        let kk = t % k;
        let (l0, l1, l2) = (llr[kk], llr[k + kk], llr[2 * k + kk]);
        let mut nm = [0f32; 64];
        for ns in 0..64u32 {
            let u = ns >> 5;
            let (mut best, mut bb) = (-1e30f32, 0u8);
            for b in 0..2u32 {
                let reg = ((ns & 31) << 1) | b;
                let w = (u << 6) | reg;
                let m = pm[reg as usize]
                    + if par(w & 0o133) != 0 { -l0 } else { l0 }
                    + if par(w & 0o171) != 0 { -l1 } else { l1 }
                    + if par(w & 0o165) != 0 { -l2 } else { l2 };
                if m > best {
                    best = m;
                    bb = b as u8;
                }
            }
            nm[ns as usize] = best;
            dec[t * 64 + ns as usize] = bb;
        }
        let mx = nm.iter().cloned().fold(f32::MIN, f32::max);
        for s in 0..64 {
            pm[s] = if mx.is_finite() { nm[s] - mx } else { 0.0 };
        }
    }
    let mut s = (0..64)
        .max_by(|&a, &b| {
            pm[a]
                .partial_cmp(&pm[b])
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .unwrap_or(0);
    let mut all = vec![0u8; n];
    for t in (0..n).rev() {
        all[t] = (s >> 5) as u8;
        s = ((s & 31) << 1) | dec[t * 64 + s] as usize;
    }
    all[k..2 * k].to_vec()
}

// ---------------------------------------------------------------- turbo code

mod qpp;
use qpp::*;

mod turbo;
pub use turbo::*;

#[cfg(test)]
mod tests;
