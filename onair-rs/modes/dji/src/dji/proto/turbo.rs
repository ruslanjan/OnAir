// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DJI DroneID (the OcuSync 2 broadcast burst), the parts a receiver needs (port of `core/src/dji/dji_proto.cpp`). Written from
// the public description in Schiller et al., "Drone Security and the Mysterious Case of DJI's DroneID", NDSS 2023 (the OFDM
// parameters, the cyclic prefixes, the ZC roots 600 and 147, the LTE turbo code and Gold sequence, the packet structure of
// the appendix), and the MIT-licensed notes and scripts of proto17/dji_droneid (the 7200-bit frame, K = 1408 with a CRC-24,
// the scrambler seed, the carrier mapping). No code of the AGPL-licensed RUB-SysSec/DroneSecurity receiver was used.
//
// A burst: 9 OFDM symbols at 15.36 Msps (FFT 1024, 15 kHz spacing, 600 carriers around an empty DC bin), cyclic prefix 80
// samples for the first and last symbol and 72 for the others (9880 samples, 643 us); symbols 4 and 6 (1-based) are
// Zadoff-Chu sequences (roots 600 and 147), the other seven carry QPSK. Some drones leave out the first symbol. The six data
// symbols after the first carry 6 x 600 x 2 = 7200 bits: Gold-scrambled (LTE sequence, seed 0x12345678), the rate-matched
// output (rv 0) of the LTE turbo code (K = 1408, QPP interleaver) of 176 bytes: the DroneID packet (91 bytes), padding and a
// CRC-24A.

use super::*;

// ---- LTE turbo code at K = 1408, rate matched (rv 0) to 7200 bits

pub(super) const D: usize = TURBO_K + 4;

pub(super) const R: usize = 45;

pub(super) const KPI: usize = R * 32;

pub(super) const ND: usize = KPI - D;

pub(super) const P: [usize; 32] = [
    0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30, 1, 17, 9, 25, 5, 21, 13, 29, 3, 19,
    11, 27, 7, 23, 15, 31,
];

/// pi(i) = (43 i + 88 i^2) mod 1408.
pub static QPP: LazyLock<Vec<usize>> = LazyLock::new(|| {
    (0..TURBO_K)
        .map(|i| (43 * i + 88 * i * i) % TURBO_K)
        .collect()
});

/// (stream, index into the stream's 1412 bits) of every transmitted bit.
pub(super) static RM_MAP: LazyLock<Vec<(usize, usize)>> = LazyLock::new(|| {
    let y = |pos: usize| pos.checked_sub(ND);
    let mut w: Vec<(usize, Option<usize>)> = vec![(0, None); 3 * KPI];
    for k in 0..KPI {
        let (col, row) = (k / R, k % R);
        let p01 = row * 32 + P[col];
        let p2 = (P[col] + 32 * row + 1) % KPI;
        w[k] = (0, y(p01));
        w[KPI + 2 * k] = (1, y(p01));
        w[KPI + 2 * k + 1] = (2, y(p2));
    }
    let k0 = R * 2;
    let mut e = Vec::with_capacity(BURST_BITS);
    let mut j = 0;
    while e.len() < BURST_BITS {
        if let (s, Some(i)) = w[(k0 + j) % (3 * KPI)] {
            e.push((s, i));
        }
        j += 1;
    }
    e
});

/// The 8-state trellis of the LTE constituent code: feedback 1 + D^2 + D^3, parity 1 + D + D^3.
/// (next state, parity) per state and input.
pub(super) type Trellis = ([[usize; 2]; 8], [[u8; 2]; 8]);

pub(super) static TRELLIS: LazyLock<Trellis> = LazyLock::new(|| {
    let mut next = [[0; 2]; 8];
    let mut par = [[0; 2]; 8];
    for s in 0..8 {
        for u in 0..2 {
            let (s0, s1, s2) = (s & 1, (s >> 1) & 1, (s >> 2) & 1);
            let a = u ^ s1 ^ s2;
            par[s][u] = (a ^ s0 ^ s2) as u8;
            next[s][u] = a | (s0 << 1) | (s1 << 2);
        }
    }
    (next, par)
});

pub(super) fn rsc_encode(c: &[u8]) -> (Vec<u8>, [u8; 3], [u8; 3]) {
    let (mut s0, mut s1, mut s2) = (0u8, 0u8, 0u8);
    let mut z = Vec::with_capacity(c.len());
    for &ck in c {
        let a = ck ^ s1 ^ s2;
        z.push(a ^ s0 ^ s2);
        s2 = s1;
        s1 = s0;
        s0 = a;
    }
    let (mut xt, mut zt) = ([0u8; 3], [0u8; 3]);
    for t in 0..3 {
        xt[t] = s1 ^ s2;
        zt[t] = s0 ^ s2;
        s2 = s1;
        s1 = s0;
        s0 = 0;
    }
    (z, xt, zt)
}

/// 176 bytes to the 7200 coded bits, one per byte.
pub fn turbo_encode(bytes: &[u8]) -> Vec<u8> {
    let c: Vec<u8> = (0..TURBO_K)
        .map(|i| (bytes.get(i / 8).copied().unwrap_or(0) >> (7 - i % 8)) & 1)
        .collect();
    let ci: Vec<u8> = (0..TURBO_K).map(|i| c[QPP[i]]).collect();
    let (z1, x1, t1) = rsc_encode(&c);
    let (z2, x2, t2) = rsc_encode(&ci);
    let mut d = [vec![0u8; D], vec![0u8; D], vec![0u8; D]];
    d[0][..TURBO_K].copy_from_slice(&c);
    d[1][..TURBO_K].copy_from_slice(&z1);
    d[2][..TURBO_K].copy_from_slice(&z2);
    let k = TURBO_K;
    d[0][k..].copy_from_slice(&[x1[0], t1[1], x2[0], t2[1]]);
    d[1][k..].copy_from_slice(&[t1[0], x1[2], t2[0], x2[2]]);
    d[2][k..].copy_from_slice(&[x1[1], t1[2], x2[1], t2[2]]);
    RM_MAP.iter().map(|&(s, i)| d[s][i]).collect()
}

/// max-log-MAP over n steps from state 0 to state 0; ls: systematic + a priori, lp: parity; out: a posteriori LLR (positive: 0).
pub(super) fn bcjr(ls: &[f32], lp: &[f32], out: &mut [f32], alpha: &mut Vec<[f32; 8]>) {
    let (next, par) = &*TRELLIS;
    let n = ls.len();
    const NEG: f32 = -1e9;
    alpha.clear();
    alpha.resize(n + 1, [NEG; 8]);
    alpha[0][0] = 0.0;
    let g = |k: usize, s: usize, u: usize| {
        0.5 * ((if u == 1 { -1.0 } else { 1.0 }) * ls[k]
            + (if par[s][u] == 1 { -1.0 } else { 1.0 }) * lp[k])
    };
    for k in 0..n {
        let a = alpha[k];
        let mut b = [NEG; 8];
        for s in 0..8 {
            if a[s] <= NEG / 2.0 {
                continue;
            }
            for u in 0..2 {
                let ns = next[s][u];
                b[ns] = b[ns].max(a[s] + g(k, s, u));
            }
        }
        alpha[k + 1] = b;
    }
    let mut beta = [NEG; 8];
    beta[0] = 0.0;
    for k in (0..n).rev() {
        let a = alpha[k];
        let (mut m0, mut m1) = (NEG, NEG);
        let mut nb = [NEG; 8];
        for s in 0..8 {
            for u in 0..2 {
                let gg = g(k, s, u);
                let ns = next[s][u];
                let v = a[s] + gg + beta[ns];
                if u == 1 {
                    m1 = m1.max(v);
                } else {
                    m0 = m0.max(v);
                }
                nb[s] = nb[s].max(gg + beta[ns]);
            }
        }
        out[k] = m0 - m1;
        beta = nb;
    }
}

/// 7200 soft bits (positive: the bit is 0) to the 176 bytes; Some when the CRC-24 of the result holds.
pub fn turbo_decode(llr: &[f32], iterations: usize) -> Option<Vec<u8>> {
    if llr.len() < BURST_BITS || llr.iter().any(|v| !v.is_finite()) {
        return None;
    }
    let mut d = [vec![0f32; D], vec![0f32; D], vec![0f32; D]];
    for (j, &(s, i)) in RM_MAP.iter().enumerate() {
        d[s][i] += llr[j];
    }
    let (k, n) = (TURBO_K, TURBO_K + 3);
    let pi = &*QPP;
    let mut sys1 = vec![0f32; n];
    let mut par1 = vec![0f32; n];
    let mut sys2 = vec![0f32; n];
    let mut par2 = vec![0f32; n];
    sys1[..k].copy_from_slice(&d[0][..k]);
    par1[..k].copy_from_slice(&d[1][..k]);
    par2[..k].copy_from_slice(&d[2][..k]);
    for i in 0..k {
        sys2[i] = sys1[pi[i]];
    }
    sys1[k..].copy_from_slice(&[d[0][k], d[2][k], d[1][k + 1]]);
    par1[k..].copy_from_slice(&[d[1][k], d[0][k + 1], d[2][k + 1]]);
    sys2[k..].copy_from_slice(&[d[0][k + 2], d[2][k + 2], d[1][k + 3]]);
    par2[k..].copy_from_slice(&[d[1][k + 2], d[0][k + 3], d[2][k + 3]]);
    let mut la1 = vec![0f32; n];
    let mut la2 = vec![0f32; n];
    let mut ls = vec![0f32; n];
    let mut o1 = vec![0f32; n];
    let mut o2 = vec![0f32; n];
    let mut alpha = Vec::new();
    let mut bits = vec![0u8; k];
    for _ in 0..iterations {
        for i in 0..n {
            ls[i] = sys1[i] + la1[i];
        }
        bcjr(&ls, &par1, &mut o1, &mut alpha);
        let ext1: Vec<f32> = (0..n).map(|i| 0.75 * (o1[i] - ls[i])).collect();
        for i in 0..k {
            la2[i] = ext1[pi[i]];
        }
        for v in &mut la2[k..] {
            *v = 0.0;
        }
        for i in 0..n {
            ls[i] = sys2[i] + la2[i];
        }
        bcjr(&ls, &par2, &mut o2, &mut alpha);
        la1.fill(0.0);
        for i in 0..k {
            la1[pi[i]] = 0.75 * (o2[i] - ls[i]);
            bits[pi[i]] = u8::from(o2[i] < 0.0);
        }
        let mut out = vec![0u8; FRAME_BYTES];
        for i in 0..k {
            out[i / 8] |= bits[i] << (7 - i % 8);
        }
        if crc24a(&out) == 0 {
            return Some(out);
        }
    }
    None
}
