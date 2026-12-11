// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TETRA speech traffic channel (TCH/S) channel coding (after core/src/tetra/tetra_traffic.cpp), from the public ETSI
//! EN 300 395-2 V1.3.1 clause 5.5 (two speech frames per time slot) and the bit orders of tables 4 and 5. This is
//! channel coding only: the 137-bit speech frames go to the speech codec plug-in that the user installed; no speech
//! codec is part of RustyAirSDR.
//!
//! Receive chain: descrambled type-4 bits -> block deinterleaving (5.5.3, the transposition of the (24,18) matrix) ->
//! type-3 bits -> depuncturing (rate 2/3 for class 1, 8/18 for class 2) and Viterbi decoding of the 16-state rate 1/3
//! mother code -> type-2 bits -> CRC check of the class 2 bits -> re-ordering by table 5 -> two speech frames.
//!
//! A frame for the plug-in is 137 bytes, one bit per byte, byte i = speech frame bit B(i+1) of table 4.
//! The half slot mode with a stolen first half (5.6) and the AMR codec are not decoded.

/// Bits of one speech frame (30 ms).
pub const FRAME_BITS: usize = 137;
/// Type-3 / type-4 bits of a full slot traffic burst.
pub const BURST_BITS: usize = 432;
/// Type-2 bits of the two frames: 2 x (51 + 56 + 30) + 8 parity + 4 tail.
const TYPE2_BITS: usize = 286;

/// Table 5: the speech frame bit (B-number of table 4) behind each pair of type-2 bits. Pairs 0..50 are class 0,
/// 51..106 class 1, 107..136 class 2.
pub const T5: [u8; 137] = [
    35, 36, 37, 38, 39, 40, 41, 42, 43, 47, 48, 56, 61, 62, 63, 64, 65, 66, 67, 68, 69, 70, 74, 75,
    83, 88, 89, 90, 91, 92, 93, 94, 95, 96, 97, 101, 102, 110, 115, 116, 117, 118, 119, 120, 121,
    122, 123, 124, 128, 129, 137, 58, 85, 112, 54, 81, 108, 135, 50, 77, 104, 131, 45, 72, 99, 126,
    55, 82, 109, 136, 5, 13, 34, 8, 16, 17, 22, 23, 24, 25, 26, 6, 14, 7, 15, 60, 87, 114, 46, 73,
    100, 127, 44, 71, 98, 125, 33, 49, 76, 103, 130, 59, 86, 113, 57, 84, 111, 18, 19, 20, 21, 31,
    32, 53, 80, 107, 134, 1, 2, 3, 4, 9, 10, 11, 12, 27, 28, 29, 30, 52, 79, 106, 133, 51, 78, 105,
    132,
];

const C0: usize = 102; // type-2 bits of class 0 for both frames
const C1: usize = 112;
const C2: usize = 60;
const PARITY_AT: usize = C0 + C1 + C2; // 274: 8 parity bits, then 4 tail bits
const ENC_BITS: usize = TYPE2_BITS - C0; // 184: the encoder takes type-2 bits 103..286
const MOTHER: usize = ENC_BITS * 3; // 552

// Puncturing (5.5.2.1, 5.5.2.2). Class 1 (112 bits, 336 mother bits): rate 8/12; class 2 (72 bits): rate 8/18.
const P23: [usize; 3] = [1, 2, 4];
const P818: [usize; 9] = [1, 2, 3, 4, 5, 7, 8, 10, 11];
const K3A: usize = 168;
const K3B: usize = 162;
const SEG_A: usize = C1 * 3;

/// k of formula (49) for type-3 bit j (1-based); a 1-based index into the mother code bits.
fn punct_k(j: usize, period: usize, p: &[usize]) -> usize {
    let t = p.len();
    let q = (j - 1) / t;
    period * q + p[j - t * q - 1]
}

/// The generator polynomials (48), bit j = coefficient of D^j.
const G: [u8; 3] = [0x1F, 0x1B, 0x15];

fn par(v: u8) -> u8 {
    (v.count_ones() & 1) as u8
}

/// CRC (5.5.1): G(X) = 1 + X^3 + X^7 over the 60 class 2 bits. Returns f(0)..f(6) in bits 0..6.
fn crc7(c: &[u8]) -> u8 {
    let mut rem = 0u8;
    for &b in c.iter().rev() {
        let fb = ((rem >> 6) & 1) ^ (b & 1);
        rem = (rem << 1) & 0x7F;
        if fb != 0 {
            rem ^= 0x09;
        }
    }
    rem
}

/// The transmit side (tests and the signal generator): two 137-bit speech frames -> 432 type-4 bits (not scrambled).
pub fn encode_tch_s(a: &[u8], b: &[u8]) -> Vec<u8> {
    let mut t2 = [0u8; TYPE2_BITS];
    for (p, &n) in T5.iter().enumerate() {
        t2[2 * p] = a[usize::from(n) - 1] & 1;
        t2[2 * p + 1] = b[usize::from(n) - 1] & 1;
    }
    let f = crc7(&t2[C0 + C1..PARITY_AT]);
    let mut all = t2[C0 + C1..PARITY_AT].iter().fold(0u8, |x, &v| x ^ v);
    for m in 0..7 {
        t2[PARITY_AT + m] = (f >> m) & 1;
        all ^= (f >> m) & 1;
    }
    t2[PARITY_AT + 7] = all;
    let mut v = [0u8; MOTHER];
    let mut w = 0u8;
    for k in 0..ENC_BITS {
        w = ((w << 1) | t2[C0 + k]) & 0x1F;
        for (i, g) in G.iter().enumerate() {
            v[3 * k + i] = par(w & g);
        }
    }
    let mut t3 = [0u8; BURST_BITS];
    t3[..C0].copy_from_slice(&t2[..C0]);
    for j in 1..=K3A {
        t3[C0 + j - 1] = v[punct_k(j, 6, &P23) - 1];
    }
    for j in 1..=K3B {
        t3[C0 + K3A + j - 1] = v[SEG_A + punct_k(j, 12, &P818) - 1];
    }
    let mut t4 = vec![0u8; BURST_BITS];
    for i in 0..18 {
        for j in 0..24 {
            t4[i * 24 + j] = t3[j * 18 + i];
        }
    }
    t4
}

/// Decodes the 432 descrambled type-4 soft bits (> 0 is a 1) of a speech traffic burst. Returns the two speech
/// frames (2 x 137 bytes, one bit per byte), or None when the CRC of the class 2 bits fails (both frames are bad).
pub fn decode_tch_s(type4: &[f32]) -> Option<Vec<u8>> {
    if type4.len() != BURST_BITS {
        return None;
    }
    let mut t3 = [0f32; BURST_BITS];
    for i in 0..18 {
        for j in 0..24 {
            t3[j * 18 + i] = type4[i * 24 + j];
        }
    }
    // depuncture: 0 = the mother bit was not sent (it costs nothing)
    let mut m = [0f32; MOTHER];
    for j in 1..=K3A {
        m[punct_k(j, 6, &P23) - 1] = t3[C0 + j - 1];
    }
    for j in 1..=K3B {
        m[SEG_A + punct_k(j, 12, &P818) - 1] = t3[C0 + K3A + j - 1];
    }
    // Viterbi, 16 states, soft decisions. State = the last four input bits (bit 0 = the most recent).
    const INF: f32 = 1e30;
    let mut pm = [INF; 16];
    pm[0] = 0.0;
    let mut dbuf = [[0u8; 16]; ENC_BITS];
    for k in 0..ENC_BITS {
        let mut nm = [INF; 16];
        for s in 0..16u8 {
            let base = pm[usize::from(s)];
            if base >= INF {
                continue;
            }
            for u in 0..2u8 {
                let w = u | (s << 1);
                let mut cost = base;
                for (i, g) in G.iter().enumerate() {
                    let r = m[3 * k + i];
                    // a received bit that disagrees with the branch costs its size
                    if (par(w & g) == 1) != (r > 0.0) {
                        cost += r.abs();
                    }
                }
                let ns = usize::from(w & 0xF);
                if cost < nm[ns] {
                    nm[ns] = cost;
                    dbuf[k][ns] = (w >> 4) & 1;
                }
            }
        }
        pm = nm;
    }
    // The 4 tail bits are zero: the encoder ends in state 0.
    let mut u = [0u8; ENC_BITS];
    let mut s = 0u8;
    for k in (0..ENC_BITS).rev() {
        u[k] = s & 1;
        s = (s >> 1) | (dbuf[k][usize::from(s)] << 3);
    }
    let mut t2 = [0u8; TYPE2_BITS];
    for (d, &l) in t2[..C0].iter_mut().zip(&t3[..C0]) {
        *d = u8::from(l > 0.0);
    }
    t2[C0..].copy_from_slice(&u);
    let f = crc7(&t2[C0 + C1..PARITY_AT]);
    let mut all = t2[C0 + C1..PARITY_AT].iter().fold(0u8, |x, &v| x ^ v);
    let mut ok = true;
    for mm in 0..7 {
        ok &= t2[PARITY_AT + mm] == (f >> mm) & 1;
        all ^= (f >> mm) & 1;
    }
    ok &= t2[PARITY_AT + 7] == all;
    if !ok {
        return None;
    }
    let mut out = vec![0u8; 2 * FRAME_BITS];
    for (p, &n) in T5.iter().enumerate() {
        out[usize::from(n) - 1] = t2[2 * p];
        out[FRAME_BITS + usize::from(n) - 1] = t2[2 * p + 1];
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frames(seed: u32) -> (Vec<u8>, Vec<u8>) {
        let mut r = seed;
        let mut bit = || {
            r = r.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            ((r >> 24) & 1) as u8
        };
        let a = (0..FRAME_BITS).map(|_| bit()).collect();
        let b = (0..FRAME_BITS).map(|_| bit()).collect();
        (a, b)
    }

    #[test]
    fn table5_is_a_permutation() {
        let mut seen = [false; 138];
        for &n in &T5 {
            assert!((1..=137).contains(&n) && !seen[usize::from(n)]);
            seen[usize::from(n)] = true;
        }
    }

    #[test]
    fn round_trip() {
        for seed in 1..20 {
            let (a, b) = frames(seed);
            let t4 = encode_tch_s(&a, &b);
            let soft: Vec<f32> = t4
                .iter()
                .map(|&x| if x == 1 { 1.0 } else { -1.0 })
                .collect();
            let out = decode_tch_s(&soft).expect("crc");
            assert_eq!(&out[..FRAME_BITS], &a[..]);
            assert_eq!(&out[FRAME_BITS..], &b[..]);
        }
    }

    #[test]
    fn corrects_errors_in_the_coded_part_and_refuses_noise() {
        let (a, b) = frames(7);
        let t4 = encode_tch_s(&a, &b);
        let mut soft: Vec<f32> = t4
            .iter()
            .map(|&x| if x == 1 { 1.0 } else { -1.0 })
            .collect();
        // type-4 positions of coded (class 1 and 2) type-3 bits: t4[i*24 + j] = t3[j*18 + i], t3 index >= 102 is coded
        let mut flipped = 0;
        for j in (6..24).step_by(3) {
            soft[5 * 24 + j] *= -0.5;
            flipped += 1;
        }
        assert!(flipped >= 6);
        let out = decode_tch_s(&soft).expect("crc after correction");
        assert_eq!(&out[..FRAME_BITS], &a[..]);
        assert_eq!(&out[FRAME_BITS..], &b[..]);
        let mut r = 12345u32;
        let mut bad = 0;
        for _ in 0..200 {
            let noise: Vec<f32> = (0..BURST_BITS)
                .map(|_| {
                    r = r.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                    if (r >> 24) & 1 == 1 { 1.0 } else { -1.0 }
                })
                .collect();
            if decode_tch_s(&noise).is_none() {
                bad += 1;
            }
        }
        // an 8-bit check lets about 1 in 256 random bursts through
        assert!(bad >= 190, "{bad}");
        assert!(decode_tch_s(&soft[..100]).is_none());
    }
}
