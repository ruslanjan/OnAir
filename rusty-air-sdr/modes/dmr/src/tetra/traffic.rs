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
//! A burst whose first half slot was stolen holds one speech frame in its second half (5.6): 4 parity bits, class 2
//! at rate 8/17 and the interleaving of the stealing channel. The AMR codec is not decoded.

/// Bits of one speech frame (30 ms).
pub const FRAME_BITS: usize = 137;
/// Type-3 / type-4 bits of a full slot traffic burst.
pub const BURST_BITS: usize = 432;
/// Type-3 / type-4 bits of a half slot.
pub const HALF_BITS: usize = 216;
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

/// The coding of one block: the bits of one speech frame are `51 + 56 + 30` (class 0, 1, 2).
struct Code {
    /// Speech frames in the block.
    frames: usize,
    /// Parity bits after the class 2 bits.
    parity: usize,
    /// Puncturing of the class 2 bits and its period (class 1 is always rate 2/3).
    p2: &'static [usize],
    period2: usize,
    /// Type-3 / type-4 bits.
    bits: usize,
}

/// Two frames in a slot (5.5): 8 parity bits, class 2 at rate 8/18, 432 bits.
const FULL: Code = Code {
    frames: 2,
    parity: 8,
    p2: &[1, 2, 3, 4, 5, 7, 8, 10, 11],
    period2: 12,
    bits: BURST_BITS,
};
/// One frame in the second half slot, the first half is stolen (5.6): 4 parity bits, class 2 at rate 8/17, 216 bits.
const HALF: Code = Code {
    frames: 1,
    parity: 4,
    p2: &[1, 2, 3, 4, 5, 7, 8, 10, 11, 13, 14, 16, 17, 19, 20, 22, 23],
    period2: 24,
    bits: HALF_BITS,
};
/// Puncturing of class 1 (5.5.2.1): rate 8/12.
const P23: [usize; 3] = [1, 2, 4];

impl Code {
    fn c0(&self) -> usize {
        51 * self.frames
    }
    fn c1(&self) -> usize {
        56 * self.frames
    }
    /// The first parity bit: after the class 0, 1 and 2 bits.
    fn parity_at(&self) -> usize {
        FRAME_BITS * self.frames
    }
    /// Bits into the encoder: class 1, class 2, parity and 4 tail bits.
    fn enc(&self) -> usize {
        self.parity_at() + self.parity + 4 - self.c0()
    }
    /// Coded bits of class 1 and of class 2.
    fn k3(&self) -> (usize, usize) {
        let a = self.c1() * 3 / 2;
        (a, self.bits - self.c0() - a)
    }
    /// The parity bits of the class 2 bits `c` (5.5.1, 5.6.1).
    fn parity_bits(&self, c: &[u8]) -> Vec<u8> {
        if self.parity == 4 {
            let f = crc(c, 4, 0x03);
            return (0..4).map(|m| (f >> m) & 1).collect();
        }
        let f = crc(c, 7, 0x09);
        let mut out: Vec<u8> = (0..7).map(|m| (f >> m) & 1).collect();
        let all = c.iter().chain(&out).fold(0u8, |x, &v| x ^ (v & 1));
        out.push(all);
        out
    }
    /// The 0-based mother code bit of each coded bit, class 1 then class 2.
    fn kept(&self) -> impl Iterator<Item = usize> + '_ {
        let (a, b) = self.k3();
        let seg = self.c1() * 3;
        (1..=a)
            .map(|j| punct_k(j, 6, &P23) - 1)
            .chain((1..=b).map(move |j| seg + punct_k(j, self.period2, self.p2) - 1))
    }
    /// The interleaving of 5.5.3 (two frames) or of the stealing channel (one frame): type-3 index of type-4 bit `i`.
    fn type3_of(&self, i: usize) -> usize {
        if self.frames == 2 {
            (i % 24) * 18 + i / 24
        } else {
            // EN 300 392-2 clause 8, block interleaver (216, 101): type-4 bit (101 k mod 216) is type-3 bit k, k from
            // 1. 77 is the inverse of 101 modulo 216.
            (i * 77 + 215) % 216
        }
    }
}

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

/// CRC with `n` parity bits; `taps` are the low coefficients of G(X) (5.5.1: 1 + X^3 + X^7, 5.6.1: 1 + X + X^4).
/// Returns f(0)..f(n-1) in bits 0..n-1.
fn crc(c: &[u8], n: u32, taps: u8) -> u8 {
    let mask = (1u8 << n) - 1;
    let mut rem = 0u8;
    for &b in c.iter().rev() {
        let fb = ((rem >> (n - 1)) & 1) ^ (b & 1);
        rem = (rem << 1) & mask;
        if fb != 0 {
            rem ^= taps;
        }
    }
    rem
}

fn encode(code: &Code, frames: &[&[u8]]) -> Vec<u8> {
    let pa = code.parity_at();
    let mut t2 = vec![0u8; pa + code.parity + 4];
    for (p, &n) in T5.iter().enumerate() {
        for (f, fr) in frames.iter().enumerate() {
            t2[code.frames * p + f] = fr[usize::from(n) - 1] & 1;
        }
    }
    let par_bits = code.parity_bits(&t2[code.c0() + code.c1()..pa]);
    t2[pa..pa + code.parity].copy_from_slice(&par_bits);
    let mut v = vec![0u8; code.enc() * 3];
    let mut w = 0u8;
    for k in 0..code.enc() {
        w = ((w << 1) | t2[code.c0() + k]) & 0x1F;
        for (i, g) in G.iter().enumerate() {
            v[3 * k + i] = par(w & g);
        }
    }
    let mut t3 = t2[..code.c0()].to_vec();
    t3.extend(code.kept().map(|k| v[k]));
    (0..code.bits).map(|i| t3[code.type3_of(i)]).collect()
}

/// The transmit side (tests and the signal generator): two 137-bit speech frames -> 432 type-4 bits (not scrambled).
pub fn encode_tch_s(a: &[u8], b: &[u8]) -> Vec<u8> {
    encode(&FULL, &[a, b])
}

/// The transmit side with a stolen first half slot: one speech frame -> the 216 type-4 bits of the second half slot.
pub fn encode_tch_s_half(a: &[u8]) -> Vec<u8> {
    encode(&HALF, &[a])
}

/// Decodes the 432 descrambled type-4 soft bits (> 0 is a 1) of a speech traffic burst. Returns the two speech
/// frames (2 x 137 bytes, one bit per byte), or None when the CRC of the class 2 bits fails (both frames are bad).
pub fn decode_tch_s(type4: &[f32]) -> Option<Vec<u8>> {
    decode(&FULL, type4)
}

/// Decodes the 216 descrambled type-4 soft bits of the second half slot of a burst whose first half was stolen: the
/// one speech frame (137 bytes) that the half slot holds, or None when its CRC fails. The check has only 4 bits:
/// call this only for a half slot that is known to hold speech.
pub fn decode_tch_s_half(type4: &[f32]) -> Option<Vec<u8>> {
    decode(&HALF, type4)
}

fn decode(code: &Code, type4: &[f32]) -> Option<Vec<u8>> {
    if type4.len() != code.bits {
        return None;
    }
    let mut t3 = vec![0f32; code.bits];
    for (i, &l) in type4.iter().enumerate() {
        t3[code.type3_of(i)] = l;
    }
    let (c0, enc) = (code.c0(), code.enc());
    // depuncture: 0 = the mother bit was not sent (it costs nothing)
    let mut m = vec![0f32; enc * 3];
    for (k, &l) in code.kept().zip(&t3[c0..]) {
        m[k] = l;
    }
    // Viterbi, 16 states, soft decisions. State = the last four input bits (bit 0 = the most recent).
    const INF: f32 = 1e30;
    let mut pm = [INF; 16];
    pm[0] = 0.0;
    let mut dbuf = vec![[0u8; 16]; enc];
    for k in 0..enc {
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
    let mut t2: Vec<u8> = t3[..c0].iter().map(|&l| u8::from(l > 0.0)).collect();
    t2.resize(c0 + enc, 0);
    let mut s = 0u8;
    for k in (0..enc).rev() {
        t2[c0 + k] = s & 1;
        s = (s >> 1) | (dbuf[k][usize::from(s)] << 3);
    }
    let pa = code.parity_at();
    if code.parity_bits(&t2[c0 + code.c1()..pa]) != t2[pa..pa + code.parity] {
        return None;
    }
    let mut out = vec![0u8; code.frames * FRAME_BITS];
    for (p, &n) in T5.iter().enumerate() {
        for f in 0..code.frames {
            out[f * FRAME_BITS + usize::from(n) - 1] = t2[code.frames * p + f];
        }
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
    fn half_slot_round_trip() {
        let soft = |t4: &[u8]| -> Vec<f32> {
            t4.iter()
                .map(|&x| if x == 1 { 1.0 } else { -1.0 })
                .collect()
        };
        let mut refused = 0;
        for seed in 1..40 {
            let (a, b) = frames(seed);
            let t4 = encode_tch_s_half(&a);
            assert_eq!(t4.len(), HALF_BITS);
            let mut s = soft(&t4);
            assert_eq!(decode_tch_s_half(&s).expect("crc"), a);
            // errors in coded bits are corrected (type-4 bit i holds type-3 bit (77 i + 215) mod 216; 51 and up are coded)
            for i in (0..HALF_BITS)
                .filter(|i| (i * 77 + 215) % 216 >= 51)
                .step_by(40)
            {
                s[i] *= -0.5;
            }
            assert_eq!(decode_tch_s_half(&s).expect("crc after correction"), a);
            // a half slot of another kind: the 4-bit check lets about 1 in 16 through
            let other = encode_tch_s(&a, &b);
            refused += u32::from(decode_tch_s_half(&soft(&other[..HALF_BITS])).is_none());
        }
        assert!(refused >= 30, "{refused}");
        assert!(decode_tch_s_half(&[1.0; BURST_BITS]).is_none());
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
