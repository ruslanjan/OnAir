// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The coding that SBAS L1 and NavIC share: the rate 1/2, K = 7 convolutional
//! code (171, 133 octal), its soft Viterbi decoder, and CRC-24Q.

/// The register is (input << 6) | state: bit 6 the current input.
const G1: u32 = 0o171;
const G2: u32 = 0o133;

fn par(v: u32) -> u8 {
    (v.count_ones() & 1) as u8
}

/// Encodes `bits` from register state `state` (the last six inputs, newest
/// in bit 5); returns the end state. Two symbols per bit (G1 then G2).
pub fn conv_encode(bits: &[u8], state: u32, out: &mut Vec<u8>) -> u32 {
    let mut s = state & 63;
    for &b in bits {
        let r = (u32::from(b & 1) << 6) | s;
        out.push(par(r & G1));
        out.push(par(r & G2));
        s = r >> 1;
    }
    s
}

/// Soft Viterbi: `soft` holds two values per bit, positive for a 0 symbol.
/// `start` / `end`: a known start or end state, or None. Returns the bits.
pub fn viterbi(soft: &[f32], start: Option<u32>, end: Option<u32>) -> Vec<u8> {
    let n = soft.len() / 2;
    const NEG: f32 = -1e30;
    let mut exp = [[0f32; 2]; 128];
    for (r, e) in exp.iter_mut().enumerate() {
        let r = r as u32;
        e[0] = if par(r & G1) != 0 { -1.0 } else { 1.0 };
        e[1] = if par(r & G2) != 0 { -1.0 } else { 1.0 };
    }
    let mut pm = [0f32; 64];
    let mut nm = [0f32; 64];
    for (s, p) in pm.iter_mut().enumerate() {
        *p = match start {
            Some(st) if st as usize != s => NEG,
            _ => 0.0,
        };
    }
    let mut dec = vec![0u8; n * 64];
    for i in 0..n {
        let a = soft[2 * i];
        let b = soft[2 * i + 1];
        let (a, b) = (
            if a.is_finite() { a } else { 0.0 },
            if b.is_finite() { b } else { 0.0 },
        );
        for ns in 0..64usize {
            let inp = (ns >> 5) as u32;
            let mut best = NEG;
            let mut bx = 0u8;
            for x in 0..2usize {
                let old = ((ns & 31) << 1) | x;
                let r = ((inp << 6) | old as u32) as usize;
                let m = pm[old] + a * exp[r][0] + b * exp[r][1];
                if m > best {
                    best = m;
                    bx = x as u8;
                }
            }
            nm[ns] = best;
            dec[i * 64 + ns] = bx;
        }
        pm = nm;
        let mx = pm.iter().copied().fold(NEG, f32::max);
        if mx.abs() > 1e6 {
            for v in pm.iter_mut() {
                if *v > NEG / 2.0 {
                    *v -= mx;
                }
            }
        }
    }
    let mut s = match end {
        Some(e) => (e & 63) as usize,
        None => {
            let mut bs = 0;
            for k in 0..64 {
                if pm[k] > pm[bs] {
                    bs = k;
                }
            }
            bs
        }
    };
    let mut out = vec![0u8; n];
    for i in (0..n).rev() {
        out[i] = (s >> 5) as u8;
        s = ((s & 31) << 1) | usize::from(dec[i * 64 + s]);
    }
    out
}

/// CRC-24Q (Qualcomm, poly 0x1864CFB) of bits, MSB first.
pub fn crc24q(bits: &[u8]) -> u32 {
    let mut r = 0u32;
    for &b in bits {
        let fb = ((r >> 23) & 1) ^ u32::from(b & 1);
        r = (r << 1) & 0xff_ffff;
        if fb != 0 {
            r ^= 0x86_4cfb;
        }
    }
    r
}

/// Value of `len` bits (MSB first) at `at`.
pub fn bits_u32(b: &[u8], at: usize, len: usize) -> u32 {
    b[at..at + len]
        .iter()
        .fold(0u32, |v, &x| (v << 1) | u32::from(x & 1))
}

/// Two's complement value of `len` bits at `at`.
pub fn bits_i32(b: &[u8], at: usize, len: usize) -> i32 {
    let v = bits_u32(b, at, len);
    if len < 32 && v & (1 << (len - 1)) != 0 {
        (v | (!0u32 << len)) as i32
    } else {
        v as i32
    }
}

/// Writes `len` bits of `v` at `at`.
pub fn put_bits(b: &mut [u8], at: usize, len: usize, v: u32) {
    for i in 0..len {
        b[at + i] = ((v >> (len - 1 - i)) & 1) as u8;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::Rng;

    #[test]
    fn crc24q_check_value() {
        // "123456789" -> 0xCDE703 (the CRC-24/LTE-A catalogue value)
        let bytes = b"123456789";
        let bits: Vec<u8> = bytes
            .iter()
            .flat_map(|&c| (0..8).rev().map(move |i| (c >> i) & 1))
            .collect();
        assert_eq!(crc24q(&bits), 0xCDE703);
    }

    #[test]
    fn viterbi_corrects_noise_both_polarities() {
        let mut r = Rng::new(1);
        let bits: Vec<u8> = (0..300).map(|_| r.bit()).collect();
        let mut sym = Vec::new();
        conv_encode(&bits, 0, &mut sym);
        for inv in [1.0f32, -1.0] {
            let soft: Vec<f32> = sym
                .iter()
                .map(|&s| inv * (if s != 0 { -1.0 } else { 1.0 }) + 0.7 * r.gauss2().0)
                .collect();
            let out = viterbi(&soft, None, None);
            let want: Vec<u8> = bits
                .iter()
                .map(|&b| if inv < 0.0 { b ^ 1 } else { b })
                .collect();
            let errs = out[10..290]
                .iter()
                .zip(&want[10..290])
                .filter(|(a, b)| a != b)
                .count();
            assert_eq!(errs, 0);
        }
    }
}
