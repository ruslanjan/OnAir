// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The K = 32, rate 1/2 convolutional code of WSPR, JT9 and JT4 (polynomials 0xF2D05351, 0xE4613C47) and its Fano
//! sequential decoder (after P. Karn's fano.c as used by WSJT-X). Port of the coding parts of core/src/hfdig/hfdig_wspr.cpp
//! and hfdig_jt9.cpp (the C++ had two copies of the decoder; one here).

const POLY1: u32 = 0xF2D0_5351;
const POLY2: u32 = 0xE461_3C47;

fn parity(x: u32) -> usize {
    (x.count_ones() & 1) as usize
}

/// `nbits` data bits (MSB first per byte) + 31 zero tail bits -> 2 (nbits + 31) coded bits.
pub fn encode(data: &[u8], nbits: usize) -> Vec<u8> {
    let mut reg = 0u32;
    let mut out = Vec::with_capacity(2 * (nbits + 31));
    for i in 0..nbits + 31 {
        let bit = if i < nbits {
            (data[i / 8] >> (7 - i % 8)) & 1
        } else {
            0
        };
        reg = (reg << 1) | u32::from(bit);
        out.push(parity(reg & POLY1) as u8);
        out.push(parity(reg & POLY2) as u8);
    }
    out
}

#[derive(Clone, Copy, Default)]
struct Node {
    enc: u32,
    gamma: i32,
    tm: [i32; 2],
    i: usize,
}

/// Fano decoding of 2 (n_data + 31) soft bits (llr > 0 means 1) into n_data bits (MSB first per byte). None when the
/// cycle budget runs out.
pub fn fano(llr: &[f32], n_data: usize, max_cycles: u64) -> Option<Vec<u8>> {
    let nbits = n_data + 31;
    if llr.len() < 2 * nbits {
        return None;
    }
    let met = |l: f32, bit: usize| -> i32 {
        let x = if bit != 0 { l } else { -l };
        let x = if x.is_finite() {
            x.clamp(-20.0, 20.0)
        } else {
            0.0
        };
        let p = 1.0 / (1.0 + (-x).exp());
        (8.0 * ((2.0 * f64::from(p.max(1e-6))).log2() - 0.5)).round() as i32
    };
    let m: Vec<[i32; 2]> = llr[..2 * nbits]
        .iter()
        .map(|&l| [met(l, 0), met(l, 1)])
        .collect();
    let branch = |k: usize, state: u32| {
        m[2 * k][parity(state & POLY1)] + m[2 * k + 1][parity(state & POLY2)]
    };
    let mut nodes = vec![Node::default(); nbits + 1];
    let fill = |nodes: &mut [Node], k: usize| {
        let s0 = nodes[k].enc;
        let m0 = branch(k, s0);
        if k >= n_data {
            nodes[k].tm = [m0, 0];
            return;
        }
        let m1 = branch(k, s0 | 1);
        if m0 >= m1 {
            nodes[k].tm = [m0, m1];
        } else {
            nodes[k].tm = [m1, m0];
            nodes[k].enc |= 1;
        }
    };
    const DELTA: i32 = 16;
    let mut t = 0i32;
    fill(&mut nodes, 0);
    let mut np = 0usize;
    let mut done = false;
    for _ in 0..max_cycles {
        let n = nodes[np];
        let ng = n.gamma + n.tm[n.i];
        if ng >= t {
            if n.gamma < t + DELTA {
                while ng >= t + DELTA {
                    t += DELTA;
                }
            }
            nodes[np + 1].gamma = ng;
            nodes[np + 1].enc = n.enc << 1;
            np += 1;
            if np == nbits {
                done = true;
                break;
            }
            fill(&mut nodes, np);
            nodes[np].i = 0;
            continue;
        }
        loop {
            if np == 0 || nodes[np - 1].gamma < t {
                t -= DELTA;
                if nodes[np].i != 0 {
                    nodes[np].i = 0;
                    nodes[np].enc ^= 1;
                }
                break;
            }
            np -= 1;
            if np < n_data && nodes[np].i != 1 {
                nodes[np].i += 1;
                nodes[np].enc ^= 1;
                break;
            }
        }
    }
    if !done {
        return None;
    }
    let mut d = vec![0u8; n_data.div_ceil(8)];
    for k in 0..n_data {
        if nodes[k].enc & 1 != 0 {
            d[k / 8] |= 0x80 >> (k % 8);
        }
    }
    Some(d)
}

/// The bit-reversal interleaver of JT9 / JT4: j0[i] = the position of coded bit i after interleaving (206 bits).
pub fn interleave206() -> &'static [usize] {
    use std::sync::OnceLock;
    static T: OnceLock<Vec<usize>> = OnceLock::new();
    T.get_or_init(|| {
        (0..256usize)
            .map(|i| (i as u8).reverse_bits() as usize)
            .filter(|&n| n <= 205)
            .collect()
    })
}

/// The bit-reversal interleaver of WSPR: coded order -> channel order (162 bits).
pub fn wspr_interleave(inp: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8; 162];
    let mut p = 0;
    for j in 0..256usize {
        let r = (j as u8).reverse_bits() as usize;
        if r < 162 && p < 162 {
            out[r] = inp[p];
            p += 1;
        }
    }
    out
}

/// Channel order -> coded order.
pub fn wspr_deinterleave(inp: &[f32]) -> Vec<f32> {
    let mut out = vec![0f32; 162];
    let mut p = 0;
    for j in 0..256usize {
        let r = (j as u8).reverse_bits() as usize;
        if r < 162 && p < 162 {
            out[p] = inp[r];
            p += 1;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fano_decodes_noisy_bits() {
        let data = [0x12u8, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xC0];
        let coded = encode(&data, 50);
        assert_eq!(coded.len(), 162);
        let llr: Vec<f32> = coded
            .iter()
            .enumerate()
            .map(|(i, &b)| {
                let s = if b != 0 { 2.0 } else { -2.0 };
                if i % 9 == 4 { -s * 0.5 } else { s }
            })
            .collect();
        let d = fano(&llr, 50, 100_000).unwrap();
        assert_eq!(d, data);
        assert!(fano(&[], 50, 10).is_none());
        let back = wspr_deinterleave(
            &wspr_interleave(&coded)
                .iter()
                .map(|&v| f32::from(v))
                .collect::<Vec<_>>(),
        );
        assert!(back.iter().zip(&coded).all(|(a, &b)| *a == f32::from(b)));
        assert_eq!(interleave206().len(), 206);
    }
}
