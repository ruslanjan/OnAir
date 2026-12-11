// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The rate 1/4 K = 7 convolutional code of the beacon: encoder and soft Viterbi decoder.

use super::*;

fn parity(x: u32) -> u32 {
    x.count_ones() & 1
}

pub fn conv_encode(bits: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(4 * (bits.len() + K - 1));
    let mut st = 0u32;
    for i in 0..bits.len() + K - 1 {
        let u = u32::from(bits.get(i).copied().unwrap_or(0) & 1);
        let reg = (u << 6) | st;
        for g in CODE_G {
            out.push(parity(reg & g) as u8);
        }
        st = reg >> 1;
    }
    out
}

/// Soft Viterbi (4 values a step, positive = bit 0). With `n_info + 6` steps the tail ends in state 0, with fewer the best end state.
pub fn viterbi(soft: &[f32], steps: usize, n_info: usize) -> Vec<u8> {
    let steps = steps.min(soft.len() / 4);
    let mut sign = [[[0f32; 4]; 64]; 2];
    for ns in 0..64u32 {
        for b in 0..2u32 {
            let ps = ((ns << 1) & 63) | b;
            let reg = ((ns >> 5) << 6) | ps;
            for (g, poly) in CODE_G.iter().enumerate() {
                sign[b as usize][ns as usize][g] = 1.0 - 2.0 * parity(reg & poly) as f32;
            }
        }
    }
    let mut pm = [-1e30f32; 64];
    pm[0] = 0.0;
    let mut tb = vec![0u8; steps * 64];
    for t in 0..steps {
        let s = &soft[4 * t..4 * t + 4];
        let mut npm = [0f32; 64];
        for ns in 0..64 {
            let (a, b) = (&sign[0][ns], &sign[1][ns]);
            let m0 = pm[(ns << 1) & 63] + a[0] * s[0] + a[1] * s[1] + a[2] * s[2] + a[3] * s[3];
            let m1 =
                pm[((ns << 1) & 63) | 1] + b[0] * s[0] + b[1] * s[1] + b[2] * s[2] + b[3] * s[3];
            let sel = m1 > m0;
            tb[t * 64 + ns] = u8::from(sel);
            npm[ns] = if sel { m1 } else { m0 };
        }
        pm = npm;
    }
    let mut ns = 0usize;
    if steps < n_info + K - 1 {
        let mut best = -1e37f32;
        for (s, &v) in pm.iter().enumerate() {
            if v > best {
                best = v;
                ns = s;
            }
        }
    }
    let mut bits = vec![0u8; steps];
    for t in (0..steps).rev() {
        bits[t] = (ns >> 5) as u8;
        ns = ((ns << 1) & 63) | usize::from(tb[t * 64 + ns]);
    }
    bits.truncate(n_info.min(steps));
    bits
}
