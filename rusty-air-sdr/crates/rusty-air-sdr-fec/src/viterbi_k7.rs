// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Soft Viterbi decoder of the K = 7 (171, 133 octal) code, written so that the compiler vectorises the 32
//! butterflies of a step: path metrics are `i16` with wrapping arithmetic (the spread of the 64 metrics stays far
//! below 2^15, so comparisons of differences are exact) and the decisions of a step are kept as bytes.
//! Same conventions as `rusty_air_sdr_fec::viterbi` (positive soft value = bit 0, punctured positions are 0, decisions bit
//! `s` = the predecessor's low bit for state `s`), which it replaces on platforms without the NEON kernel.

const fn sig(j: usize, poly: u32) -> i16 {
    if ((2 * j) as u32 & poly).count_ones() & 1 == 1 {
        -1
    } else {
        1
    }
}

const SX: [i16; 32] = {
    let mut t = [0i16; 32];
    let mut j = 0;
    while j < 32 {
        t[j] = sig(j, 0x79);
        j += 1;
    }
    t
};
const SY: [i16; 32] = {
    let mut t = [0i16; 32];
    let mut j = 0;
    while j < 32 {
        t[j] = sig(j, 0x5B);
        j += 1;
    }
    t
};

#[inline(always)]
fn step(n: &[i16; 64], a: i16, b: i16, nn: &mut [i16; 64], d: &mut [u8; 64]) {
    let mut ev = [0i16; 32];
    let mut od = [0i16; 32];
    for j in 0..32 {
        ev[j] = n[2 * j];
        od[j] = n[2 * j + 1];
    }
    let mut lo = [0i16; 32];
    let mut hi = [0i16; 32];
    for j in 0..32 {
        let m = SX[j].wrapping_mul(a).wrapping_add(SY[j].wrapping_mul(b));
        let p0 = ev[j].wrapping_add(m);
        let p1 = od[j].wrapping_sub(m);
        let r0 = ev[j].wrapping_sub(m);
        let r1 = od[j].wrapping_add(m);
        let c0 = p1.wrapping_sub(p0) > 0;
        let c1 = r1.wrapping_sub(r0) > 0;
        lo[j] = if c0 { p1 } else { p0 };
        hi[j] = if c1 { r1 } else { r0 };
        d[j] = c0 as u8;
        d[j + 32] = c1 as u8;
    }
    nn[..32].copy_from_slice(&lo);
    nn[32..].copy_from_slice(&hi);
}

/// Decodes `soft.len() / 2` steps into `bits` (one per step) with the trace-back from the best final state; `dec`
/// is a work buffer. Returns the best path metric.
pub fn decode(soft: &[i8], bits: &mut [u8], dec: &mut Vec<[u8; 64]>) -> i64 {
    let steps = (soft.len() / 2).min(bits.len());
    dec.clear();
    dec.resize(steps, [0; 64]);
    let mut n = [0i16; 64];
    let mut nn = [0i16; 64];
    let mut off = 0i64;
    for t in 0..steps {
        let a = soft[2 * t] as i16;
        let b = soft[2 * t + 1] as i16;
        step(&n, a, b, &mut nn, &mut dec[t]);
        let r = nn[0];
        for (x, y) in n.iter_mut().zip(nn.iter()) {
            *x = y.wrapping_sub(r);
        }
        off += r as i64;
    }
    let mut state = 0usize;
    for s in 1..64 {
        if n[s] > n[state] {
            state = s;
        }
    }
    let best = off + n[state] as i64;
    for t in (0..steps).rev() {
        bits[t] = (state >> 5) as u8;
        let b = dec[t][state] as usize;
        state = ((state & 31) << 1) | b;
    }
    best
}
