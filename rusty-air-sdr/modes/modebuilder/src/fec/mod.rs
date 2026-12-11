// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! FEC: repetition, positional Hamming (and the extended codes), convolutional codes with a
//! hard-decision Viterbi decoder, and Reed-Solomon over GF(2^m) for any field polynomial, first root
//! and root spacing (Berlekamp-Massey, Chien, Forney). Port of core/src/modebuilder/fec.cpp.

use crate::def::{Definition, Fec};

fn parity(v: u32) -> u8 {
    (v.count_ones() & 1) as u8
}

fn ham_base(d: &Definition) -> usize {
    if d.ham_extended { d.ham_n - 1 } else { d.ham_n }
}

fn ham_encode_word(d: &Definition, data: &[u8], out: &mut Vec<u8>) {
    let n0 = ham_base(d);
    let mut c = vec![0u8; n0 + 1];
    let mut di = 0;
    for (i, ci) in c.iter_mut().enumerate().skip(1) {
        if i & (i - 1) != 0 {
            *ci = data[di] & 1;
            di += 1;
        }
    }
    let mut p = 1;
    while p <= n0 {
        let mut x = 0;
        for (i, &ci) in c.iter().enumerate().skip(1) {
            if i & p != 0 && i != p {
                x ^= ci;
            }
        }
        c[p] = x;
        p <<= 1;
    }
    let start = out.len();
    out.extend_from_slice(&c[1..]);
    if d.ham_extended {
        let x = out[start..].iter().fold(0, |a, b| a ^ b);
        out.push(x);
    }
}

/// false: two errors seen (extended code).
fn ham_decode_word(d: &Definition, w: &mut [u8], data: &mut [u8], corrected: &mut usize) -> bool {
    let n0 = ham_base(d);
    let mut syn = 0usize;
    for i in 1..=n0 {
        if w[i - 1] & 1 != 0 {
            syn ^= i;
        }
    }
    let overall = w.iter().fold(0, |a, b| a ^ (b & 1));
    let mut ok = true;
    if d.ham_extended {
        if syn != 0 && overall != 0 {
            if syn <= n0 {
                w[syn - 1] ^= 1;
            }
            *corrected += 1;
        } else if syn != 0 {
            ok = false;
        } else if overall != 0 {
            *corrected += 1;
        }
    } else if syn != 0 && syn <= n0 {
        w[syn - 1] ^= 1;
        *corrected += 1;
    }
    let mut di = 0;
    for i in 1..=n0 {
        if i & (i - 1) != 0 {
            data[di] = w[i - 1];
            di += 1;
        }
    }
    ok
}

fn conv_encode(d: &Definition, inp: &[u8]) -> Vec<u8> {
    let k = d.conv_k;
    let mut reg = 0u32;
    let mut o = Vec::with_capacity((inp.len() + k as usize) * d.conv_polys.len());
    let mut step = |b: u8, o: &mut Vec<u8>| {
        reg = (reg >> 1) | (u32::from(b & 1) << (k - 1));
        for &g in &d.conv_polys {
            o.push(parity(reg & g));
        }
    };
    for &b in inp {
        step(b, &mut o);
    }
    if d.conv_tail {
        for _ in 0..k - 1 {
            step(0, &mut o);
        }
    }
    o
}

/// Hard-decision Viterbi; returns the inputs (data and tail).
fn viterbi(d: &Definition, coded: &[u8], steps: usize) -> Vec<u8> {
    let k = d.conv_k;
    let np = d.conv_polys.len();
    let s = 1usize << (k - 1);
    let smask = s - 1;
    let out_bits: Vec<u8> = (0..1u32 << k)
        .map(|reg| {
            d.conv_polys
                .iter()
                .fold(0u8, |v, &g| (v << 1) | parity(reg & g))
        })
        .collect();
    let words = s.div_ceil(64);
    let mut dec = vec![0u64; steps * words];
    let big = 1 << 28;
    let mut pm = vec![big; s];
    let mut nm = vec![0i32; s];
    pm[0] = 0;
    for t in 0..steps {
        let mut rx = 0u8;
        for j in 0..np {
            rx = (rx << 1) | coded.get(t * np + j).map_or(0, |b| b & 1);
        }
        for ns in 0..s {
            let b = ns >> (k - 2);
            let s0 = (ns << 1) & smask;
            let s1 = s0 | 1;
            let r0 = s0 | (b << (k - 1));
            let r1 = s1 | (b << (k - 1));
            let m0 = pm[s0] + (out_bits[r0] ^ rx).count_ones() as i32;
            let m1 = pm[s1] + (out_bits[r1] ^ rx).count_ones() as i32;
            if m1 < m0 {
                nm[ns] = m1;
                dec[t * words + (ns >> 6)] |= 1u64 << (ns & 63);
            } else {
                nm[ns] = m0;
            }
        }
        std::mem::swap(&mut pm, &mut nm);
    }
    let mut st = 0usize;
    if !d.conv_tail {
        let mut best = big;
        for (i, &m) in pm.iter().enumerate() {
            if m < best {
                best = m;
                st = i;
            }
        }
    }
    let mut inp = vec![0u8; steps];
    for t in (0..steps).rev() {
        inp[t] = (st >> (k - 2)) as u8;
        let x = ((dec[t * words + (st >> 6)] >> (st & 63)) & 1) as usize;
        st = ((st << 1) & smask) | x;
    }
    inp
}

pub fn coded_bits(d: &Definition, data_bits: usize) -> usize {
    match d.fec {
        Fec::None => data_bits,
        Fec::Repetition => data_bits * d.rep_n,
        Fec::Hamming => data_bits.div_ceil(d.ham_k) * d.ham_n,
        Fec::Convolutional => {
            (data_bits
                + if d.conv_tail {
                    d.conv_k as usize - 1
                } else {
                    0
                })
                * d.conv_polys.len()
        }
        Fec::ReedSolomon => {
            let m = d.rs_m as usize;
            let syms = data_bits.div_ceil(m);
            let blocks = syms.div_ceil(d.rs_k.max(1));
            (syms + blocks * (d.rs_n - d.rs_k)) * m
        }
    }
}

pub fn encode(d: &Definition, inp: &[u8]) -> Vec<u8> {
    match d.fec {
        Fec::None => inp.to_vec(),
        Fec::Repetition => inp
            .iter()
            .flat_map(|&b| std::iter::repeat_n(b & 1, d.rep_n))
            .collect(),
        Fec::Hamming => {
            let mut o = Vec::new();
            let mut blk = vec![0u8; d.ham_k];
            for ch in inp.chunks(d.ham_k) {
                blk.fill(0);
                blk[..ch.len()].copy_from_slice(ch);
                ham_encode_word(d, &blk, &mut o);
            }
            o
        }
        Fec::Convolutional => conv_encode(d, inp),
        Fec::ReedSolomon => {
            let rs = ReedSolomon::new(d.rs_m, d.rs_poly, d.rs_n, d.rs_k, d.rs_fcr, d.rs_prim);
            let m = d.rs_m as usize;
            let syms: Vec<u32> = inp
                .chunks(m)
                .map(|ch| {
                    (0..m).fold(0u32, |v, i| {
                        (v << 1) | u32::from(ch.get(i).copied().unwrap_or(0) & 1)
                    })
                })
                .collect();
            let mut o = Vec::new();
            for blk in syms.chunks(d.rs_k.max(1)) {
                for v in rs.encode(blk) {
                    for b in (0..m).rev() {
                        o.push(((v >> b) & 1) as u8);
                    }
                }
            }
            o
        }
    }
}

/// Coded -> `data_bits` data bits. Returns (bits, corrected, ok); ok is false when a code word
/// could not be corrected.
pub fn decode(d: &Definition, coded: &[u8], data_bits: usize) -> (Vec<u8>, usize, bool) {
    let bit = |i: usize| coded.get(i).map_or(0, |b| b & 1);
    let mut out = vec![0u8; data_bits];
    let mut corrected = 0usize;
    match d.fec {
        Fec::None => {
            for (i, o) in out.iter_mut().enumerate() {
                *o = bit(i);
            }
            (out, 0, true)
        }
        Fec::Repetition => {
            for (i, o) in out.iter_mut().enumerate() {
                let ones: usize = (0..d.rep_n)
                    .map(|k| usize::from(bit(i * d.rep_n + k)))
                    .sum();
                *o = u8::from(ones * 2 > d.rep_n);
                corrected += if *o != 0 { d.rep_n - ones } else { ones };
            }
            (out, corrected, true)
        }
        Fec::Hamming => {
            let mut ok = true;
            let mut w = vec![0u8; d.ham_n];
            let mut data = vec![0u8; d.ham_k];
            let mut o = 0;
            let mut cw = 0;
            while o < data_bits {
                for (k, wk) in w.iter_mut().enumerate() {
                    *wk = bit(cw * d.ham_n + k);
                }
                ok &= ham_decode_word(d, &mut w, &mut data, &mut corrected);
                for &b in &data {
                    if o < data_bits {
                        out[o] = b;
                        o += 1;
                    }
                }
                cw += 1;
            }
            (out, corrected, ok)
        }
        Fec::Convolutional => {
            let steps = data_bits
                + if d.conv_tail {
                    d.conv_k as usize - 1
                } else {
                    0
                };
            let inp = viterbi(d, coded, steps);
            out.copy_from_slice(&inp[..data_bits]);
            let re = conv_encode(d, if d.conv_tail { &inp[..data_bits] } else { &inp });
            corrected = re
                .iter()
                .zip(coded)
                .filter(|(a, b)| (*a ^ *b) & 1 != 0)
                .count();
            (out, corrected, true)
        }
        Fec::ReedSolomon => {
            let rs = ReedSolomon::new(d.rs_m, d.rs_poly, d.rs_n, d.rs_k, d.rs_fcr, d.rs_prim);
            let m = d.rs_m as usize;
            let syms = data_bits.div_ceil(m);
            let k = d.rs_k.max(1);
            let nk = d.rs_n - d.rs_k;
            let (mut cpos, mut o) = (0usize, 0usize);
            let mut ok = true;
            let mut s = 0;
            while s < syms {
                let len = k.min(syms - s) + nk;
                let mut cw: Vec<u32> = (0..len)
                    .map(|_| {
                        let mut v = 0u32;
                        for _ in 0..m {
                            v = (v << 1) | u32::from(bit(cpos));
                            cpos += 1;
                        }
                        v
                    })
                    .collect();
                match rs.decode(&mut cw) {
                    Some(r) => corrected += r,
                    None => ok = false,
                }
                for &v in &cw[..len - nk] {
                    for b in (0..m).rev() {
                        if o < data_bits {
                            out[o] = ((v >> b) & 1) as u8;
                            o += 1;
                        }
                    }
                }
                s += k;
            }
            (out, corrected, ok)
        }
    }
}

mod rs;
#[cfg(test)]
mod tests;

pub use rs::ReedSolomon;
