// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Convolutional code, puncturing, interleaving, frame build and decode.

use super::*;

pub(super) const P1: [u8; 61] = [
    1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1,
    1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1,
];
pub(super) const P2: [u8; 12] = [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0];
pub(super) const P3: [u8; 8] = [1, 1, 1, 1, 1, 1, 1, 0];

pub(super) fn parity5(v: u32) -> u8 {
    ((v & 0x1F).count_ones() & 1) as u8
}

/// Convolutional encoding of `inp` (flush included by the caller), punctured with `p`, appended to `out`.
pub(super) fn conv_punct(inp: &[u8], p: &[u8], out: &mut Vec<u8>) {
    let mut sr = 0u32;
    let mut k = 0;
    for &b in inp {
        sr = ((sr << 1) | u32::from(b & 1)) & 0x1F;
        for g in [parity5(sr & 0x19), parity5(sr & 0x17)] {
            if p[k % p.len()] != 0 {
                out.push(g);
            }
            k += 1;
        }
    }
}

pub(super) fn depunct(inp: &[f32], p: &[u8], n_in: usize) -> Vec<f32> {
    let mut out = vec![0.0f32; 2 * n_in];
    let mut j = 0;
    for k in 0..2 * n_in {
        if j >= inp.len() {
            break;
        }
        if p[k % p.len()] != 0 {
            out[k] = inp[j];
            j += 1;
        }
    }
    out
}

pub(super) fn bytes_to_bits(b: &[u8], nbits: usize) -> Vec<u8> {
    (0..nbits)
        .map(|i| (b[i >> 3] >> (7 - (i & 7))) & 1)
        .collect()
}
pub(super) fn bits_to_bytes(bits: &[u8], out: &mut [u8]) {
    out.iter_mut().for_each(|v| *v = 0);
    for (i, &b) in bits.iter().enumerate() {
        if b != 0 && i / 8 < out.len() {
            out[i / 8] |= 0x80 >> (i & 7);
        }
    }
}

pub(super) fn interleave(t3: &[u8]) -> [u8; 368] {
    let mut out = [0u8; 368];
    for i in 0..368.min(t3.len()) {
        out[qpp(i)] = t3[i];
    }
    out
}

pub fn build_lsf(lsf: &[u8; 30]) -> [u8; 368] {
    let mut inp = bytes_to_bits(lsf, 240);
    inp.resize(244, 0);
    let mut t3 = Vec::new();
    conv_punct(&inp, &P1, &mut t3);
    interleave(&t3)
}

pub fn build_stream(lsf: &[u8; 30], cnt: usize, fn_: u16, payload: &[u8; 16]) -> [u8; 368] {
    let mut lich = [0u8; 6];
    lich[..5].copy_from_slice(&lsf[5 * cnt..5 * cnt + 5]);
    lich[5] = ((cnt & 7) << 5) as u8;
    let mut t3 = Vec::new();
    for k in 0..4 {
        let b0 = k * 12;
        let mut d = 0u16;
        for i in 0..12 {
            d = (d << 1) | u16::from((lich[(b0 + i) >> 3] >> (7 - ((b0 + i) & 7))) & 1);
        }
        let cw = golay_encode(d);
        for i in (0..24).rev() {
            t3.push(((cw >> i) & 1) as u8);
        }
    }
    let mut c = [0u8; 18];
    c[0] = (fn_ >> 8) as u8;
    c[1] = fn_ as u8;
    c[2..].copy_from_slice(payload);
    let mut inp = bytes_to_bits(&c, 144);
    inp.resize(148, 0);
    conv_punct(&inp, &P2, &mut t3);
    interleave(&t3)
}

pub fn build_packet(chunk: &[u8; 25], eof: bool, counter: usize) -> [u8; 368] {
    let mut c = [0u8; 26];
    c[..25].copy_from_slice(chunk);
    c[25] = (if eof { 0x80 } else { 0 }) | ((counter & 31) << 2) as u8;
    let mut inp = bytes_to_bits(&c, 206);
    inp.resize(210, 0);
    let mut t3 = Vec::new();
    conv_punct(&inp, &P3, &mut t3);
    interleave(&t3)
}

pub fn sync_symbols(sync: u16) -> [i8; 8] {
    let mut s = [0i8; 8];
    for (i, v) in s.iter_mut().enumerate() {
        *v = dibit_symbol(((sync >> (14 - 2 * i)) & 3) as u8);
    }
    s
}

pub(super) fn dibit_symbol(d: u8) -> i8 {
    match d {
        1 => 3,
        0 => 1,
        2 => -1,
        _ => -3,
    }
}

pub fn frame_symbols(sync: u16, bits: &[u8; 368]) -> [i8; 192] {
    let mut s = [0i8; 192];
    s[..8].copy_from_slice(&sync_symbols(sync));
    for i in 0..184 {
        let b0 = bits[2 * i] ^ rand_bit(2 * i);
        let b1 = bits[2 * i + 1] ^ rand_bit(2 * i + 1);
        s[8 + i] = dibit_symbol((b0 << 1) | b1);
    }
    s
}

/// Soft bits (positive = 1) of the 184 payload symbols (in level units), derandomized and deinterleaved.
pub fn soft_bits(sym: &[f32]) -> [f32; 368] {
    let mut t4 = [0f32; 368];
    for i in 0..184.min(sym.len()) {
        let s = if sym[i].is_finite() {
            sym[i].clamp(-4.0, 4.0)
        } else {
            0.0
        };
        t4[2 * i] = -s;
        t4[2 * i + 1] = s.abs() - 2.0;
    }
    for k in 0..368 {
        if rand_bit(k) != 0 {
            t4[k] = -t4[k];
        }
    }
    let mut soft = [0f32; 368];
    for i in 0..368 {
        soft[i] = t4[qpp(i)];
    }
    soft
}

/// Soft Viterbi of the K=5 code (generators 0x19, 0x17): `s2` holds 2 * n soft values (0 = punctured); returns the bits and the
/// count of received bits that disagree with the re-encoded path.
pub fn viterbi(s2: &[f32], n: usize) -> (Vec<u8>, u32) {
    const NEG: f32 = -1e30;
    let mut pm = [NEG; 16];
    pm[0] = 0.0;
    let mut dec = vec![0u8; n * 16];
    let mut prv = vec![0u8; n * 16];
    for t in 0..n {
        let mut nm = [NEG; 16];
        let a = s2.get(2 * t).copied().unwrap_or(0.0);
        let b = s2.get(2 * t + 1).copied().unwrap_or(0.0);
        for st in 0..16u32 {
            if pm[st as usize] <= NEG {
                continue;
            }
            for u in 0..2u32 {
                let sr = ((st << 1) | u) & 0x1F;
                let g1 = parity5(sr & 0x19);
                let g2 = parity5(sr & 0x17);
                let m =
                    pm[st as usize] + if g1 != 0 { a } else { -a } + if g2 != 0 { b } else { -b };
                let ns = (sr & 15) as usize;
                if m > nm[ns] {
                    nm[ns] = m;
                    dec[t * 16 + ns] = u as u8;
                    prv[t * 16 + ns] = st as u8;
                }
            }
        }
        pm = nm;
    }
    let mut out = vec![0u8; n];
    let mut st = 0usize;
    for t in (0..n).rev() {
        out[t] = dec[t * 16 + st];
        st = prv[t * 16 + st] as usize;
    }
    let mut sr = 0u32;
    let mut bad = 0;
    for t in 0..n {
        sr = ((sr << 1) | u32::from(out[t])) & 0x1F;
        let (g1, g2) = (parity5(sr & 0x19), parity5(sr & 0x17));
        let a = s2.get(2 * t).copied().unwrap_or(0.0);
        let b = s2.get(2 * t + 1).copied().unwrap_or(0.0);
        if a != 0.0 && (a > 0.0) != (g1 == 1) {
            bad += 1;
        }
        if b != 0.0 && (b > 0.0) != (g2 == 1) {
            bad += 1;
        }
    }
    (out, bad)
}

/// (LSF bytes, CRC ok, corrected bits).
pub fn decode_lsf(soft: &[f32; 368]) -> ([u8; 30], bool, u32) {
    let d = depunct(soft, &P1, 244);
    let (out, corr) = viterbi(&d, 244);
    let mut l = [0u8; 30];
    bits_to_bytes(&out[..240], &mut l);
    (l, crc16(&l) == 0, corr)
}

pub struct StreamFrame {
    pub lich: [u8; 6],
    pub lich_ok: bool,
    pub golay_errs: u32,
    pub fn_: u16,
    pub payload: [u8; 16],
    pub corrected: u32,
}

pub fn decode_stream(soft: &[f32; 368]) -> StreamFrame {
    let mut ok = true;
    let mut errs = 0;
    let mut lb = [0u8; 48];
    for k in 0..4 {
        let mut cw = 0u32;
        for i in 0..24 {
            cw = (cw << 1) | u32::from(soft[k * 24 + i] > 0.0);
        }
        let (d, e) = match golay_decode(cw) {
            Some(x) => x,
            None => {
                ok = false;
                ((cw >> 12) as u16, 4)
            }
        };
        errs += e;
        for i in 0..12 {
            lb[k * 12 + i] = ((d >> (11 - i)) & 1) as u8;
        }
    }
    let mut lich = [0u8; 6];
    bits_to_bytes(&lb, &mut lich);
    let d = depunct(&soft[96..], &P2, 148);
    let (out, corr) = viterbi(&d, 148);
    let mut c = [0u8; 18];
    bits_to_bytes(&out[..144], &mut c);
    let mut payload = [0u8; 16];
    payload.copy_from_slice(&c[2..]);
    StreamFrame {
        lich,
        lich_ok: ok,
        golay_errs: errs,
        fn_: (u16::from(c[0]) << 8) | u16::from(c[1]),
        payload,
        corrected: corr,
    }
}

/// (chunk, eof, counter, corrected bits).
pub fn decode_packet(soft: &[f32; 368]) -> ([u8; 25], bool, usize, u32) {
    let d = depunct(soft, &P3, 210);
    let (out, corr) = viterbi(&d, 210);
    let mut c = [0u8; 26];
    bits_to_bytes(&out[..206], &mut c);
    let mut ch = [0u8; 25];
    ch.copy_from_slice(&c[..25]);
    (ch, c[25] & 0x80 != 0, ((c[25] >> 2) & 31) as usize, corr)
}

/// BERT frame: the corrected bit count only (the 197 PRBS bits are not checked).
pub fn decode_bert(soft: &[f32; 368]) -> u32 {
    let d = depunct(soft, &P2, 201);
    viterbi(&d, 201).1
}
