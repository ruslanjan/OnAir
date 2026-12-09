// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Q65 (A .. E, T/R 15 / 30 / 60 / 120 / 300 s): 85 symbols, 65-FSK (tone 0 sync at 22 symbols, tones 1 .. 64 data), the 77-bit
//! message (12 six-bit symbols and 5 bits) and a CRC-12 through the Q-ary repeat-accumulate code (15,65) over GF(64) of Nico
//! Palermo, IV3NWV (two CRC symbols punctured): 63 channel symbols, decoded by belief propagation over GF(64) with the Bessel
//! metric of the tone energies. Decoder: audio resampled so that a symbol is a power of two samples -> spectrogram -> sync
//! tone over frequency and time -> fine fit (and drift) -> the 64 tone energies of every symbol (also smeared over the
//! neighbouring bins, for spread signals) -> BP -> CRC and likelihood; decoded signals are subtracted and the search repeated.
//! Port of core/src/hfdig/hfdig_q65.cpp (after WSJT-X lib/qra/q65/*.c, genq65.f90, q65_decode.f90, K1JT / IV3NWV, GPL-3).

use crate::common::{AUDIO_RATE, DecState, FtxDecode, Slot};
use crate::dsp::{self, Cand};
use crate::tables::*;
use std::collections::HashSet;

const ISYNC: [usize; 22] = [
    1, 9, 12, 13, 15, 22, 23, 26, 27, 33, 35, 38, 46, 50, 55, 60, 62, 66, 69, 74, 76, 85,
];
const M: usize = 64;
// the code qra15_65_64_irr_e23
const K: usize = 15;
const NC: usize = 50;
const V: usize = 65;
const C: usize = 116;
const NMSG: usize = 216;
const MAXVDEG: usize = 5;
const MAXCDEG: usize = 3;

fn nsps_of(period: f64) -> usize {
    let i = crate::wave::Q65_PERIODS
        .iter()
        .position(|p| (p - period).abs() < 0.5)
        .unwrap_or(2);
    crate::wave::Q65_NSPS[i]
}

fn sym_len(baud: f64) -> usize {
    1usize << (10000.0 / baud).log2().round() as u32
}

fn crc12(x: &[usize]) -> [usize; 2] {
    let mut sr = 0usize;
    for &v in x {
        let mut t = v;
        for _ in 0..6 {
            if (t ^ sr) & 1 != 0 {
                sr = (sr >> 1) ^ 0xF01;
            } else {
                sr >>= 1;
            }
            t >>= 1;
        }
    }
    [sr & 0x3F, sr >> 6]
}

fn qra_encode(x: &[usize; K]) -> [usize; 65] {
    let mut y = [0usize; 65];
    y[..K].copy_from_slice(x);
    let mut chk = 0usize;
    for k in 0..NC {
        let t = x[Q65_ACC_INPUT_IDX[k] as usize];
        if t != 0 {
            let e = (Q65_LOG[t] as usize + Q65_ACC_INPUT_WLOG[k] as usize) % (M - 1);
            chk ^= Q65_EXP[e] as usize;
        }
        y[K + k] = chk;
    }
    y
}

/// 13 six-bit message symbols -> the 63 channel symbols (CRC-12 added, the two CRC symbols punctured).
pub fn encode(msg13: &[usize; 13]) -> [usize; 63] {
    let mut x = [0usize; K];
    x[..13].copy_from_slice(msg13);
    let c = crc12(&x[..13]);
    x[13] = c[0];
    x[14] = c[1];
    let y = qra_encode(&x);
    let mut cw = [0usize; 63];
    cw[..13].copy_from_slice(&y[..13]);
    cw[13..].copy_from_slice(&y[15..65]);
    cw
}

fn fwht64(x: &mut [f32]) {
    let mut len = 1;
    while len < 64 {
        let mut i = 0;
        while i < 64 {
            for j in i..i + len {
                let (a, b) = (x[j], x[j + len]);
                x[j] = a + b;
                x[j + len] = a - b;
            }
            i += 2 * len;
        }
        len <<= 1;
    }
}

fn pd_norm(p: &mut [f32]) {
    let t: f32 = p.iter().sum();
    if !(t > 0.0) || !t.is_finite() {
        p.fill(1.0 / M as f32);
        return;
    }
    let r = 1.0 / t;
    for v in p {
        *v *= r;
    }
}

fn qra_extrinsic(pex: &mut [f32], pix: &[f32], maxiter: usize) -> bool {
    let mut v2c = vec![0f32; NMSG * M];
    let mut c2v = vec![0f32; NMSG * M];
    let mut msgout = [0f32; M];
    c2v[..M * V].copy_from_slice(&pix[..M * V]);
    for nv in 0..V {
        let ndeg = Q65_VDEG[nv] as usize;
        for k in 1..ndeg {
            let idx = Q65_V2CMIDX[nv * MAXVDEG + k] as usize;
            v2c[idx * M..(idx + 1) * M].copy_from_slice(&pix[nv * M..(nv + 1) * M]);
        }
    }
    let mut ok = false;
    for _ in 0..maxiter {
        for nc in V..C {
            let ndeg = Q65_CDEG[nc] as usize;
            if ndeg == 1 {
                return false;
            }
            let base = nc * MAXCDEG;
            for k in 0..ndeg {
                let idx = Q65_C2VMIDX[base + k] as usize;
                fwht64(&mut v2c[idx * M..(idx + 1) * M]);
            }
            for k in 0..ndeg {
                msgout.fill(1.0 / M as f32);
                for kk in 0..ndeg {
                    if kk != k {
                        let s = Q65_C2VMIDX[base + kk] as usize * M;
                        for i in 0..M {
                            msgout[i] *= v2c[s + i];
                        }
                    }
                }
                msgout[0] += 1e-7;
                fwht64(&mut msgout);
                let imsg = Q65_C2VMIDX[base + k] as usize;
                let w = Q65_MSGW[imsg] as usize;
                let dst = &mut c2v[imsg * M..(imsg + 1) * M];
                if w == 0 {
                    dst.copy_from_slice(&msgout);
                } else {
                    for i in 0..M {
                        dst[Q65_PMAT[w * M + i] as usize] = msgout[i];
                    }
                }
            }
        }
        for nv in 0..V {
            let ndeg = Q65_VDEG[nv] as usize;
            let base = nv * MAXVDEG;
            for k in 0..ndeg {
                msgout.fill(1.0 / M as f32);
                for kk in 0..ndeg {
                    if kk != k {
                        let s = Q65_V2CMIDX[base + kk] as usize * M;
                        for i in 0..M {
                            msgout[i] *= c2v[s + i];
                        }
                    }
                }
                pd_norm(&mut msgout);
                let imsg = Q65_V2CMIDX[base + k] as usize;
                let w = Q65_MSGW[imsg] as usize;
                let dst = &mut v2c[imsg * M..(imsg + 1) * M];
                if w == 0 {
                    dst.copy_from_slice(&msgout);
                } else {
                    for i in 0..M {
                        dst[i] = msgout[Q65_PMAT[w * M + i] as usize];
                    }
                }
            }
        }
        let totex: f32 = (0..V)
            .map(|nv| {
                v2c[nv * M..(nv + 1) * M]
                    .iter()
                    .fold(0f32, |a, &b| a.max(b))
            })
            .sum();
        if totex > V as f32 - 0.01 {
            ok = true;
            break;
        }
    }
    pex.copy_from_slice(&v2c[..M * V]);
    ok
}

/// Energies of the 64 tones of the 63 symbols -> the 13 message symbols (CRC-12 and likelihood checked).
pub fn decode_energies(e: &[f32]) -> Option<[usize; 13]> {
    let es_no = (6.0 * (13.0 / 63.0) * 10f64.powf(0.28)) as f32;
    let mut pix = vec![0f32; 63 * M];
    let mut rsum = 0f64;
    for i in 0..63 * M {
        let v = if e[i].is_finite() { e[i].max(0.0) } else { 0.0 };
        rsum += f64::from(v);
        pix[i] = v.sqrt();
    }
    rsum /= (63 * M) as f64;
    let sigma = (rsum / (1.0 + f64::from(es_no) / M as f64) / 2.0).sqrt() as f32;
    if !(sigma > 0.0) {
        return None;
    }
    let cm = (2.0 * es_no).sqrt() / sigma;
    for k in 0..63 {
        let r = &mut pix[k * M..(k + 1) * M];
        for v in r.iter_mut() {
            let x = *v * cm;
            let xsq = x * x;
            let x = (xsq * (x + 0.039) / (xsq * 0.9931 + x * 2.6936 + 0.5185)).min(80.0);
            *v = x.exp();
        }
        pd_norm(r);
    }
    let mut ix = vec![0f32; 65 * M];
    ix[..13 * M].copy_from_slice(&pix[..13 * M]);
    for v in &mut ix[13 * M..15 * M] {
        *v = 1.0 / M as f32;
    }
    ix[15 * M..].copy_from_slice(&pix[13 * M..]);
    let mut ex = vec![0f32; 65 * M];
    if !qra_extrinsic(&mut ex, &ix, 100) {
        return None;
    }
    let mut x = [0usize; K];
    for k in 0..K {
        let mut mx = -1f32;
        for i in 0..M {
            let r = ex[k * M + i] * ix[k * M + i];
            if r >= mx {
                mx = r;
                x[k] = i;
            }
        }
    }
    let c = crc12(&x[..13]);
    if c[0] != x[13] || c[1] != x[14] {
        return None;
    }
    let mut msg = [0usize; 13];
    msg.copy_from_slice(&x[..13]);
    let cw = encode(&msg);
    let t: f64 = (0..63)
        .map(|k| f64::from(pix[k * M + cw[k]].max(1e-36)).ln())
        .sum();
    if t < -260.0 {
        return None;
    }
    Some(msg)
}

/// 85 tones: 0 sync, 1 + symbol data.
pub fn tones(msg: &str) -> Option<Vec<u8>> {
    let b = crate::msg77::pack77(msg)?;
    let mut d = [0usize; 13];
    for i in 0..12 {
        d[i] = (0..6).fold(0, |v, k| v * 2 + usize::from(b[i * 6 + k]));
    }
    d[12] = 2 * (0..5).fold(0, |v, k| v * 2 + usize::from(b[72 + k]));
    let cw = encode(&d);
    let mut t = vec![0u8; 85];
    let (mut j, mut k) = (0, 0);
    for i in 1..=85 {
        if j < 22 && i == ISYNC[j] {
            j += 1;
        } else {
            t[i - 1] = cw[k] as u8 + 1;
            k += 1;
        }
    }
    Some(t)
}

struct Q65<'a> {
    s: &'a Slot,
    mult: i64,
    n: usize,
    baud: f64,
    r: f64,
    t0: f64,
}

/// Decodes one slot of Q65 (s.sub: 0 A .. 4 E, s.period).
pub fn decode(s: &Slot, st: &mut DecState) -> Vec<FtxDecode> {
    let nsps = nsps_of(s.period);
    let baud = 12000.0 / nsps as f64;
    let n = sym_len(baud);
    let q = Q65 {
        s,
        mult: 1 << s.sub.min(4),
        n,
        baud,
        r: baud * n as f64,
        t0: if s.period < 20.0 { 0.5 } else { 1.0 },
    };
    q.run(st)
}

mod q65_impl;
