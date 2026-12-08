// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! JT9 (A): 85 symbols of 6912 / 12000 s, 9-FSK (tone 0 sync at 16 symbols, tones 1 .. 8 data = 3 bits, Gray code), spacing
//! 1.736 Hz, 60 s periods; 72-bit messages + 31 tail bits, the K = 32 r = 1/2 convolutional code (206 bits), bit-reversal
//! interleaving, Fano decoding of soft bits. Decoder: a spectrogram at 7111.1 Hz (a symbol is 4096 samples), the sync pattern
//! over frequency and time, a fine fit (and Doppler drift), soft bits from the eight tone energies, Fano, a check of the
//! decoded codeword against the soft bits. Port of core/src/hfdig/hfdig_jt9.cpp (after WSJT-X lib/gen9.f90, jt9sync.f90,
//! interleave9.f90, jt9fano.f90, K1JT et al., GPL-3).

use crate::common::{AUDIO_RATE, FtxDecode, Slot};
use crate::dsp::{self, Cand, igray_inv, log_i0};
use std::collections::HashSet;

const SYNC: [u8; 85] = [
    1, 1, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    1, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0,
    0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 1,
];
const BAUD: f64 = 12000.0 / 6912.0;
const RATE: f64 = 4096.0 * BAUD;
const N: usize = 4096;
const HOP: usize = 1024;

/// The 72 message bits (MSB first per byte) of a JT72 message.
pub fn msg_bytes(msg: &str) -> [u8; 9] {
    let sym = crate::jt72::pack(msg);
    let mut bytes = [0u8; 9];
    for i in 0..72 {
        if (sym[i / 6] >> (5 - i % 6)) & 1 != 0 {
            bytes[i / 8] |= 0x80 >> (i % 8);
        }
    }
    bytes
}

/// The 72 decoded bits -> 12 six-bit symbols.
pub fn bytes_to_sym(data: &[u8]) -> [u8; 12] {
    let mut sym = [0u8; 12];
    for (i, s) in sym.iter_mut().enumerate() {
        let mut v = 0;
        for b in 0..6 {
            let k = i * 6 + b;
            v = v * 2 + ((data[k / 8] >> (7 - k % 8)) & 1);
        }
        *s = v;
    }
    sym
}

/// 85 tones 0 .. 8 (0 = sync).
pub fn tones(msg: &str) -> Option<Vec<u8>> {
    if msg.trim().is_empty() {
        return None;
    }
    let coded = crate::conv::encode(&msg_bytes(msg), 72);
    let j0 = crate::conv::interleave206();
    let mut scr = [0u8; 207];
    for i in 0..206 {
        scr[j0[i]] = coded[i];
    }
    let mut t = vec![0u8; 85];
    let mut j = 0;
    for i in 0..85 {
        if SYNC[i] != 0 {
            continue;
        }
        let s = scr[3 * j] * 4 + scr[3 * j + 1] * 2 + scr[3 * j + 2];
        t[i] = (s ^ (s >> 1)) + 1;
        j += 1;
    }
    Some(t)
}

/// Decodes one slot of JT9.
pub fn decode(s: &Slot) -> Vec<FtxDecode> {
    let mut res = Vec::new();
    let y = dsp::resample(&s.x, AUDIO_RATE, RATE);
    let t0 = 1.0;
    let df = RATE / N as f64;
    let bin_lo = ((s.f_lo / df).floor() as i64).max(2);
    let f_max_bin = (s.f_hi / df).ceil() as i64;
    let bin_hi = (N as i64 / 2 - 2).min(f_max_bin + 12);
    let sg = dsp::spectrogram(&y, N, HOP, bin_lo, bin_hi, false);
    if sg.frames < 4 * 84 + 1 {
        return res;
    }
    let lag_lo = ((t0 + s.dt_min - s.x0) * RATE / HOP as f64)
        .floor()
        .max(0.0) as usize;
    let lag_hi = ((t0 + s.dt_max - s.x0) * RATE / HOP as f64)
        .ceil()
        .min((sg.frames - 1 - 4 * 84) as f64);
    if lag_hi < lag_lo as f64 {
        return res;
    }
    let st: Vec<i8> = SYNC.iter().map(|&v| if v != 0 { 0 } else { -1 }).collect();
    let nb = (sg.n_bins as i64).min(f_max_bin - bin_lo + 1).max(0) as usize;
    let cands = dsp::sync_scan(&sg, &st, 1, 4, lag_lo, lag_hi as usize, nb, 1.0, 24, 3);
    let mut seen = HashSet::new();
    for c in cands {
        if let Some(d) = try_candidate(&y, s, &c, t0, df, &st)
            && seen.insert(d.msg.clone())
        {
            res.push(d);
        }
    }
    res
}

fn try_candidate(y: &[f32], s: &Slot, c: &Cand, t0: f64, df: f64, st: &[i8]) -> Option<FtxDecode> {
    let mut bs = (c.lag * HOP) as i64;
    let mut bf = c.bin as f64 * df;
    dsp::fine_fit(y, RATE, N, st, df, &mut bs, &mut bf, df);
    let eps = dsp::drift_search(y, RATE, N, st, df, bs, &mut bf, df);
    let yw;
    let yy: &[f32] = if eps != 0.0 {
        yw = dsp::warp_drift(y, eps, bs as f64 + 0.5 * 85.0 * N as f64, RATE);
        dsp::fine_fit(&yw, RATE, N, st, df, &mut bs, &mut bf, df);
        &yw
    } else {
        y
    };
    let b0 = (bf / df).round() as i64;
    let shift = bf - b0 as f64 * df;
    let mut pw = vec![[0f32; 12]; 85];
    for (i, p) in pw.iter_mut().enumerate() {
        dsp::symbol_powers(yy, RATE, bs + (i * N) as i64, N, shift, b0 - 2, p);
    }
    let (mut es, mut nn, mut ns) = (0f64, 0f64, 0usize);
    for i in 0..85 {
        if SYNC[i] != 0 {
            es += f64::from(pw[i][2]);
            ns += 1;
        }
        nn += 0.5 * f64::from(pw[i][0] + pw[i][11]);
    }
    es /= ns as f64;
    nn /= 85.0;
    if !(nn > 0.0) {
        return None;
    }
    let sig = (es - nn).max(0.1 * nn);
    let mut soft = [0f32; 207];
    let mut j = 0;
    for i in 0..85 {
        if SYNC[i] != 0 {
            continue;
        }
        let mut l = [0f64; 8];
        let mut mx = -1e300f64;
        for g in 0..8 {
            l[g] = log_i0(2.0 * (sig * f64::from(pw[i][g + 3])).sqrt() / nn);
            mx = mx.max(l[g]);
        }
        let mut pb = [[0f64; 2]; 3];
        for g in 0..8 {
            let sy = igray_inv(g);
            let e = (l[g] - mx).exp();
            for (b, p) in pb.iter_mut().enumerate() {
                p[(sy >> (2 - b)) & 1] += e;
            }
        }
        for b in 0..3 {
            soft[3 * j + b] = ((pb[b][1] + 1e-30) / (pb[b][0] + 1e-30)).ln() as f32;
        }
        j += 1;
    }
    decode_soft(&soft, crate::wave::Mode::Jt9).map(|msg| {
        let mut d = FtxDecode {
            msg,
            hz: bf as f32,
            dt: (bs as f64 / RATE + s.x0 - t0) as f32,
            snr_db: (10.0 * (sig / nn * df / 2500.0).log10()).round() as f32,
            ..FtxDecode::default()
        };
        d.fill_call_grid();
        d
    })
}

/// The 206 interleaved soft bits of JT9 / JT4 (channel order) -> the message, after Fano and the codeword check.
pub fn decode_soft(soft: &[f32], mode: crate::wave::Mode) -> Option<String> {
    let j0 = crate::conv::interleave206();
    let coded: Vec<f32> = (0..206).map(|i| soft[j0[i]]).collect();
    let data = crate::conv::fano(&coded, 72, 8000 * 103)?;
    if mode == crate::wave::Mode::Jt4 && data[..9].iter().all(|&v| v == 0) {
        // the all-zero word is what the Fano decoder returns beside strong signals; no station sends it
        return None;
    }
    let (msg, free) = crate::jt72::unpack(&bytes_to_sym(&data));
    if msg.is_empty() {
        return None;
    }
    let re = crate::conv::encode(&data, 72);
    let (mut corr, mut tot) = (0f64, 0f64);
    for i in 0..206 {
        corr += if re[i] != 0 { 1.0 } else { -1.0 } * f64::from(coded[i]);
        tot += f64::from(coded[i].abs());
    }
    let q = corr / (tot + 1e-30);
    if q > if free { 0.30 } else { 0.12 } {
        Some(msg)
    } else {
        None
    }
}
