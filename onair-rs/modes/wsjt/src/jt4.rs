// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! JT4 (sub-modes A .. G): 206 symbols of 2520 / 11025 s (4.375 baud), 4-FSK: tone = sync bit + 2 * data bit, spacing
//! 4.375 Hz * 2^k. The 72-bit message + 31 tail bits, the K = 32 r = 1/2 convolutional code of JT9, bit-reversal
//! interleaving, Fano decoding. Decoder: a spectrogram with one symbol per FFT, a search over frequency and time for the
//! parity pattern of the sync vector (both polarities), a fine fit, soft bits from the two tones of the sync bit, Fano.
//! Port of core/src/hfdig/hfdig_jt4.cpp (sync vector, tone mapping and interleave from WSJT-X lib/jt4.f90, gen4.f90,
//! interleave4.f90, K1JT et al., GPL-3).

use crate::common::{AUDIO_RATE, FtxDecode, Slot};
use crate::dsp::{self, log_i0, low_mean};
use std::collections::HashSet;

const NSYM: usize = 206;
const N: usize = 4096;
const HOP: usize = 1024;
const BAUD: f64 = 11025.0 / 2520.0;
const RATE: f64 = N as f64 * BAUD;

const SYNC: [u8; NSYM] = [
    0, 0, 0, 1, 1, 0, 0, 0, 1, 1, 0, 1, 1, 0, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 1, 0, 1, 1, 0, 1, 1, 0, 1, 0, 1, 1, 1, 1, 1, 0, 1, 0, 0, 0, 1, 0, 0, 1, 0,
    0, 1, 1, 1, 1, 1, 0, 0, 0, 1, 0, 1, 0, 0, 0, 1, 1, 1, 1, 0, 1, 1, 0, 0, 1, 0, 0, 0, 1, 1, 0, 1,
    0, 1, 0, 1, 0, 1, 0, 1, 1, 1, 1, 1, 0, 1, 0, 1, 0, 1, 1, 0, 1, 0, 1, 0, 1, 1, 1, 0, 0, 1, 0, 1,
    1, 0, 1, 1, 1, 1, 0, 0, 0, 0, 1, 1, 0, 1, 1, 0, 0, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 0, 1,
    0, 0, 0, 1, 1, 0, 1, 1, 0, 0, 1, 0, 0, 0, 1, 1, 1, 1, 1, 1, 0, 0, 1, 1, 0, 0, 0, 0, 1, 1, 0, 0,
    0, 1, 0, 1, 1, 0, 1, 1, 1, 1, 0, 1, 0, 1,
];

/// 206 tones 0 .. 3.
pub fn tones(msg: &str) -> Option<Vec<u8>> {
    if msg.trim().is_empty() {
        return None;
    }
    let coded = crate::conv::encode(&crate::jt9::msg_bytes(msg), 72);
    let j0 = crate::conv::interleave206();
    let mut t = vec![0u8; NSYM];
    for i in 0..206 {
        t[j0[i]] = 2 * coded[i];
    }
    for i in 0..NSYM {
        t[i] += SYNC[i];
    }
    Some(t)
}

/// Decodes one slot of JT4 (s.sub: 0 A .. 6 G).
pub fn decode(s: &Slot) -> Vec<FtxDecode> {
    let mut res = Vec::new();
    let m = 1i64 << s.sub.min(6);
    let y = dsp::resample(&s.x, AUDIO_RATE, RATE);
    let t0 = 1.0;
    let df = RATE / N as f64;
    let bin_lo = ((s.f_lo / df).floor() as i64).max(2);
    let f_max_bin = (s.f_hi / df).ceil() as i64;
    let bin_hi = (N as i64 / 2 - 2).min(f_max_bin + 3 * m + 3);
    let sg = dsp::spectrogram(&y, N, HOP, bin_lo, bin_hi, false);
    if sg.frames < 4 * (NSYM - 1) + 1 {
        return res;
    }
    let lag_lo = ((t0 + s.dt_min - s.x0) * RATE / HOP as f64)
        .floor()
        .max(0.0) as usize;
    let lag_hi = ((t0 + s.dt_max - s.x0) * RATE / HOP as f64)
        .ceil()
        .min((sg.frames - 1 - 4 * (NSYM - 1)) as f64);
    if lag_hi < lag_lo as f64 {
        return res;
    }
    let lag_hi = lag_hi as usize;
    let mut sample = Vec::new();
    for f in (0..sg.frames).step_by(3) {
        let r = sg.row(f);
        for b in (0..sg.n_bins).step_by(2) {
            sample.push(r[b]);
        }
    }
    let nz = f64::from(low_mean(sample, 0.5) / 0.6137).max(1e-30);
    let b_max = f_max_bin.min(bin_hi - 3 * m - 1);
    struct C {
        bin: i64,
        lag: usize,
        z: f64,
        inv: usize,
    }
    let mut cands = Vec::new();
    let norm = nz * (4.0 * NSYM as f64).sqrt();
    for b in bin_lo..=b_max {
        let (mut best, mut worst, mut bl, mut wl) = (-1e30f64, 1e30f64, 0, 0);
        for lag in lag_lo..=lag_hi {
            let mut sum = 0f64;
            for i in 0..NSYM {
                let r = &sg.row(lag + 4 * i)[(b - bin_lo) as usize..];
                let pr = i64::from(SYNC[i]);
                let at = |t: i64| f64::from(r.get((t * m) as usize).copied().unwrap_or(0.0));
                sum += at(pr) + at(pr + 2) - at(1 - pr) - at(3 - pr);
            }
            if sum > best {
                best = sum;
                bl = lag;
            }
            if sum < worst {
                worst = sum;
                wl = lag;
            }
        }
        cands.push(C {
            bin: b,
            lag: bl,
            z: best / norm,
            inv: 0,
        });
        cands.push(C {
            bin: b,
            lag: wl,
            z: -worst / norm,
            inv: 1,
        });
    }
    cands.sort_by(|a, b| b.z.total_cmp(&a.z));
    let mut pick: Vec<C> = Vec::new();
    for c in cands {
        if c.z < 3.5 || pick.len() >= 32 {
            break;
        }
        let near = pick.iter().any(|p| {
            ((p.bin - c.bin).abs() <= 1 && p.inv == c.inv)
                || ((p.bin - c.bin).abs() <= 3 * m + 1 && c.z < 0.6 * p.z)
        });
        if !near {
            pick.push(c);
        }
    }
    let mut seen = HashSet::new();
    for c in &pick {
        if let Some(d) = try_candidate(&y, s, c.bin, c.lag, c.inv, t0, df, m)
            && seen.insert(d.msg.clone())
        {
            res.push(d);
        }
    }
    res
}

fn powers(y: &[f32], bs: i64, bf: f64, df: f64, m: i64) -> Vec<[f32; 4]> {
    let b0 = (bf / df).round() as i64;
    let shift = bf - b0 as f64 * df;
    let nb = (3 * m + 3) as usize;
    let mut tmp = vec![0f32; nb];
    (0..NSYM)
        .map(|i| {
            dsp::symbol_powers(y, RATE, bs + (i * N) as i64, N, shift, b0 - 1, &mut tmp);
            let mut p = [0f32; 4];
            for t in 0..4 {
                p[t] = tmp[(t as i64 * m + 1) as usize];
            }
            p
        })
        .collect()
}

fn sync_score(pw: &[[f32; 4]], inv: usize) -> f64 {
    pw.iter()
        .enumerate()
        .map(|(i, p)| {
            let pr = SYNC[i] as usize ^ inv;
            f64::from(p[pr] + p[pr + 2] - p[1 - pr] - p[3 - pr])
        })
        .sum()
}

#[allow(clippy::too_many_arguments)]
fn try_candidate(
    y: &[f32],
    s: &Slot,
    bin: i64,
    lag: usize,
    inv: usize,
    t0: f64,
    df: f64,
    m: i64,
) -> Option<FtxDecode> {
    let mut bs = (lag * HOP) as i64;
    let mut bf = bin as f64 * df;
    {
        let (mut best, mut b1, mut f1) = (-1e30, bs, bf);
        for dt in -1..=1 {
            for k in -2..=2 {
                let st = bs + dt * (N / 8) as i64;
                let f = bin as f64 * df + 0.2 * f64::from(k) * df;
                let sc = sync_score(&powers(y, st, f, df, m), inv);
                if sc > best {
                    best = sc;
                    b1 = st;
                    f1 = f;
                }
            }
        }
        bs = b1;
        bf = f1;
    }
    let pw = powers(y, bs, bf, df, m);
    let (mut right, mut wrong) = (0f64, 0f64);
    for (i, p) in pw.iter().enumerate() {
        let pr = SYNC[i] as usize ^ inv;
        right += f64::from(p[pr] + p[pr + 2]);
        wrong += f64::from(p[1 - pr] + p[3 - pr]);
    }
    let nn = wrong / (2.0 * NSYM as f64);
    if !(nn > 0.0) {
        return None;
    }
    let sig = (right / NSYM as f64 - 2.0 * nn).max(0.1 * nn);
    let soft: Vec<f32> = pw
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let pr = SYNC[i] as usize ^ inv;
            let l0 = log_i0(2.0 * (sig * f64::from(p[pr])).sqrt() / nn);
            let l1 = log_i0(2.0 * (sig * f64::from(p[pr + 2])).sqrt() / nn);
            (l1 - l0) as f32
        })
        .collect();
    let msg = crate::jt9::decode_soft(&soft, crate::wave::Mode::Jt4)?;
    let mut d = FtxDecode {
        msg,
        hz: bf as f32,
        dt: (bs as f64 / RATE + s.x0 - t0) as f32,
        snr_db: (10.0 * (sig / nn * df / 2500.0).log10()).round() as f32,
        ..FtxDecode::default()
    };
    d.fill_call_grid();
    Some(d)
}
