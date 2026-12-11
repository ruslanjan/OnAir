// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// See `explains` in [`try_candidate`].
const MIN_EXPLAINED: f64 = 0.45;

pub(super) fn try_candidate(
    y: &[f32],
    s: &Slot,
    c: &Cand,
    t0: f64,
    mult: i64,
    df: f64,
) -> Option<Ok65> {
    let st = sync_tones();
    let mut bs = (c.lag * HOP) as i64;
    let mut bf = c.bin as f64 * df;
    let step = df * mult as f64;
    dsp::fine_fit(y, RATE, N, &st, step, &mut bs, &mut bf, df);
    let eps = dsp::drift_search(y, RATE, N, &st, step, bs, &mut bf, df);
    let yw;
    let yy: &[f32] = if eps != 0.0 {
        yw = dsp::warp_drift(y, eps, bs as f64 + 0.5 * 126.0 * N as f64, RATE);
        dsp::fine_fit(&yw, RATE, N, &st, step, &mut bs, &mut bf, df);
        &yw
    } else {
        y
    };
    let b0 = (bf / df).round() as i64;
    let shift = bf - b0 as f64 * df;
    let nb = (66 * mult + 1) as usize;
    let mut pw = vec![vec![0f32; nb]; 126];
    for (i, p) in pw.iter_mut().enumerate() {
        dsp::symbol_powers(yy, RATE, bs + (i * N) as i64, N, shift, b0, p);
    }
    let (mut es, mut nn, mut ns) = (0f64, 0f64, 0usize);
    for i in 0..126 {
        if NPRC[i] != 0 {
            es += f64::from(pw[i][0]);
            ns += 1;
        }
        nn += f64::from(pw[i][mult as usize]);
    }
    es /= ns as f64;
    nn /= 126.0;
    if !(nn > 0.0) {
        return None;
    }
    let sig = (es - nn).max(0.05 * nn);
    let mut q = vec![[0f64; 64]; 63];
    let mut hard = [0u8; 63];
    let mut rel = [0f64; 63];
    let mut k = 0;
    for i in 0..126 {
        if NPRC[i] != 0 {
            continue;
        }
        let tp = k;
        k += 1;
        let mut l = [0f64; 64];
        let mut mx = -1e300f64;
        for g in 0..64 {
            let e = f64::from(pw[i][(g + 2) * mult as usize]);
            l[g] = log_i0(2.0 * (sig * e).sqrt() / nn);
            mx = mx.max(l[g]);
        }
        let mut tot = 0.0;
        for v in &mut l {
            *v = (*v - mx).exp();
            tot += *v;
        }
        let (ii, jj) = (tp / 9, tp % 9);
        let cw = 62 - (ii + 7 * jj);
        for g in 0..64 {
            q[cw][igray_inv(g)] = (l[g] / tot).max(1e-12);
        }
        let mut bv = 0;
        for v in 1..64 {
            if q[cw][v] > q[cw][bv] {
                bv = v;
            }
        }
        hard[cw] = bv as u8;
        rel[cw] = q[cw][bv];
    }
    let mut order: Vec<usize> = (0..63).collect();
    order.sort_by(|&a, &b| rel[a].total_cmp(&rel[b]));
    let mut best_cost = 1e300;
    let mut best_cw = [0u8; 63];
    let mut best_ne: Option<usize> = None;
    let mut attempt = |era: &[usize], best_ne: &mut Option<usize>| {
        let mut cw = hard;
        if rs_decode63(&mut cw, era).is_none() {
            return;
        }
        let cost: f64 = (0..63)
            .map(|i| q[i][hard[i] as usize].ln() - q[i][cw[i] as usize].ln())
            .sum();
        if cost < best_cost {
            best_cost = cost;
            best_cw = cw;
            *best_ne = Some(era.len());
        }
    };
    for ne in (0..=48).step_by(3) {
        attempt(&order[..ne], &mut best_ne);
    }
    if best_ne.is_none_or(|n| n > 30) {
        let mut rs = 0x9E37_79B9_7F4A_7C15u64;
        let mut rnd = || {
            rs ^= rs << 13;
            rs ^= rs >> 7;
            rs ^= rs << 17;
            ((rs >> 11) as f64 + 0.5) / 9_007_199_254_740_992.0
        };
        let mut era = Vec::with_capacity(51);
        for _ in 0..TRIALS {
            era.clear();
            for (r, &o) in order.iter().enumerate() {
                if era.len() >= 50 {
                    break;
                }
                if (r as f64) < ERA_WIDTH && rnd() < 1.0 - r as f64 / ERA_WIDTH {
                    era.push(o);
                }
            }
            attempt(&era, &mut best_ne);
        }
    }
    let ne = best_ne?;
    let mut sent = [0u8; 63];
    for i in 0..63 {
        sent[62 - i] = best_cw[i];
    }
    let (msg, free) = crate::jt72::unpack(&sent[51..]);
    if msg.is_empty() {
        return None;
    }
    let avg_p: f64 = (0..63).map(|i| q[i][best_cw[i] as usize]).sum::<f64>() / 63.0;
    // the codeword against the strongest tones: a codeword that the erasures made out of a few symbols explains
    // little of what was received (the decodes of real signals: 0.57 and more, at any SNR)
    let avg_best: f64 = rel.iter().sum::<f64>() / 63.0;
    let explains = avg_p > MIN_EXPLAINED * avg_best;
    // the all-zero codeword is what the decoder finds beside strong signals; no station sends it
    let zero = best_cw.iter().all(|&v| v == 0);
    let ok = !zero
        && explains
        && if free {
            ne == 0 && avg_p > 0.35
        } else {
            avg_p > 0.12 || ne == 0
        };
    let snr = 10.0 * (sig / nn * df / 2500.0).log10();
    if !ok || snr < -28.0 {
        return None;
    }
    let mut d = FtxDecode {
        msg,
        hz: bf as f32,
        dt: (bs as f64 / RATE + s.x0 - t0) as f32,
        snr_db: snr.round() as f32,
        ..FtxDecode::default()
    };
    d.fill_call_grid();
    Some(Ok65 {
        d,
        start: bs,
        freq: bf,
    })
}
