// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The SSB search without a sync raster: where in the channel a PSS stands, for a capture whose frequency is not
//! known (a recording) or lies outside every band of the table. One SSB period of the block is transformed in pieces
//! at 512 x SCS; for every offset half a subcarrier apart the PSS band is cut out of the spectrum and correlated with
//! the three PSS at 128 x SCS, as the raster search does it, and the offsets with the strongest peaks are returned.

use super::*;

/// Wide transform: four times the PSS search transform, at four times its rate.
const NW: usize = 4 * NFFT;
/// A lone peak must stand this far above the mean of its correlation: the largest of some 10^7 noise values is
/// already 12 dB above it.
const MIN_DB: f64 = 16.0;

/// The SSB offsets from the channel centre (Hz) within `max_off`, strongest first, at most `max_n`. Only for a
/// channel rate of 512 x SCS; an empty list otherwise.
pub fn blind_offsets(
    x: &[Complex32],
    fs: f64,
    scs_khz: u32,
    max_off: f64,
    max_n: usize,
) -> Vec<f64> {
    let scs = scs_khz as f64 * 1e3;
    if (fs / (512.0 * scs) - 1.0).abs() > 1e-3 || !max_off.is_finite() {
        return Vec::new();
    }
    let len = x.len().min(((PERIOD + 0.0015) * fs) as usize);
    let step_w = NW - 4 * ND;
    if len < NW {
        return Vec::new();
    }
    let shift = 16i64;
    let nh = (max_off / (scs / 2.0)).floor().clamp(0.0, 400.0) as i64;
    let nhyp = (2 * nh + 1) as usize;
    let fwd = fft_plan(NW, false);
    let inv = fft_plan(NFFT, true);
    let t = tpl();
    // per offset and N_ID2: the sum and the largest of the correlation energy
    let mut sum = vec![0f64; 3 * nhyp];
    let mut top = vec![0f32; 3 * nhyp];
    let mut count = 0usize;
    let mut b = vec![ZERO; NW];
    let mut c = vec![ZERO; NFFT];
    let mut s = 0;
    while s + 4 * ND <= len {
        for (i, v) in b.iter_mut().enumerate() {
            *v = if s + i < len { x[s + i] } else { ZERO };
        }
        fwd.process(&mut b);
        let valid = ((len - s).min(step_w) / 4).min(NFFT - ND);
        for h in -nh..=nh {
            for n2 in 0..3 {
                let tt = &t.spec[n2];
                for (j, cv) in c.iter_mut().enumerate() {
                    let jj = if j < NFFT / 2 {
                        j as i64
                    } else {
                        j as i64 - NFFT as i64
                    };
                    *cv = b[(jj + h * shift).rem_euclid(NW as i64) as usize] * tt[j];
                }
                inv.process(&mut c);
                let i = n2 * nhyp + (h + nh) as usize;
                for cv in &c[..valid] {
                    let e = cv.norm_sqr();
                    sum[i] += e as f64;
                    top[i] = top[i].max(e);
                }
            }
        }
        count += valid;
        s += step_w;
    }
    if count == 0 {
        return Vec::new();
    }
    // the best N_ID2 of every offset, then the strongest offsets that are not neighbours of a stronger one
    let mut best: Vec<(f64, i64)> = (0..nhyp)
        .map(|k| {
            let db = (0..3)
                .map(|n2| {
                    let i = n2 * nhyp + k;
                    let mean = (sum[i] / count as f64).max(1e-30);
                    10.0 * ((top[i] as f64).max(1e-30) / mean).log10()
                })
                .fold(f64::MIN, f64::max);
            (db, k as i64 - nh)
        })
        .collect();
    best.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut out: Vec<f64> = Vec::new();
    let first = best.first().map_or(0.0, |v| v.0);
    for (db, h) in best {
        // the same PSS shifted by a few tens of subcarriers looks like another N_ID2, 3 dB weaker
        if db < MIN_DB || db < first - 2.0 || out.len() >= max_n {
            break;
        }
        let off = h as f64 * scs / 2.0;
        if out.iter().all(|o| (o - off).abs() > 8.0 * scs) {
            out.push(off);
        }
    }
    out
}
