// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Clutter cancellation (ECA, NLMS), the cross-ambiguity function and the
//! 2-D cell-averaging CFAR (port of `core/src/radar/passive.cpp`).

use super::{Caf, CafParams, Cd, CfarParams, Detection};
use rustfft::FftPlanner;
use std::f64::consts::PI;

fn power(x: &[Cd]) -> f64 {
    if x.is_empty() {
        0.0
    } else {
        x.iter().map(|v| v.norm_sqr()).sum::<f64>() / x.len() as f64
    }
}

pub(super) fn db_of(x: f64) -> f64 {
    10.0 * x.max(1e-300).log10()
}

/// Complex Gaussian elimination with partial pivoting; false when singular.
fn solve(a: &mut [Vec<Cd>], b: &mut [Cd]) -> bool {
    let n = b.len();
    for c in 0..n {
        let p = (c..n)
            .max_by(|&x, &y| a[x][c].norm().total_cmp(&a[y][c].norm()))
            .unwrap_or(c);
        if a[p][c].norm() < 1e-300 {
            return false;
        }
        a.swap(p, c);
        b.swap(p, c);
        for r in c + 1..n {
            let f = a[r][c] / a[c][c];
            for k in c..n {
                let v = a[c][k];
                a[r][k] -= f * v;
            }
            let v = b[c];
            b[r] -= f * v;
        }
    }
    for r in (0..n).rev() {
        let mut s = b[r];
        for k in r + 1..n {
            s -= a[r][k] * b[k];
        }
        b[r] = s / a[r][r];
    }
    true
}

/// Remove from `surv` every delayed copy (0 .. taps-1 samples) of `ref_`:
/// the direct path and static multipath. Block least squares. Returns the
/// cancellation depth in dB.
pub fn cancel_eca(ref_: &[Cd], surv: &mut [Cd], taps: usize) -> f64 {
    let n = ref_.len().min(surv.len());
    if taps < 1 || n < taps * 4 {
        return 0.0;
    }
    let before = power(surv);
    let c: Vec<Cd> = (0..taps)
        .map(|l| (l..n).map(|t| ref_[t] * ref_[t - l].conj()).sum())
        .collect();
    let mut a = vec![vec![Cd::default(); taps]; taps];
    let mut b = vec![Cd::default(); taps];
    for i in 0..taps {
        for j in 0..taps {
            a[i][j] = if i >= j { c[i - j] } else { c[j - i].conj() };
        }
        a[i][i] *= 1.0 + 1e-9;
        b[i] = (i..n).map(|t| surv[t] * ref_[t - i].conj()).sum();
    }
    if !solve(&mut a, &mut b) {
        return 0.0;
    }
    for t in 0..n {
        let y: Cd = (0..taps.min(t + 1)).map(|i| b[i] * ref_[t - i]).sum();
        surv[t] -= y;
    }
    db_of(before) - db_of(power(surv))
}

/// The same with a normalised LMS filter run over the block.
pub fn cancel_nlms(ref_: &[Cd], surv: &mut [Cd], taps: usize, mu: f64, passes: usize) -> f64 {
    let n = ref_.len().min(surv.len());
    if taps < 1 || n < taps * 4 {
        return 0.0;
    }
    let before = power(surv);
    let mut w = vec![Cd::default(); taps];
    let mut out = surv.to_vec();
    for _ in 0..passes.max(1) {
        for t in 0..n {
            let (mut y, mut e2) = (Cd::default(), 1e-12);
            for i in 0..taps.min(t + 1) {
                let x = ref_[t - i];
                y += w[i] * x;
                e2 += x.norm_sqr();
            }
            let e = surv[t] - y;
            out[t] = e;
            let g = e * (mu / e2);
            for i in 0..taps.min(t + 1) {
                w[i] += g * ref_[t - i].conj();
            }
        }
    }
    surv[..n].copy_from_slice(&out[..n]);
    db_of(before) - db_of(power(surv))
}

/// The cross-ambiguity function (bistatic range x Doppler) of the cleaned
/// surveillance signal `resid` against `ref_` (the first `cpi_samples()`).
pub fn cross_ambiguity(ref_: &[Cd], resid: &[Cd], p: &CafParams) -> Caf {
    let (nr, nd) = (p.range_bins, p.doppler_bins);
    let mut c = Caf {
        p: *p,
        nr,
        nd,
        pwr: vec![0.0; nr * nd],
    };
    let n = p.cpi_samples();
    if ref_.len() < n || resid.len() < n || nd == 0 {
        return c;
    }
    let win: Vec<f64> = (0..nd)
        .map(|m| 0.5 - 0.5 * (2.0 * PI * (m as f64 + 0.5) / nd as f64).cos())
        .collect();
    let fft = FftPlanner::new().plan_fft_forward(nd);
    let mut x = vec![Cd::default(); nd];
    for d in 0..nr {
        for (m, xm) in x.iter_mut().enumerate() {
            let (t0, t1) = (m * p.decim, (m + 1) * p.decim);
            let s: Cd = (t0.max(d)..t1).map(|t| resid[t] * ref_[t - d].conj()).sum();
            *xm = s * win[m];
        }
        fft.process(&mut x);
        for (k, v) in x.iter().enumerate() {
            c.pwr[((k + nd / 2) % nd) * nr + d] = v.norm_sqr() as f32;
        }
    }
    c
}

/// 2-D cell-averaging CFAR on the map; detections strongest first.
pub fn cfar_detect(c: &Caf, cp: &CfarParams) -> Vec<Detection> {
    let mut out = Vec::new();
    if c.nr == 0 || c.nd == 0 {
        return out;
    }
    let (nd, nr) = (c.nd as i64, c.nr as i64);
    let w = (cp.guard + cp.train) as i64;
    let g = cp.guard as i64;
    let min_r = cp.min_range_bin as i64;
    let at = |d: i64, r: i64| c.at(d.rem_euclid(nd) as usize, r.clamp(0, nr - 1) as usize);
    for d in 0..nd {
        if c.doppler_hz(d as f64).abs() < cp.zero_doppler_hz {
            continue;
        }
        for r in min_r.max(0)..nr {
            let v = at(d, r);
            let (mut sum, mut cnt) = (0.0f64, 0i64);
            for dd in -w..=w {
                for rr in -w..=w {
                    if dd.abs() <= g && rr.abs() <= g {
                        continue;
                    }
                    let r2 = r + rr;
                    if r2 < min_r || r2 >= nr {
                        continue;
                    }
                    sum += f64::from(at(d + dd, r2));
                    cnt += 1;
                }
            }
            if cnt < 8 {
                continue;
            }
            let alpha = cnt as f64 * (cp.pfa.powf(-1.0 / cnt as f64) - 1.0);
            let noise = sum / cnt as f64;
            if f64::from(v) <= alpha * noise {
                continue;
            }
            let peak = (-1..=1).all(|dd| {
                (-1..=1).all(|rr: i64| {
                    (dd == 0 && rr == 0) || !(0..nr).contains(&(r + rr)) || at(d + dd, r + rr) <= v
                })
            });
            if !peak {
                continue;
            }
            let lg = |dd: i64, rr: i64| f64::from(at(d + dd, r + rr)).max(1e-30).ln();
            let refine = |a: f64, b: f64, cc: f64| {
                let den = a - 2.0 * b + cc;
                if den.abs() < 1e-12 {
                    0.0
                } else {
                    (0.5 * (a - cc) / den).clamp(-0.5, 0.5)
                }
            };
            let rf = if r > 0 && r < nr - 1 {
                refine(lg(0, -1), lg(0, 0), lg(0, 1))
            } else {
                0.0
            };
            out.push(Detection {
                range_m: c.range_m(r as f64 + rf),
                doppler_hz: c.doppler_hz(d as f64 + refine(lg(-1, 0), lg(0, 0), lg(1, 0))),
                snr_db: db_of(f64::from(v) / noise),
                r_bin: r as usize,
                d_bin: d as usize,
            });
        }
    }
    out.sort_by(|a, b| b.snr_db.total_cmp(&a.snr_db));
    out
}
