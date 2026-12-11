// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Symbol timing, level clusters, cluster SNR and the carrier from x^m.

use super::*;

pub struct Timing {
    pub t: Vec<f64>,
    pub s: Vec<Complex32>,
    pub sps: f64,
}

/// Symbol instants: the best phase from the first symbols, then (with
/// `clock_loop`) a Gardner-style loop that follows a clock-rate offset.
pub fn recover_timing(z: &[Complex32], sps: f64, clock_loop: bool, loop_bw: f64) -> Timing {
    let mut r = Timing {
        t: Vec::new(),
        s: Vec::new(),
        sps,
    };
    let n = z.len();
    if !(sps > 1.0) || (n as f64) < 8.0 * sps {
        return r;
    }
    let max_syms = (4000usize).min((n as f64 / sps) as usize - 2);
    let (mut best_m, mut best_phi) = (-1.0, 0.0);
    for p in 0..32 {
        let phi = sps * p as f64 / 32.0;
        let m: f64 = (1..max_syms)
            .map(|k| interp(z, phi + k as f64 * sps).norm_sqr() as f64)
            .sum();
        if m > best_m {
            best_m = m;
            best_phi = phi;
        }
    }
    let pw = mean_power(z).max(1e-20);
    let mut t = best_phi + sps;
    let mut integ = 0.0;
    let g = loop_bw.max(0.0005);
    let (kp, ki) = (4.0 * 0.707 * g, 4.0 * g * g);
    let mut prev = interp(z, t - sps);
    let mut step = sps;
    let cap = (n as f64 / sps * 1.2) as usize + 16;
    while t < n as f64 - 2.0 && r.t.len() < cap {
        let cur = interp(z, t);
        if clock_loop {
            let mid = interp(z, t - step / 2.0);
            let e = (((cur - prev) * mid.conj()).re as f64 / pw).clamp(-1.0, 1.0);
            integ = (integ + ki * e).clamp(-0.05, 0.05);
            step = (sps * (1.0 - (kp * e + integ))).clamp(sps * 0.9, sps * 1.1);
        }
        r.t.push(t);
        r.s.push(cur);
        prev = cur;
        t += step;
    }
    // the mean spacing over the second half (after the loop has pulled in)
    if r.t.len() > 3 {
        let h = r.t.len() / 2;
        r.sps = (r.t[r.t.len() - 1] - r.t[h]) / (r.t.len() - 1 - h) as f64;
    }
    r
}

/// k level centres of `v` (k-means in one dimension), sorted.
pub fn level_centres(v: &[f32], k: usize) -> Vec<f32> {
    let mut s: Vec<f32> = v.iter().cloned().filter(|x| x.is_finite()).collect();
    s.sort_by(|a, b| a.total_cmp(b));
    if s.is_empty() || k == 0 {
        return vec![0.0; k];
    }
    let mut c: Vec<f32> = (0..k)
        .map(|i| {
            let q = 0.05
                + 0.9
                    * if k == 1 {
                        0.5
                    } else {
                        i as f64 / (k - 1) as f64
                    };
            s[(q * (s.len() - 1) as f64) as usize]
        })
        .collect();
    for _ in 0..25 {
        let mut sum = vec![0f64; k];
        let mut cnt = vec![0usize; k];
        for &x in &s {
            let b = nearest(&c, x);
            sum[b] += x as f64;
            cnt[b] += 1;
        }
        for i in 0..k {
            if cnt[i] > 0 {
                c[i] = (sum[i] / cnt[i] as f64) as f32;
            }
        }
        c.sort_by(|a, b| a.total_cmp(b));
    }
    c
}

pub fn nearest(c: &[f32], x: f32) -> usize {
    let mut b = 0;
    for i in 1..c.len() {
        if (x - c[i]).abs() < (x - c[b]).abs() {
            b = i;
        }
    }
    b
}

/// Signal over the clusters' spread, dB, for levels `c` of soft values `v`.
pub fn cluster_snr(v: &[f32], c: &[f32]) -> f64 {
    if c.len() < 2 {
        return 0.0;
    }
    let mut var = 0f64;
    for &x in v {
        let l = nearest(c, x);
        var += ((x - c[l]) as f64).powi(2);
    }
    var /= v.len().max(1) as f64;
    // half the smallest spacing
    let half = c
        .windows(2)
        .map(|w| (w[1] - w[0]) as f64)
        .fold(f64::MAX, f64::min)
        / 2.0;
    10.0 * (half * half / var.max(1e-20)).max(1e-6).log10()
}

/// The frequency of the strongest line of x^m (the carrier of an m-ary
/// PSK times m), Hz / m. `amp`: keep the amplitude (QAM) or not (PSK).
pub fn mth_power_cfo(x: &[Complex32], rate: f64, m: u32, amp: bool) -> (f64, f64) {
    let l = 1usize << ((x.len().min(1 << 18) as f64).log2().floor() as u32).max(4);
    if x.len() < l || l < 16 {
        return (0.0, 0.0);
    }
    let mut u: Vec<Complex32> = (0..l)
        .map(|i| {
            let v = x[i];
            let a = v.norm();
            let v = if amp {
                v
            } else if a > 0.0 {
                v / a
            } else {
                Complex32::default()
            };
            let mut q = v;
            for _ in 1..m {
                q *= v;
            }
            q * (0.5 - 0.5 * (2.0 * PI * i as f64 / l as f64).cos()) as f32
        })
        .collect();
    FftBox::new(l).run(&mut u);
    let mags: Vec<f64> = u.iter().map(|v| v.norm_sqr() as f64).collect();
    let mut best = 0;
    for i in 0..l {
        if mags[i] > mags[best] {
            best = i;
        }
    }
    // a line stands over its neighbourhood (a broad hump of x^m near DC is not a line)
    let w = (l / 64).max(16) as i64;
    let mut nb: Vec<f32> = (-w..=w)
        .filter(|d| d.abs() > 3)
        .map(|d| mags[(best as i64 + d).rem_euclid(l as i64) as usize] as f32)
        .collect();
    let med = crate::common::percentile(&mut nb, 0.5) as f64;
    let lg = |i: i64| (mags[i.rem_euclid(l as i64) as usize]).max(1e-30).ln();
    let (a, b, c) = (lg(best as i64 - 1), lg(best as i64), lg(best as i64 + 1));
    let den = a - 2.0 * b + c;
    let off = if den.abs() > 1e-12 {
        0.5 * (a - c) / den
    } else {
        0.0
    };
    let mut bin = best as f64 + off;
    if bin > l as f64 / 2.0 {
        bin -= l as f64;
    }
    (
        bin * rate / l as f64 / m as f64,
        10.0 * (mags[best] / med.max(1e-30)).log10(),
    )
}
