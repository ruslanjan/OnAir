// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Fine fit of the start (samples) and frequency of the sync symbols: a 5 x 5 grid (steps N / 16, df / 4), then 3 x 3 at half the steps.
#[allow(clippy::too_many_arguments)]
pub fn fine_fit(
    y: &[f32],
    rate: f64,
    n: usize,
    sync_tone: &[i8],
    tone_step: f64,
    start: &mut i64,
    freq: &mut f64,
    df: f64,
) -> f64 {
    let energy = |s0: i64, f: f64| -> f64 {
        sync_tone
            .iter()
            .enumerate()
            .filter(|(_, t)| **t >= 0)
            .map(|(i, &t)| {
                tone_energy(
                    y,
                    rate,
                    s0 + (i * n) as i64,
                    n,
                    f + f64::from(t) * tone_step,
                )
            })
            .sum()
    };
    let (mut bs, mut bf, mut be) = (*start, *freq, -1.0);
    let st1 = (n as i64 / 16).max(1);
    for k in -2..=2 {
        for q in -2..=2 {
            let e = energy(*start + k * st1, *freq + f64::from(q) * df / 4.0);
            if e > be {
                be = e;
                bs = *start + k * st1;
                bf = *freq + f64::from(q) * df / 4.0;
            }
        }
    }
    let (s2, f2) = (bs, bf);
    for k in -1..=1 {
        for q in -1..=1 {
            if k == 0 && q == 0 {
                continue;
            }
            let e = energy(s2 + k * (st1 / 2), f2 + f64::from(q) * df / 8.0);
            if e > be {
                be = e;
                bs = s2 + k * (st1 / 2);
                bf = f2 + f64::from(q) * df / 8.0;
            }
        }
    }
    *start = bs;
    *freq = bf;
    be
}

/// Subtracts FSK symbols of N samples (symbol i from start + i N at freqs[i] Hz): a least-squares sinusoid fit per symbol.
pub fn subtract_tones(y: &mut [f32], rate: f64, start: i64, n: usize, freqs: &[f64]) {
    for (i, &f) in freqs.iter().enumerate() {
        let s0 = start + (i * n) as i64;
        let a = s0.max(0);
        let b = (y.len() as i64).min(s0 + n as i64);
        if b <= a {
            continue;
        }
        let w = 2.0 * PI * f / rate;
        let (mut cr, mut ci, mut cc, mut ss, mut cs) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for k in a..b {
            let ph = w * (k - s0) as f64;
            let (c, s, v) = (ph.cos(), ph.sin(), f64::from(y[k as usize]));
            cr += v * c;
            ci += v * s;
            cc += c * c;
            ss += s * s;
            cs += c * s;
        }
        let det = cc * ss - cs * cs;
        if det < 1e-9 {
            continue;
        }
        let aa = (cr * ss - ci * cs) / det;
        let bb = (ci * cc - cr * cs) / det;
        for k in a..b {
            let ph = w * (k - s0) as f64;
            y[k as usize] -= (aa * ph.cos() + bb * ph.sin()) as f32;
        }
    }
}

/// Doppler drift: the track of the sync tones (offset a + D t bins, D up to +-6 bins over the transmission) with the most energy;
/// f becomes the frequency in the middle; returns eps (0 when the drift does not beat none by 15 %).
#[allow(clippy::too_many_arguments)]
pub fn drift_search(
    y: &[f32],
    rate: f64,
    n: usize,
    sync_tone: &[i8],
    tone_step: f64,
    start: i64,
    f: &mut f64,
    df: f64,
) -> f64 {
    let nsym = sync_tone.len();
    let t_total = nsym as f64 * n as f64 / rate;
    const W: i64 = 9;
    let b0 = (*f / df).round() as i64;
    let fit = *f - b0 as f64 * df;
    let mut pw: Vec<Vec<f32>> = Vec::new();
    let mut pos: Vec<f64> = Vec::new();
    for (i, &t) in sync_tone.iter().enumerate() {
        if t < 0 {
            continue;
        }
        let mut o = vec![0f32; (2 * W + 1) as usize];
        let tone_bin = (f64::from(t) * tone_step / df).round() as i64;
        symbol_powers(
            y,
            rate,
            start + (i * n) as i64,
            n,
            fit,
            b0 + tone_bin - W,
            &mut o,
        );
        pw.push(o);
        pos.push(i as f64 / (nsym.max(2) - 1) as f64 - 0.5);
    }
    if pw.len() < 8 {
        return 0.0;
    }
    let score = |a: f64, d: f64| -> f64 {
        let mut sc = 0.0;
        for (k, p) in pw.iter().enumerate() {
            let o = a + d * pos[k] + W as f64;
            let i0 = o.floor() as i64;
            if i0 < 0 || i0 + 1 > 2 * W {
                continue;
            }
            let u = o - i0 as f64;
            sc += (1.0 - u) * f64::from(p[i0 as usize]) + u * f64::from(p[i0 as usize + 1]);
        }
        sc
    };
    let steps = |lo: f64, hi: f64| {
        (0..)
            .map(move |k| lo + 0.5 * f64::from(k))
            .take_while(move |&v| v <= hi + 0.01)
    };
    let (mut s0, mut a0) = (0.0, 0.0);
    for a in steps(-4.0, 4.0) {
        let v = score(a, 0.0);
        if v > s0 {
            s0 = v;
            a0 = a;
        }
    }
    let (mut best, mut ba, mut bd) = (s0, a0, 0.0);
    for d in steps(-6.0, 6.0) {
        if d == 0.0 {
            continue;
        }
        for a in steps(-4.0, 4.0) {
            let v = score(a, d);
            if v > best {
                best = v;
                ba = a;
                bd = d;
            }
        }
    }
    if bd != 0.0 {
        for dd in [0.25, -0.25] {
            for da in [0.25, -0.25, 0.0] {
                let v = score(ba + da, bd + dd);
                if v > best {
                    best = v;
                    ba += da;
                    bd += dd;
                }
            }
        }
    }
    if bd == 0.0 || best < 1.15 * s0 {
        *f += a0 * df;
        return 0.0;
    }
    *f += ba * df;
    if (*f * t_total).abs() < 1e-9 {
        return 0.0;
    }
    bd * df / (*f * t_total)
}

/// The audio with that drift taken out (the time axis warped about sample `mid`).
pub fn warp_drift(y: &[f32], eps: f64, mid: f64, rate: f64) -> Vec<f32> {
    let at = |k: i64| {
        if k >= 0 && (k as usize) < y.len() {
            f64::from(y[k as usize])
        } else {
            0.0
        }
    };
    (0..y.len())
        .map(|n| {
            let tn = (n as f64 - mid) / rate;
            let ts = ((1.0 + 2.0 * eps * tn).max(1e-9).sqrt() - 1.0) / eps;
            let pos = mid + ts * rate;
            let i = pos.floor() as i64;
            let u = pos - i as f64;
            let (p0, p1, p2, p3) = (at(i - 1), at(i), at(i + 1), at(i + 2));
            (p1 + 0.5
                * u
                * (p2 - p0
                    + u * (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3 + u * (3.0 * (p1 - p2) + p3 - p0))))
                as f32
        })
        .collect()
}

/// Inverse Gray code (WSJT-X igray(n, -1)).
pub fn igray_inv(g: usize) -> usize {
    let mut n = g;
    let mut sh = 1;
    while (n >> sh) > 0 {
        n ^= n >> sh;
        sh <<= 1;
    }
    n
}
