// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn trial(y: &[Cf], fs: f64, baud: f64, o: Order, alpha: f64, init_hz: f64) -> Trial {
    let mut t = Trial {
        evm: 9.0,
        ..Default::default()
    };
    let c = DemodConfig {
        order: o,
        sps: fs / baud,
        alpha,
        init_freq: 2.0 * PI * init_hz / fs,
        ..Default::default()
    };
    if c.sps < 1.6 || y.is_empty() {
        return t;
    }
    let mut d = Demod::new(c);
    let mut sym = Vec::new();
    let step = y.len().div_ceil(8);
    let (mut ft, mut ff) = (Vec::new(), Vec::new());
    let mut s = 0;
    while s < y.len() {
        let e = (s + step).min(y.len());
        d.process(&y[s..e], &mut sym);
        ft.push(e as f64 / fs);
        ff.push(d.stats().freq * fs / (2.0 * PI));
        s = e;
    }
    t.st = d.stats();
    if sym.len() < 40 {
        return t;
    }
    let from = sym.len() * 2 / 5;
    let (mut e, mut odd) = (0.0, 0.0);
    for z in &sym[from..] {
        let (p, k) = decide(*z, o);
        e += (*z - p).norm_sqr() as f64;
        if k & 1 == 1 {
            odd += 1.0;
        }
    }
    let n = (sym.len() - from) as f64;
    t.evm = (e / n).sqrt();
    t.used_odd = odd / n;
    let keep = (sym.len() - from).min(2048);
    t.sym = sym[sym.len() - keep..].to_vec();
    if ft.len() >= 4 {
        let a = ft.len() / 2;
        let m = (ft.len() - a) as f64;
        let mt = ft[a..].iter().sum::<f64>() / m;
        let mf = ff[a..].iter().sum::<f64>() / m;
        let (mut num, mut den) = (0.0, 0.0);
        for i in a..ft.len() {
            num += (ft[i] - mt) * (ff[i] - mf);
            den += (ft[i] - mt) * (ft[i] - mt);
        }
        t.slope = if den > 0.0 { num / den } else { 0.0 };
    }
    t
}

/// The standard rate nearest b when within tol (fraction).
pub fn snap_rate(b: f64, tol: f64) -> Option<f64> {
    let (r, d) = STD_RATES
        .iter()
        .map(|&r| (r, (b - r).abs() / r))
        .min_by(|a, b| a.1.total_cmp(&b.1))?;
    (d <= tol).then_some(r)
}

/// Roll-off from the spectrum of the channel: (alpha, rectangular pulses).
pub fn estimate_rolloff(y: &[Cf], fs: f64, baud: f64, band_hz: f64) -> (f64, bool) {
    let s = psd(y, 4096);
    let n = s.len();
    let f = |i: usize| (i as f64 - n as f64 / 2.0) * fs / n as f64;
    let mut srt: Vec<f64> = (0..n)
        .filter(|&i| band_hz <= 0.0 || f(i).abs() < 0.45 * band_hz)
        .map(|i| s[i])
        .collect();
    if srt.is_empty() {
        srt = s.clone();
    }
    let q = srt.len() / 20;
    let fl = *srt.select_nth_unstable_by(q, f64::total_cmp).1;
    let (mut inn, mut out) = (0.0, 0.0);
    for i in 0..n {
        let v = (s[i] - fl).max(0.0);
        if f(i).abs() <= 0.75 * baud {
            inn += v;
        } else if f(i).abs() <= 3.0 * baud {
            out += v;
        }
    }
    let rect = inn + out > 0.0 && out / (inn + out) > 0.02;
    let tot: f64 = (0..n)
        .filter(|&i| f(i).abs() <= 1.5 * baud)
        .map(|i| (s[i] - fl).max(0.0))
        .sum();
    let (mut lo, mut hi, mut acc) = (0usize, n - 1, 0.0);
    for i in 0..n {
        if f(i).abs() > 1.5 * baud {
            continue;
        }
        acc += (s[i] - fl).max(0.0);
        if acc >= 0.01 * tot {
            lo = i;
            break;
        }
    }
    acc = 0.0;
    for i in (0..n).rev() {
        if f(i).abs() > 1.5 * baud {
            continue;
        }
        acc += (s[i] - fl).max(0.0);
        if acc >= 0.01 * tot {
            hi = i;
            break;
        }
    }
    let occ = if hi > lo { hi - lo } else { 1 } as f64 * fs / n as f64;
    ((occ / baud - 1.0).clamp(0.05, 1.0), rect)
}
