// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The standard bit rates and the FFSK and FSK slicers.

use super::*;

/// "1200" when within 1.5 % of a standard rate, else "".
pub fn nearest_standard_baud(baud: f64) -> &'static str {
    const T: [(f64, &str); 7] = [
        (300.0, "300"),
        (512.0, "512"),
        (600.0, "600"),
        (1200.0, "1200"),
        (2400.0, "2400"),
        (4800.0, "4800"),
        (9600.0, "9600"),
    ];
    T.iter()
        .find(|x| (baud / x.0 - 1.0).abs() < 0.015)
        .map(|x| x.1)
        .unwrap_or("")
}

/// Audio FFSK from the zero crossings of the discriminator: a 1 is one cycle of the high tone, a 0 half a cycle of the low tone (f / 2).
pub fn slice_ffsk(disc_in: &[f32], rate: f64) -> FskResult {
    let mut r = FskResult::default();
    if disc_in.len() < (0.2 * rate) as usize {
        return r;
    }
    // the audio is below about 1.2 kHz: a boxcar of 1 / 3000 s (two passes) takes the noise off the zero crossings
    let l = ((rate / 3000.0) as usize).max(2);
    let boxcar = |inp: &[f32]| -> Vec<f32> {
        let mut out = vec![0f32; inp.len()];
        let mut acc = 0.0f64;
        for i in 0..inp.len() {
            acc += f64::from(inp[i]);
            if i >= l {
                acc -= f64::from(inp[i - l]);
            }
            out[i] = (acc / l.min(i + 1) as f64) as f32;
        }
        out
    };
    let disc = boxcar(&boxcar(disc_in));
    let lo = pct(&disc, 0.05);
    let hi = pct(&disc, 0.95);
    let mid = pct(&disc, 0.5);
    if hi - lo < 0.1 {
        return r;
    }
    let e = find_edges(&disc, rate, mid, 0.12 * (hi - lo));
    if e.len() < 60 {
        return r;
    }
    let iv: Vec<f64> = e.windows(2).map(|w| w[1] - w[0]).collect();
    let mut sv = iv.clone();
    sv.sort_by(f64::total_cmp);
    let p10 = sv[sv.len() / 10];
    let mut sh: Vec<f64> = iv
        .iter()
        .copied()
        .filter(|&d| d >= 0.75 * p10 && d <= 1.3 * p10)
        .collect();
    if sh.len() < 20 {
        return r;
    }
    sh.sort_by(f64::total_cmp);
    let u = sh[sh.len() / 2];
    let one = |d: f64| (d / u - 1.0).abs() < 0.3;
    let two = |d: f64| (d / u - 2.0).abs() < 0.4;
    let n1 = iv.iter().filter(|&&d| one(d)).count() as f64;
    let n2 = iv.iter().filter(|&&d| !one(d) && two(d)).count() as f64;
    let tot = iv.len() as f64;
    if (n1 + n2) / tot < 0.85 || n1 / tot < 0.15 || n2 / tot < 0.1 {
        return r;
    }
    {
        // grammar: between two 2u intervals the 1u intervals come in pairs (a high tone symbol is two half cycles)
        let (mut runs1, mut even, mut cnt) = (0, 0, 0);
        let mut seen2 = false;
        for &d in &iv {
            if one(d) {
                cnt += 1;
            } else if two(d) {
                if seen2 {
                    runs1 += 1;
                    if cnt % 2 == 0 {
                        even += 1;
                    }
                }
                seen2 = true;
                cnt = 0;
            }
        }
        if runs1 < 10 || (even as f64) < 0.9 * runs1 as f64 {
            return r;
        }
    }
    let mut runs: Vec<Vec<u8>> = vec![Vec::new()];
    for &d in &iv {
        if one(d) {
            if let Some(x) = runs.last_mut() {
                x.push(1);
            }
        } else if two(d) {
            if let Some(x) = runs.last_mut() {
                x.push(2);
            }
        } else if runs.last().is_some_and(|x| !x.is_empty()) {
            runs.push(Vec::new());
        }
    }
    let mut err_all = 0usize;
    for run in &runs {
        if run.len() < 24 {
            continue;
        }
        let mut best: (usize, Vec<u8>) = (usize::MAX, Vec::new());
        for par in 0..2 {
            let mut bits = Vec::new();
            let mut err = 0;
            let mut i = par;
            while i < run.len() {
                if run[i] == 2 {
                    bits.push(0);
                    i += 1;
                } else if i + 1 < run.len() && run[i + 1] == 1 {
                    bits.push(1);
                    i += 2;
                } else {
                    err += 1;
                    bits.push(0);
                    i += 1;
                }
            }
            if err < best.0 {
                best = (err, bits);
            }
        }
        err_all += best.0;
        r.bits.extend_from_slice(&best.1);
    }
    let n = r.bits.len();
    let changes = r.bits.windows(2).filter(|w| w[0] != w[1]).count();
    if n < 64 || err_all as f64 > 0.03 * n as f64 || (changes as f64) < 0.1 * n as f64 {
        r.bits.clear();
        return r; // (steady tones are not data)
    }
    r.found = true;
    r.ffsk = true;
    r.baud = 1.0 / (2.0 * u);
    r.hi_hz = 1.0 / (2.0 * u);
    r.lo_hz = 0.5 * r.hi_hz;
    r.coherence = 1.0 - err_all as f64 / n as f64;
    r
}

/// Two-level FSK of the discriminator (audio FFSK is tried first): the baud rate from the edges, then the bits read at the centres with a
/// clock that follows the edges.
pub fn slice_fsk(disc: &[f32], rate: f64) -> FskResult {
    let f = slice_ffsk(disc, rate);
    if f.found {
        return f;
    }
    let mut r = FskResult::default();
    if disc.len() < (0.2 * rate) as usize {
        return r;
    }
    let lo = pct(disc, 0.05);
    let hi = pct(disc, 0.95);
    if hi - lo < 0.12 {
        return r; // under about 1 kHz peak to peak at 48 kHz: not FSK
    }
    let mid = 0.5 * (lo + hi);
    let hyst = 0.15 * (hi - lo);
    // two-level data sits near its two levels; a tone (a sine) spends only about 43 % of its time beyond 75 % of its swing
    let far = disc
        .iter()
        .filter(|&&v| (f64::from(v) - mid).abs() > 0.375 * (hi - lo))
        .count();
    if (far as f64) < 0.6 * disc.len() as f64 {
        return r;
    }
    let e = find_edges(disc, rate, mid, hyst);
    let Some((baud, coh)) = estimate_baud(&e) else {
        return r;
    };
    let ph = coherence_at(&e, baud).1;
    let t = 1.0 / baud;
    let mut t0 = ph / TAU * t;
    let end_t = disc.len() as f64 / rate;
    let e0 = e[0];
    if t0 > e0 - 2.0 * t {
        t0 -= ((t0 - (e0 - 2.0 * t)) / t).ceil() * t;
    }
    while t0 < e0 - t {
        t0 += t;
    }
    r.found = true;
    r.baud = baud;
    r.coherence = coh;
    let mut ei = 0;
    let mut c = t0 + 0.5 * t;
    while c < end_t - t {
        let bnd = c - 0.5 * t;
        while ei < e.len() && e[ei] < bnd - 0.5 * t {
            ei += 1;
        }
        // an edge within a quarter bit of the boundary pulls the clock
        if ei < e.len() && (e[ei] - bnd).abs() < 0.25 * t {
            c += 0.15 * (e[ei] - bnd);
        }
        let pos = (c * rate).max(0.0);
        let i = pos as usize;
        if i + 1 >= disc.len() {
            break;
        }
        let x = f64::from(disc[i]) + f64::from(disc[i + 1] - disc[i]) * (pos - i as f64);
        r.bits.push(u8::from(x > mid));
        c += t;
    }
    r
}
