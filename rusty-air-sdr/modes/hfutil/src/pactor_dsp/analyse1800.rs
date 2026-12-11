// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The clock line over blocks of 2 s added as powers (a sender clock 50 ppm off smears a 10 s coherent line).
pub(super) fn block_line(e: &[f64], baud: f64, from: usize, to: usize) -> f64 {
    let b = (2.0 * FS) as usize;
    let (mut num, mut den) = (0.0, 0.0);
    let mut b0 = from;
    while b0 + b <= to {
        let (r, _) = line_stat(e, baud, b0, b0 + b);
        if r > 0.0 {
            let seg = &e[b0..b0 + b];
            let mean = seg.iter().sum::<f64>() / b as f64;
            let var: f64 = seg.iter().map(|v| (v - mean) * (v - mean)).sum();
            num += r * var;
            den += var;
        }
        b0 += b;
    }
    if den > 0.0 { num / den } else { 0.0 }
}

/// PACTOR-IV (1800 baud single carrier).
pub(super) fn analyse1800(x: &[f32]) -> Option<Analysis> {
    let n = x.len();
    let nn = n.min((10.0 * FS) as usize);
    if nn < 4 * (2.0 * FS) as usize / 2 {
        return None;
    }
    let xs = &x[n - nn..];
    let baud = 1800.0;
    let h = lowpass_taps(1350.0, 41);
    let (mut best_db, mut best_f) = (-1e9, 1500.0);
    let mut fc = 1220.0;
    while fc <= 1780.0 {
        let z = baseband1500(xs, fc, &h);
        let e: Vec<f64> = z.iter().map(|v| v.norm_sqr()).collect();
        let db = to_db(block_line(&e, baud, 64, nn - 64));
        if db > best_db {
            best_db = db;
            best_f = fc;
        }
        fc += 20.0;
    }
    if best_db < 9.0 {
        return None; // 2 s blocks added as powers: noise alone stays below about 5 dB
    }
    let z = baseband1500(xs, best_f, &h);
    let e: Vec<f64> = z.iter().map(|v| v.norm_sqr()).collect();
    // the symbol timing per 1 s block (the C++ takes one phase for the whole 10 s: a sender clock 60 ppm off then
    // drifts by a symbol and smears the constellation)
    let sps = FS / baud;
    let blk = FS as usize;
    let mut s: Vec<Cd> = Vec::new();
    let mut b0 = 64;
    while b0 + 16 < nn - 64 {
        let b1 = (b0 + blk).min(nn - 64);
        let (_, ph) = line_stat(&e, baud, b0, b1);
        let tau = (-ph.arg() / (2.0 * PI) * sps).rem_euclid(sps);
        let mut t = (b0 as f64 / sps).floor() * sps + tau;
        if t < b0 as f64 {
            t += sps;
        }
        while t < b1 as f64 && t + 2.0 < nn as f64 - 64.0 {
            let i = t.floor() as usize;
            let f = t - i as f64;
            s.push(z[i] * (1.0 - f) + z[i + 1] * f);
            t += sps;
        }
        b0 = b1;
    }
    if s.len() < 500 {
        return None;
    }
    let pw = s.iter().map(|v| v.norm_sqr()).sum::<f64>() / s.len() as f64;
    if pw.is_nan() || pw <= 0.0 {
        return None;
    }
    for v in s.iter_mut() {
        *v /= pw.sqrt();
    }
    // power-law lines: the m-th power of a PSK signal has a line at m times the carrier error; its height tells the order
    let mut nf = 1;
    while nf < s.len() * 2 {
        nf <<= 1;
    }
    let mut fft = crate::common::FftC::new(nf);
    let mut peak_m = |m: i32| -> (f64, f64) {
        let mut v = vec![rusty_air_sdr_core::Complex32::default(); nf];
        for (k, q) in s.iter().enumerate() {
            let p = q.powi(m);
            v[k] = rusty_air_sdr_core::Complex32::new(p.re as f32, p.im as f32);
        }
        fft.forward(&mut v);
        let (mut bi, mut bv) = (0, 0.0f64);
        for (i, c) in v.iter().enumerate() {
            let a2 = c.norm_sqr() as f64;
            if a2 > bv {
                bv = a2;
                bi = i;
            }
        }
        let mut fr = bi as f64 / nf as f64;
        if fr > 0.5 {
            fr -= 1.0;
        }
        (bv.sqrt() / s.len() as f64, fr / m as f64)
    };
    let (p2, f2) = peak_m(2);
    let (p4, f4) = peak_m(4);
    let (p8, f8) = peak_m(8);
    // constant modulus (PSK) or not (QAM): the spread of the symbol power
    let (mut m2, mut m4) = (0.0, 0.0);
    for q in &s {
        let e2 = q.norm_sqr();
        m2 += e2;
        m4 += e2 * e2;
    }
    m2 /= s.len() as f64;
    m4 /= s.len() as f64;
    let cv = m4 / (m2 * m2) - 1.0;
    let (con, f_off) = if p2 > 0.5 {
        (2, f2)
    } else if p4 > 0.7 && cv < 0.28 {
        (4, f4)
    } else if p8 > 0.5 && p4 < 0.3 && cv < 0.28 {
        (8, f8)
    } else if cv >= 0.28 {
        (16, f4) // QAM (16 or 32 points): not told apart here
    } else {
        (0, 0.0)
    };
    let from = s.len() - s.len().min(SYMBOL_PTS);
    Some(Analysis {
        found: true,
        variant: 4,
        baud,
        n_carriers: 1,
        points: s[from..]
            .iter()
            .map(|v| (v.re as f32, v.im as f32))
            .collect(),
        centre_hz: best_f + f_off * baud,
        bw_hz: 2400.0,
        line_db: best_db,
        snr_db: best_db,
        constellation: con,
        symbols: s.len(),
        length_sec: nn as f64 / FS,
        note: format!(
            "1800 baud clock line {best_db:.1} dB; symbol power lines p2 {p2:.2} p4 {p4:.2} p8 {p8:.2}, modulus spread {cv:.2}"
        ),
        ..Analysis::default()
    })
}

/// Analyse a stretch of audio. variant: 2, 3 or 4 selects what to look for; 0 tries all and returns the strongest.
pub fn analyse(x: &[f32], variant: i32) -> Analysis {
    if x.len() < (2.0 * FS) as usize || x.iter().any(|v| !v.is_finite()) {
        return Analysis::default();
    }
    if variant == 4 {
        return analyse1800(x).unwrap_or_default();
    }
    if variant == 0 {
        // the 1800 baud single carrier has a clock line that the 100 baud signals do not: try it first
        if let Some(a4) = analyse1800(x)
            && a4.line_db > 12.0
        {
            return a4;
        }
    }
    analyse100(x, variant).unwrap_or_default()
}
