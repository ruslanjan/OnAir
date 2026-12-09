// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The analysis of one capture.

use super::*;

/// Analyse one capture `x` at `rate`.
pub(super) fn analyse_capture(x: &[Complex32], rate: f64, cfg: &Cfg) -> Option<WbResult> {
    let spec = spectrum_measure(x, rate, cfg.fft, Win::Hann, cfg.band_lo, cfg.band_hi)?;
    let mut r = WbResult {
        duty: 1.0,
        ..WbResult::default()
    };
    let user_band = cfg.band_hi > cfg.band_lo;
    r.signal = spec.snr_db >= 3.0 && spec.obw_hz < 0.95 * rate;
    if !r.signal {
        r.spec = spec;
        return Some(r);
    }
    let (centre, bw) = if user_band {
        (0.5 * (cfg.band_lo + cfg.band_hi), cfg.band_hi - cfg.band_lo)
    } else {
        (spec.centre_hz, spec.obw_hz.max(4.0 * spec.bin_hz))
    };
    // at least 16384 samples of baseband
    let er = (bw * 5.0)
        .max(2000.0)
        .max(16384.0 * rate / x.len() as f64)
        .min(rate);
    let e = extract_band(x, rate, centre, er);
    r.ex_rate = er;
    r.ex_centre = centre;
    // power over time (at most 4000 steps) and the bursts
    let blk = ((e.len() / 4000).max(16)).min(e.len().max(1));
    r.power = e
        .chunks_exact(blk)
        .map(|c| {
            crate::common::db(c.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / blk as f64)
                as f32
        })
        .collect();
    r.power_step = blk as f64 / er;
    (r.bursts, r.burst_thr, r.duty) = detect_bursts(&r.power, r.power_step, 0.0);
    // the signal while it is on: the bursts, joined where the gap between them is under `gap` s (an
    // on-off keyed signal is a train of short bursts; the C++ app joined the bursts alone, which
    // took the off symbols out of OOK)
    let bursts = r.bursts.clone();
    let on = |y: &[Complex32], yr: f64, gap: f64| -> Vec<Complex32> {
        if bursts.is_empty() {
            return y.to_vec();
        }
        let mut groups: Vec<(f64, f64)> = Vec::new();
        for b in &bursts {
            match groups.last_mut() {
                Some(g) if b.start_s - g.1 <= gap => g.1 = b.start_s + b.len_s,
                _ => groups.push((b.start_s, b.start_s + b.len_s)),
            }
        }
        let mut s = Vec::new();
        for (a, z) in groups {
            let a = ((a * yr) as usize).min(y.len());
            let z = ((z * yr) as usize).min(y.len());
            s.extend_from_slice(&y[a..z]);
            if s.len() > 1 << 20 {
                break;
            }
        }
        if s.len() >= 4096 { s } else { y.to_vec() }
    };
    let sig = on(&e, er, f64::INFINITY);
    r.sym = estimate_symbol_rate(&sig, er);
    r.baud = if cfg.baud > 0.0 {
        Some(cfg.baud)
    } else {
        r.sym.as_ref().map(|s| snap_baud(s.baud))
    };
    // demodulation baseband: at least 8 samples a symbol
    let (dsig, dr) = match r.baud {
        Some(b) => {
            let dr = (b * 8.0).max(bw * 2.5).max(2000.0).min(rate);
            let gap = 32.0 / b;
            if (dr - er).abs() > 0.01 * er {
                (on(&extract_band(x, rate, centre, dr), dr, gap), dr)
            } else {
                (on(&e, er, gap), er)
            }
        }
        None => (sig, er),
    };
    // the SNR in the band the guess looks at (1.2 times the occupied width)
    let n0 = lin(spec.floor_db) / (spec.enbw * spec.bin_hz);
    let wide = (1.2 * spec.obw_hz).min(dr);
    let band_snr = (lin(spec.signal_power_db) - n0 * spec.obw_hz).max(0.0) / (n0 * wide).max(1e-30);
    r.guess = guess(&dsig, dr, spec.obw_hz, band_snr, spec.snr_db, r.baud);
    r.demod_kind = cfg.kind.or(r.guess.kind).filter(|k| k.has_bits());
    if let (Some(k), Some(b)) = (r.demod_kind, r.baud) {
        let p = DemodParams {
            kind: k,
            baud: b,
            differential: cfg.differential,
            rolloff: cfg.rolloff,
            bw_hz: spec.obw_hz * 1.2,
            ..DemodParams::default()
        };
        r.demod = Some(demodulate(&dsig, dr, &p));
    }
    r.spec = spec;
    Some(r)
}
