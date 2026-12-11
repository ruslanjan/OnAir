// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Audio FSK: data sent as two audio tones on an FM carrier (MPT1327 FFSK
//! 1200 / 1800 Hz, Bell 202 1200 / 2200 Hz).
//!
//! The discriminator of such a carrier is a sine wave whose period changes
//! with the bits, not a set of levels: the level search reads it as 4FSK,
//! and the square of the discriminator has its strongest line at twice a
//! tone (an MPT1327 control channel at 429 MHz read "4FSK, 3600 Bd,
//! Motorola Type II"). The half cycles of the discriminator tell the tones
//! apart: they gather at the two tones, with a few in between where a bit
//! changes.

use super::*;

/// The tone pairs (Hz) and their bit rate.
const PAIRS: [([f64; 2], f64); 2] = [([1200.0, 1800.0], 1200.0), ([1200.0, 2200.0], 1200.0)];

/// Half cycles measured at least, and the share of them each tone needs.
const MIN_HALF: usize = 400;
const MIN_EACH: f64 = 0.12;
const MIN_BOTH: f64 = 0.6;

/// The tone pair of an AFSK carrier, its bit rate and how far the weaker
/// tone's line stands over the discriminator spectrum (dB); `dm` is the
/// discriminator's mean (the carrier offset).
pub(super) fn afsk_test(w: &Work, dm: f64) -> Option<([f64; 2], f64, f64)> {
    let n = w.d.len();
    let fsd = w.fsd;
    // the tones must stand out of a discriminator band that holds them
    if n < 4096 || fsd < 6000.0 {
        return None;
    }
    // a light smoothing (a quarter of the upper tone's cycle) against noise
    let k = ((fsd / 9000.0).round() as usize).max(1);
    let mut s = vec![0f64; n];
    let mut acc = 0.0;
    let mut cnt = 0usize;
    for i in 0..n {
        let v = if w.on[i] { w.d[i] as f64 - dm } else { 0.0 };
        acc += v;
        cnt += 1;
        if cnt > k {
            let j = i - k;
            acc -= if w.on[j] { w.d[j] as f64 - dm } else { 0.0 };
            cnt = k;
        }
        s[i] = acc / cnt as f64;
    }
    // a half cycle counts when it swings to a third of the usual peak: the noise
    // of a quiet carrier (a pause between messages) crosses zero too
    let mut mags: Vec<f64> = s.iter().step_by(7).map(|v| v.abs()).collect();
    mags.sort_by(f64::total_cmp);
    let thr = mags.get(mags.len() * 9 / 10).copied().unwrap_or(0.0) / 3.0;
    // the zero crossings, placed between samples, and the half cycles between them
    let mut last: Option<f64> = None;
    let mut peak = 0.0f64;
    let mut half: Vec<f64> = Vec::new();
    for i in 1..n {
        if !(w.on[i] && w.on[i - 1] && i > k && w.on[i - k]) {
            last = None;
            continue;
        }
        let (a, b) = (s[i - 1], s[i]);
        peak = peak.max(a.abs());
        if (a < 0.0) != (b < 0.0) && a != b {
            let t = (i - 1) as f64 + a / (a - b);
            if let Some(l) = last
                && peak >= thr
            {
                half.push(fsd / (2.0 * (t - l)));
            }
            last = Some(t);
            peak = 0.0;
        }
    }
    if half.len() < MIN_HALF {
        return None;
    }
    let nh = half.len() as f64;
    let share = |f: f64| half.iter().filter(|&&h| (h / f - 1.0).abs() < 0.13).count() as f64 / nh;
    let (pair, rate) = PAIRS.iter().copied().find(|(p, _)| {
        let (lo, hi) = (share(p[0]), share(p[1]));
        lo >= MIN_EACH && hi >= MIN_EACH && lo + hi >= MIN_BOTH
    })?;
    // and both tones are lines of the discriminator's spectrum
    let z: Vec<Complex32> = s.iter().map(|&v| Complex32::new(v as f32, 0.0)).collect();
    let p = power_spec(&z);
    let db = pair
        .iter()
        .map(|&t| {
            let l = find_line(&p, fsd, 0.9 * t, 1.1 * t);
            if l.ok { l.db } else { 0.0 }
        })
        .fold(f64::MAX, f64::min);
    (db >= 10.0).then_some((pair, rate, db))
}

/// The tone spacing (Hz) of a row that is audio FSK.
pub(super) fn afsk_spacing(k: &Known) -> Option<f64> {
    if k.module == Mod::Fm && k.tones == 2 && k.tone_hz > 0.0 {
        Some(k.tone_hz)
    } else if k.mode_id == "packet" {
        // the converted C++ row (APRS: Bell 202, 1200 / 2200 Hz) has no tones
        Some(1000.0)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// FM at 48 kS/s, +-1.5 kHz peak, audio from `tone` (Hz per sample index).
    fn fm(tone: impl Fn(usize) -> f64) -> Vec<Complex32> {
        let fs = 48_000.0;
        let (mut tp, mut ph) = (0.0f64, 0.0f64);
        let mut r = 1u32;
        (0..96_000)
            .map(|i| {
                tp += 2.0 * PI * tone(i) / fs;
                ph += 2.0 * PI * 1500.0 * tp.sin() / fs;
                r = r.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let n = (r >> 8) as f32 / (1u32 << 24) as f32 - 0.5;
                Complex32::new(ph.cos() as f32 + 0.05 * n, ph.sin() as f32 - 0.05 * n)
            })
            .collect()
    }

    #[test]
    fn ffsk_tones_are_found() {
        // 1200 bit/s, a fixed pseudo-random bit pattern: 1 -> 1200 Hz, 0 -> 1800 Hz
        let x = fm(|i| {
            if (i / 40).wrapping_mul(2_654_435_761) >> 7 & 1 == 1 {
                1200.0
            } else {
                1800.0
            }
        });
        let r = identify(
            &x,
            48_000.0,
            &Options {
                rf_hz: 429.05e6,
                ..Options::default()
            },
        );
        assert_eq!(r.f.afsk_hz, [1200.0, 1800.0], "{}", r.summary);
        assert_eq!(r.f.sym_rate, 1200.0);
        assert_eq!(r.cands[0].name, "MPT1327 trunking", "{}", r.headline);
    }

    #[test]
    fn one_tone_is_not_afsk() {
        let x = fm(|_| 1000.0);
        let r = identify(
            &x,
            48_000.0,
            &Options {
                rf_hz: 429.05e6,
                ..Options::default()
            },
        );
        assert_eq!(r.f.afsk_hz, [0.0, 0.0], "{}", r.summary);
    }
}
