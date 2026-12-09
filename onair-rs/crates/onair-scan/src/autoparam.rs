// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "Auto" detectors (C++ `autoparam/autoparam.cpp`): what can be read from
//! a stretch of audio so a mode need not ask the user.
//!
//! * [`find_fsk_pairs`]: two spectral lines a known shift apart (the tones of
//!   an FSK signal).
//! * [`measure_fsk_baud`]: the symbol rate of an FSK pair from the run
//!   lengths of the keying.
//! * [`analyse_tone_comb`]: the occupied band and tone spacing of a
//!   multi-tone signal.
//! * [`readable_fraction`]: how much of a decoded text reads as text.
//!
//! A receiver confirms a result with a trial decode before it trusts it:
//! these functions only select what is worth a try. Run them on a worker
//! thread (they do FFTs over seconds of audio).

use rustfft::FftPlanner;
use rustfft::num_complex::Complex32;
use std::f64::consts::PI;

fn power_spectrum(x: &[f32], nfft: usize, hop: usize) -> Vec<f64> {
    let mut p = vec![0.0f64; nfft / 2];
    let win: Vec<f32> = (0..nfft)
        .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / nfft as f64).cos()) as f32)
        .collect();
    let fft = FftPlanner::<f32>::new().plan_fft_forward(nfft);
    let mut buf = vec![Complex32::new(0.0, 0.0); nfft];
    let mut frames = 0;
    let mut s = 0;
    while s + nfft <= x.len() {
        for i in 0..nfft {
            let v = x[s + i];
            buf[i] = Complex32::new(if v.is_finite() { v * win[i] } else { 0.0 }, 0.0);
        }
        fft.process(&mut buf);
        for (k, pk) in p.iter_mut().enumerate() {
            *pk += f64::from(buf[k].norm_sqr());
        }
        frames += 1;
        s += hop;
    }
    if frames > 0 {
        for v in &mut p {
            *v /= f64::from(frames);
        }
    }
    p
}

fn median(mut v: Vec<f64>, frac: f64) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let k = ((v.len() as f64 * frac) as usize).min(v.len() - 1);
    let (_, m, _) = v.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
    *m
}

/// A pair of FSK tones.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct FskPair {
    pub low_hz: f64,
    pub shift_hz: f64,
    /// Index into the caller's shift table.
    pub shift_idx: usize,
    /// The weaker line against the floor.
    pub score: f64,
}

/// Pairs of spectral lines (300..3300 Hz) one of `shifts` apart, best
/// first, at most `max_pairs`.
pub fn find_fsk_pairs(
    x: &[f32],
    fs: f64,
    shifts: &[f64],
    max_pairs: usize,
    tol_hz: f64,
) -> Vec<FskPair> {
    const N: usize = 2048;
    let mut out = Vec::new();
    if x.len() < N || shifts.is_empty() || !(fs > 0.0) {
        return out;
    }
    let bin = fs / N as f64;
    let lo = (300.0 / bin).ceil() as usize;
    let hi = (N / 2 - 2).min((3300.0 / bin) as usize);
    if hi <= lo + 2 {
        return out;
    }
    let pw = power_spectrum(x, N, N / 2);
    let fl = median(pw[lo..=hi].to_vec(), 0.5).max(1e-12);
    let mut lines: Vec<(f64, f64)> = Vec::new();
    for k in lo + 1..hi {
        let a = pw[k];
        if a < pw[k - 1] || a <= pw[k + 1] || a < 4.0 * fl {
            continue;
        }
        let (l0, l1, l2) = ((pw[k - 1] + 1e-30).ln(), a.ln(), (pw[k + 1] + 1e-30).ln());
        let den = l0 - 2.0 * l1 + l2;
        let off = if den < 0.0 {
            (0.5 * (l0 - l2) / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        lines.push(((k as f64 + off) * bin, a));
    }
    let max_shift = shifts.iter().copied().fold(0.0, f64::max);
    let mut pairs = Vec::new();
    for i in 0..lines.len() {
        for j in i + 1..lines.len() {
            let d = lines[j].0 - lines[i].0;
            if d > max_shift + tol_hz + 2.0 {
                break;
            }
            let mut si = None;
            let mut best = tol_hz;
            for (q, &s) in shifts.iter().enumerate() {
                if (d - s).abs() < best {
                    best = (d - s).abs();
                    si = Some(q);
                }
            }
            if let Some(q) = si {
                pairs.push(FskPair {
                    low_hz: lines[i].0,
                    shift_idx: q,
                    shift_hz: shifts[q],
                    score: lines[i].1.min(lines[j].1) / fl,
                });
            }
        }
    }
    pairs.sort_by(|a, b| b.score.total_cmp(&a.score));
    for p in &pairs {
        let dup = out
            .iter()
            .any(|q: &FskPair| q.shift_idx == p.shift_idx && (q.low_hz - p.low_hz).abs() < 25.0);
        if !dup && p.score >= 0.15 * pairs[0].score {
            out.push(*p);
        }
        if out.len() >= max_pairs {
            break;
        }
    }
    out
}

/// The symbol rate of an FSK pair.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct FskBaud {
    /// Indices into the caller's table.
    pub best: Option<usize>,
    pub second: Option<usize>,
    /// 0..=1: the margin of the best over the second.
    pub confidence: f64,
}

/// Which of `bauds` fits the run lengths of the keying best (at least 2 s
/// of audio).
pub fn measure_fsk_baud(x: &[f32], fs: f64, low_hz: f64, shift_hz: f64, bauds: &[f64]) -> FskBaud {
    let mut r = FskBaud::default();
    if !(fs > 0.0) || x.len() < (fs * 2.0) as usize || bauds.is_empty() {
        return r;
    }
    let len = ((fs * 0.0035).round() as usize).max(8);
    let mut ba = vec![Complex32::new(0.0, 0.0); len];
    let mut bb = ba.clone();
    let (mut sa, mut sb) = (Complex32::new(0.0, 0.0), Complex32::new(0.0, 0.0));
    let (mut pa, mut pb) = (0.0f64, 0.0f64);
    let wa = 2.0 * PI * low_hz / fs;
    let wb = 2.0 * PI * (low_hz + shift_hz) / fs;
    let mut runs = Vec::new();
    let (mut cur, mut run, mut bi) = (0i32, 0usize, 0usize);
    for (i, &v) in x.iter().enumerate() {
        let v = if v.is_finite() { v } else { 0.0 };
        let ma = Complex32::new(v * pa.cos() as f32, -v * pa.sin() as f32);
        let mb = Complex32::new(v * pb.cos() as f32, -v * pb.sin() as f32);
        pa = (pa + wa) % (2.0 * PI);
        pb = (pb + wb) % (2.0 * PI);
        sa += ma - ba[bi];
        ba[bi] = ma;
        sb += mb - bb[bi];
        bb[bi] = mb;
        bi = (bi + 1) % len;
        let d = if sa.norm_sqr() > sb.norm_sqr() { 1 } else { -1 };
        if i < len {
            cur = d;
            continue;
        }
        if d == cur {
            run += 1;
            continue;
        }
        if run > 0 {
            runs.push(run);
        }
        cur = d;
        run = 1;
    }
    let min_len = 0.4 / 110.0;
    let mut sec = Vec::new();
    let mut acc = 0.0;
    for v in runs {
        let s = v as f64 / fs;
        if s < min_len {
            acc += s;
            continue;
        }
        sec.push(s + acc);
        acc = 0.0;
    }
    if sec.len() < 8 {
        return r;
    }
    let sc: Vec<f64> = bauds
        .iter()
        .map(|&b| {
            sec.iter()
                .map(|s| (2.0 * PI * s * b * 2.0).cos())
                .sum::<f64>()
                / sec.len() as f64
        })
        .collect();
    let mut i1 = 0;
    for b in 1..sc.len() {
        if sc[b] > sc[i1] {
            i1 = b;
        }
    }
    let i2 = (0..sc.len())
        .filter(|&b| b != i1)
        .max_by(|&a, &b| sc[a].total_cmp(&sc[b]));
    r.best = Some(i1);
    r.second = i2;
    r.confidence = match i2 {
        None => 1.0,
        Some(i2) => ((sc[i1] - sc[i2]) / sc[i1].abs().max(0.05)).clamp(0.0, 1.0),
    };
    r
}

/// The occupied band and the tone pitch of a multi-tone signal.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ToneComb {
    pub found: bool,
    pub lo_hz: f64,
    pub hi_hz: f64,
    pub occupied_hz: f64,
    pub centre_hz: f64,
    /// Pitch of the tones; 0 when no comb stands out.
    pub spacing_hz: f64,
    pub snr_db: f64,
}

pub fn analyse_tone_comb(x: &[f32], fs: f64) -> ToneComb {
    const N: usize = 4096;
    let mut r = ToneComb::default();
    if x.len() < N * 2 || !(fs > 0.0) {
        return r;
    }
    let bin = fs / N as f64;
    let pw = power_spectrum(x, N, N / 2);
    let lo = (200.0 / bin) as usize;
    let hi = (N / 2 - 2).min((3600.0 / bin) as usize);
    if hi <= lo + 8 {
        return r;
    }
    let fl = (median(pw[lo..=hi].to_vec(), 0.2) * 1.6).max(1e-12);
    let w = ((5.0 / bin).round() as usize).max(1);
    let sm: Vec<f64> = (lo..=hi)
        .map(|k| {
            let a = k.saturating_sub(w);
            let b = (k + w).min(N / 2 - 1);
            pw[a..=b].iter().sum::<f64>() / (b - a + 1) as f64
        })
        .collect();
    let thr = 3.0 * fl;
    let gap = (300.0 / bin) as usize;
    let (mut best_a, mut best_b, mut best_p) = (None, 0usize, 0.0);
    let (mut a, mut b, mut acc) = (None::<usize>, 0usize, 0.0);
    for (k, &v) in sm.iter().enumerate() {
        if v < thr {
            continue;
        }
        if a.is_none() || k - b > gap {
            if a.is_some() && acc > best_p {
                best_p = acc;
                best_a = a;
                best_b = b;
            }
            a = Some(k);
            acc = 0.0;
        }
        b = k;
        acc += v;
    }
    if a.is_some() && acc > best_p {
        best_a = a;
        best_b = b;
    }
    let Some(ba) = best_a else {
        return r;
    };
    r.lo_hz = (lo + ba) as f64 * bin;
    r.hi_hz = (lo + best_b) as f64 * bin;
    r.occupied_hz = r.hi_hz - r.lo_hz;
    r.centre_hz = (r.lo_hz + r.hi_hz) / 2.0;
    let max_v = sm[ba..=best_b].iter().copied().fold(0.0, f64::max);
    r.snr_db = 10.0 * (max_v / fl).log10();
    let l = best_b - ba + 1;
    if l > 8 {
        let mut v: Vec<f64> = (0..l).map(|k| (pw[lo + ba + k] + fl * 0.1).ln()).collect();
        let mean = v.iter().sum::<f64>() / l as f64;
        for d in &mut v {
            *d -= mean;
        }
        let r0: f64 = v.iter().map(|d| d * d).sum();
        let min_lag = ((7.0 / bin) as usize).max(3);
        let max_lag = (l / 2).min((520.0 / bin) as usize);
        if max_lag > min_lag {
            let mut ac = vec![0.0; max_lag + 2];
            for lag in min_lag - 1..=max_lag + 1 {
                if lag + 1 >= l {
                    break;
                }
                let c: f64 = (0..l - lag).map(|k| v[k] * v[k + lag]).sum();
                ac[lag] = c / ((l - lag) as f64 / l as f64);
            }
            let best = ac[min_lag..=max_lag].iter().copied().fold(0.0, f64::max);
            if best > 0.2 * r0 {
                for lag in min_lag..=max_lag {
                    if ac[lag] > ac[lag - 1] && ac[lag] >= ac[lag + 1] && ac[lag] >= 0.6 * best {
                        r.spacing_hz = lag as f64 * bin;
                        break;
                    }
                }
            }
        }
    }
    r.found = r.snr_db >= 4.0;
    r
}

/// The fraction of letters, digits, spaces and common punctuation.
pub fn readable_fraction(t: &str) -> f64 {
    if t.is_empty() {
        return 0.0;
    }
    let good = t
        .bytes()
        .filter(|&c| c.is_ascii_alphanumeric() || b" \n\r.,-/?':".contains(&c))
        .count();
    good as f64 / t.len() as f64
}

#[cfg(test)]
mod tests {
    use super::*;

    const FS: f64 = 8000.0;

    fn rng(seed: &mut u64) -> f32 {
        *seed = seed
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        ((*seed >> 40) as f32 / (1u64 << 24) as f32) - 0.5
    }

    /// FSK at `baud` with tones `lo` and `lo + shift`, random bits.
    fn fsk(lo: f64, shift: f64, baud: f64, secs: f64) -> Vec<f32> {
        let n = (FS * secs) as usize;
        let mut seed = 11;
        let spb = FS / baud;
        let mut ph = 0.0f64;
        let mut bit = false;
        let mut out = Vec::with_capacity(n);
        for i in 0..n {
            if (i as f64 % spb) < 1.0 {
                bit = rng(&mut seed) > 0.0;
            }
            let f = if bit { lo + shift } else { lo };
            ph += 2.0 * PI * f / FS;
            out.push(ph.sin() as f32 * 0.5 + rng(&mut seed) * 0.05);
        }
        out
    }

    #[test]
    fn fsk_pair_and_baud() {
        let x = fsk(1275.0, 170.0, 45.45, 6.0);
        let p = find_fsk_pairs(&x, FS, &[85.0, 170.0, 425.0, 850.0], 3, 10.0);
        assert!(!p.is_empty());
        assert_eq!(p[0].shift_idx, 1);
        assert!((p[0].low_hz - 1275.0).abs() < 8.0, "{:?}", p[0]);
        let b = measure_fsk_baud(&x, FS, p[0].low_hz, 170.0, &[45.45, 50.0, 75.0, 100.0]);
        assert_eq!(b.best, Some(0), "{b:?}");
        // A rate and its half score the same (as in the C++): 75 baud has no half in the list.
        let x = fsk(1000.0, 425.0, 75.0, 6.0);
        let b = measure_fsk_baud(&x, FS, 1000.0, 425.0, &[45.45, 50.0, 75.0, 100.0]);
        assert_eq!(b.best, Some(2), "{b:?}");
    }

    #[test]
    fn tone_comb() {
        // 16 tones 62.5 Hz apart from 1000 Hz
        let n = (FS * 4.0) as usize;
        let mut seed = 5;
        let x: Vec<f32> = (0..n)
            .map(|i| {
                let t = i as f64 / FS;
                let s: f64 = (0..16)
                    .map(|k| (2.0 * PI * (1000.0 + 62.5 * k as f64) * t + k as f64).sin())
                    .sum();
                (s * 0.05) as f32 + rng(&mut seed) * 0.01
            })
            .collect();
        let r = analyse_tone_comb(&x, FS);
        assert!(r.found);
        assert!(
            (r.lo_hz - 1000.0).abs() < 15.0 && (r.hi_hz - 1937.5).abs() < 15.0,
            "{r:?}"
        );
        assert!((r.spacing_hz - 62.5).abs() < 4.0, "{r:?}");
    }

    #[test]
    fn empty_and_bad_input() {
        assert!(find_fsk_pairs(&[], FS, &[170.0], 3, 10.0).is_empty());
        assert_eq!(
            measure_fsk_baud(&[0.0; 10], FS, 1000.0, 170.0, &[50.0]).best,
            None
        );
        assert!(!analyse_tone_comb(&vec![f32::NAN; 20_000], FS).found);
        assert!(!analyse_tone_comb(&vec![0.0; 20_000], FS).found);
        assert_eq!(readable_fraction(""), 0.0);
        assert_eq!(readable_fraction("CQ CQ DE X"), 1.0);
        assert!(readable_fraction("\u{1}\u{2}ab") < 0.6);
    }
}
