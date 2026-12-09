// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! QRSS / DFCW grabber (slow Morse, elements of 1 .. 120 s). The audio is mixed to the chosen centre (found
//! automatically from the strongest steady narrow tone, or set by hand) and brought to 100 Hz complex. A spectrogram
//! with a window of about half an element is cut from it; the strongest bin in the window is followed as the
//! key-down level (and for DFCW as the frequency that tells a dot from a dash). The element length comes from the
//! data: every candidate from 1 to 120 s is tried and the one under which the run lengths fall on whole multiples
//! wins. Then the runs are read as Morse. DFCW conventions (dot lower, dash upper, the other order selectable, one
//! element between letters, three between words) are the usual amateur ones, not a formal specification.
//! Port of core/src/hamsci/hamsci_qrss.cpp.

use crate::util::{Cd, PI, fft, morse_decode, morse_encode, morse_tokens, next_pow2};

const DEC_RATE: f64 = 100.0;
const DOTS: [f64; 16] = [
    1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 15.0, 20.0, 30.0, 45.0, 60.0, 90.0, 120.0,
];

#[derive(Default)]
struct Track {
    hop_sec: f64,
    level: Vec<f32>,
    freq: Vec<f32>,
    rows: Vec<Vec<f32>>,
    bin_hz: f64,
}

fn make_track(y: &[Cd], rate: f64, dot_sec: f64, span_hz: f64, want_rows: bool) -> Track {
    let mut t = Track::default();
    let w = 32usize.max((dot_sec * 0.5 * rate).round() as usize);
    let n = next_pow2(w * 2);
    let hop = (w / 4).max(1);
    t.hop_sec = hop as f64 / rate;
    t.bin_hz = rate / n as f64;
    let half = 2i64.max((span_hz / 2.0 / t.bin_hz).floor() as i64);
    let win = crate::util::hann(w);
    let mut a = vec![Cd::new(0.0, 0.0); n];
    let mut p: Vec<Vec<f32>> = Vec::new();
    let mut s = 0;
    while s + w <= y.len() {
        for i in 0..n {
            a[i] = if i < w {
                y[s + i] * win[i]
            } else {
                Cd::new(0.0, 0.0)
            };
        }
        fft(&mut a);
        let row: Vec<f32> = (-half..=half)
            .map(|k| a[((k + n as i64) % n as i64) as usize].norm_sqr() as f32)
            .collect();
        p.push(row);
        s += hop;
    }
    if p.is_empty() {
        return t;
    }
    let all: Vec<f32> = p
        .iter()
        .flat_map(|r| r.iter().step_by(2).cloned())
        .collect();
    let noise = (f64::from(crate::util::median_f32(&all)) / 0.69).max(1e-20);
    for r in &p {
        let mut bk = 0;
        for k in 1..r.len() {
            if r[k] > r[bk] {
                bk = k;
            }
        }
        let mut f = bk as f64 - half as f64;
        if bk > 0 && bk + 1 < r.len() {
            let (l, c, rr) = (f64::from(r[bk - 1]), f64::from(r[bk]), f64::from(r[bk + 1]));
            let den = l - 2.0 * c + rr;
            if den < 0.0 {
                f += 0.5 * (l - rr) / den;
            }
        }
        t.freq.push((f * t.bin_hz) as f32);
        t.level
            .push((10.0 * (f64::from(r[bk]).max(1e-20) / noise).log10()) as f32);
        if want_rows {
            t.rows.push(
                r.iter()
                    .map(|&v| (10.0 * (f64::from(v).max(1e-20) / noise).log10()) as f32)
                    .collect(),
            );
        }
    }
    t
}

#[derive(Clone, Copy, Debug)]
struct Run {
    on: bool,
    sec: f64,
    freq: f64,
}

fn two_means(f: &[f64], iters: usize) -> f64 {
    let mut a = f.iter().cloned().fold(f64::INFINITY, f64::min);
    let mut b = f.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
    for _ in 0..iters {
        let (mut sa, mut sb, mut na, mut nb) = (0.0, 0.0, 0, 0);
        for &v in f {
            if (v - a).abs() <= (v - b).abs() {
                sa += v;
                na += 1;
            } else {
                sb += v;
                nb += 1;
            }
        }
        if na > 0 {
            a = sa / na as f64;
        }
        if nb > 0 {
            b = sb / nb as f64;
        }
    }
    0.5 * (a + b)
}

fn runs_of(t: &Track, dfcw: bool) -> Option<(Vec<Run>, f64)> {
    let nf = t.level.len();
    if nf < 20 {
        return None;
    }
    let mut s = t.level.clone();
    s.sort_by(|a, b| a.total_cmp(b));
    let lo = f64::from(s[s.len() * 20 / 100]);
    let hi = f64::from(s[s.len() * 95 / 100]);
    if hi - lo < 6.0 {
        return None;
    }
    let thr = lo + 0.5 * (hi - lo);
    let mut st = vec![0u8; nf];
    if !dfcw {
        for i in 0..nf {
            st[i] = u8::from(f64::from(t.level[i]) > thr);
        }
    } else {
        let f: Vec<f64> = (0..nf)
            .filter(|&i| f64::from(t.level[i]) > thr)
            .map(|i| f64::from(t.freq[i]))
            .collect();
        if f.len() < 8 {
            return None;
        }
        let mid = two_means(&f, 12);
        for i in 0..nf {
            st[i] = if f64::from(t.level[i]) > thr {
                if f64::from(t.freq[i]) > mid { 2 } else { 1 }
            } else {
                0
            };
        }
        let mut sm = st.clone();
        for i in 1..nf - 1 {
            let mut v = [st[i - 1], st[i], st[i + 1]];
            v.sort_unstable();
            sm[i] = v[1];
        }
        st = sm;
    }
    let mut runs = Vec::new();
    let mut cur = st[0];
    let mut start = 0;
    let push = |runs: &mut Vec<Run>, cur: u8, start: usize, end: usize| {
        let dur = (end - start) as f64 * t.hop_sec;
        let mut fr = 0.0;
        if cur != 0 {
            if dfcw {
                fr = if cur == 2 { 1.0 } else { -1.0 };
            } else {
                fr = t.freq[start..end]
                    .iter()
                    .map(|&v| f64::from(v))
                    .sum::<f64>()
                    / (end - start).max(1) as f64;
            }
        }
        runs.push(Run {
            on: cur != 0,
            sec: dur,
            freq: fr,
        });
    };
    for i in 1..nf {
        if st[i] != cur {
            push(&mut runs, cur, start, i);
            cur = st[i];
            start = i;
        }
    }
    push(&mut runs, cur, start, nf);
    // the first and last runs are cut by the ends of the record
    if !runs.is_empty() {
        runs.remove(0);
    }
    runs.pop();
    if runs.len() >= 4 {
        Some((runs, hi - lo))
    } else {
        None
    }
}

/// Least squares element length: every run is about k * T + sg * 0.13 * T (the window lengthens marks and shortens
/// gaps by about 0.13 element each; measured in the C++ tests).
fn refine_dot(runs: &[Run], mut dot: f64, dfcw: bool) -> (f64, f64) {
    const BIAS: f64 = 0.13;
    for _ in 0..6 {
        let (mut num, mut den) = (0.0, 0.0);
        for r in runs {
            let sg = if r.on { 1.0 } else { -1.0 };
            let u = (r.sec - sg * BIAS * dot) / dot;
            let k = if dfcw {
                u.round().max(1.0)
            } else if r.on {
                if u < 2.0 { 1.0 } else { 3.0 }
            } else if u < 2.0 {
                1.0
            } else if u < 5.0 {
                3.0
            } else {
                7.0
            };
            let w = k + sg * BIAS;
            num += r.sec * w;
            den += w * w;
        }
        if den > 0.0 && num > 0.0 {
            dot = num / den;
        }
    }
    (dot, BIAS * dot)
}

fn corrected(runs: &[Run], b: f64) -> Vec<Run> {
    runs.iter()
        .map(|r| Run {
            sec: (r.sec - if r.on { b } else { -b }).max(0.0),
            ..*r
        })
        .collect()
}

fn fit_error(runs: &[Run], dot: f64, dfcw: bool) -> f64 {
    let mut e = 0.0;
    let mut n = 0.0;
    if dfcw && !runs.is_empty() {
        let mut d: Vec<f64> = runs.iter().map(|r| r.sec).collect();
        d.sort_by(|a, b| a.total_cmp(b));
        let p = d[d.len() / 6];
        e += (p / dot - 1.0).abs().min(1.0) * runs.len() as f64 * 0.5;
        n += (runs.len() as f64 * 0.5).floor();
    }
    for r in runs {
        let u = r.sec / dot;
        let best = if dfcw {
            let k = u.round().max(1.0);
            if u < 0.6 { 1.0 } else { (u - k).abs() / k }
        } else if r.on {
            (u - 1.0).abs().min((u - 3.0).abs() / 3.0)
        } else {
            (u - 1.0)
                .abs()
                .min((u - 3.0).abs() / 3.0)
                .min((u - 7.0).abs() / 7.0)
        };
        e += best.min(1.0);
        n += 1.0;
    }
    if n > 0.0 { e / n } else { 1.0 }
}

fn morse_text(runs: &[Run], dot: f64, dfcw: bool, rev: bool) -> String {
    let mut out = String::new();
    let mut code = String::new();
    let flush = |code: &mut String, out: &mut String| {
        if code.is_empty() {
            return;
        }
        out.push_str(morse_decode(code).unwrap_or("?"));
        code.clear();
    };
    let space = |out: &mut String| {
        if !out.is_empty() && !out.ends_with(' ') {
            out.push(' ');
        }
    };
    if !dfcw {
        for r in runs {
            let u = r.sec / dot;
            if r.on {
                code.push(if u < 2.0 { '.' } else { '-' });
            } else if u >= 5.0 {
                flush(&mut code, &mut out);
                space(&mut out);
            } else if u >= 2.0 {
                flush(&mut code, &mut out);
            }
        }
        flush(&mut code, &mut out);
    } else {
        let f: Vec<f64> = runs.iter().filter(|r| r.on).map(|r| r.freq).collect();
        if f.len() < 4 {
            return String::new();
        }
        let mid = two_means(&f, 10);
        for r in runs {
            let k = (r.sec / dot).round().max(1.0) as usize;
            if r.on {
                let upper = r.freq > mid;
                let sym = if upper != rev { '-' } else { '.' };
                for _ in 0..k.min(16) {
                    code.push(sym);
                }
            } else if k >= 3 {
                flush(&mut code, &mut out);
                space(&mut out);
            } else {
                flush(&mut code, &mut out);
            }
        }
        flush(&mut code, &mut out);
    }
    out.trim_end().to_string()
}

/// Test signal: the keyed tone (5 % ramps), `lead_sec` of silence first.
pub fn generate(
    text: &str,
    dot_sec: f64,
    fs: f64,
    tone_hz: f64,
    dfcw: bool,
    shift_hz: f64,
    amp: f64,
    lead_sec: f64,
) -> Vec<f32> {
    let mut keys: Vec<(bool, f64, f64)> = Vec::new();
    for tok in morse_tokens(text) {
        if tok == " " {
            keys.push((false, if dfcw { 3.0 } else { 7.0 }, 0.0));
            continue;
        }
        let code = morse_encode(&tok).unwrap_or("");
        let cs: Vec<char> = code.chars().collect();
        for (i, &c) in cs.iter().enumerate() {
            let dash = c == '-';
            if dfcw {
                keys.push((true, 1.0, if dash { shift_hz } else { 0.0 }));
            } else {
                keys.push((true, if dash { 3.0 } else { 1.0 }, 0.0));
                if i + 1 < cs.len() {
                    keys.push((false, 1.0, 0.0));
                }
            }
        }
        keys.push((false, if dfcw { 1.0 } else { 3.0 }, 0.0));
    }
    let mut y = vec![0f32; (lead_sec * fs).max(0.0) as usize];
    let mut ph = 0.0;
    for (on, u, df) in keys {
        let n = (u * dot_sec * fs).round() as usize;
        let w = 2.0 * PI * (tone_hz + df) / fs;
        for i in 0..n {
            if on {
                ph += w;
                let uu = i as f64 / n as f64;
                let ramp = (uu.min(1.0 - uu) * 20.0).min(1.0);
                y.push((amp * ramp * ph.sin()) as f32);
            } else {
                y.push(0.0);
            }
        }
    }
    y
}

/// What the grabber shows.
#[derive(Clone, Debug, Default)]
pub struct QrssState {
    pub centre_hz: f64,
    /// Element length found (0 = not yet).
    pub dot_sec: f64,
    pub snr_db: f64,
    pub locked: bool,
    pub text: String,
    /// Newest last: power in dB over the noise floor across the window.
    pub rows: Vec<Vec<f32>>,
    pub row_sec: f64,
    pub bin_hz: f64,
    pub span_hz: f64,
}

pub struct QrssGrabber {
    fs: f64,
    dfcw: bool,
    centre: f64,
    span_hz: f64,
    dot_fixed: f64,
    auto: bool,
    pub dfcw_rev: bool,
    input: Vec<f32>,
    dec: Vec<Cd>,
    phase: f64,
    dec_cnt: usize,
    acc: Cd,
    sample_n: u64,
    dec_n: u64,
    rows_done: u64,
    last_search_sec: f64,
    dot_known: f64,
    st: QrssState,
    pub max_rows: usize,
}

mod grabber;

#[cfg(test)]
mod tests;
