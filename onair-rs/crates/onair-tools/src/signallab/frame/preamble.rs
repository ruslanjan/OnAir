// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Length of the alternating run that starts at `from`.
pub fn preamble_length(b: &[u8], from: usize) -> usize {
    if from >= b.len() {
        return 0;
    }
    let mut i = from + 1;
    while i < b.len() && b[i] != b[i - 1] {
        i += 1;
    }
    i - from
}

/// Find a pattern allowing `max_err` bit errors; the positions just after it.
pub fn find_pattern(b: &[u8], pat: &[u8], max_err: usize, from: usize) -> Vec<usize> {
    let mut out = Vec::new();
    let l = pat.len();
    if l == 0 || b.len() < l {
        return out;
    }
    let mut i = from;
    while i + l <= b.len() {
        let mut e = 0;
        for k in 0..l {
            e += (b[i + k] != pat[k]) as usize;
            if e > max_err {
                break;
            }
        }
        if e <= max_err {
            out.push(i + l);
            i += l;
        } else {
            i += 1;
        }
    }
    out
}

/// Normalised autocorrelation of the bit stream (+1 / -1) up to `max_lag`.
pub fn bit_autocorr(b: &[u8], max_lag: usize) -> Vec<f64> {
    let mut r = vec![0.0; max_lag + 1];
    let n = b.len();
    if n < 4 {
        return r;
    }
    let nn = next_pow2(2 * n);
    let mut a = vec![Complex64::new(0.0, 0.0); nn];
    for i in 0..n {
        a[i] = Complex64::new(if b[i] != 0 { 1.0 } else { -1.0 }, 0.0);
    }
    fft(&mut a, false);
    for v in a.iter_mut() {
        *v = Complex64::new(v.norm_sqr(), 0.0);
    }
    fft(&mut a, true);
    for l in 0..=max_lag.min(n - 1) {
        r[l] = a[l].re / (n - l) as f64;
    }
    r
}

/// The start and length of the longest periodic run (period 2, 4, 6, 8) or
/// long constant run that starts in the first part of the stream.
pub(super) fn longest_preamble(s: &[u8]) -> (usize, usize) {
    let (mut best, mut at) = (0usize, 0usize);
    let lim = (s.len() * 2 / 5).max(16);
    let mut i = 0;
    while i < lim && i < s.len() {
        let mut e = i + 1;
        while e < s.len() && s[e] == s[i] {
            e += 1;
        }
        if e - i >= 16 && e - i > best {
            best = e - i;
            at = i;
        }
        i = e;
    }
    for p in [2usize, 4, 6, 8] {
        let mut i = p;
        while i < s.len() && i < lim + p {
            if s[i] != s[i - p] {
                i += 1;
                continue;
            }
            let st = i - p;
            let mut e = i;
            while e < s.len() && s[e] == s[e - p] {
                e += 1;
            }
            let mixed = (st + 1..st + p).any(|k| s[k] != s[st]);
            let len = e - st;
            if mixed && len >= (4 * p).max(12) && len > best + if p > 2 { 4 } else { 0 } {
                best = len;
                at = st;
            }
            i = e + 1;
        }
    }
    (at, best)
}

pub(super) fn agree(a: &[u8], pa: usize, b: &[u8], pb: usize, n: usize, inv: bool) -> f64 {
    let (mut ok, mut t) = (0usize, 0usize);
    for k in 0..n {
        if pa + k >= a.len() || pb + k >= b.len() {
            break;
        }
        t += 1;
        ok += ((a[pa + k] ^ inv as u8) == b[pb + k]) as usize;
    }
    if t > 0 { ok as f64 / t as f64 } else { 0.0 }
}

/// Runs, alternations and any pattern of period up to 8 are not sync words.
pub(super) fn trivial(v: u32, bits: u32) -> bool {
    let m = if bits >= 32 {
        u32::MAX
    } else {
        (1 << bits) - 1
    };
    let v = v & m;
    (1..=8).any(|p| ((v >> p) ^ v) & (m >> p) == 0)
}

/// Adds the variants of a sync word: other starts and lengths (whole bytes
/// mostly), each a little lower in score. `maj_at(k)` gives the shared bit at
/// k (k < 0 reaches back into the preamble), `rate(start, pattern)` the score
/// and the hits.
pub(super) fn add_variants(
    out: &mut Vec<SyncCandidate>,
    maj_at: &dyn Fn(i64) -> Option<u8>,
    lc: usize,
    min_len: usize,
    max_len: usize,
    rate: RateFn<'_>,
) {
    let make = |start: i64, len: usize, pen: f64, out: &mut Vec<SyncCandidate>| {
        let mut pattern = Vec::with_capacity(len);
        for k in start..start + len as i64 {
            match maj_at(k) {
                Some(b) => pattern.push(b),
                None => return,
            }
        }
        if out.iter().any(|e| e.pattern == pattern) {
            return;
        }
        let (sc, hits) = rate(start, &pattern);
        out.push(SyncCandidate {
            pattern,
            score: sc - pen,
            hits,
            inverted: false,
        });
    };
    let l = lc.min(max_len);
    let r = l % 8;
    if l >= 16 && r != 0 && r <= 3 {
        make(0, l - r, 0.0, out);
    } else if r >= 5 {
        make(-((8 - r) as i64), l + (8 - r), 0.0, out);
    } else {
        make(0, l, 0.0, out);
    }
    let mut pen = 0.01;
    for back in 0..=7i64 {
        let mut len = 8;
        while len <= max_len {
            if len + 8 > min_len && (len >= 16 || lc < 16) && len <= lc + back as usize {
                make(-back, len, pen, out);
                pen += 0.002;
            }
            len += 8;
        }
    }
}
