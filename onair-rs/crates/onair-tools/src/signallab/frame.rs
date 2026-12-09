// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Stage 5a: preamble, sync word and frame length. Bursty input: the bursts
//! are aligned at the end of their preamble and the leading bits they all
//! agree on are the sync word. Continuous input: the commonest non-trivial
//! window, grown to the pattern its occurrences share, and the bit-stream
//! autocorrelation for the frame period.

use super::Bits;
use super::linecode::invert;
use crate::util::{fft, next_pow2};
use num_complex::Complex64;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct SyncCandidate {
    pub pattern: Bits,
    pub score: f64,
    pub hits: usize,
    pub inverted: bool,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct FrameInfo {
    /// Alternating bits before the sync word (typical).
    pub preamble_bits: usize,
    /// The best sync word.
    pub sync: SyncCandidate,
    pub sync_candidates: Vec<SyncCandidate>,
    /// Payload bits after the sync word, or the shortest when they vary.
    pub frame_bits: usize,
    pub variable_length: bool,
    /// Continuous streams: lags of the autocorrelation peaks.
    pub autocorr_peaks: Vec<usize>,
    /// The payloads after the sync word, aligned.
    pub frames: Vec<Bits>,
    /// Where each one started (bit index in its stream).
    pub frame_start: Vec<usize>,
    /// Which input stream.
    pub frame_stream: Vec<usize>,
}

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
fn longest_preamble(s: &[u8]) -> (usize, usize) {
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

fn agree(a: &[u8], pa: usize, b: &[u8], pb: usize, n: usize, inv: bool) -> f64 {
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
fn trivial(v: u32, bits: u32) -> bool {
    let m = if bits >= 32 {
        u32::MAX
    } else {
        (1 << bits) - 1
    };
    let v = v & m;
    (1..=8).any(|p| ((v >> p) ^ v) & (m >> p) == 0)
}

/// Scores a sync pattern at a start: (score, hits).
type RateFn<'a> = &'a dyn Fn(i64, &[u8]) -> (f64, usize);

/// Adds the variants of a sync word: other starts and lengths (whole bytes
/// mostly), each a little lower in score. `maj_at(k)` gives the shared bit at
/// k (k < 0 reaches back into the preamble), `rate(start, pattern)` the score
/// and the hits.
fn add_variants(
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

pub fn find_sync_candidates(
    streams: &[Bits],
    min_len: usize,
    max_len: usize,
) -> Vec<SyncCandidate> {
    let mut out: Vec<SyncCandidate> = Vec::new();
    // ---- bursts: align at the end of the preamble
    let ss: Vec<&Bits> = streams.iter().filter(|s| s.len() >= min_len + 8).collect();
    if ss.len() >= 2 {
        let pe: Vec<usize> = ss
            .iter()
            .map(|s| {
                let p = longest_preamble(s);
                if p.1 >= 8 { p.0 + p.1 } else { 0 }
            })
            .collect();
        let w = max_len + 16;
        let mut pos = vec![0i64; ss.len()];
        let mut inv = vec![false; ss.len()];
        pos[0] = pe[0] as i64;
        for j in 1..ss.len() {
            let mut best = -1.0;
            for d in -3i64..=3 {
                let p = pe[j] as i64 + d;
                if p < 0 {
                    continue;
                }
                for iv in [false, true] {
                    let a = agree(ss[0], pe[0], ss[j], p as usize, max_len, iv);
                    if a > best + 1e-9 || ((a - best).abs() < 1e-9 && d == 0 && !iv) {
                        best = a;
                        pos[j] = p;
                        inv[j] = iv;
                    }
                }
            }
        }
        // majority bit and agreement at offset k from the aligned preamble end
        let maj = |k: i64| -> Option<(u8, f64)> {
            let (mut ones, mut n) = (0usize, 0usize);
            for j in 0..ss.len() {
                let p = pos[j] + k;
                if p < 0 || p >= ss[j].len() as i64 {
                    continue;
                }
                ones += (ss[j][p as usize] ^ inv[j] as u8) as usize;
                n += 1;
            }
            if n < ss.len() * 3 / 4 || n < 2 {
                return None;
            }
            Some(((ones * 2 > n) as u8, ones.max(n - ones) as f64 / n as f64))
        };
        let mut lc = 0usize;
        let mut agg_sum = 0.0;
        for k in 0..w {
            match maj(k as i64) {
                Some((_, ag)) if ag >= 0.85 => {
                    agg_sum += ag;
                    lc += 1;
                }
                _ => break,
            }
        }
        if lc >= min_len {
            let n_ss = ss.len();
            add_variants(
                &mut out,
                &|k| maj(k).map(|v| v.0),
                lc,
                min_len,
                max_len,
                &|start, pat| {
                    let mut hits = 0;
                    for j in 0..n_ss {
                        if pos[j] + start >= 0
                            && agree(pat, 0, ss[j], (pos[j] + start) as usize, pat.len(), inv[j])
                                >= 0.9
                        {
                            hits += 1;
                        }
                    }
                    (
                        hits as f64 / n_ss as f64
                            * (agg_sum / lc as f64)
                            * (pat.len() as f64 / 16.0).min(1.0)
                            + 0.5,
                        hits,
                    )
                },
            );
        }
    }
    // ---- repeated windows (continuous streams, or several frames per burst)
    {
        const K: u32 = 16;
        let km = (1u32 << K) - 1;
        let mut occ: HashMap<u32, Vec<(usize, usize)>> = HashMap::new();
        for (si, s) in streams.iter().enumerate() {
            let mut v = 0u32;
            for i in 0..s.len() {
                v = ((v << 1) | s[i] as u32) & km;
                if i + 1 >= K as usize && !trivial(v, K) {
                    let o = occ.entry(v).or_default();
                    if o.len() < 4096 {
                        o.push((si, i + 1));
                    }
                }
            }
        }
        let mut top: Vec<(usize, u32)> = occ
            .iter()
            .filter(|(_, v)| v.len() >= 3)
            .map(|(k, v)| (v.len(), *k))
            .collect();
        top.sort_by(|a, b| b.cmp(a));
        let total_bits: usize = streams.iter().map(|s| s.len()).sum();
        for &(_, key) in top.iter().take(6) {
            let o = &occ[&key];
            let ninv = occ.get(&(!key & km)).map(|v| v.len()).unwrap_or(0);
            let bit_at = |p: &(usize, usize), off: i64| -> Option<u8> {
                let i = p.1 as i64 + off;
                let s = &streams[p.0];
                if i >= 0 && i < s.len() as i64 {
                    Some(s[i as usize])
                } else {
                    None
                }
            };
            let column = |k: i64| -> (usize, usize) {
                let (mut ones, mut n) = (0usize, 0usize);
                for p in o {
                    if let Some(b) = bit_at(p, k) {
                        ones += b as usize;
                        n += 1;
                    }
                }
                (ones, n)
            };
            let agreeing = |k: i64| {
                let (ones, n) = column(k);
                !(n < o.len() * 3 / 4 || (ones.max(n - ones) as f64) < 0.9 * n as f64)
            };
            let mut left = -(K as i64);
            while -left < 2 * max_len as i64 && agreeing(left - 1) {
                left -= 1;
            }
            let mut right = 0i64;
            while right < max_len as i64 && agreeing(right) {
                right += 1;
            }
            let mut r: Bits = (left..right)
                .map(|k| {
                    let (ones, n) = column(k);
                    (ones * 2 > n) as u8
                })
                .collect();
            let inverted = ninv > o.len();
            if inverted {
                r = invert(&r);
            }
            // the sync word sits after the preamble: start where the
            // alternation (or a constant run, or a periodic run) stops
            let mut lead = preamble_length(&r, 0);
            let mut run = 1;
            while run < r.len() && r[run] == r[0] {
                run += 1;
            }
            lead = lead.max(run);
            let lp = longest_preamble(&r);
            if lp.0 == 0 {
                lead = lead.max(lp.1);
            }
            let rs = if lead >= 6 { lead } else { 0 };
            if r.len() < rs + min_len {
                continue;
            }
            let mut d: Vec<usize> = o
                .windows(2)
                .filter(|w| w[0].0 == w[1].0)
                .map(|w| w[1].1 - w[0].1)
                .collect();
            let mut reg = 0.0;
            if d.len() >= 2 {
                d.sort_unstable();
                let med = d[d.len() / 2];
                let near = d
                    .iter()
                    .filter(|v| **v + 2 >= med && **v <= med + 2)
                    .count();
                reg = near as f64 / d.len() as f64;
            }
            let expect = total_bits as f64 / (1u64 << K) as f64;
            let hits = if inverted { ninv } else { o.len() };
            let before = out.len();
            let rr = r.clone();
            add_variants(
                &mut out,
                &|k| {
                    let i = rs as i64 + k;
                    if i >= 0 && i < rr.len() as i64 {
                        Some(rr[i as usize])
                    } else {
                        None
                    }
                },
                r.len() - rs,
                min_len,
                max_len,
                &|_, pat| {
                    (
                        (hits as f64 / (expect + 3.0) / 4.0).min(1.0)
                            * (pat.len() as f64 / 24.0).min(1.0)
                            * (0.6 + 0.4 * reg),
                        hits,
                    )
                },
            );
            for c in out.iter_mut().skip(before) {
                c.inverted = inverted;
            }
            if out.len() > before {
                break; // the commonest window found the frame; the rest are its neighbours
            }
        }
    }
    out.sort_by(|a, b| b.score.total_cmp(&a.score));
    out
}

pub fn find_frames(streams: &[Bits]) -> FrameInfo {
    let mut fi = FrameInfo {
        sync_candidates: find_sync_candidates(streams, 8, 32),
        ..Default::default()
    };
    let mut pl: Vec<usize> = streams
        .iter()
        .map(|s| longest_preamble(s).1)
        .filter(|l| *l >= 8)
        .collect();
    if !pl.is_empty() {
        pl.sort_unstable();
        fi.preamble_bits = pl[pl.len() / 2];
    }
    if streams.len() == 1 && streams[0].len() > 256 {
        let r = bit_autocorr(&streams[0], (streams[0].len() / 3).min(4096));
        let mut pk: Vec<(f64, usize)> = Vec::new();
        for l in 24..r.len().saturating_sub(1) {
            if r[l] > r[l - 1] && r[l] >= r[l + 1] && r[l] > 0.1 {
                pk.push((r[l], l));
            }
        }
        pk.sort_by(|a, b| b.0.total_cmp(&a.0).then(b.1.cmp(&a.1)));
        fi.autocorr_peaks = pk.iter().take(5).map(|p| p.1).collect();
    }
    if fi.sync_candidates.is_empty() {
        for (i, s) in streams.iter().enumerate() {
            fi.frames.push(s.clone());
            fi.frame_start.push(0);
            fi.frame_stream.push(i);
        }
        return fi;
    }
    let mut f = frames_for(streams, &fi.sync_candidates[0], 0);
    f.sync_candidates = fi.sync_candidates;
    f.preamble_bits = fi.preamble_bits;
    f.autocorr_peaks = fi.autocorr_peaks;
    f
}

/// The frames that follow each occurrence of the sync word (or its inverse);
/// `frame_bits` 0: up to the next one or the end of the stream.
pub fn frames_for(streams: &[Bits], sync: &SyncCandidate, frame_bits: usize) -> FrameInfo {
    let mut fi = FrameInfo {
        sync: sync.clone(),
        ..Default::default()
    };
    let p = &sync.pattern;
    let pinv = invert(p);
    // short words must match exactly
    let max_err = if p.len() >= 24 { p.len() / 12 } else { 0 };
    for (si, s) in streams.iter().enumerate() {
        let mut at: Vec<(usize, bool)> = Vec::new();
        if p.is_empty() {
            at.push((0, false));
        } else {
            at.extend(
                find_pattern(s, p, max_err, 0)
                    .into_iter()
                    .map(|q| (q, false)),
            );
            at.extend(
                find_pattern(s, &pinv, max_err, 0)
                    .into_iter()
                    .map(|q| (q, true)),
            );
        }
        at.sort_unstable();
        for k in 0..at.len() {
            let st = at[k].0;
            let mut en = if k + 1 < at.len() {
                at[k + 1].0.saturating_sub(p.len())
            } else {
                s.len()
            };
            if frame_bits > 0 {
                en = en.min(st + frame_bits);
            }
            if en <= st + 8 {
                continue;
            }
            let mut f = s[st..en].to_vec();
            if at[k].1 {
                f = invert(&f);
            }
            fi.frames.push(f);
            fi.frame_start.push(st);
            fi.frame_stream.push(si);
        }
    }
    fi.sync.hits = fi.frames.len();
    if fi.frames.is_empty() {
        return fi;
    }
    if frame_bits > 0 {
        fi.frame_bits = frame_bits;
        return fi;
    }
    let mut len: Vec<usize> = fi.frames.iter().map(|f| f.len()).collect();
    len.sort_unstable();
    // the last frame of a continuous stream is cut short: judge on the others
    let lmin = if len.len() > 3 { len[1] } else { len[0] };
    let lmed = len[len.len() / 2];
    fi.variable_length = lmed > lmin + 16;
    let mut fb = lmin;
    if fb % 8 <= 4 && fb >= 16 {
        fb -= fb % 8;
    }
    fi.frame_bits = fb;
    if !fi.variable_length {
        let mut keep = Vec::new();
        let mut ks = Vec::new();
        let mut kst = Vec::new();
        for i in 0..fi.frames.len() {
            if fi.frames[i].len() < fb {
                continue;
            }
            keep.push(fi.frames[i][..fb].to_vec());
            ks.push(fi.frame_start[i]);
            kst.push(fi.frame_stream[i]);
        }
        fi.frames = keep;
        fi.frame_start = ks;
        fi.frame_stream = kst;
    }
    fi
}
