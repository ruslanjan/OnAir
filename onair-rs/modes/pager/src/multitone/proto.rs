// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Multitone paging analysis (after core/src/multitone/multitone_proto.cpp): FSK slicing of a discriminator recording and the
//! POCSAG-polynomial BCH search on the bits. Nothing here knows the Multitone format (it is not public); it only measures: baud rate, bits,
//! and which 32-bit words pass the BCH(31,21) + even parity check (generator x^10+x^9+x^8+x^6+x^5+x^3+1, as POCSAG) at the best alignment.

use onair_pager::bch::correct_word;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;

/// POCSAG frame sync code word.
pub const POCSAG_SYNC: u32 = 0x7CD2_15D8;
/// The 16-bit word seen in all recordings of the real audio FFSK signal.
pub const SYNC16: u32 = 0x605A;

/// Result of slicing.
#[derive(Debug, Clone, Default)]
pub struct FskResult {
    pub found: bool,
    pub baud: f64,
    pub coherence: f64,
    /// As sliced, polarity +1 (higher frequency = 1).
    pub bits: Vec<u8>,
    /// Audio-frequency FFSK (tones f and 2f, one 2f cycle or one f half cycle per symbol), found from the zero crossings.
    pub ffsk: bool,
    pub lo_hz: f64,
    pub hi_hz: f64,
}

/// One FSK data burst and what can be measured of it.
#[derive(Debug, Clone, Default)]
pub struct Burst {
    pub baud: f64,
    pub nearest_std: &'static str,
    pub coherence: f64,
    pub n_bits: usize,
    pub ffsk: bool,
    pub tone_lo_hz: f64,
    pub tone_hi_hz: f64,
    pub sync_count: usize,
    pub sync16_at: Vec<usize>,
    pub after_sync: String,
    pub manchester: bool,
    pub data_bits: usize,
    pub bits_hex: String,
    pub valid_words: usize,
    pub total_words: usize,
    pub best_run: usize,
    pub repeat_bits: usize,
    pub align: usize,
    pub sync_found: bool,
    pub sync_at: Option<usize>,
    pub words: Vec<u32>,
    pub word_ok: Vec<bool>,
    pub verdict: String,
    pub dup_bits: usize,
    pub data_baud: f64,
    pub marker_bits: usize,
    pub marker: String,
    pub marker_count: usize,
    pub marker_gap: usize,
    pub frame_words: Vec<String>,
    pub doubled_words: usize,
    pub distinct_words: usize,
    pub half_equal_words: usize,
}

/// The `q` quantile of `v` (0 for an empty slice).
pub fn pct(v: &[f32], q: f64) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let mut c = v.to_vec();
    let i = ((q * c.len() as f64) as usize).min(c.len() - 1);
    let (_, x, _) = c.select_nth_unstable_by(i, |a, b| a.total_cmp(b));
    f64::from(*x)
}

/// Edges of a two-level signal: crossings of the mid level, with hysteresis so that noise does not make pairs (seconds).
fn find_edges(v: &[f32], rate: f64, mid: f64, hyst: f64) -> Vec<f64> {
    let mut e = Vec::new();
    if v.len() < 4 {
        return e;
    }
    let mut state = f64::from(v[0]) > mid;
    let mut last_opp = 0usize;
    let cross = |a: usize, e: &mut Vec<f64>| {
        let fa = f64::from(v[a]);
        let fb = f64::from(v[(a + 1).min(v.len() - 1)]);
        let fr = if fb != fa {
            (mid - fa) / (fb - fa)
        } else {
            0.0
        };
        e.push((a as f64 + fr.clamp(0.0, 1.0)) / rate);
    };
    for (i, &x) in v.iter().enumerate().skip(1) {
        let x = f64::from(x);
        if !state {
            if x <= mid {
                last_opp = i;
            } else if x > mid + hyst {
                cross(last_opp, &mut e);
                state = true;
                last_opp = i;
            }
        } else if x >= mid {
            last_opp = i;
        } else if x < mid - hyst {
            cross(last_opp, &mut e);
            state = false;
            last_opp = i;
        }
    }
    e
}

fn coherence_at(e: &[f64], baud: f64) -> (f64, f64) {
    let (mut re, mut im) = (0.0, 0.0);
    for &t in e {
        let a = TAU * baud * t;
        re += a.cos();
        im += a.sin();
    }
    let c = if e.is_empty() {
        0.0
    } else {
        (re * re + im * im).sqrt() / e.len() as f64
    };
    (c, im.atan2(re))
}

/// The baud rate from the edge times: a first guess from the lower end of the intervals, then the best bit clock (edge coherence) around
/// it; a tone (every interval about the same) is not data: at least 12 % of the intervals must be longer than 1.5 bit times.
fn estimate_baud(edges_in: &[f64]) -> Option<(f64, f64)> {
    if edges_in.len() < 12 {
        return None;
    }
    let iv: Vec<f64> = edges_in.windows(2).map(|w| w[1] - w[0]).collect();
    let mut sv = iv.clone();
    sv.sort_by(f64::total_cmp);
    let t0 = sv[sv.len() * 15 / 100];
    if t0 <= 0.0 {
        return None;
    }
    let b0 = 1.0 / t0;
    let e: Vec<f64> = if edges_in.len() > 1200 {
        let st = edges_in.len() as f64 / 1200.0;
        let mut s = Vec::with_capacity(1201);
        let mut x = 0.0;
        while x < edges_in.len() as f64 {
            s.push(edges_in[x as usize]);
            x += st;
        }
        s
    } else {
        edges_in.to_vec()
    };
    let l = (edges_in[edges_in.len() - 1] - edges_in[0]).max(0.05);
    let step = 0.2 / l;
    let (mut bb, mut bc) = (0.0, 0.0);
    let mut b = (0.8 * b0).max(60.0);
    let hi = (1.25 * b0).min(12000.0);
    let mut guard = 0;
    while b <= hi && guard < 200_000 {
        let c = coherence_at(&e, b).0;
        if c > bc {
            bc = c;
            bb = b;
        }
        b += step;
        guard += 1;
    }
    if bc < 0.25 {
        return None;
    }
    let (mut fb, mut fc) = (bb, 0.0);
    let mut b = bb - 2.0 * step;
    while b <= bb + 2.0 * step {
        let c = coherence_at(edges_in, b).0;
        if c > fc {
            fc = c;
            fb = b;
        }
        b += step / 8.0;
    }
    // a clock at half the rate fits whole-bit-time edges almost as well when the data has only long intervals
    let half = fb * 0.5;
    if half >= 60.0 {
        let (mut hc, mut hb) = (0.0, half);
        let mut b = half * 0.97;
        let mut guard = 0;
        while b <= half * 1.03 && guard < 200_000 {
            let c = coherence_at(edges_in, b).0;
            if c > hc {
                hc = c;
                hb = b;
            }
            b += step / 4.0;
            guard += 1;
        }
        if hc >= 0.8 * fc {
            fb = hb;
            fc = hc;
        }
    }
    let long = iv.iter().filter(|&&d| d * fb > 1.5).count();
    (!iv.is_empty() && long as f64 / iv.len() as f64 >= 0.12 && fc >= 0.3).then_some((fb, fc))
}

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

/// What repeats in the bit stream (never what it means): doubled bits, a marker that comes back at a fixed spacing, the words between.
pub fn analyse_framing(bits_in: &[u8], b: &mut Burst) {
    b.dup_bits = 1;
    b.data_baud = b.baud;
    b.marker_bits = 0;
    b.marker.clear();
    b.marker_count = 0;
    b.marker_gap = 0;
    b.frame_words.clear();
    b.doubled_words = 0;
    b.distinct_words = 0;
    b.half_equal_words = 0;
    if bits_in.len() < 96 {
        return;
    }
    // 1. every bit twice in a row?
    let mut bits = bits_in.to_vec();
    for par in 0..2 {
        if b.dup_bits != 1 {
            break;
        }
        let (mut same, mut tot) = (0usize, 0usize);
        let mut i = par;
        while i + 1 < bits_in.len() {
            same += usize::from(bits_in[i] == bits_in[i + 1]);
            tot += 1;
            i += 2;
        }
        if tot >= 48 && same as f64 >= 0.95 * tot as f64 {
            b.dup_bits = 2;
            bits = bits_in[par..].chunks_exact(2).map(|c| c[0]).collect();
        }
    }
    b.data_baud = b.baud / b.dup_bits as f64;
    let n = bits.len();
    if n < 64 {
        return;
    }
    // 2. a pattern of P bits that comes back at distances that are whole multiples of P
    let s: String = bits
        .iter()
        .map(|&x| if x != 0 { '1' } else { '0' })
        .collect();
    let mut best: (usize, String, Vec<usize>, f64) = (0, String::new(), Vec::new(), 0.0);
    for p in 8..=32usize {
        if p > n {
            break;
        }
        let mut m: BTreeMap<&str, Vec<usize>> = BTreeMap::new();
        for i in 0..=n - p {
            m.entry(&s[i..i + p]).or_default().push(i);
        }
        for (pat, pos) in &m {
            if pos.len() < 4 {
                continue;
            }
            let changes = pat.as_bytes().windows(2).filter(|w| w[0] != w[1]).count();
            if changes < 5 {
                continue; // a run of one value is an idle pattern, not a marker
            }
            let (mut fit, mut gaps) = (0usize, 0usize);
            let mut keep = vec![pos[0]];
            for &q in &pos[1..] {
                let g = q - keep[keep.len() - 1];
                if g < p {
                    continue;
                }
                gaps += 1;
                if g % p == 0 {
                    fit += 1;
                }
                keep.push(q);
            }
            if keep.len() < 4 || gaps == 0 || (fit as f64) < 0.8 * gaps as f64 {
                continue;
            }
            let sc = (keep.len() * p) as f64;
            if sc > best.3 + 1e-9 {
                best = (p, pat.to_string(), keep, sc);
            }
        }
    }
    let (p, pat, pos, _) = best;
    if p == 0 {
        return;
    }
    b.marker_bits = p;
    b.marker = pat;
    b.marker_count = pos.len();
    let mut gc: BTreeMap<usize, usize> = BTreeMap::new();
    for w in pos.windows(2) {
        *gc.entry(w[1] - w[0]).or_default() += 1;
    }
    let mut gap = p;
    let mut gn = 0;
    for (&g, &c) in &gc {
        if c > gn {
            gn = c;
            gap = g;
        }
    }
    b.marker_gap = gap;
    // 3. the words between the marker and the next place one gap on
    let mut prev = String::new();
    let mut distinct = BTreeSet::new();
    for &q in &pos {
        if q + gap > n || gap <= p {
            continue;
        }
        let w = s[q + p..q + gap].to_string();
        if b.frame_words.len() < 64 {
            b.frame_words.push(w.clone());
        }
        if w == prev {
            b.doubled_words += 1;
        }
        if w.len() > 8 && (w.len() - 8).is_multiple_of(2) {
            let h = (w.len() - 8) / 2;
            let wb = w.as_bytes();
            let d = (0..h).filter(|&i| wb[8 + i] != wb[8 + h + i]).count();
            if d <= 1 {
                b.half_equal_words += 1;
            }
        }
        distinct.insert(w.clone());
        prev = w;
    }
    b.distinct_words = distinct.len();
}

fn word_at(s: &[u8], i: usize) -> u32 {
    s[i..i + 32]
        .iter()
        .fold(0u32, |w, &x| (w << 1) | u32::from(x & 1))
}

fn valid(w: u32) -> bool {
    let f = correct_word(w);
    w != 0 && w != 0xFFFF_FFFF && f.ok && f.bits == 0
}

/// Best BCH(31,21) + parity alignment of a bit stream: counts, words, POCSAG sync, the 0x605A word, hex, Manchester, repetition, framing and
/// the verdict.
pub fn analyse_bits(bits: &[u8], b: &mut Burst) {
    b.n_bits = bits.len();
    b.bits_hex = bits
        .chunks_exact(8)
        .take(64)
        .map(|c| {
            format!(
                "{:02X}",
                c.iter().fold(0u32, |v, &x| (v << 1) | u32::from(x & 1))
            )
        })
        .collect();
    // the POCSAG sync word anywhere, either polarity
    b.sync_found = false;
    b.sync_at = None;
    let mut w = 0u32;
    for (i, &x) in bits.iter().enumerate() {
        w = (w << 1) | u32::from(x & 1);
        if i < 31 {
            continue;
        }
        if (w ^ POCSAG_SYNC).count_ones() <= 2 || (!w ^ POCSAG_SYNC).count_ones() <= 2 {
            b.sync_found = true;
            b.sync_at = Some(i - 31);
            break;
        }
    }
    // Manchester: every pair 01 or 10 (a 1 is read as 10); pairs 00 or 11 are clock slips (skip one bit)
    b.manchester = false;
    let mut dec = Vec::new();
    {
        let mut slips = 0usize;
        let mut i = 0;
        while i + 1 < bits.len() {
            if (bits[i] & 1) != (bits[i + 1] & 1) {
                dec.push(bits[i] & 1);
                i += 2;
            } else {
                slips += 1;
                i += 1;
            }
        }
        if !b.ffsk && dec.len() >= 32 && slips as f64 <= 0.15 * dec.len() as f64 {
            b.manchester = true;
        }
    }
    let s: &[u8] = if b.manchester { &dec } else { bits };
    b.data_bits = s.len();
    // a pattern that repeats: the smallest shift (8 - 512 bits) at which 92 % of the bits equal the bits that far on
    b.repeat_bits = 0;
    for p in 8..=512usize {
        if p * 3 > s.len() {
            break;
        }
        let n = s.len() - p;
        let same = (0..n).filter(|&i| s[i] == s[i + p]).count();
        if same as f64 >= 0.92 * n as f64 {
            b.repeat_bits = p;
            break;
        }
    }
    // the best alignment of valid 32-bit words (the complement of a word passes as well, so the polarity cannot be told)
    let (mut best_run, mut best_valid, mut best_align, mut best_total, mut best_start) =
        (0, 0, 0, s.len() / 32, 0);
    for al in 0..32usize {
        let (mut run, mut nvalid, mut total, mut b_run, mut b_start, mut run_start) =
            (0, 0, 0, 0, 0, 0);
        let mut i = al;
        while i + 32 <= s.len() {
            total += 1;
            if valid(word_at(s, i)) {
                if run == 0 {
                    run_start = (i - al) / 32;
                }
                nvalid += 1;
                run += 1;
                if run > b_run {
                    b_run = run;
                    b_start = run_start;
                }
            } else {
                run = 0;
            }
            i += 32;
        }
        if b_run > best_run || (b_run == best_run && nvalid > best_valid) || al == 0 {
            (best_run, best_valid, best_align, best_total, best_start) =
                (b_run, nvalid, al, total, b_start);
        }
    }
    b.best_run = best_run;
    b.valid_words = best_valid;
    b.align = best_align;
    b.total_words = best_total;
    b.words.clear();
    b.word_ok.clear();
    let first = if best_run >= 2 {
        best_align + best_start.saturating_sub(1) * 32
    } else {
        best_align
    };
    let mut i = first;
    while i + 32 <= s.len() && b.words.len() < 32 {
        let w = word_at(s, i);
        b.words.push(w);
        b.word_ok.push(valid(w));
        i += 32;
    }
    // the 16-bit word 0x605A, either polarity, up to 1 bit wrong
    b.sync16_at.clear();
    b.after_sync.clear();
    let mut at = Vec::new();
    let mut i = 0;
    while i + 16 <= bits.len() {
        let w = bits[i..i + 16]
            .iter()
            .fold(0u32, |v, &x| (v << 1) | u32::from(x & 1));
        if ((w ^ SYNC16) & 0xFFFF).count_ones() <= 1
            || ((w ^ SYNC16 ^ 0xFFFF) & 0xFFFF).count_ones() <= 1
        {
            at.push(i);
            i += 16;
        } else {
            i += 1;
        }
    }
    b.sync_count = at.len();
    b.sync16_at = at.iter().take(8).copied().collect();
    let from = at
        .windows(2)
        .find(|w| w[1] - w[0] == 16)
        .map(|w| w[1] + 16)
        .or(at.first().map(|&a| a + 16));
    if let Some(from) = from {
        let mut i = from;
        let mut n = 0;
        while i + 16 <= bits.len() && n < 12 {
            let w = bits[i..i + 16]
                .iter()
                .fold(0u32, |v, &x| (v << 1) | u32::from(x & 1));
            b.after_sync.push_str(&format!("{w:04X} "));
            i += 16;
            n += 1;
        }
    }
    b.verdict = if let Some(at) = b.sync_at {
        format!(
            "POCSAG sync word 0x7CD215D8 found at bit {at}: this stream is standard POCSAG framing, read it in the POCSAG mode. Not Multitone's own format (unverified)"
        )
    } else if best_run >= 2 {
        format!(
            "{best_run} consecutive 32-bit words pass the POCSAG BCH(31,21) + parity check ({best_valid} of {best_total} at bit offset {best_align}): the same polynomial (an inverted stream passes too). Header and framing are NOT known (Multitone's format is not public); unverified"
        )
    } else {
        format!(
            "FSK data at {:.1} baud{}; no run of valid BCH(31,21) words (best {best_valid} of {best_total}): not POCSAG-coded, or too damaged. Format unknown; unverified",
            b.baud,
            if b.manchester {
                ", Manchester coded"
            } else {
                ""
            }
        )
    };
    if b.ffsk && !(b.sync_found || best_run >= 2) {
        b.verdict = format!(
            "Audio FFSK: tones {:.1} and {:.1} Hz, {:.1} baud; no BCH words. The 16-bit word 0x605A is in the stream {} times{}. The meaning of the words after it is not worked out; unverified.",
            b.tone_lo_hz,
            b.tone_hi_hz,
            b.baud,
            b.sync_count,
            if b.sync_count >= 2 {
                " (as in the recordings of the real signal)"
            } else {
                ""
            }
        );
    }
    if b.manchester && best_run >= 2 {
        b.verdict.push_str(" (Manchester decoded.)");
    }
    if b.repeat_bits > 0 {
        b.verdict.push_str(&format!(
            " The bit pattern repeats every {} bits.",
            b.repeat_bits
        ));
    }
    analyse_framing(bits, b);
    if b.marker_bits > 0 {
        if b.dup_bits > 1 {
            b.verdict.push_str(&format!(
                " Every bit is sent twice (data rate {:.1} baud).",
                b.data_baud
            ));
        }
        b.verdict.push_str(&format!(
            " Framing measured: a {}-bit marker {} {} times, one every {} bits, {} different words after it ({} repeat the one before, {} are a first byte and a value sent twice). Their meaning is not worked out.",
            b.marker_bits, b.marker, b.marker_count, b.marker_gap, b.distinct_words, b.doubled_words, b.half_equal_words
        ));
    }
}
