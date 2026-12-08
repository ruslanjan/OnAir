// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Throb and ThrobX (fldigi, after gmfsk): 9 tones 8 Hz apart (Throb1 / Throb2, symbols of 1.024 / 0.512 s) or 16 Hz
//! apart (Throb4, 0.256 s); 11 tones 7.8125 / 15.625 Hz apart for ThrobX. A symbol is one or two tones under a
//! raised-cosine pulse; the character is the pair. The tone pair tables are from fldigi's throb.cxx (W1HKJ, GPL-3.0,
//! after gmfsk by OH2BNS and ThrobX by KD8ATU). Port of core/src/hamsci/hamsci_throb.cpp: the tone comb is found in
//! the averaged spectrum, every variant and timing is tried, and the two strongest tones per symbol are read.

use crate::util::{Cd, PI, fft, next_pow2};

const PAIRS: [[usize; 2]; 45] = [
    [5, 5],
    [4, 5],
    [1, 2],
    [1, 3],
    [1, 4],
    [4, 6],
    [1, 5],
    [1, 6],
    [1, 7],
    [3, 7],
    [1, 8],
    [2, 3],
    [2, 4],
    [2, 8],
    [2, 5],
    [5, 6],
    [2, 6],
    [2, 9],
    [3, 4],
    [3, 5],
    [1, 9],
    [3, 6],
    [8, 9],
    [3, 8],
    [3, 3],
    [2, 2],
    [1, 1],
    [3, 9],
    [4, 7],
    [4, 8],
    [4, 9],
    [5, 7],
    [5, 8],
    [5, 9],
    [6, 7],
    [6, 8],
    [6, 9],
    [7, 8],
    [7, 9],
    [8, 8],
    [7, 7],
    [6, 6],
    [4, 4],
    [9, 9],
    [2, 7],
];
const XPAIRS: [[usize; 2]; 55] = [
    [6, 11],
    [1, 6],
    [2, 6],
    [2, 5],
    [2, 7],
    [2, 8],
    [5, 6],
    [2, 9],
    [2, 10],
    [4, 8],
    [4, 6],
    [2, 11],
    [3, 4],
    [3, 5],
    [3, 6],
    [6, 9],
    [6, 10],
    [3, 7],
    [3, 8],
    [3, 9],
    [6, 8],
    [6, 7],
    [3, 10],
    [3, 11],
    [4, 5],
    [4, 7],
    [4, 9],
    [4, 10],
    [1, 2],
    [1, 3],
    [1, 4],
    [1, 5],
    [1, 7],
    [1, 8],
    [1, 9],
    [1, 10],
    [2, 3],
    [2, 4],
    [4, 11],
    [5, 7],
    [5, 8],
    [5, 9],
    [5, 10],
    [5, 11],
    [7, 8],
    [7, 9],
    [7, 10],
    [7, 11],
    [8, 9],
    [8, 10],
    [8, 11],
    [9, 10],
    [9, 11],
    [10, 11],
    [1, 11],
];
const CHARS: &[u8; 45] = b"\0ABCD\0FGHIJKLMNOPQRSTUVWXYZ1234567890,.'/)(E ";
const XCHARS: &[u8; 55] = b"\0 ABCDEFGHIJKLMNOPQRSTUVWXYZ1234567890,.'/)(#\"+-;:?!@=\n";

#[derive(Clone, Copy)]
struct Var {
    nt: usize,
    sym: f64,
    sp: f64,
    x: bool,
    full: bool,
}
const VARS: [Var; 6] = [
    Var {
        nt: 9,
        sym: 1.024,
        sp: 8.0,
        x: false,
        full: false,
    },
    Var {
        nt: 9,
        sym: 0.512,
        sp: 8.0,
        x: false,
        full: false,
    },
    Var {
        nt: 9,
        sym: 0.256,
        sp: 16.0,
        x: false,
        full: true,
    },
    Var {
        nt: 11,
        sym: 1.024,
        sp: 7.8125,
        x: true,
        full: false,
    },
    Var {
        nt: 11,
        sym: 0.512,
        sp: 7.8125,
        x: true,
        full: false,
    },
    Var {
        nt: 11,
        sym: 0.256,
        sp: 15.625,
        x: true,
        full: true,
    },
];
pub const NAMES: [&str; 6] = [
    "Throb1", "Throb2", "Throb4", "ThrobX1", "ThrobX2", "ThrobX4",
];

pub fn name(v: usize) -> &'static str {
    NAMES.get(v).copied().unwrap_or("?")
}

fn tone_hz(v: &Var, k: f64) -> f64 {
    (k - (v.nt as f64 - 1.0) / 2.0) * v.sp
}

fn pulse(v: &Var, u: f64) -> f64 {
    if v.full {
        return 0.5 * (1.0 - (2.0 * PI * u).cos());
    }
    if u < 0.2 {
        0.5 * (1.0 - (PI * u / 0.2).cos())
    } else if u >= 0.8 {
        0.5 * (1.0 + (PI * (u - 0.8) / 0.2).cos())
    } else {
        1.0
    }
}

fn pair(v: &Var, i: usize) -> (usize, usize) {
    let p = if v.x { XPAIRS[i] } else { PAIRS[i] };
    (p[0] - 1, p[1] - 1)
}

fn find_symbol(v: &Var, t1: usize, t2: usize) -> Option<usize> {
    let n = if v.x { 55 } else { 45 };
    (0..n).find(|&i| pair(v, i) == (t1, t2))
}

fn char_symbol(v: &Var, c: char) -> Option<usize> {
    let c = c.to_ascii_uppercase();
    if c == '\0' {
        return None;
    }
    let n = if v.x { 55 } else { 45 };
    (0..n).find(|&i| {
        let t = if v.x { XCHARS[i] } else { CHARS[i] } as char;
        t == c && !(!v.x && i == 5)
    })
}

pub fn generate(
    text: &str,
    variant: usize,
    fs: f64,
    centre_hz: f64,
    amp: f64,
    preamble: usize,
) -> Vec<f32> {
    let v = VARS[variant.min(5)];
    let mut syms: Vec<(usize, usize)> = Vec::new();
    let (mut idle, mut space) = (0usize, if v.x { 1 } else { 44 });
    let flip = |idle: &mut usize, space: &mut usize| {
        if v.x {
            std::mem::swap(idle, space);
        }
    };
    for _ in 0..preamble {
        syms.push(pair(&v, idle));
        flip(&mut idle, &mut space);
    }
    for ch in text.chars() {
        let c = ch.to_ascii_uppercase();
        if !v.x {
            let shifted = match c {
                '?' => Some(20),
                '@' => Some(13),
                '=' => Some(9),
                '\n' => Some(0),
                _ => None,
            };
            if let Some(s) = shifted {
                syms.push(pair(&v, 5));
                syms.push(pair(&v, s));
                continue;
            }
            if c == '\r' {
                continue;
            }
        }
        if c == ' ' {
            syms.push(pair(&v, space));
            flip(&mut idle, &mut space);
            continue;
        }
        match char_symbol(&v, c) {
            Some(s) => syms.push(pair(&v, s)),
            None => {
                syms.push(pair(&v, space));
                flip(&mut idle, &mut space);
            }
        }
    }
    syms.push(pair(&v, idle));
    let s = v.sym * fs;
    let n = (syms.len() as f64 * s).ceil() as usize;
    let mut y = vec![0f32; n];
    for (k, &(t1, t2)) in syms.iter().enumerate() {
        let a = (k as f64 * s).round() as usize;
        let b = n.min(((k + 1) as f64 * s).round() as usize);
        let w1 = 2.0 * PI * (centre_hz + tone_hz(&v, t1 as f64)) / fs;
        let w2 = 2.0 * PI * (centre_hz + tone_hz(&v, t2 as f64)) / fs;
        for i in a..b {
            let u = (i - a) as f64 / (b - a) as f64;
            y[i] =
                (amp * pulse(&v, u) * ((w1 * i as f64).sin() + (w2 * i as f64).sin()) / 2.0) as f32;
        }
    }
    y
}

#[derive(Clone, Debug, Default)]
struct Dec {
    valid: f64,
    usage: usize,
    score: f64,
    snr: f64,
    text: String,
    symbols: usize,
    dup: f64,
    centre: f64,
}

struct Base {
    y: Vec<Cd>,
    rate: f64,
}

fn baseband(x: &[f32], fs: f64, centre: f64) -> Base {
    let d = ((fs / 480.0).floor() as usize).max(1);
    let m = x.len() / d;
    let w = 2.0 * PI * centre / fs;
    let step = Cd::new(w.cos(), -w.sin());
    let mut osc = Cd::new(1.0, 0.0);
    let mut y = Vec::with_capacity(m);
    for k in 0..m {
        let mut acc = Cd::new(0.0, 0.0);
        if k % 64 == 0 {
            let ph = w * (k * d) as f64;
            osc = Cd::new(ph.cos(), -ph.sin());
        }
        for i in 0..d {
            acc += osc * f64::from(x[k * d + i]);
            osc *= step;
        }
        y.push(acc / d as f64);
    }
    Base {
        y,
        rate: fs / d as f64,
    }
}

fn symbol_energies(b: &Base, v: &Var, t0_sec: f64, extra: usize, e: &mut Vec<Vec<f32>>) {
    e.clear();
    let s_len = v.sym * b.rate;
    let mut s = t0_sec * b.rate;
    let nt = v.nt + 2 * extra;
    let rots: Vec<(f64, Cd)> = (0..nt)
        .map(|j| {
            let w = 2.0 * PI * tone_hz(v, j as f64 - extra as f64) / b.rate;
            (w, Cd::new(w.cos(), -w.sin()))
        })
        .collect();
    while s + s_len <= b.y.len() as f64 {
        let a = (s + 0.2 * s_len).floor() as usize;
        let en_ = ((s + 0.8 * s_len).floor() as usize).min(b.y.len());
        let mut en = vec![0f32; nt];
        for (j, &(w, r)) in rots.iter().enumerate() {
            let mut z = Cd::new(0.0, 0.0);
            let mut p = Cd::new((w * a as f64).cos(), -(w * a as f64).sin());
            for &yy in &b.y[a..en_] {
                z += yy * p;
                p *= r;
            }
            en[j] = z.norm_sqr() as f32;
        }
        e.push(en);
        s += s_len;
    }
}

fn total(e: &[Vec<f32>]) -> f64 {
    e.iter().flat_map(|r| r.iter()).map(|&f| f64::from(f)).sum()
}

fn decode_variant(x: &[f32], fs: f64, vi: usize, centre: f64) -> Dec {
    let v = VARS[vi];
    let mut best = Dec {
        valid: 1.0,
        ..Dec::default()
    };
    let s_len = v.sym * fs;
    if (x.len() as f64) < 6.0 * s_len {
        return best;
    }
    let base = baseband(x, fs, centre);
    let mut e = Vec::new();
    let (mut best_t, mut best_e) = (0.0, -1.0);
    let steps = 24;
    for t in 0..steps {
        symbol_energies(&base, &v, t as f64 * v.sym / steps as f64, 0, &mut e);
        let tot = total(&e);
        if tot > best_e {
            best_e = tot;
            best_t = t as f64 * v.sym / steps as f64;
        }
    }
    for dt in -3..=3 {
        if dt == 0 {
            continue;
        }
        let mut t0 = best_t + dt as f64 * v.sym / (steps * 4) as f64;
        if t0 < 0.0 {
            t0 += v.sym;
        }
        symbol_energies(&base, &v, t0, 0, &mut e);
        let tot = total(&e);
        if tot > best_e {
            best_e = tot;
            best_t = t0;
        }
    }
    const EXTRA: usize = 6;
    let capture;
    {
        let mut w = Vec::new();
        symbol_energies(&base, &v, best_t, EXTRA, &mut w);
        let nw = v.nt + 2 * EXTRA;
        let mut aa = vec![0f64; nw];
        let mut tot = 0.0;
        for r in &w {
            for k in 0..nw {
                aa[k] += f64::from(r[k]);
                tot += f64::from(r[k]);
            }
        }
        let mx = aa.iter().cloned().fold(0.0, f64::max);
        let mut srt = aa.clone();
        srt.sort_by(|a, b| a.total_cmp(b));
        let noise_ref = (srt[0] + srt[1] + srt[2]) / 3.0;
        let thr = (0.08 * mx).max(4.0 * noise_ref);
        let (mut lo, mut hi) = (None, 0usize);
        for k in 0..nw {
            if aa[k] > thr {
                if lo.is_none() {
                    lo = Some(k);
                }
                hi = k;
            }
        }
        let mut align = EXTRA as i64;
        if let Some(lo) = lo {
            align = ((lo + hi) as f64 / 2.0 - (v.nt as f64 - 1.0) / 2.0).round() as i64;
        }
        let align = align.clamp(0, 2 * EXTRA as i64) as usize;
        let best_in: f64 = aa[align..align + v.nt].iter().sum();
        capture = best_in / tot.max(1e-30);
        e = w.iter().map(|r| r[align..align + v.nt].to_vec()).collect();
        best.centre = centre + (align as f64 - EXTRA as f64) * v.sp;
    }
    let best_t_samples = best_t * fs;
    let ns = e.len();
    if ns < 4 {
        return best;
    }
    let tot: Vec<f64> = e
        .iter()
        .map(|r| r.iter().map(|&f| f64::from(f)).sum())
        .collect();
    let mut srt = tot.clone();
    srt.sort_by(|a, b| a.total_cmp(b));
    let q = (ns / 4).max(1);
    let med = srt[ns - q..].iter().sum::<f64>() / q as f64;
    let mut sym = vec![None; ns];
    let (mut conc, mut wsum, mut snr_acc) = (0.0, 0.0, 0.0);
    let mut pr = vec![(0usize, 0usize); ns];
    for i in 0..ns {
        let mut k1 = 0;
        for k in 1..v.nt {
            if e[i][k] > e[i][k1] {
                k1 = k;
            }
        }
        let mut k2 = if k1 == 0 { 1 } else { 0 };
        for k in 0..v.nt {
            if k != k1 && e[i][k] > e[i][k2] {
                k2 = k;
            }
        }
        let e1 = f64::from(e[i][k1]);
        let e2 = f64::from(e[i][k2]);
        if !v.x && e1.sqrt() > 2.0 * e2.sqrt() {
            k2 = k1;
        }
        let qq = (e1 + e2) / tot[i].max(1e-30);
        conc += qq * tot[i];
        wsum += tot[i];
        snr_acc += (e1 + e2) / 2.0 / ((tot[i] - e1 - e2) / (v.nt - 2) as f64).max(1e-30);
        pr[i] = (k1.min(k2), k1.max(k2));
        sym[i] = find_symbol(&v, pr[i].0, pr[i].1);
    }
    best.score = conc / wsum.max(1e-30) * capture;
    {
        let (mut ok, mut act) = (0, 0);
        let mut used = vec![0usize; v.nt];
        for i in 0..ns {
            if tot[i] < 0.1 * med {
                continue;
            }
            act += 1;
            if sym[i].is_some() {
                ok += 1;
            }
            used[pr[i].0] += 1;
            used[pr[i].1] += 1;
        }
        best.usage = used.iter().filter(|&&u| act > 0 && u * 20 >= act).count();
        best.valid = if act > 0 { ok as f64 / act as f64 } else { 0.0 };
    }
    best.snr = 10.0 * (snr_acc / ns as f64).max(1e-6).log10();
    best.symbols = ns;
    {
        let mut dup = [0usize; 2];
        let mut cnt = [0usize; 2];
        for i in 0..ns - 1 {
            let p = i & 1;
            cnt[p] += 1;
            if pr[i] == pr[i + 1] {
                dup[p] += 1;
            }
        }
        let f = |p: usize| {
            if cnt[p] > 0 {
                dup[p] as f64 / cnt[p] as f64
            } else {
                0.0
            }
        };
        best.dup = f(0).max(f(1));
    }
    let _ = best_t_samples;
    let mut shift = false;
    let mut lastc = '\0';
    for i in 0..ns {
        let Some(s) = sym[i] else { continue };
        if tot[i] < 0.1 * med {
            continue;
        }
        if !v.x {
            let (a, b) = pr[i];
            if shift {
                shift = false;
                let out = match (a, b) {
                    (0, 8) => Some('?'),
                    (1, 7) => Some('@'),
                    (2, 6) => Some('='),
                    (4, 4) => Some('\n'),
                    _ => None,
                };
                if let Some(c) = out {
                    best.text.push(c);
                }
                continue;
            }
            if (a, b) == (3, 5) {
                shift = true;
                continue;
            }
            let c = CHARS[s];
            if c != 0 {
                best.text.push(c as char);
            }
        } else if s == 0 || s == 1 {
            if lastc != '\0' && lastc != ' ' {
                best.text.push(' ');
                lastc = ' ';
            } else {
                lastc = '\0';
            }
        } else {
            let c = XCHARS[s] as char;
            best.text.push(c);
            lastc = c;
        }
    }
    best
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct ThrobResult {
    pub text: String,
    pub variant: usize,
    pub centre_hz: f64,
    pub snr_db: f64,
    pub score: f64,
    pub symbols: usize,
}

/// Looks for the tone comb in 300 .. 3500 Hz, tries every variant and timing, returns the best reading.
/// `variant`: None automatic, or a variant index.
pub fn decode(x: &[f32], fs: f64, variant: Option<usize>) -> Option<ThrobResult> {
    let n = x.len();
    if n < (8.0 * fs) as usize {
        return None;
    }
    let nn = 8192usize.max(next_pow2((fs * 1.2) as usize));
    let bin_hz = fs / nn as f64;
    let mut p = vec![0f64; nn / 2];
    let mut a = vec![Cd::new(0.0, 0.0); nn];
    let win: Vec<f64> = (0..nn)
        .map(|i| 0.5 - 0.5 * (2.0 * PI * i as f64 / nn as f64).cos())
        .collect();
    let mut frames = 0;
    let mut s = 0;
    while s + nn <= n {
        for i in 0..nn {
            a[i] = Cd::new(f64::from(x[s + i]) * win[i], 0.0);
        }
        fft(&mut a);
        for k in 0..nn / 2 {
            p[k] += a[k].norm_sqr();
        }
        s += nn / 2;
        frames += 1;
    }
    if frames < 2 {
        return None;
    }
    let k_lo = (300.0 / bin_hz) as usize;
    let k_hi = ((3500.0f64.min(fs / 2.0 - 200.0)) / bin_hz) as usize;
    if k_hi <= k_lo + 10 {
        return None;
    }
    let l: Vec<f64> = p.iter().map(|&v| (v + 1e-20).log10()).collect();
    let med_l = crate::util::median(&l[k_lo..k_hi]);
    let mut loc: Vec<(f64, f64)> = Vec::new();
    for ci in [0usize, 2, 3, 5] {
        let v = VARS[ci];
        let mut fc = 300.0 + 5.0 * v.sp;
        while fc < 3500.0 - 5.0 * v.sp {
            let mut sc = 0.0;
            for m in 0..v.nt {
                let f = fc + tone_hz(&v, m as f64);
                let k = ((f / bin_hz).round() as usize).min(nn / 2 - 1);
                let mut b = l[k];
                if k > 0 {
                    b = b.max(l[k - 1]);
                }
                if k + 1 < nn / 2 {
                    b = b.max(l[k + 1]);
                }
                sc += b - med_l;
            }
            loc.push((sc / v.nt as f64, fc));
            fc += bin_hz / 2.0;
        }
    }
    loc.sort_by(|p, q| q.0.total_cmp(&p.0));
    let mut cands: Vec<(f64, f64)> = Vec::new();
    for c in loc {
        if cands.iter().any(|q| (q.1 - c.1).abs() < 40.0) {
            continue;
        }
        cands.push(c);
        if cands.len() == 2 {
            break;
        }
    }
    let mut best_dec = Dec::default();
    let mut best_v: Option<usize> = None;
    for c in &cands {
        for vi in 0..6 {
            if let Some(want) = variant
                && vi != want
                && !(want == 0 && vi == 1)
                && !(want == 3 && vi == 4)
            {
                continue;
            }
            let mut d = decode_variant(x, fs, vi, c.1);
            if d.score <= 0.0 {
                continue;
            }
            let v = VARS[vi];
            {
                let hw = (v.sp / 3.0).min(1.5 / v.sym);
                let (mut inn, mut all) = (0.0, 0.0);
                let lo = d.centre + tone_hz(&v, 0.0) - v.sp * 0.7;
                let hi = d.centre + tone_hz(&v, (v.nt - 1) as f64) + v.sp * 0.7;
                let mut k = (lo / bin_hz).max(1.0) as usize;
                while k < nn / 2 && k as f64 * bin_hz <= hi {
                    let f = k as f64 * bin_hz;
                    all += p[k];
                    if (0..v.nt).any(|m| (f - (d.centre + tone_hz(&v, m as f64))).abs() <= hw) {
                        inn += p[k];
                    }
                    k += 1;
                }
                d.score *= if all > 0.0 { inn / all } else { 0.0 };
            }
            if v.x {
                d.score *= d.valid;
            }
            if d.usage < 4 {
                d.score *= 0.5;
            }
            d.score -= 0.002 * v.nt as f64;
            if best_v.is_none() || d.score > best_dec.score {
                best_dec = d;
                best_v = Some(vi);
            }
        }
    }
    let mut bv = best_v?;
    if best_dec.score < 0.55 {
        return None;
    }
    if variant.is_none() && (bv == 1 || bv == 4) && best_dec.dup > 0.8 {
        let d = decode_variant(x, fs, bv - 1, best_dec.centre);
        if d.score > 0.5 {
            best_dec = d;
            bv -= 1;
        }
    }
    if best_dec.text.is_empty() {
        return None;
    }
    {
        // finer centre (new): the comb offset within +-half a spacing that holds the most averaged power, weighted by a
        // triangle around each tone (the comb search above steps in whole bins and can be a quarter spacing off)
        let v = VARS[bv];
        let hw = v.sp / 2.0;
        let comb_power = |c: f64| -> f64 {
            let mut e = 0.0;
            for m in 0..v.nt {
                let f = c + tone_hz(&v, m as f64);
                let k0 = ((f - hw) / bin_hz).max(1.0) as usize;
                let k1 = (((f + hw) / bin_hz) as usize).min(nn / 2 - 1);
                for k in k0..=k1 {
                    e += p[k] * (1.0 - ((k as f64 * bin_hz - f).abs() / hw)).max(0.0);
                }
            }
            e
        };
        let (mut best_c, mut best_e) = (best_dec.centre, comb_power(best_dec.centre));
        let mut d = -hw;
        while d <= hw {
            let c = best_dec.centre + d;
            let e = comb_power(c);
            if e > best_e {
                best_e = e;
                best_c = c;
            }
            d += bin_hz / 2.0;
        }
        best_dec.centre = best_c;
    }
    Some(ThrobResult {
        text: best_dec.text,
        variant: bv,
        centre_hz: best_dec.centre,
        snr_db: best_dec.snr,
        score: best_dec.score,
        symbols: best_dec.symbols,
    })
}

/// Streaming: analyses the last 30 s every 6 s and reports the characters that the last report did not have.
pub struct ThrobDecoder {
    fs: f64,
    pub variant: Option<usize>,
    buf: Vec<f32>,
    total: u64,
    next_try: u64,
    last_text: String,
    out: Vec<ThrobResult>,
}

impl ThrobDecoder {
    pub fn new(fs: f64) -> Self {
        ThrobDecoder {
            fs,
            variant: None,
            buf: Vec::new(),
            total: 0,
            next_try: 0,
            last_text: String::new(),
            out: Vec::new(),
        }
    }
    pub fn reset(&mut self) {
        let v = self.variant;
        *self = ThrobDecoder::new(self.fs);
        self.variant = v;
    }
    pub fn take(&mut self) -> Vec<ThrobResult> {
        std::mem::take(&mut self.out)
    }
    pub fn feed(&mut self, x: &[f32]) {
        let fs = self.fs;
        self.buf.extend_from_slice(x);
        self.total += x.len() as u64;
        let max_n = (30.0 * fs) as usize;
        if self.buf.len() > max_n {
            let d = self.buf.len() - max_n;
            self.buf.drain(..d);
        }
        if self.total < self.next_try || self.buf.len() < (14.0 * fs) as usize {
            return;
        }
        self.next_try = self.total + (6.0 * fs) as u64;
        let Some(mut r) = decode(&self.buf, fs, self.variant) else {
            return;
        };
        // the tail of the new text after its longest overlap with the last one
        let a: Vec<char> = self.last_text.chars().collect();
        let b: Vec<char> = r.text.chars().collect();
        let mut ov = 0;
        for k in (1..=a.len().min(b.len())).rev() {
            if a[a.len() - k..] == b[..k] {
                ov = k;
                break;
            }
        }
        let mut fresh: String = b[ov..].iter().collect();
        if ov < 3 && !a.is_empty() && self.last_text.contains(&r.text) {
            fresh.clear();
        }
        self.last_text.push_str(&fresh);
        let cnt = self.last_text.chars().count();
        if cnt > 400 {
            self.last_text = self.last_text.chars().skip(cnt - 400).collect();
        }
        if !fresh.is_empty() {
            r.text = fresh;
            self.out.push(r);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::testutil::*;
    const FS: f64 = 12000.0;

    fn squash(s: &str) -> String {
        s.chars().filter(|c| !c.is_whitespace()).collect()
    }

    #[test]
    fn variants_round_trip() {
        for v in 0..6 {
            let text = "CQ CQ DE W1AW K";
            let fc = [900.0, 1500.0, 2700.0][v % 3];
            let x = generate(text, v, FS, fc, 0.5, 4);
            let mut y = noise_only((x.len() + FS as usize).max((16.0 * FS) as usize), 0.005, 3);
            for (i, s) in x.iter().enumerate() {
                y[i + FS as usize] += s;
            }
            let r = decode(&y, FS, None).expect("decode");
            assert!(
                squash(&r.text).contains(&squash(text)),
                "{}: '{}' as {}",
                name(v),
                r.text,
                name(r.variant)
            );
            assert_eq!(r.variant, v, "{}", name(v));
            assert!(
                (r.centre_hz - fc).abs() < 3.0,
                "{} centre {}",
                name(v),
                r.centre_hz
            );
        }
        let mut x = generate("TEST? A@B=C", 1, FS, 1200.0, 0.5, 4);
        x.resize(x.len().max((16.0 * FS) as usize), 0.0);
        let r = decode(&x, FS, None).unwrap();
        assert!(squash(&r.text).contains("TEST?A@B=C"), "{}", r.text);
    }

    #[test]
    fn noise_and_carrier() {
        for seed in 0..3 {
            assert!(decode(&noise_only((20.0 * FS) as usize, 0.1, seed + 30), FS, None).is_none());
        }
        let cw: Vec<f32> = (0..(20.0 * FS) as usize)
            .map(|i| (0.5 * (2.0 * PI * 1500.0 * i as f64 / FS).sin()) as f32)
            .collect();
        assert!(decode(&cw, FS, None).is_none());
    }
}
