// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn decode_variant(x: &[f32], fs: f64, vi: usize, centre: f64) -> Dec {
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
    pub(super) fs: f64,
    pub variant: Option<usize>,
    pub(super) buf: Vec<f32>,
    pub(super) total: u64,
    pub(super) next_try: u64,
    pub(super) last_text: String,
    pub(super) out: Vec<ThrobResult>,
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
