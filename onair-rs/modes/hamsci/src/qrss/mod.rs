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

impl QrssGrabber {
    pub fn new(fs: f64, dfcw: bool) -> Self {
        let mut g = QrssGrabber {
            fs,
            dfcw,
            centre: 1000.0,
            span_hz: 12.0,
            dot_fixed: 0.0,
            auto: true,
            dfcw_rev: false,
            input: Vec::new(),
            dec: Vec::new(),
            phase: 0.0,
            dec_cnt: 0,
            acc: Cd::new(0.0, 0.0),
            sample_n: 0,
            dec_n: 0,
            rows_done: 0,
            last_search_sec: -1e9,
            dot_known: 0.0,
            st: QrssState::default(),
            max_rows: 400,
        };
        g.reset();
        g
    }
    pub fn reset(&mut self) {
        self.input.clear();
        self.dec.clear();
        self.last_search_sec = -1e9;
        self.dot_known = 0.0;
        self.phase = 0.0;
        self.dec_cnt = 0;
        self.acc = Cd::new(0.0, 0.0);
        self.sample_n = 0;
        self.dec_n = 0;
        self.rows_done = 0;
        self.st = QrssState {
            centre_hz: self.centre,
            ..QrssState::default()
        };
    }
    /// Manual centre (audio Hz); None = automatic.
    pub fn set_centre(&mut self, hz: Option<f64>) {
        match hz {
            Some(h) => {
                self.centre = h;
                self.auto = false;
            }
            None => self.auto = true,
        }
        self.reset();
    }
    /// 0 = automatic.
    pub fn set_dot_sec(&mut self, s: f64) {
        self.dot_fixed = s;
    }
    pub fn state(&self) -> &QrssState {
        &self.st
    }

    pub fn feed(&mut self, x: &[f32]) {
        let d = ((self.fs / DEC_RATE).round() as usize).max(1);
        let have_centre = !self.auto || self.st.locked;
        if !have_centre {
            self.input.extend_from_slice(x);
            self.sample_n += x.len() as u64;
            let fs = self.fs;
            let max_n = (60.0 * fs) as usize;
            if self.input.len() > max_n {
                let k = self.input.len() - max_n;
                self.input.drain(..k);
            }
            let every = ((5.0 * fs) as u64).max(1);
            if self.input.len() >= (30.0 * fs) as usize && self.sample_n % every < x.len() as u64 {
                self.search_centre();
            }
            self.st.centre_hz = self.centre;
            return;
        }
        let w = 2.0 * PI * self.centre / self.fs;
        for &v in x {
            self.sample_n += 1;
            self.phase += w;
            if self.phase > 2.0 * PI {
                self.phase -= 2.0 * PI;
            }
            self.acc += Cd::new(self.phase.cos(), -self.phase.sin()) * f64::from(v);
            self.dec_cnt += 1;
            if self.dec_cnt >= d {
                self.dec.push(self.acc / d as f64);
                self.acc = Cd::new(0.0, 0.0);
                self.dec_cnt = 0;
                self.dec_n += 1;
            }
        }
        self.st.centre_hz = self.centre;
        let keep_max = (3.0 * 3600.0 * DEC_RATE) as usize;
        if self.dec.len() > keep_max {
            let k = self.dec.len() - keep_max;
            self.dec.drain(..k);
        }
        if (self.dec_n - self.rows_done) as f64 / DEC_RATE >= 2.0 {
            self.rows_done = self.dec_n;
            self.analyse();
        }
    }

    fn search_centre(&mut self) {
        let fs = self.fs;
        let n = next_pow2((fs * 6.0) as usize);
        let mut p = vec![0f64; n / 2];
        let mut a = vec![Cd::new(0.0, 0.0); n];
        let win: Vec<f64> = (0..n)
            .map(|i| 0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos())
            .collect();
        let mut fr = 0;
        let mut s = 0;
        while s + n <= self.input.len() {
            for i in 0..n {
                a[i] = Cd::new(f64::from(self.input[s + i]) * win[i], 0.0);
            }
            fft(&mut a);
            for k in 0..n / 2 {
                p[k] += a[k].norm_sqr();
            }
            s += n / 2;
            fr += 1;
        }
        let bin_hz = fs / n as f64;
        let k_lo = (300.0 / bin_hz) as usize;
        let k_hi = ((3500.0f64.min(fs / 2.0 - 100.0)) / bin_hz) as usize;
        if k_hi <= k_lo || k_hi > p.len() {
            return;
        }
        let med = crate::util::median(&p[k_lo..k_hi]);
        let mut bk = k_lo;
        for k in k_lo..k_hi {
            if p[k] > p[bk] {
                bk = k;
            }
        }
        if fr >= 2 && p[bk] > 30.0 * med {
            self.centre = bk as f64 * bin_hz;
            self.st.locked = true;
            let old = std::mem::take(&mut self.input);
            self.sample_n -= old.len() as u64;
            self.feed(&old);
        }
    }

    fn analyse(&mut self) {
        let rate = self.fs / ((self.fs / DEC_RATE).round()).max(1.0);
        let dur = self.dec.len() as f64 / rate;
        if dur < 20.0 {
            return;
        }
        let mut dot = self.dot_fixed;
        let mut runs: Vec<Run> = Vec::new();
        let mut snr = 0.0;
        if dot <= 0.0
            && self.dot_known > 0.0
            && dur - self.last_search_sec < 30f64.max(0.25 * self.last_search_sec)
        {
            dot = self.dot_known;
        }
        if dot > 0.0 {
            let t = make_track(&self.dec, rate, dot, self.span_hz, false);
            if let Some((r, s)) = runs_of(&t, self.dfcw) {
                runs = r;
                snr = s;
            }
        } else {
            self.last_search_sec = dur;
            let (mut best_e, mut best_d) = (1e9, 0.0);
            for d in DOTS {
                if dur < 12.0 * d {
                    continue;
                }
                let t = make_track(&self.dec, rate, d, self.span_hz, false);
                let Some((r, s)) = runs_of(&t, self.dfcw) else {
                    continue;
                };
                if r.len() < 5 {
                    continue;
                }
                let (tt, b) = refine_dot(&r, d, self.dfcw);
                let e = fit_error(&corrected(&r, b), tt, self.dfcw) + 0.0005 * tt;
                if e < best_e {
                    best_e = e;
                    best_d = tt;
                    snr = s;
                    runs = r;
                }
            }
            if best_d > 0.0 && best_e < 0.2 {
                dot = best_d;
            }
            self.dot_known = dot;
        }
        self.st.dot_sec = dot;
        self.st.snr_db = snr;
        {
            let wd = if dot > 0.0 { dot } else { 3.0 };
            let keep = self
                .dec
                .len()
                .min((self.max_rows as f64 * wd * 0.125 * rate + wd * rate) as usize);
            let tail = &self.dec[self.dec.len() - keep..];
            let mut t = make_track(tail, rate, wd, self.span_hz, true);
            if t.rows.len() > self.max_rows {
                let k = t.rows.len() - self.max_rows;
                t.rows.drain(..k);
            }
            self.st.rows = t.rows;
            self.st.row_sec = t.hop_sec;
            self.st.bin_hz = t.bin_hz;
            self.st.span_hz = self.span_hz;
        }
        if dot <= 0.0 || runs.is_empty() {
            return;
        }
        let t = make_track(&self.dec, rate, dot, self.span_hz, false);
        let Some((runs, _)) = runs_of(&t, self.dfcw) else {
            return;
        };
        let (tt, b) = refine_dot(&runs, dot, self.dfcw);
        if self.dot_fixed <= 0.0 {
            dot = tt;
            self.dot_known = tt;
            self.st.dot_sec = tt;
        }
        self.st.text = morse_text(&corrected(&runs, b), dot, self.dfcw, self.dfcw_rev);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::testutil::*;
    const FS: f64 = 12000.0;

    fn run(text: &str, dot: f64, dfcw: bool, noise: f64, tail: f64) -> QrssState {
        let mut x = generate(text, dot, FS, 1000.0, dfcw, 1.5, 0.3, 5.0);
        x.extend(vec![0f32; (tail * FS) as usize]);
        let n = noise_only(x.len(), noise, 7);
        for (a, b) in x.iter_mut().zip(n) {
            *a += b;
        }
        let mut g = QrssGrabber::new(FS, dfcw);
        for c in x.chunks(4096) {
            g.feed(c);
        }
        g.state().clone()
    }

    #[test]
    fn qrss3_and_dfcw() {
        let s = run("CQ", 3.0, false, 0.01, 40.0);
        assert!(s.locked && (s.centre_hz - 1000.0).abs() < 1.0, "{s:?}");
        assert!((s.dot_sec - 3.0).abs() < 0.4, "dot {}", s.dot_sec);
        assert_eq!(s.text, "CQ");
        assert!(!s.rows.is_empty());
        let s = run("CQ", 6.0, true, 0.01, 72.0);
        assert!((s.dot_sec - 6.0).abs() < 0.8, "dot {}", s.dot_sec);
        assert_eq!(s.text, "CQ");
    }

    #[test]
    fn noise_alone() {
        let mut g = QrssGrabber::new(FS, false);
        g.feed(&noise_only((90.0 * FS) as usize, 0.05, 3));
        assert!(!g.state().locked && g.state().text.is_empty());
    }
}
