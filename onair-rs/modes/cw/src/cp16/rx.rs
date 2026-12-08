// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! CP16 receiver (port of core/src/cp16/cp16_rx.cpp) on 8 kHz complex samples centred on the dial: upper sideband
//! carriers at +f, lower sideband at -f. Every second the last 20 s are measured again:
//!   carriers  a 4096-point spectrum averaged over the window; the comb of 16 equally spaced lines (5 .. 30 Hz) that
//!             stands out most against the gaps between its lines; a comb below 0 Hz is a lower sideband signal
//!   rows      each carrier through a box filter one spacing long, the edges of all 16 envelopes, and the period
//!             (25 .. 500 ms) and phase in which they line up best; the longest period that lines up is taken
//! Each row is then the mean of the box-filtered carriers over the row, scaled between the blank and the inked level:
//! that is the picture. Characters are read from every 16 rows after the first inked row against the glyphs, at the
//! alignment and the comb arrangement (the outer columns of a glyph are often blank) that fit best.

use super::proto::{self, CARRIERS, CELL_ROWS, ROWS};
use crate::common::FftPlan;
use onair_core::Complex32;
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const FS: f64 = 8000.0;
const N: usize = 4096;
const BIN: f64 = FS / N as f64;
const HIST_SEC: f64 = 32.0;
const WIN_SEC: f64 = 20.0;
const FIRST_SEC: f64 = 5.0;
const EVERY_SEC: f64 = 1.0;
const STEP: usize = 4;
/// the comb can sit this many carriers off (the built-in Latin glyphs light only the middle columns)
const MAX_SHIFT: i32 = 8;
const POS: usize = CARRIERS + 2 * MAX_SHIFT as usize;
const NUM_ARR: usize = 2 * MAX_SHIFT as usize + 1;
const COMB_MIN: f32 = 0.12;
const TIME_RATIO: f32 = 6.0;
const CONC_MIN: f64 = 0.25;
pub const SURE: f32 = 0.62;
pub const SURE_MARGIN: f32 = 0.03;
pub const SHOW: f32 = 0.40;
const BIG: usize = 1 << 16;

fn arr_shift(a: usize) -> i32 {
    // 0, -1, 1, -2, 2, ...
    let k = a.div_ceil(2) as i32;
    if a % 2 == 1 { -k } else { k }
}

#[derive(Clone)]
pub struct Row {
    pub serial: u64,
    pub t: f64,
    v: [f32; POS],
    d: [f32; POS],
}

/// A character read.
#[derive(Debug, Clone)]
pub struct Char {
    pub ch: char,
    pub score: f32,
    pub margin: f32,
    pub sure: bool,
    pub time_sec: f64,
    /// a gap of a cell or more before it
    pub space_before: bool,
}

pub struct Cp16Rx {
    hist: Vec<Complex32>,
    hist_start: i64,
    next_est: i64,
    fft: FftPlan,
    big: FftPlan,
    win: Vec<f32>,
    a: Vec<f32>,
    pub comb_ok: bool,
    pub time_ok: bool,
    lost: u32,
    pub comb_f: f64,
    pub comb_d: f64,
    pub lsb: bool,
    pub period: f64,
    row_at: f64,
    row_serial: u64,
    rows: VecDeque<Row>,
    levels: VecDeque<f32>,
    n0: f32,
    a1: f32,
    pub snr_db: f32,
    read_ptr: u64,
    last_end: u64,
    any_char: bool,
    pub arr: usize,
    arr_fixed: bool,
    arr_score: [f64; NUM_ARR],
    arr_votes: u32,
    /// new picture rows (16 dots 0 .. 255 each)
    pub picture: Vec<[u8; CARRIERS]>,
    pub chars: Vec<Char>,
    pub events: Vec<String>,
}

impl Default for Cp16Rx {
    fn default() -> Self {
        Self::new()
    }
}

impl Cp16Rx {
    pub fn new() -> Cp16Rx {
        Cp16Rx {
            hist: Vec::new(),
            hist_start: 0,
            next_est: (FIRST_SEC * FS) as i64,
            fft: FftPlan::new(N),
            big: FftPlan::new(BIG),
            win: crate::common::hann(N),
            a: vec![0.0; N],
            comb_ok: false,
            time_ok: false,
            lost: 0,
            comb_f: 0.0,
            comb_d: 15.0,
            lsb: false,
            period: 0.0,
            row_at: -1.0,
            row_serial: 0,
            rows: VecDeque::new(),
            levels: VecDeque::new(),
            n0: 0.0,
            a1: 1.0,
            snr_db: 0.0,
            read_ptr: 0,
            last_end: 0,
            any_char: false,
            arr: 0,
            arr_fixed: false,
            arr_score: [0.0; NUM_ARR],
            arr_votes: 0,
            picture: Vec::new(),
            chars: Vec::new(),
            events: Vec::new(),
        }
    }

    fn hist_end(&self) -> i64 {
        self.hist_start + self.hist.len() as i64
    }
    fn at(&self, i: i64) -> &[Complex32] {
        &self.hist[(i - self.hist_start) as usize..]
    }

    /// The audio frequency of the left column (Hz above or below the dial).
    pub fn base_hz(&self) -> f64 {
        let s = arr_shift(self.arr) as f64;
        if self.lsb {
            -(self.comb_f + (15.0 + s) * self.comb_d)
        } else {
            self.comb_f + s * self.comb_d
        }
    }

    // ------------------------------------------------------------ carriers
    fn a_at(&self, f: f64) -> f32 {
        let x = f / BIN + (N / 2) as f64;
        let i = x.floor();
        if i < 0.0 || i as usize + 1 >= N {
            return 0.0;
        }
        let i = i as usize;
        let u = (x - i as f64) as f32;
        self.a[i] * (1.0 - u) + self.a[i + 1] * u
    }
    fn comb_score(&self, f: f64, d: f64) -> f32 {
        let on: f32 = (0..CARRIERS).map(|j| self.a_at(f + j as f64 * d)).sum();
        let gap: f32 = (0..CARRIERS - 1)
            .map(|j| self.a_at(f + (j as f64 + 0.5) * d))
            .sum();
        (on - gap * 16.0 / 15.0) / 16.0
    }

    fn find_comb(&mut self, w0: i64, w1: i64) -> bool {
        let mut p = vec![0f64; N];
        let mut b = vec![Complex32::default(); N];
        let mut frames = 0;
        let mut s = w0;
        while s + N as i64 <= w1 {
            let x = self.at(s);
            for i in 0..N {
                b[i] = x[i] * self.win[i];
            }
            self.fft.run(&mut b);
            for i in 0..N {
                p[(i + N / 2) % N] += b[i].norm_sqr() as f64;
            }
            frames += 1;
            s += (N / 2) as i64;
        }
        if frames < 4 {
            return false;
        }
        let mut srt: Vec<f64> = p[N / 16..N - N / 16].to_vec();
        let m = srt.len() / 2;
        srt.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
        let top = p.iter().cloned().fold(0.0, f64::max);
        let floor = srt[m].max(1e-30).max(top * 1e-6);
        for i in 0..N {
            self.a[i] = (p[i] / floor).log10().clamp(0.0, 7.0) as f32;
        }
        let (mut sp0, mut sp1) = (5.0, 30.0);
        let near = self.comb_ok;
        if near {
            sp0 = f64::max(sp0, self.comb_d - 0.3);
            sp1 = f64::min(sp1, self.comb_d + 0.3);
        }
        let range = if near {
            (
                self.comb_f - 0.4 * self.comb_d,
                self.comb_f + 0.4 * self.comb_d,
            )
        } else {
            // the strongest 300 Hz of the band
            let wbox = (300.0 / BIN) as usize;
            let (mut best, mut bi, mut acc) = (-1f64, 0usize, 0f64);
            for i in 0..N {
                acc += self.a[i] as f64;
                if i >= wbox {
                    acc -= self.a[i - wbox] as f64;
                    if acc > best {
                        best = acc;
                        bi = i - wbox / 2;
                    }
                }
            }
            let c = (bi as f64 - (N / 2) as f64) * BIN;
            (c - 15.0 * sp1 / 2.0 - 260.0, c - 15.0 * sp0 / 2.0 + 260.0)
        };
        let (mut best_s, mut bf, mut bd) = (-1e9f32, 0.0, 15.0);
        let mut d = sp0;
        while d <= sp1 + 1e-9 {
            let mut f = range.0;
            while f <= range.1 {
                if f >= -3950.0 && f + 15.0 * d <= 3950.0 {
                    let s = self.comb_score(f, d);
                    if s > best_s {
                        best_s = s;
                        bf = f;
                        bd = d;
                    }
                }
                f += 0.5;
            }
            d += 0.2;
        }
        let (mut cf, mut cd) = (bf, bd);
        for i in 0..=40 {
            let d = bd - 0.2 + 0.01 * i as f64;
            for k in 0..=24 {
                let f = bf - 0.6 + 0.05 * k as f64;
                let s = self.comb_score(f, d);
                if s > best_s {
                    best_s = s;
                    cf = f;
                    cd = d;
                }
            }
        }
        if best_s < COMB_MIN {
            return false;
        }
        // the lines that are there, each at its peak: a straight line through them gives the spacing and the start
        // much better than the comb score when only some of the carriers are keyed (the built-in glyphs light five)
        let mut pts: Vec<(f64, f64)> = Vec::new();
        for j in 0..CARRIERS {
            let f0 = cf + j as f64 * cd;
            let c = f0 / BIN + (N / 2) as f64;
            let r = (cd / 3.0 / BIN).max(1.0) as i64;
            let (lo, hi) = ((c as i64 - r).max(1), (c as i64 + r).min(N as i64 - 2));
            if lo >= hi {
                continue;
            }
            let k = (lo..=hi)
                .max_by(|&a, &b| self.a[a as usize].total_cmp(&self.a[b as usize]))
                .unwrap_or(lo) as usize;
            if self.a[k] < 1.0 || self.a[k] < self.a[k - 1] || self.a[k] < self.a[k + 1] {
                continue;
            }
            let (a, b, cc) = (self.a[k - 1] as f64, self.a[k] as f64, self.a[k + 1] as f64);
            let den = a - 2.0 * b + cc;
            let dk = if den < 0.0 {
                (0.5 * (a - cc) / den).clamp(-0.5, 0.5)
            } else {
                0.0
            };
            pts.push((j as f64, (k as f64 + dk - (N / 2) as f64) * BIN));
        }
        if pts.len() >= 3 {
            let n = pts.len() as f64;
            let (sx, sy) = pts.iter().fold((0.0, 0.0), |s, p| (s.0 + p.0, s.1 + p.1));
            let (mx, my) = (sx / n, sy / n);
            let sxx: f64 = pts.iter().map(|p| (p.0 - mx) * (p.0 - mx)).sum();
            let sxy: f64 = pts.iter().map(|p| (p.0 - mx) * (p.1 - my)).sum();
            if sxx > 0.0 {
                let d = sxy / sxx;
                if (d - cd).abs() < 0.5 && (5.0..=30.0).contains(&d) {
                    cd = d;
                    cf = my - d * mx;
                }
            }
        }
        if self.comb_ok {
            // the same carriers: keep the numbering, so the rows already read stay valid
            let k = ((cf - self.comb_f) / cd).round();
            if k.abs() <= MAX_SHIFT as f64 {
                cf -= k * cd;
            }
        }
        self.comb_f = cf;
        self.comb_d = cd;
        self.lsb = cf + 7.5 * cd < 0.0;
        true
    }

    // ------------------------------------------------------------ rows
    fn envelope_len(&self) -> usize {
        ((FS / self.comb_d).round() as usize).max(8)
    }

    fn find_timing(&mut self, w0: i64, w1: i64) -> Option<(f64, f64)> {
        let l = self.envelope_len();
        let n = (w1 - w0) as usize;
        const BIN_STEPS: usize = 4;
        const BIN_S: usize = STEP * BIN_STEPS;
        let bin_rate = FS / BIN_S as f64;
        let m = n / BIN_S;
        if m < 512 {
            return None;
        }
        let mut g = vec![0f32; m];
        let ks = n / STEP;
        let mut e = vec![0f32; ks];
        let x = self.at(w0)[..n].to_vec();
        for j in 0..CARRIERS {
            let f = self.comb_f + j as f64 * self.comb_d;
            let mixed: Vec<Complex32> = x
                .iter()
                .enumerate()
                .map(|(i, v)| {
                    let ph = (-2.0 * PI * f * (w0 + i as i64) as f64 / FS).rem_euclid(2.0 * PI);
                    *v * Complex32::from_polar(1.0, ph as f32)
                })
                .collect();
            let mut acc = Complex32::default();
            for i in 0..n {
                acc += mixed[i];
                if i >= l {
                    acc -= mixed[i - l];
                }
                if i % STEP == STEP - 1 {
                    e[i / STEP] = acc.norm() / l as f32;
                }
            }
            for k in BIN_STEPS..ks {
                let b = k / BIN_STEPS;
                if b >= m {
                    break;
                }
                let dl = e[k] - e[k - BIN_STEPS];
                g[b] += dl * dl;
            }
        }
        let mean = g.iter().map(|&v| v as f64).sum::<f64>() / m as f64;
        if !(mean > 0.0) {
            return None;
        }
        let mut gg = vec![Complex32::default(); BIG];
        for b in 0..m.min(BIG) {
            gg[b] = Complex32::new((g[b] as f64 - mean) as f32, 0.0);
        }
        self.big.run(&mut gg);
        let res = bin_rate / BIG as f64;
        let (mut u0, mut u1) = (1.0 / proto::MAX_ROW_SEC, 1.0 / proto::MIN_ROW_SEC);
        if self.time_ok && self.period > 0.0 {
            let u = FS / self.period;
            u0 = u0.max(u * 0.97);
            u1 = u1.min(u * 1.03);
        }
        let i0 = ((u0 / res) as usize).max(2);
        let i1 = ((u1 / res) as usize + 1).min(BIG / 2 - 2);
        if i1 < i0 + 4 {
            return None;
        }
        let w0i = ((1.0 / proto::MAX_ROW_SEC / res) as usize).max(2);
        let w1i = ((1.0 / proto::MIN_ROW_SEC / res) as usize + 1).min(BIG / 2 - 2);
        let top = i1.max(w1i) + 2;
        let mag: Vec<f32> = (0..top)
            .map(|i| if i == 0 { 0.0 } else { gg[i].norm() })
            .collect();
        let mut band = mag[w0i..w1i].to_vec();
        let mm = band.len() / 2;
        band.select_nth_unstable_by(mm, |a, b| a.total_cmp(b));
        let med = band[mm].max(1e-20);
        let mut peaks: Vec<usize> = (i0..i1)
            .filter(|&i| mag[i] >= mag[i - 1] && mag[i] > mag[i + 1] && mag[i] >= 4.0 * med)
            .collect();
        if peaks.is_empty() {
            return None;
        }
        peaks.sort_by(|&a, &b| mag[b].total_cmp(&mag[a]));
        peaks.truncate(12);
        let mut cands = peaks.clone();
        for &p in &peaks {
            for div in [2.0, 3.0] {
                let c = (p as f64 / div).round() as usize;
                if c < i0 {
                    continue;
                }
                let mut q = c;
                for i in c.saturating_sub(4).max(i0)..=(c + 4).min(i1 - 1) {
                    if mag[i] > mag[q] {
                        q = i;
                    }
                }
                cands.push(q);
            }
        }
        cands.sort_unstable();
        cands.dedup();
        let mut tried: Vec<(f64, f64, f64, f32)> = Vec::new();
        for c in cands {
            let mut u = c as f64 * res;
            let (a, b, cc) = (mag[c - 1] as f64, mag[c] as f64, mag[c + 1] as f64);
            let den = a - 2.0 * b + cc;
            if den < 0.0 {
                u += (0.5 * (a - cc) / den).clamp(-0.5, 0.5) * res;
            }
            if u <= 0.0 {
                continue;
            }
            if let Some((conc, edge)) = fold(&g, mean, FS / u, l, BIN_S) {
                tried.push((u, edge, conc, mag[c] / med));
            }
        }
        let cmax = tried.iter().map(|t| t.2).fold(0.0, f64::max);
        if cmax <= 0.0 {
            return None;
        }
        // the longest row that concentrates the edges nearly as well as the best and is a whole multiple of it (the
        // best can be a harmonic of the row rate; a multiple of the character rate that is no multiple of it is not a row)
        let best = tried.iter().max_by(|a, b| a.2.total_cmp(&b.2))?.0;
        let pick = tried
            .iter()
            .filter(|t| {
                let k = best / t.0;
                t.2 >= 0.85 * cmax && k.round() >= 1.0 && (k - k.round()).abs() < 0.03 * k.round()
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))?;
        if pick.3 < TIME_RATIO || pick.2 < CONC_MIN {
            return None;
        }
        Some((FS / pick.0, w0 as f64 + pick.1))
    }

    fn read_row(&self, s: f64) -> [f32; POS] {
        let i0 = s.ceil() as i64;
        let i1 = (s + self.period).floor() as i64;
        let l = self.envelope_len();
        let n = (i1 - i0).max(0) as usize;
        let boxed = n >= l + 2 * STEP;
        let x = &self.at(i0)[..n];
        let mut v = [0f32; POS];
        for (p, vp) in v.iter_mut().enumerate() {
            let f = self.comb_f + (p as f64 - MAX_SHIFT as f64) * self.comb_d;
            let ph = |i: usize| {
                let a = (-2.0 * PI * f * (i0 + i as i64) as f64 / FS).rem_euclid(2.0 * PI);
                Complex32::from_polar(1.0, a as f32)
            };
            if boxed {
                let mixed: Vec<Complex32> = x.iter().enumerate().map(|(i, s)| *s * ph(i)).collect();
                let mut acc = Complex32::default();
                let (mut sum, mut cnt) = (0f32, 0);
                for i in 0..n {
                    acc += mixed[i];
                    if i >= l {
                        acc -= mixed[i - l];
                    }
                    if i + 1 >= l && (i + 1 - l).is_multiple_of(STEP) {
                        sum += acc.norm() / l as f32;
                        cnt += 1;
                    }
                }
                *vp = if cnt > 0 { sum / cnt as f32 } else { 0.0 };
            } else {
                let (a, b) = (n / 10, n - n / 10);
                let acc: Complex32 = (a..b).map(|i| x[i] * ph(i)).sum();
                *vp = acc.norm() / (b - a).max(1) as f32;
            }
        }
        v
    }

    fn update_levels(&mut self, v: &[f32; POS]) {
        // the levels from the 16 columns of the comb and its neighbours that are inked at all
        for p in 0..POS {
            self.levels.push_back(v[p]);
        }
        while self.levels.len() > POS * 240 {
            self.levels.pop_front();
        }
        if self.levels.len() < POS * 8 {
            return;
        }
        let mut s: Vec<f32> = self.levels.iter().copied().collect();
        s.sort_by(|a, b| a.total_cmp(b));
        let n = s.len();
        let mut cs = vec![0f64; n + 1];
        for i in 0..n {
            cs[i + 1] = cs[i] + s[i] as f64;
        }
        let (mut best, mut bk) = (-1f64, n / 2);
        let mut k = n / 20;
        while k < n - n / 50 {
            let m0 = cs[k] / k as f64;
            let m1 = (cs[n] - cs[k]) / (n - k) as f64;
            let w0 = k as f64 / n as f64;
            let bv = w0 * (1.0 - w0) * (m1 - m0) * (m1 - m0);
            if bv > best {
                best = bv;
                bk = k;
            }
            k += (n / 400).max(1);
        }
        self.n0 = (cs[bk] / bk as f64) as f32;
        self.a1 = ((cs[n] - cs[bk]) / (n - bk) as f64) as f32;
        if self.a1 <= self.n0 * 1.05 {
            self.a1 = self.n0 * 1.05 + 1e-12;
        }
        self.snr_db = 20.0 * (self.a1.max(1e-9) / self.n0.max(1e-9)).log10();
    }

    fn make_dots(&self, r: &mut Row) {
        for p in 0..POS {
            let d = (r.v[p] - self.n0) / (self.a1 - self.n0);
            r.d[p] = if d.is_finite() {
                d.clamp(0.0, 1.0)
            } else {
                0.0
            };
        }
    }

    fn dot_of(&self, r: &Row, a: usize, c: usize) -> f32 {
        let j = if self.lsb { CARRIERS - 1 - c } else { c } as i32;
        r.d[(j + arr_shift(a) + MAX_SHIFT).clamp(0, POS as i32 - 1) as usize]
    }

    fn inked(&self, r: &Row) -> bool {
        r.d.iter().any(|&d| d >= 0.5)
    }

    fn row_by_serial(&self, s: u64) -> Option<&Row> {
        let f = self.rows.front()?.serial;
        if s < f {
            return None;
        }
        self.rows.get((s - f) as usize)
    }

    fn best_start(&self, from: u64, r: u64, a: usize) -> (u64, proto::Match) {
        let mut best = (
            0,
            proto::Match {
                ch: '?',
                score: -1.0,
                second: 0.0,
            },
        );
        let s0 = if r >= from + 15 { r - 15 } else { from };
        for s in s0..=r {
            let dots: [[f32; CARRIERS]; ROWS] = std::array::from_fn(|k| {
                let rr = self.row_by_serial(s + k as u64);
                std::array::from_fn(|c| rr.map(|rr| self.dot_of(rr, a, c)).unwrap_or(0.0))
            });
            let m = proto::recognise(&dots);
            if m.score > best.1.score {
                best = (s, m);
            }
        }
        best
    }

    /// The arrangements that hold (nearly) all the ink in their 16 columns, centred near the ink.
    fn arrangements_that_fit(&self) -> [bool; NUM_ARR] {
        let mut ink = [0f64; POS];
        let (mut total, mut mom) = (0f64, 0f64);
        for r in &self.rows {
            for p in 0..POS {
                if r.d[p] >= 0.5 {
                    ink[p] += 1.0;
                    total += 1.0;
                    mom += p as f64;
                }
            }
        }
        let centre = if total > 0.0 { mom / total } else { 0.0 };
        let mut valid = [false; NUM_ARR];
        let mut nearest = 0;
        let wc = |a: usize| MAX_SHIFT as f64 + arr_shift(a) as f64 + 7.5;
        for a in 0..NUM_ARR {
            let mut out = 0.0;
            for p in 0..POS {
                let j = p as i32 - MAX_SHIFT - arr_shift(a);
                if !(0..CARRIERS as i32).contains(&j) {
                    out += ink[p];
                }
            }
            if (wc(a) - centre).abs() < (wc(nearest) - centre).abs() {
                nearest = a;
            }
            // the built-in glyphs sit a little left of the middle (columns 4 .. 10)
            let side = if self.lsb { 1.5 } else { -1.5 };
            valid[a] =
                total < 50.0 || (out <= 0.03 * total && (wc(a) + side - centre).abs() <= 2.6);
        }
        if !valid.iter().any(|&v| v) {
            valid[nearest] = true;
        }
        valid
    }

    fn read_characters(&mut self) {
        let Some(front) = self.rows.front().map(|r| r.serial) else {
            return;
        };
        if self.read_ptr < front {
            self.read_ptr = front;
        }
        loop {
            let last = match self.rows.back() {
                Some(r) => r.serial,
                None => return,
            };
            let mut r = self.read_ptr;
            while r <= last && !self.row_by_serial(r).is_some_and(|x| self.inked(x)) {
                r += 1;
            }
            if r > last {
                self.read_ptr = r;
                return;
            }
            if r + 15 > last {
                return;
            }
            let (start, m) = if !self.arr_fixed {
                let valid = self.arrangements_that_fit();
                let mut all: Vec<Option<(u64, proto::Match)>> = vec![None; NUM_ARR];
                let mut bi: Option<usize> = None;
                for a in 0..NUM_ARR {
                    if valid[a] {
                        let t = self.best_start(self.read_ptr, r, a);
                        if bi.is_none_or(|b| t.1.score > all[b].map(|x| x.1.score).unwrap_or(-1.0))
                        {
                            bi = Some(a);
                        }
                        all[a] = Some(t);
                    }
                }
                let bi = bi.unwrap_or(0);
                if all[bi].map(|x| x.1.score).unwrap_or(0.0) >= SHOW {
                    for a in 0..NUM_ARR {
                        if let Some(t) = all[a] {
                            self.arr_score[a] += t.1.score.max(0.0) as f64;
                        }
                    }
                    self.arr_votes += 1;
                    let mut b = bi;
                    for a in 0..NUM_ARR {
                        if valid[a] && self.arr_score[a] > self.arr_score[b] {
                            b = a;
                        }
                    }
                    self.arr = b;
                    if self.arr_votes >= 12 {
                        self.arr_fixed = true;
                    }
                }
                all[bi].unwrap_or_else(|| self.best_start(self.read_ptr, r, self.arr))
            } else {
                self.best_start(self.read_ptr, r, self.arr)
            };
            if m.score < 0.25 {
                self.read_ptr = r + 1;
                continue;
            }
            let t = self.row_by_serial(start).map(|x| x.t).unwrap_or(0.0);
            self.chars.push(Char {
                ch: if m.score >= SHOW { m.ch } else { '?' },
                score: m.score,
                margin: m.score - m.second,
                sure: m.score >= SURE && m.score - m.second >= SURE_MARGIN,
                time_sec: t,
                space_before: self.any_char && start >= self.last_end + 14,
            });
            self.any_char = true;
            self.last_end = start + ROWS as u64;
            self.read_ptr = self.last_end;
        }
    }

    // ------------------------------------------------------------ the pipeline
    fn estimate(&mut self) {
        let w1 = self.hist_end();
        let w0 = self.hist_start.max(w1 - (WIN_SEC * FS) as i64);
        if !self.find_comb(w0, w1) {
            if self.comb_ok {
                self.lost += 1;
                if self.lost >= 4 {
                    self.comb_ok = false;
                    self.time_ok = false;
                    self.events.push("carriers lost".into());
                }
            }
            if !self.comb_ok {
                return;
            }
        } else {
            if !self.comb_ok {
                self.events.push(format!(
                    "16 carriers {:.2} Hz apart ({} sideband)",
                    self.comb_d,
                    if self.lsb { "lower" } else { "upper" }
                ));
            }
            self.comb_ok = true;
            self.lost = 0;
        }
        let Some((p, b0)) = self.find_timing(w0, w1) else {
            return;
        };
        if !self.time_ok {
            self.period = p;
            self.arr_fixed = false;
            self.arr = 0;
            self.arr_votes = 0;
            self.arr_score = [0.0; NUM_ARR];
            self.row_at = b0;
            while self.row_at - p >= w0 as f64 {
                self.row_at -= p;
            }
            self.events.push(format!(
                "rows of {:.1} ms ({:.2} s a character)",
                1000.0 * p / FS,
                CELL_ROWS as f64 * p / FS
            ));
        } else {
            self.period = 0.7 * self.period + 0.3 * p;
            let k = ((self.row_at - b0) / p).round();
            let diff = b0 + k * p - self.row_at;
            self.row_at += if diff.abs() < 0.35 * p {
                0.5 * diff
            } else {
                diff
            };
        }
        self.time_ok = true;
    }

    fn extract(&mut self) {
        if !self.time_ok || self.period <= 0.0 {
            return;
        }
        let new_from = self.row_serial;
        while self.row_at + self.period + 1.0 < self.hist_end() as f64 {
            if self.row_at < self.hist_start as f64 {
                self.row_at += self.period;
                continue;
            }
            let v = self.read_row(self.row_at);
            self.update_levels(&v);
            self.rows.push_back(Row {
                serial: self.row_serial,
                t: self.row_at / FS,
                v,
                d: [0.0; POS],
            });
            self.row_serial += 1;
            while self.rows.len() > 2000 {
                self.rows.pop_front();
            }
            self.row_at += self.period;
        }
        let redo = new_from.min(self.read_ptr);
        let mut rows = std::mem::take(&mut self.rows);
        for r in rows.iter_mut().filter(|r| r.serial >= redo) {
            self.make_dots(r);
        }
        self.rows = rows;
        let a = self.arr;
        let pic: Vec<[u8; CARRIERS]> = self
            .rows
            .iter()
            .filter(|r| r.serial >= new_from)
            .map(|r| std::array::from_fn(|c| (255.0 * self.dot_of(r, a, c)).round() as u8))
            .collect();
        self.picture.extend(pic);
        self.read_characters();
    }

    /// 8 kHz samples.
    pub fn process(&mut self, x: &[Complex32]) {
        let keep = (HIST_SEC * FS) as usize;
        for &v in x {
            self.hist.push(v);
            if self.hist.len() > keep + 4 * FS as usize {
                let drop = self.hist.len() - keep;
                self.hist.drain(..drop);
                self.hist_start += drop as i64;
            }
            if self.hist_end() == self.next_est {
                self.estimate();
                self.extract();
                self.next_est += (EVERY_SEC * FS) as i64;
            }
        }
    }
}

/// The slopes folded at period p: the share of their energy in the best window one filter long against a flat fold
/// (0 flat, 1 all in the window), and the first row edge in samples from the start.
fn fold(g: &[f32], mean: f64, p: f64, l: usize, bin_s: usize) -> Option<(f64, f64)> {
    if !(p > 2.0 * bin_s as f64) || !p.is_finite() {
        return None;
    }
    let w = (l as f64 + 2.0 * bin_s as f64).min(0.6 * p);
    let nb = ((p / bin_s as f64) as usize).clamp(16, 256);
    let mut h = vec![0f64; nb];
    let mut total = 0.0;
    for (b, &gv) in g.iter().enumerate() {
        let t = (b as f64 + 0.5) * bin_s as f64;
        let v = (gv as f64 - 0.5 * mean).max(0.0);
        let k = (((t % p) / p * nb as f64) as usize).min(nb - 1);
        h[k] += v;
        total += v;
    }
    if total <= 0.0 {
        return None;
    }
    let wb = ((w / p * nb as f64).round() as usize).max(1);
    if wb >= nb {
        return None;
    }
    let mut acc: f64 = h[..wb].iter().sum();
    let (mut best_acc, mut best_k) = (acc, 0);
    for k in 1..nb {
        acc += h[(k + wb - 1) % nb] - h[k - 1];
        if acc > best_acc {
            best_acc = acc;
            best_k = k;
        }
    }
    let (mut re, mut im) = (0.0, 0.0);
    for k in best_k..best_k + wb {
        let ph = 2.0 * PI * (k as f64 + 0.5) / nb as f64;
        re += h[k % nb] * ph.cos();
        im += h[k % nb] * ph.sin();
    }
    let mut phi = im.atan2(re);
    if phi < 0.0 {
        phi += 2.0 * PI;
    }
    let edge = phi / (2.0 * PI) * p - (l as f64 - 1.0) / 2.0 - bin_s as f64 / 2.0;
    let uni = wb as f64 / nb as f64;
    Some(((best_acc / total - uni) / (1.0 - uni), edge))
}
