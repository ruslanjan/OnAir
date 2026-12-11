// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

    pub(super) fn hist_end(&self) -> i64 {
        self.hist_start + self.hist.len() as i64
    }
    pub(super) fn at(&self, i: i64) -> &[Complex32] {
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
    pub(super) fn a_at(&self, f: f64) -> f32 {
        let x = f / BIN + (N / 2) as f64;
        let i = x.floor();
        if i < 0.0 || i as usize + 1 >= N {
            return 0.0;
        }
        let i = i as usize;
        let u = (x - i as f64) as f32;
        self.a[i] * (1.0 - u) + self.a[i + 1] * u
    }
    pub(super) fn comb_score(&self, f: f64, d: f64) -> f32 {
        let on: f32 = (0..CARRIERS).map(|j| self.a_at(f + j as f64 * d)).sum();
        let gap: f32 = (0..CARRIERS - 1)
            .map(|j| self.a_at(f + (j as f64 + 0.5) * d))
            .sum();
        (on - gap * 16.0 / 15.0) / 16.0
    }

    pub(super) fn find_comb(&mut self, w0: i64, w1: i64) -> bool {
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
    pub(super) fn envelope_len(&self) -> usize {
        ((FS / self.comb_d).round() as usize).max(8)
    }

    pub(super) fn find_timing(&mut self, w0: i64, w1: i64) -> Option<(f64, f64)> {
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

    pub(super) fn read_row(&self, s: f64) -> [f32; POS] {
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

    pub(super) fn update_levels(&mut self, v: &[f32; POS]) {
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

    pub(super) fn make_dots(&self, r: &mut Row) {
        for p in 0..POS {
            let d = (r.v[p] - self.n0) / (self.a1 - self.n0);
            r.d[p] = if d.is_finite() {
                d.clamp(0.0, 1.0)
            } else {
                0.0
            };
        }
    }

    pub(super) fn dot_of(&self, r: &Row, a: usize, c: usize) -> f32 {
        let j = if self.lsb { CARRIERS - 1 - c } else { c } as i32;
        r.d[(j + arr_shift(a) + MAX_SHIFT).clamp(0, POS as i32 - 1) as usize]
    }

    pub(super) fn inked(&self, r: &Row) -> bool {
        r.d.iter().any(|&d| d >= 0.5)
    }

    pub(super) fn row_by_serial(&self, s: u64) -> Option<&Row> {
        let f = self.rows.front()?.serial;
        if s < f {
            return None;
        }
        self.rows.get((s - f) as usize)
    }
}
