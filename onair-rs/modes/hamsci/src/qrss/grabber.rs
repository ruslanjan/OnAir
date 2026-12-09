// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

    pub(super) fn search_centre(&mut self) {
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

    pub(super) fn analyse(&mut self) {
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
