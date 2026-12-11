// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Weather fax (radiofax) on USB audio: the decoder, the synthetic test chart and the test transmission. Port of
// core/src/marine/marine_fax.cpp.
//
// Facts used (fldigi src/wefax/wefax.cxx, which follows HAMFAX and ITU-T T.3 / WMO No. 386):
//  - image width = IOC x pi cut to an integer: 576 -> 1809, 288 -> 904
//  - start tone 300 Hz (IOC 576) or 675 Hz (IOC 288), stop tone 450 Hz (5 s), then 10 s of black
//  - black 1500 Hz, white 2300 Hz, carrier 1900 Hz, deviation +-400 Hz
//  - phasing line: white for the first and the last 2.5 % of the line, black in between, then one white line
//
// The decoder: an FM discriminator around 1900 Hz (narrow and wide low pass), running sums of the frequency so the
// mean over any fractional interval costs two look-ups; a tone detector (start / stop tones, 10 Hz bins 200..800
// Hz); a pulse detector that locks the line start and the line period on the phasing lines (least squares, the slant
// comes from it); the picture lines; without start tone and phasing the line period is found by correlating the
// signal with itself one line later and the picture is rolled to its frame.

use super::*;

impl FaxDecoder {
    pub(super) fn f_at(&self, n: i64) -> f64 {
        let a = (n - self.base).max(0) as usize;
        let b = (n + self.sm_d - self.base).max(0) as usize;
        match (self.cum.get(a), self.cum.get(b)) {
            (Some(x), Some(y)) => (y - x) / self.sm_d as f64,
            _ => CENTRE_HZ,
        }
    }

    pub(super) fn corr_at(&self, a: i64, len: i64, lag: i64) -> f64 {
        let (mut sx, mut sy, mut sxx, mut syy, mut sxy) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for n in a..a + len {
            let (x, y) = (self.f_at(n), self.f_at(n + lag));
            sx += x;
            sy += y;
            sxx += x * x;
            syy += y * y;
            sxy += x * y;
        }
        let nn = len as f64;
        let (vx, vy) = (sxx - sx * sx / nn, syy - sy * sy / nn);
        if vx <= 0.0 || vy <= 0.0 {
            return 0.0;
        }
        (sxy - sx * sy / nn) / (vx * vy).sqrt()
    }

    pub(super) fn free_search(&mut self) {
        self.free_next = self.n_aud + (self.fs * 0.5) as i64;
        if self.chain.len() >= 3 {
            self.free_hits = 0;
            return;
        }
        let from = self.free_from.max(self.base);
        const LINES: f64 = 6.0;
        let mut cands: Vec<(i32, f64, f64)> = Vec::new();
        let mut r_max: f64 = 0.0;
        for lpm in [240, 120, 90, 60] {
            if self.lpm_set > 0 && lpm != self.lpm_set {
                continue;
            }
            let pn = self.fs * 60.0 / f64::from(lpm);
            let len = (LINES * pn) as i64;
            let l0 = pn.round() as i64;
            let r = (pn * 0.003).ceil() as i64 + 1;
            let a = self.n_aud - len - l0 - r - 1 - self.sm_d;
            if a < from {
                continue;
            }
            let m = self.mean_f(a as f64, (a + len) as f64);
            let sd = (self.mean_f2(a as f64, (a + len) as f64) - m * m)
                .max(0.0)
                .sqrt();
            if sd < 60.0 {
                continue;
            }
            let (mut in_band, mut total) = (0, 0);
            let mut n = a;
            while n + self.sm_d <= a + len {
                let f = self.f_at(n);
                if f > 1350.0 && f < 2450.0 {
                    in_band += 1;
                }
                total += 1;
                n += self.sm_d;
            }
            if f64::from(in_band) < 0.6 * f64::from(total) {
                continue;
            }
            let rr: Vec<f64> = (-r..=r).map(|d| self.corr_at(a, len, l0 + d)).collect();
            let mut bi = -r;
            for d in -r..=r {
                if rr[(d + r) as usize] > rr[(bi + r) as usize] {
                    bi = d;
                }
            }
            if bi <= -r || bi >= r {
                continue;
            }
            let (l, c, h) = (
                rr[(bi + r - 1) as usize],
                rr[(bi + r) as usize],
                rr[(bi + r + 1) as usize],
            );
            let mut p = (l0 + bi) as f64;
            let den = l - 2.0 * c + h;
            if den < 0.0 {
                p += (0.5 * (l - h) / den).clamp(-0.5, 0.5);
            }
            let r_off = self.corr_at(a, len, (0.37 * pn).round() as i64);
            if c - r_off < 0.15 {
                continue;
            }
            cands.push((lpm, c, p));
            r_max = r_max.max(c);
        }
        let best = cands
            .iter()
            .find(|c| c.1 >= 0.3 && c.1 >= 0.85 * r_max)
            .copied();
        let Some((best_lpm, _, best_p)) = best else {
            self.free_hits = 0;
            self.free_lpm = 0;
            return;
        };
        if best_lpm != self.free_lpm {
            self.free_lpm = best_lpm;
            self.free_hits = 0;
        }
        self.free_hits += 1;
        if self.free_hits < 2 {
            return;
        }
        let hs = from.max(self.n_aud - ((LINES + 1.0) * best_p) as i64);
        self.start_free(best_lpm, best_p, hs);
    }

    pub(super) fn start_free(&mut self, lpm: i32, p0: f64, hist_start: i64) {
        self.st.lpm = lpm;
        self.p_nom = self.fs * 60.0 / f64::from(lpm);
        if self.ioc_set > 0 {
            self.st.ioc = self.ioc_set;
        }
        self.img_w = image_width(self.st.ioc);
        if self.img_w == 0 {
            self.img_w = image_width(576);
        }
        self.fit_p = p0;
        self.fit_a = hist_start as f64;
        let m = self.manual_ppm;
        self.est_ppm = if self.auto_slant {
            (p0 / self.p_nom - 1.0) * 1e6
        } else {
            0.0
        };
        self.p_use = self.p_nom * (1.0 + (self.est_ppm + m) * 1e-6);
        self.applied_manual = m;
        // a chart is mostly white background: the commonest frequency is the white level and gives the mistuning
        let mut hist = [0u32; 131];
        let step = 4;
        let mut n = hist_start.max(self.base);
        while n + step < self.n_aud {
            let f = self.mean_f(n as f64, (n + step) as f64);
            hist[(((f - 1250.0) / 10.0) as i64).clamp(0, 130) as usize] += 1;
            n += step;
        }
        let mut bk = 0;
        for k in 1..131 {
            if hist[k] > hist[bk] {
                bk = k;
            }
        }
        let mode = 1250.0 + 10.0 * bk as f64 + 5.0;
        let d = if (mode - WHITE_HZ).abs() <= 130.0 {
            mode - WHITE_HZ
        } else {
            0.0
        };
        self.d_hat = d;
        self.fb_use = BLACK_HZ + d;
        self.fw_use = WHITE_HZ + d;
        self.fb_avg = self.fb_use;
        self.img_start = hist_start as f64;
        self.row_idx = 0;
        self.st.state = 2;
        self.st.lines = 0;
        self.st.phasing_lines = 0;
        self.st.slant_ppm = self.est_ppm + m;
        self.free_run = true;
        self.ref_lag = (REF_K as f64 * p0).round() as i64;
        self.ref_acc = [0.0; (2 * REF_R + 1) as usize];
        self.ref_rows = 0;
        self.new_picture();
        self.pulses.clear();
        self.chain.clear();
        self.image_lines();
    }

    // Free-running picture: put the chart's white margin with its dark frame lines at the line boundary.
    pub(super) fn align_lines(&mut self) {
        let w = self.img_w;
        let n = self.row_idx.min(96);
        if w < 64 || n < 16 || self.pix.len() < self.row_idx * w {
            return;
        }
        let mut mean = vec![0.0; w];
        let mut sd = vec![0.0; w];
        for r in self.row_idx - n..self.row_idx {
            let row = &self.pix[r * w..(r + 1) * w];
            for x in 0..w {
                let v = f64::from(row[x]);
                mean[x] += v;
                sd[x] += v * v;
            }
        }
        for x in 0..w {
            mean[x] /= n as f64;
            sd[x] = (sd[x] / n as f64 - mean[x] * mean[x]).max(0.0).sqrt();
        }
        let ww = (w / 113).max(4) as i64;
        let wi = w as i64;
        let at = |v: &[f64], x: i64| v[x.rem_euclid(wi) as usize];
        let (mut best, mut best_b, mut best_s, mut bc) = (-1e9, 0.0, 0.0, -1i64);
        for c in 0..wi {
            let (mut b, mut s, mut l, mut r) = (0.0, 0.0, 1e9f64, 1e9f64);
            for k in -ww / 2..ww / 2 {
                b += at(&mean, c + k);
                s += at(&sd, c + k);
            }
            b /= ww as f64;
            s /= ww as f64;
            for k in ww / 2..ww {
                l = l.min(at(&mean, c - k - 1));
                r = r.min(at(&mean, c + k));
            }
            let score = b - 0.5 * (l + r) - s;
            if score > best {
                best = score;
                bc = c;
                best_b = b;
                best_s = s;
            }
        }
        if bc <= 2 || bc >= wi - 2 || best < 60.0 || best_b < 170.0 || best_s > 45.0 {
            return;
        }
        let bc = bc as usize;
        let mut tmp = vec![0u8; w];
        for r in 0..self.row_idx {
            let row = &mut self.pix[r * w..(r + 1) * w];
            for x in 0..w {
                tmp[x] = row[(x + bc) % w];
            }
            row.copy_from_slice(&tmp);
        }
        self.seq += 1;
        self.img_start += bc as f64 * (self.p_use / w as f64);
    }

    // Free-running picture: each new row against the one REF_K rows above gives the line period (the slant).
    pub(super) fn refine_row(&mut self, s: f64) {
        if !self.auto_slant {
            return;
        }
        let s0 = s.floor() as i64;
        let len = self.p_nom as i64;
        if s0 - self.ref_lag - REF_R < self.base || s0 + len + self.sm_d > self.n_aud {
            return;
        }
        let mr = self.mean_f(s0 as f64, (s0 + len) as f64);
        for d in -REF_R..=REF_R {
            let o = self.ref_lag + d;
            let mut acc = 0.0;
            for n in s0..s0 + len {
                acc += (self.f_at(n) - mr) * (self.f_at(n - o) - mr);
            }
            self.ref_acc[(d + REF_R) as usize] += acc;
        }
        self.ref_rows += 1;
        if self.ref_rows == 24 || self.ref_rows == 96 {
            self.align_lines();
        }
        if self.ref_rows % 4 != 0 {
            return;
        }
        let ra = &self.ref_acc;
        let mut bi = -REF_R;
        for d in -REF_R..=REF_R {
            if ra[(d + REF_R) as usize] > ra[(bi + REF_R) as usize] {
                bi = d;
            }
        }
        if bi <= -REF_R || bi >= REF_R {
            return;
        }
        let (l, c, h) = (
            ra[(bi + REF_R - 1) as usize],
            ra[(bi + REF_R) as usize],
            ra[(bi + REF_R + 1) as usize],
        );
        let den = l - 2.0 * c + h;
        if !(den < 0.0) {
            return;
        }
        let lag = (self.ref_lag + bi) as f64 + (0.5 * (l - h) / den).clamp(-0.5, 0.5);
        let p = lag / REF_K as f64;
        if (p / self.p_nom - 1.0).abs() > 0.003 {
            return;
        }
        self.est_ppm = (p / self.p_nom - 1.0) * 1e6;
        self.st.slant_ppm = self.est_ppm + self.manual_ppm;
        self.period_dirty = true;
    }
}
