// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The marks and spaces: element timing and the keying evaluation.

use super::*;

impl CwDec {
    pub(super) fn finish_fall(&mut self, out: &mut Sink) {
        self.pend = false;
        let mut m = self.pend_mark;
        let n = self.ea.len();
        let (si, ei) = (self.start_idx, self.end_idx.min(n));
        let a0 = si + (ei.saturating_sub(si)) / 3;
        let a1 = si + 2 * (ei.saturating_sub(si)) / 3;
        if a1 < a0 + 3 || a1 > n {
            self.push_mark(m, out);
            return;
        }
        let l = median_f32(&self.ea[a0..a1]);
        let ea = &self.ea;
        // the first crossing of th walking from `from` towards `to` (exclusive), interpolated; -1 when none
        let cross = |from: i64, to: i64, th: f32, up: bool| -> f64 {
            let dir = if to >= from { 1 } else { -1 };
            let mut i = from;
            while i != to {
                if i < 1 || i >= n as i64 {
                    break;
                }
                let (v0, v1) = (ea[i as usize - 1], ea[i as usize]);
                if if up {
                    v0 < th && v1 >= th
                } else {
                    v0 >= th && v1 < th
                } {
                    return (i - 1) as f64 + ((th - v0) / (v1 - v0 + 1e-12)) as f64;
                }
                i += dir;
            }
            -1.0
        };
        let r10 = cross(1, a0 as i64, 0.1 * l, true);
        let r90 = cross(1, a0 as i64, 0.9 * l, true);
        if r10 >= 0.0 && r90 >= r10 {
            m.rise = ((r90 - r10) / self.r2).max(1.5e-3);
        }
        let f90 = cross((n as i64 - 1).min(ei as i64 - 1), a1 as i64, 0.9 * l, false);
        let f10 = if f90 >= 0.0 {
            cross(f90 as i64 + 1, n as i64, 0.1 * l, false)
        } else {
            -1.0
        };
        if f90 >= 0.0 && f10 >= f90 {
            m.fall = ((f10 - f90) / self.r2).max(1.5e-3);
        }
        if m.dur >= 0.05 {
            let s_idx = si + (0.005 * self.r2) as usize;
            let e_idx = si + (0.025 * self.r2) as usize;
            let (mut s1, mut s2, mut c1, mut c2) = (0.0, 0.0, 0, 0);
            for i in s_idx..e_idx.min(self.ef.len()) {
                if self.ea[i] > 0.7 * l {
                    s1 += self.ef[i] as f64;
                    c1 += 1;
                }
            }
            let hi = (self.ef.len() as i64 - (0.003 * self.r2) as i64)
                .min(ei as i64 - (0.004 * self.r2) as i64);
            let mut i = (si + (ei - si) / 2) as i64;
            while i < hi {
                if self.ea[i as usize] > 0.7 * l {
                    s2 += self.ef[i as usize] as f64;
                    c2 += 1;
                }
                i += 1;
            }
            if c1 >= 4 && c2 >= 8 {
                m.chirp = s1 / c1 as f64 - s2 / c2 as f64;
            }
        }
        self.push_mark(m, out);
    }

    pub(super) fn push_mark(&mut self, m: Mark, out: &mut Sink) {
        self.marks.push_back(m);
        if self.marks.len() > KEEP {
            self.marks.pop_front();
        }
        out.good(0.0, self.fc);
        self.since_eval += 1;
        if self.marks.len() >= 10 && self.since_eval >= 5 {
            self.since_eval = 0;
            self.evaluate(out);
        }
    }

    pub(super) fn evaluate(&mut self, out: &mut Sink) {
        let d: Vec<f64> = self.marks.iter().map(|m| m.dur * 1000.0).collect();
        let mut s = d.clone();
        s.sort_by(f64::total_cmp);
        let (mut c0, mut c1) = (s[s.len() / 6], s[s.len() * 5 / 6]);
        for _ in 0..30 {
            let (mut s0, mut s1, mut n0, mut n1) = (0.0, 0.0, 0, 0);
            for &x in &d {
                if (x - c0).abs() <= (x - c1).abs() {
                    s0 += x;
                    n0 += 1;
                } else {
                    s1 += x;
                    n1 += 1;
                }
            }
            if n0 > 0 {
                c0 = s0 / n0 as f64;
            }
            if n1 > 0 {
                c1 = s1 / n1 as f64;
            }
        }
        let two = c1 > 1.8 * c0 && c1 < 4.5 * c0;
        let (mut dits, mut dahs) = (Vec::new(), Vec::new());
        for &x in &d {
            if !two || (x - c0).abs() <= (x - c1).abs() {
                dits.push(x);
            } else {
                dahs.push(x);
            }
        }
        if dits.len() < 3 {
            self.res = Res::default();
            return;
        }
        let mut r = Res {
            dit: mean(&dits),
            ..Res::default()
        };
        r.dahs = two && dahs.len() >= 2;
        r.dah = if r.dahs { mean(&dahs) } else { 0.0 };
        r.dah_ratio = if r.dahs { r.dah / r.dit } else { 0.0 };
        r.wpm = 1200.0 / r.dit;
        let sd: f64 = dits.iter().map(|x| (x - r.dit).powi(2)).sum();
        r.cv = 100.0 * (sd / dits.len() as f64).sqrt() / r.dit;
        let (mut el, mut ch, mut wd, mut eg) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        for &g in &self.gaps {
            let q = g * 1000.0 / r.dit;
            if q < 2.0 {
                el.push(q);
                eg.push(g * 1000.0);
            } else if q < 5.0 {
                ch.push(q);
            } else {
                wd.push(q);
            }
        }
        r.el_gap = if el.is_empty() { 0.0 } else { mean(&el) };
        // T = (dit + element gap) / 2, so a heavy or light weight does not change the speed
        if eg.len() >= 3 {
            r.wpm = 1200.0 / (0.5 * (r.dit + mean(&eg)));
        }
        // (the C++ had these four in a comment by mistake, so the character and word gaps always read "-")
        r.char_gap = if ch.is_empty() { 0.0 } else { mean(&ch) };
        r.word_gap = if wd.is_empty() { 0.0 } else { mean(&wd) };
        r.n_char = ch.len();
        r.n_word = wd.len();
        r.weight = if r.el_gap > 0.0 { 1.0 / r.el_gap } else { 0.0 };
        let ri: Vec<f64> = self
            .marks
            .iter()
            .filter(|m| m.rise > 0.0)
            .map(|m| m.rise * 1000.0)
            .collect();
        let fa: Vec<f64> = self
            .marks
            .iter()
            .filter(|m| m.fall > 0.0)
            .map(|m| m.fall * 1000.0)
            .collect();
        let chv: Vec<f64> = self
            .marks
            .iter()
            .filter(|m| m.chirp > -900.0)
            .map(|m| m.chirp)
            .collect();
        r.rise = if ri.is_empty() { -1.0 } else { mean(&ri) };
        r.fall = if fa.is_empty() { -1.0 } else { mean(&fa) };
        r.chirp = if chv.is_empty() { 0.0 } else { mean(&chv) };
        r.chirp_n = chv.len();
        r.ok = true;
        self.res = r;
        if (r.wpm - self.last_wpm).abs() > 0.05 * self.last_wpm || self.t - self.last_row > 30.0 {
            self.last_wpm = r.wpm;
            self.last_row = self.t;
            out.row(
                "Keying",
                format!("{:.1} wpm", r.wpm),
                format!(
                    "dit {:.1} ms, dah {:.2} dits, gaps {:.2} / {:.2} / {:.2} dits, weight {:.2}, scatter {:.1} %, rise {}, fall {}, chirp {:+.1} Hz",
                    r.dit, r.dah_ratio, r.el_gap, r.char_gap, r.word_gap, r.weight, r.cv, ms(r.rise), ms(r.fall), r.chirp
                ),
                0.0,
            );
        }
    }
}
