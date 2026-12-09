// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Cp16Rx {
    pub(super) fn best_start(&self, from: u64, r: u64, a: usize) -> (u64, proto::Match) {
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
    pub(super) fn arrangements_that_fit(&self) -> [bool; NUM_ARR] {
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

    pub(super) fn read_characters(&mut self) {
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
    pub(super) fn estimate(&mut self) {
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

    pub(super) fn extract(&mut self) {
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
pub(super) fn fold(g: &[f32], mean: f64, p: f64, l: usize, bin_s: usize) -> Option<(f64, f64)> {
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
