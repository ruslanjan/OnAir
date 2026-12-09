// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Timing {
    pub fn reset(&mut self) {
        *self = Timing::default();
    }
    pub fn locked(&self) -> bool {
        self.dot > 0.0
    }
    pub fn wpm(&self) -> f64 {
        if self.dot > 0.0 {
            1200.0 / self.dot
        } else {
            0.0
        }
    }
    pub fn dot_ms(&self) -> f64 {
        self.dot
    }
    pub fn dash_ratio(&self) -> f64 {
        if self.dot > 0.0 {
            self.dash / self.dot
        } else {
            0.0
        }
    }
    pub fn char_gap_dots(&self) -> f64 {
        if self.dot > 0.0 {
            self.char_gap / self.dot
        } else {
            0.0
        }
    }
    pub fn farnsworth(&self) -> bool {
        self.char_gap > 0.0 && self.char_gap_dots() > 4.2
    }
    pub fn mark(&mut self, ms: f64) {
        self.push(true, ms);
    }
    pub fn space(&mut self, ms: f64) {
        self.push(false, ms);
    }
    /// The text decoded since the last call.
    pub fn take(&mut self) -> String {
        std::mem::take(&mut self.out)
    }

    pub(super) fn push(&mut self, on: bool, ms: f64) {
        if ms.is_nan() || ms <= 0.0 {
            return;
        }
        if !self.locked() {
            if self.backlog.len() > 400 {
                self.backlog.drain(..100);
            }
            self.backlog.push(Ev { on, ms });
            if on && ms >= 10.0 {
                self.marks.push(ms);
                if self.marks.len() > 40 {
                    self.marks.remove(0);
                }
            }
            self.estimate();
            if self.locked() {
                self.replay();
            }
            return;
        }
        if on {
            self.cur.push(Ev { on: true, ms });
            self.char_open = true;
            if self.cur.len() >= 15 {
                self.resync();
            }
            return;
        }
        if ms < 2.0 * self.dot {
            if self.char_open {
                self.cur.push(Ev { on: false, ms });
            }
            return;
        }
        if self.char_open {
            self.end_char();
        }
        let word_thr = self.word_threshold_ms();
        if ms < 120.0 * self.dot {
            self.gaps.push(ms);
            if self.gaps.len() > 40 {
                self.gaps.remove(0);
            }
            self.gap_clusters();
        }
        if ms >= word_thr {
            self.word_space();
        }
    }

    pub(super) fn gap_clusters(&mut self) {
        if self.gaps.len() < 6 {
            return;
        }
        let mut g = self.gaps.clone();
        g.sort_by(f64::total_cmp);
        self.char_gap = g[g.len() * 3 / 10];
    }

    /// A key-up at least this long is a word space.
    pub fn word_threshold_ms(&self) -> f64 {
        if self.dot <= 0.0 {
            return 0.0;
        }
        if self.char_gap < 1.8 * self.dot || self.char_gap > 60.0 * self.dot {
            return 5.0 * self.dot;
        }
        (4.2 * self.dot).max(1.67 * self.char_gap)
    }

    /// The key is up and has been for `ms`: ends the character and the word in time.
    pub fn idle(&mut self, ms: f64) {
        if !self.locked() {
            return;
        }
        if self.char_open && ms >= 2.0 * self.dot {
            self.end_char();
        }
        if self.unspaced && ms >= self.word_threshold_ms() {
            self.word_space();
        }
    }

    pub(super) fn word_space(&mut self) {
        if self.unspaced {
            self.out.push(' ');
        }
        self.unspaced = false;
    }

    pub(super) fn end_char(&mut self) {
        self.char_open = false;
        let mut e = std::mem::take(&mut self.cur);
        while e.last().is_some_and(|v| !v.on) {
            e.pop();
        }
        let g = 0.35 * self.dot;
        // drop-outs inside a mark: mark + short space + mark -> one mark
        let mut i = 1;
        while i + 1 < e.len() {
            if !e[i].on && e[i].ms < g && e[i - 1].on && e[i + 1].on {
                e[i - 1].ms += e[i].ms + e[i + 1].ms;
                e.drain(i..i + 2);
            } else {
                i += 1;
            }
        }
        // spikes: a short mark is part of the gap around it
        let mut i = 0;
        while i < e.len() {
            if e[i].on && e[i].ms < g {
                if i > 0 && i + 1 < e.len() {
                    e[i - 1].ms += e[i].ms + e[i + 1].ms;
                    e.drain(i..i + 2);
                } else if i + 1 < e.len() {
                    e.drain(0..2);
                } else {
                    e.remove(i);
                    if i > 0 {
                        e.remove(i - 1);
                        i -= 1;
                    }
                }
            } else {
                i += 1;
            }
        }
        let thr = if self.dash > 0.0 {
            0.5 * (self.dot + self.dash)
        } else {
            2.0 * self.dot
        };
        let mut code = String::new();
        for v in e.iter().filter(|v| v.on) {
            code.push(if v.ms < thr { '.' } else { '-' });
            self.marks.push(v.ms);
        }
        if self.marks.len() > 30 {
            let k = self.marks.len() - 30;
            self.marks.drain(..k);
        }
        if code.is_empty() {
            return;
        }
        self.estimate();
        match (code.len() <= 9).then(|| decode_symbol(&code)).flatten() {
            Some(t) => self.out.push_str(t),
            None => {
                self.out.push('*');
                self.unknown += 1;
            }
        }
        self.chars += 1;
        self.unspaced = true;
    }

    pub(super) fn estimate(&mut self) {
        if self.marks.len() < 4 {
            return;
        }
        let mut m = self.marks.clone();
        m.sort_by(f64::total_cmp);
        let (mut c1, mut c2) = (m[m.len() / 4], m[m.len() * 9 / 10]);
        let (mut n1, mut n2) = (0usize, 0usize);
        for _ in 0..12 {
            let (mut s1, mut s2) = (0.0, 0.0);
            n1 = 0;
            n2 = 0;
            let mid = 0.5 * (c1 + c2);
            for &v in &m {
                if v < mid {
                    s1 += v;
                    n1 += 1;
                } else {
                    s2 += v;
                    n2 += 1;
                }
            }
            if n1 > 0 {
                c1 = s1 / n1 as f64;
            }
            if n2 > 0 {
                c2 = s2 / n2 as f64;
            }
        }
        let clamp_dot = |d: f64| d.clamp(24.0, 240.0);
        let was = self.dot;
        let changed = |s: &mut Timing| {
            if was > 0.0 && (s.dot - was).abs() > 0.3 * was {
                s.gaps.clear();
                s.char_gap = 0.0;
            }
        };
        if n1 > 0 && n2 > 0 && c2 / c1 >= 2.0 {
            self.dot = clamp_dot(c1);
            changed(self);
            self.dash = (2.0 * self.dot).max(c2);
            return;
        }
        let mean = m.iter().sum::<f64>() / m.len() as f64;
        if self.locked() {
            if mean < 0.6 * self.dot {
                self.dot = clamp_dot(mean);
                self.dash = 3.0 * self.dot;
                changed(self);
            } else if self.dash > 0.0 && mean > 1.5 * self.dash {
                self.dot = clamp_dot(mean / 3.0);
                self.dash = 3.0 * self.dot;
                changed(self);
            }
            return;
        }
        if self.marks.len() < 8 {
            return;
        }
        let mut sp: Vec<f64> = self
            .backlog
            .iter()
            .filter(|v| !v.on && v.ms >= 10.0)
            .map(|v| v.ms)
            .collect();
        if sp.len() < 6 {
            return;
        }
        sp.sort_by(f64::total_cmp);
        let unit = sp[sp.len() / 5];
        if mean / unit < 1.6 {
            self.dot = clamp_dot(mean);
        } else if mean / unit > 2.2 {
            self.dot = clamp_dot(mean / 3.0);
        } else {
            return;
        }
        self.dash = 3.0 * self.dot;
    }

    pub(super) fn resync(&mut self) {
        if self.replaying {
            return;
        }
        let mk: Vec<f64> = self
            .cur
            .iter()
            .filter(|v| v.on && v.ms >= 10.0)
            .map(|v| v.ms)
            .collect();
        let (was, was_dash) = (self.dot, self.dash);
        let keep = std::mem::replace(&mut self.marks, mk);
        self.estimate();
        if (self.dot - was).abs() < 0.2 * was {
            self.marks = keep;
            self.dot = was;
            self.dash = was_dash;
            return;
        }
        let e = std::mem::take(&mut self.cur);
        self.char_open = false;
        self.replaying = true;
        for v in e {
            self.push(v.on, v.ms);
        }
        self.replaying = false;
    }

    pub(super) fn replay(&mut self) {
        if self.replaying {
            return;
        }
        let b = std::mem::take(&mut self.backlog);
        self.marks.clear();
        self.replaying = true;
        for v in b {
            self.push(v.on, v.ms);
        }
        self.replaying = false;
    }
}

/// Debounce between the envelope detector and the timing: the key state once a millisecond; a change counts once it
/// has lasted a third of a dot (3 to 25 ms; 6 ms before the speed is known).
#[derive(Debug, Clone, Default)]
pub struct Keyer {
    pub(super) key: bool,
    pub(super) started: bool,
    pub(super) run: i64,
    pub(super) cnt: i64,
}

impl Keyer {
    pub fn key(&self) -> bool {
        self.key
    }
    pub fn sample(&mut self, raw: bool, tm: &mut Timing) {
        let g = if tm.locked() {
            ((0.33 * tm.dot_ms()).round() as i64).clamp(3, 25)
        } else {
            6
        };
        self.cnt = if raw != self.key { self.cnt + 1 } else { 0 };
        self.run += 1;
        if self.cnt >= g {
            let d = (self.run - self.cnt) as f64;
            if self.key {
                tm.mark(d);
            } else if self.started {
                tm.space(d);
            }
            self.started = true;
            self.key = raw;
            self.run = self.cnt;
            self.cnt = 0;
        }
        if !self.key && self.started && self.run % 10 == 0 {
            tm.idle(self.run as f64);
        }
        // a key-up that never ends (the signal left): keep the counter bounded
        if self.run > 1_000_000 {
            self.run = 100_000;
        }
    }
}
