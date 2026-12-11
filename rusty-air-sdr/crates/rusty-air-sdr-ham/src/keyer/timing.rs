// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// ".-" -> "A"; prosigns as "<AR>"; `None` when the code is not in the table.
pub fn decode_symbol(code: &str) -> Option<&'static str> {
    TABLE.iter().find(|(c, _)| *c == code).map(|(_, t)| *t)
}

/// The code of one character or prosign token ("A", "<AR>"); empty when it is not in the table.
pub fn encode_symbol(tok: &str) -> &'static str {
    let t = tok.to_ascii_uppercase();
    let t = match t.as_str() {
        "+" => "<AR>",
        "=" => "<BT>",
        "(" => "<KN>",
        "&" => "<AS>",
        s => s,
    };
    TABLE
        .iter()
        .find(|(_, s)| *s == t)
        .map(|(c, _)| *c)
        .unwrap_or("")
}

/// A text cut into tokens: characters, "<XX>" prosigns, and " " for a word space (lower case is read as upper case).
pub fn tokenize(text: &str) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    let mut i = 0;
    while i < text.len() {
        let c = text[i..].chars().next().unwrap_or(' ');
        let n = c.len_utf8();
        if c == ' ' || c == '\n' || c == '\t' {
            if out.last().is_some_and(|l| l != " ") {
                out.push(" ".into());
            }
            i += n;
            continue;
        }
        if c == '<'
            && let Some(e) = text[i..].find('>')
        {
            out.push(text[i..i + e + 1].to_ascii_uppercase());
            i += e + 1;
            continue;
        }
        out.push(c.to_uppercase().collect());
        i += n;
    }
    out
}

impl Default for Timing {
    fn default() -> Self {
        Timing {
            cur: Vec::new(),
            backlog: Vec::new(),
            replaying: false,
            marks: Vec::new(),
            dot: 0.0,
            dash: 0.0,
            gaps: Vec::new(),
            char_gap: 0.0,
            spaced: true,
            char_open: false,
            out: String::new(),
            chars: 0,
            unknown: 0,
        }
    }
}

impl Timing {
    pub fn new() -> Self {
        Self::default()
    }
    /// A key-down that just ended.
    pub fn mark(&mut self, ms: f64) {
        self.push(true, ms);
    }
    /// A key-up that just ended.
    pub fn space(&mut self, ms: f64) {
        self.push(false, ms);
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
    /// Characters read, and those not in the table.
    pub fn counts(&self) -> (u64, u64) {
        (self.chars, self.unknown)
    }
    /// The text decoded since the last call.
    pub fn take(&mut self) -> String {
        std::mem::take(&mut self.out)
    }

    pub(super) fn push(&mut self, on: bool, ms: f64) {
        if ms <= 0.0 {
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

    fn gap_clusters(&mut self) {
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
        if !self.spaced && ms >= self.word_threshold_ms() {
            self.word_space();
        }
    }

    fn word_space(&mut self) {
        if !self.spaced {
            self.out.push(' ');
        }
        self.spaced = true;
    }

    fn end_char(&mut self) {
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
        while self.marks.len() > 30 {
            self.marks.remove(0);
        }
        if code.is_empty() {
            return;
        }
        self.estimate();
        match if code.len() <= 9 {
            decode_symbol(&code)
        } else {
            None
        } {
            Some(t) => self.out.push_str(t),
            None => {
                self.out.push('*');
                self.unknown += 1;
            }
        }
        self.chars += 1;
        self.spaced = false;
    }

    /// Dots and dashes from the last marks: a 2-means on their lengths.
    fn estimate(&mut self) {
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
        let clamp_dot = |d: f64| d.clamp(24.0, 240.0); // 50 to 5 WPM
        let was = self.dot;
        let changed = |t: &mut Timing| {
            if was > 0.0 && (t.dot - was).abs() > 0.3 * was {
                t.gaps.clear();
                t.char_gap = 0.0;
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
            // one kind of element only: a big change of speed is taken from it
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
        if m.len() < 8 {
            return;
        }
        // still no dashes and dots apart: the gaps inside the characters are one dot long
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

    /// A character far too long: the speed went up. Its own marks give the new speed.
    fn resync(&mut self) {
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

    fn replay(&mut self) {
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
