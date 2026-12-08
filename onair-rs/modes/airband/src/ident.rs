// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Morse identification reader shared by VOR / ILS and NDB (port of the ident part of `core/src/vor/vor_rx.cpp`): a keying
//! depth stream at a slow rate (about 200 Hz) is thresholded half way between its 10th and 90th percentile over the last
//! 10 s (with hysteresis), marks and gaps are timed, the dot length follows the beacon (split of the sorted mark lengths),
//! letters end after 2.2 dots of silence and words after 5.5. A word counts when it is read twice in a row.

use crate::common::morse_letter;
use std::collections::VecDeque;

/// What one update produced.
#[derive(Debug, Default, Clone, PartialEq)]
pub enum IdentEvent {
    #[default]
    None,
    /// A word was read (letters, maybe '?').
    Word(String),
    /// A word was read twice in a row: the confirmed identification.
    Confirmed(String),
}

#[derive(Debug, Clone)]
pub struct IdentReader {
    rate: f64,
    mag: VecDeque<f32>,
    s1: f32,
    s2: f32,
    thr: f32,
    p10: f32,
    p90: f32,
    present: bool,
    pub key: bool,
    key_run: u32,
    since_stats: u32,
    pending: f64,
    carry: f64,
    marks: VecDeque<f64>,
    letter: Vec<f64>,
    word: String,
    last_word: String,
    pub confirmed: String,
    pub unit: f64,
    /// Longest mark taken as Morse, s (an NDB's long dash between idents is longer).
    pub max_mark: f64,
    /// Smallest p90 depth that counts as keying.
    pub min_depth: f32,
    pub words: u64,
}

impl IdentReader {
    pub fn new(rate: f64) -> IdentReader {
        IdentReader {
            rate: rate.max(1.0),
            mag: VecDeque::new(),
            s1: 0.0,
            s2: 0.0,
            thr: 0.0,
            p10: 0.0,
            p90: 0.0,
            present: false,
            key: false,
            key_run: 0,
            since_stats: 0,
            pending: 0.0,
            carry: 0.0,
            marks: VecDeque::new(),
            letter: Vec::new(),
            word: String::new(),
            last_word: String::new(),
            confirmed: String::new(),
            unit: 0.15,
            max_mark: 1e9,
            min_depth: 0.03,
            words: 0,
        }
    }

    pub fn reset(&mut self) {
        let (r, mm, md) = (self.rate, self.max_mark, self.min_depth);
        *self = IdentReader::new(r);
        self.max_mark = mm;
        self.min_depth = md;
    }

    /// The keying depth seen now (p90 of the last 10 s).
    pub fn depth(&self) -> f32 {
        self.p90
    }
    /// The marks of the letter being read, as '.' and '-'.
    pub fn partial(&self) -> String {
        self.letter
            .iter()
            .map(|&d| if d < 2.0 * self.unit { '.' } else { '-' })
            .collect()
    }
    pub fn wpm(&self) -> f64 {
        1.2 / self.unit
    }

    /// One depth sample at the reader's rate.
    pub fn push(&mut self, m: f32) -> IdentEvent {
        let m = if m.is_finite() {
            m.clamp(0.0, 100.0)
        } else {
            0.0
        };
        let ms = (m + self.s1 + self.s2) / 3.0;
        self.s2 = self.s1;
        self.s1 = m;
        self.mag.push_back(ms);
        if self.mag.len() > (10.0 * self.rate) as usize {
            self.mag.pop_front();
        }
        self.since_stats += 1;
        if self.since_stats as f64 >= self.rate / 10.0 && self.mag.len() as f64 > self.rate / 4.0 {
            self.since_stats = 0;
            let mut s: Vec<f32> = self.mag.iter().copied().collect();
            s.sort_by(|a, b| a.total_cmp(b));
            self.p10 = s[s.len() / 10];
            self.p90 = s[s.len() * 9 / 10];
            self.present = self.p90 > self.min_depth && self.p90 > 2.5 * self.p10;
            self.thr = 0.5 * (self.p10 + self.p90);
        }
        let was = self.key;
        self.key = if !self.present {
            false
        } else if self.key {
            ms > self.thr * 0.85
        } else {
            ms > self.thr * 1.15
        };
        let dt = 1.0 / self.rate;
        if self.key != was {
            if !self.key {
                self.pending = self.key_run as f64 * dt + self.carry;
            } else {
                self.carry = if self.pending > 0.0 {
                    self.pending + self.key_run as f64 * dt
                } else {
                    0.0
                };
                self.pending = 0.0;
            }
            self.key_run = 0;
        }
        self.key_run = self.key_run.saturating_add(1);
        let mut ev = IdentEvent::None;
        if !self.key {
            let off = self.key_run as f64 * dt;
            if self.pending > 0.0 && off > 0.45 * self.unit {
                if self.pending > self.max_mark {
                    // a long dash (NDB): not Morse; it ends the word being read
                    self.letter.clear();
                } else if self.pending > (0.45 * self.unit).max(0.02) {
                    self.letter.push(self.pending);
                    if self.letter.len() > 8 {
                        self.letter.remove(0);
                    }
                    self.marks.push_back(self.pending);
                    if self.marks.len() > 30 {
                        self.marks.pop_front();
                    }
                    self.estimate_unit();
                }
                self.pending = 0.0;
                self.carry = 0.0;
            }
            if !self.letter.is_empty() && self.pending == 0.0 && off > 2.2 * self.unit {
                self.end_letter();
            }
            if !self.word.is_empty() && off > 5.5 * self.unit {
                ev = self.end_word();
            }
        }
        ev
    }

    fn estimate_unit(&mut self) {
        if self.marks.len() < 3 {
            return;
        }
        let mut s: Vec<f64> = self.marks.iter().copied().collect();
        s.sort_by(|a, b| a.total_cmp(b));
        let mut split = 0;
        let mut best = 1.7;
        for i in 1..s.len() {
            if s[i] / s[i - 1] > best {
                best = s[i] / s[i - 1];
                split = i;
            }
        }
        if split > 0 {
            let dot: f64 = s[..split].iter().sum::<f64>() / split as f64;
            let dash: f64 = s[split..].iter().sum::<f64>() / (s.len() - split) as f64;
            self.unit = 0.5 * (dot + dash / 3.0);
        } else {
            let med = s[s.len() / 2];
            self.unit = if med < 0.25 { med } else { med / 3.0 };
        }
        self.unit = self.unit.clamp(0.03, 0.4);
    }

    fn end_letter(&mut self) {
        let pat = self.partial();
        self.letter.clear();
        if self.word.len() < 12 {
            self.word.push(morse_letter(&pat));
        }
    }

    fn end_word(&mut self) -> IdentEvent {
        let w = std::mem::take(&mut self.word);
        if w.contains('?') || w.len() > 5 {
            return IdentEvent::None;
        }
        self.words += 1;
        let ev = if w == self.last_word && self.confirmed != w {
            self.confirmed = w.clone();
            IdentEvent::Confirmed(w.clone())
        } else {
            IdentEvent::Word(w.clone())
        };
        self.last_word = w;
        ev
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::morse_schedule;

    #[test]
    fn reads_a_keyed_depth() {
        let rate = 200.0;
        let (sched, len) = morse_schedule("DXB", 7.0);
        let period = (len + 1.5).max(4.0);
        let mut r = IdentReader::new(rate);
        let mut got = None;
        for i in 0..(30.0 * rate) as usize {
            let t = i as f64 / rate;
            let tm = t % period;
            let on = sched.iter().any(|&(a, b)| tm >= a && tm < b);
            if let IdentEvent::Confirmed(w) = r.push(if on { 0.1 } else { 0.005 }) {
                got = Some(w);
            }
        }
        assert_eq!(got.as_deref(), Some("DXB"));
    }
}
