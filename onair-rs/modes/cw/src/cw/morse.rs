// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Morse code table (ITU-R M.1677-1 and the usual prosigns), the callsign pattern, and the timing decoder that follows
//! the speed (port of core/src/cw/cw_morse.cpp).
//!
//! Timing: the marks of the last characters are split into two clusters (dots and dashes, a 2-means on their lengths);
//! the dot length gives the speed (WPM = 1200 / dot ms, 5 to 50 WPM). A gap shorter than 2 dots is inside a character,
//! longer ends it, and a gap past the word threshold (from the learned character gap, so Farnsworth spacing reads as
//! sent) is a word space. Spikes and drop-outs shorter than a third of a dot are merged away.

const TABLE: &[(&str, &str)] = &[
    (".-", "A"),
    ("-...", "B"),
    ("-.-.", "C"),
    ("-..", "D"),
    (".", "E"),
    ("..-.", "F"),
    ("--.", "G"),
    ("....", "H"),
    ("..", "I"),
    (".---", "J"),
    ("-.-", "K"),
    (".-..", "L"),
    ("--", "M"),
    ("-.", "N"),
    ("---", "O"),
    (".--.", "P"),
    ("--.-", "Q"),
    (".-.", "R"),
    ("...", "S"),
    ("-", "T"),
    ("..-", "U"),
    ("...-", "V"),
    (".--", "W"),
    ("-..-", "X"),
    ("-.--", "Y"),
    ("--..", "Z"),
    ("-----", "0"),
    (".----", "1"),
    ("..---", "2"),
    ("...--", "3"),
    ("....-", "4"),
    (".....", "5"),
    ("-....", "6"),
    ("--...", "7"),
    ("---..", "8"),
    ("----.", "9"),
    (".-.-.-", "."),
    ("--..--", ","),
    ("..--..", "?"),
    ("-..-.", "/"),
    (".----.", "'"),
    ("-.-.--", "!"),
    ("-.--.-", ")"),
    ("---...", ":"),
    ("-.-.-.", ";"),
    ("-....-", "-"),
    ("..--.-", "_"),
    (".-..-.", "\""),
    ("...-..-", "$"),
    (".--.-.", "@"),
    (".-.-.", "<AR>"),
    ("...-.-", "<SK>"),
    ("-...-", "<BT>"),
    ("-.--.", "<KN>"),
    (".-...", "<AS>"),
    ("........", "<HH>"),
    ("...---...", "<SOS>"),
    ("-.-.-", "<KA>"),
    ("...-.", "<VE>"),
];

/// ".-" -> "A"; None when not in the table.
pub fn decode_symbol(code: &str) -> Option<&'static str> {
    TABLE.iter().find(|(c, _)| *c == code).map(|(_, t)| *t)
}

/// The code of a character or prosign token ("A", "<AR>", also "+", "=", "(", "&"); None when unknown.
pub fn encode_symbol(tok: &str) -> Option<&'static str> {
    let t = tok.to_ascii_uppercase();
    let t = match t.as_str() {
        "+" => "<AR>",
        "=" => "<BT>",
        "(" => "<KN>",
        "&" => "<AS>",
        s => s,
    };
    TABLE.iter().find(|(_, x)| *x == t).map(|(c, _)| *c)
}

/// A text cut into tokens: characters, "<XX>" prosigns and " " for a word space.
pub fn tokenize(text: &str) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    let b: Vec<char> = text.chars().collect();
    let mut i = 0;
    while i < b.len() {
        let c = b[i];
        if c.is_whitespace() {
            if out.last().is_some_and(|s| s != " ") {
                out.push(" ".into());
            }
            i += 1;
            continue;
        }
        if c == '<'
            && let Some(e) = b[i..].iter().position(|&x| x == '>')
        {
            out.push(b[i..=i + e].iter().collect::<String>().to_ascii_uppercase());
            i += e + 1;
            continue;
        }
        out.push(c.to_ascii_uppercase().to_string());
        i += 1;
    }
    out
}

/// A word shaped like an amateur callsign: an optional "XX/" part, a prefix (one or two letters, a figure and a
/// letter, or a letter and a figure), one or two figures, one to four letters, an optional "/P" part.
pub fn is_callsign(word: &str) -> bool {
    if word.len() < 3 || word.len() > 14 || !word.is_ascii() {
        return false;
    }
    let parts: Vec<&str> = word.split('/').collect();
    let alnum = |s: &str| {
        !s.is_empty()
            && s.len() <= 4
            && s.bytes()
                .all(|c| c.is_ascii_uppercase() || c.is_ascii_digit())
    };
    let core = match parts.len() {
        1 => parts[0],
        2 => {
            // either "PRE/CALL" or "CALL/P"
            if base_call(parts[1]) && alnum(parts[0]) {
                parts[1]
            } else if alnum(parts[1]) {
                parts[0]
            } else {
                return false;
            }
        }
        3 if alnum(parts[0]) && alnum(parts[2]) => parts[1],
        _ => return false,
    };
    base_call(core)
}

fn base_call(w: &str) -> bool {
    let b = w.as_bytes();
    let up = |c: u8| c.is_ascii_uppercase();
    let dg = |c: u8| c.is_ascii_digit();
    // the prefix forms, then 1-2 figures, then 1-4 letters
    let rest_ok = |r: &[u8]| {
        let nd = r.iter().take_while(|&&c| dg(c)).count();
        let tail = &r[nd..];
        (1..=2).contains(&nd) && (1..=4).contains(&tail.len()) && tail.iter().all(|&c| up(c))
    };
    let mut ok = false;
    // one or two letters
    for k in 1..=2 {
        if b.len() > k && b[..k].iter().all(|&c| up(c)) && rest_ok(&b[k..]) {
            ok = true;
        }
    }
    // figure + letter, letter + figure
    if b.len() > 2 && ((dg(b[0]) && up(b[1])) || (up(b[0]) && dg(b[1]))) && rest_ok(&b[2..]) {
        ok = true;
    }
    ok
}

/// The callsigns in a text, first seen first, each once.
pub fn callsigns(text: &str) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for w in text.split(' ') {
        if is_callsign(w) && !out.iter().any(|x| x == w) {
            out.push(w.to_owned());
        }
    }
    out
}

#[derive(Debug, Clone, Copy)]
struct Ev {
    on: bool,
    ms: f64,
}

/// The clustering timing decoder (cw_morse.h `Timing`).
#[derive(Debug, Clone, Default)]
pub struct Timing {
    cur: Vec<Ev>,
    backlog: Vec<Ev>,
    replaying: bool,
    marks: Vec<f64>,
    dot: f64,
    dash: f64,
    gaps: Vec<f64>,
    char_gap: f64,
    unspaced: bool,
    char_open: bool,
    out: String,
    pub chars: u64,
    pub unknown: u64,
}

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

    fn push(&mut self, on: bool, ms: f64) {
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
        if self.unspaced && ms >= self.word_threshold_ms() {
            self.word_space();
        }
    }

    fn word_space(&mut self) {
        if self.unspaced {
            self.out.push(' ');
        }
        self.unspaced = false;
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

/// Debounce between the envelope detector and the timing: the key state once a millisecond; a change counts once it
/// has lasted a third of a dot (3 to 25 ms; 6 ms before the speed is known).
#[derive(Debug, Clone, Default)]
pub struct Keyer {
    key: bool,
    started: bool,
    run: i64,
    cnt: i64,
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_and_calls() {
        assert_eq!(decode_symbol(".-.-."), Some("<AR>"));
        assert_eq!(encode_symbol("="), Some("-...-"));
        assert_eq!(
            tokenize("cq <ar>  k"),
            vec!["C", "Q", " ", "<AR>", " ", "K"]
        );
        for c in [
            "LY2ABC",
            "K1ABC",
            "9A1AA",
            "DL1XYZ/P",
            "G4ABC",
            "OK1XX",
            "EA8/DL1XYZ",
        ] {
            assert!(is_callsign(c), "{c}");
        }
        for c in ["CQ", "599", "TEST", "NAME", "ABCDEF"] {
            assert!(!is_callsign(c), "{c}");
        }
    }

    #[test]
    fn timing_reads_clean_keying() {
        let mut t = Timing::default();
        let dot = 60.0;
        for _ in 0..3 {
            for tok in tokenize("PARIS PARIS ") {
                if tok == " " {
                    t.space(7.0 * dot);
                    continue;
                }
                let code = encode_symbol(&tok).unwrap();
                for (i, c) in code.chars().enumerate() {
                    if i > 0 {
                        t.space(dot);
                    }
                    t.mark(if c == '.' { dot } else { 3.0 * dot });
                }
                t.space(3.0 * dot);
            }
        }
        t.idle(1000.0);
        let s = t.take();
        assert!(s.contains("PARIS PARIS"), "{s}");
        assert!((t.wpm() - 20.0).abs() < 1.0);
    }
}
