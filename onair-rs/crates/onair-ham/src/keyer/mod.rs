// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The CW keyer: paddles or a straight key to key-down / key-up edges, keyed audio with soft edges, text to edges, and edges back to
//! text with a CW timing decoder. Port of `core/src/ham/ham_keyer.cpp` and the code table and timing decoder of
//! `core/src/cw/cw_morse.cpp`.
//!
//! Modes (the usual definitions of the Curtis 8044 keyer chip and its successors):
//! - Straight: the key is the key-down.
//! - Iambic A: each paddle makes its element while held, both squeezed alternate; releasing both stops after the element.
//! - Iambic B: as A, with dit and dah memories, and a squeeze released during an element adds one more opposite element.
//! - Ultimatic: both held: the paddle pressed last repeats.
//! - Bug: dits automatic from the dit paddle, the dah paddle keys straight.
//!
//! Timing: dot = 1200 / wpm ms, dash = 3 dots, a gap of 1 dot inside the character; the weight moves the mark / space ratio
//! (50 = 1 : 1). Pure logic with a clock from the caller (milliseconds). Nothing here transmits: a transmitter takes the edges or the
//! audio through its own safety checks.

use serde::{Deserialize, Serialize};

// ---------------------------------------------------------------- code table

/// ITU-R M.1677-1 letters, figures and punctuation, and the usual prosigns.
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

// ---------------------------------------------------------------- timing decoder

#[derive(Clone, Copy)]
struct Ev {
    on: bool,
    ms: f64,
}

/// Key-down and key-up lengths to text; follows the speed. The marks of the last characters make two clusters (dots and dashes); a
/// gap shorter than 2 dots is inside a character, longer ends it, and a word space starts at about 5 dots (more with Farnsworth
/// spacing). Spikes and drop-outs shorter than a third of a dot are merged away.
pub struct Timing {
    cur: Vec<Ev>,
    backlog: Vec<Ev>,
    replaying: bool,
    marks: Vec<f64>,
    dot: f64,
    dash: f64,
    gaps: Vec<f64>,
    char_gap: f64,
    spaced: bool,
    char_open: bool,
    out: String,
    chars: u64,
    unknown: u64,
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

    fn push(&mut self, on: bool, ms: f64) {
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

// ---------------------------------------------------------------- keyer

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum KeyerMode {
    Straight,
    IambicA,
    #[default]
    IambicB,
    Ultimatic,
    Bug,
}

impl KeyerMode {
    pub const ALL: [KeyerMode; 5] = [
        KeyerMode::Straight,
        KeyerMode::IambicA,
        KeyerMode::IambicB,
        KeyerMode::Ultimatic,
        KeyerMode::Bug,
    ];
    pub fn name(self) -> &'static str {
        match self {
            KeyerMode::Straight => "Straight key",
            KeyerMode::IambicA => "Iambic A",
            KeyerMode::IambicB => "Iambic B",
            KeyerMode::Ultimatic => "Ultimatic",
            KeyerMode::Bug => "Bug",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct KeyerCfg {
    pub mode: KeyerMode,
    /// 5 .. 60
    pub wpm: f64,
    /// 25 .. 75: the mark's share of a mark + space pair, %
    pub weight: f64,
    /// Left and right paddle swapped.
    pub swap: bool,
    /// 2.5 .. 4.5
    pub dash_ratio: f64,
}

impl Default for KeyerCfg {
    fn default() -> Self {
        KeyerCfg {
            mode: KeyerMode::IambicB,
            wpm: 20.0,
            weight: 50.0,
            swap: false,
            dash_ratio: 3.0,
        }
    }
}

impl KeyerCfg {
    fn dot(&self) -> f64 {
        1200.0 / self.wpm.clamp(5.0, 60.0)
    }
    /// (dot, weight shift, dash ratio)
    fn shape(&self) -> (f64, f64, f64) {
        let dot = self.dot();
        let w = self.weight.clamp(25.0, 75.0);
        (
            dot,
            dot * (w - 50.0) / 50.0,
            self.dash_ratio.clamp(2.5, 4.5),
        )
    }
}

/// A key-down (`down`) or key-up at `ms`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KeyEdge {
    pub ms: f64,
    pub down: bool,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum El {
    None,
    Dit,
    Dah,
}

/// The keyer. Give it the paddle or key changes at their times (nondecreasing ms), call [`CwKeyer::run`] often, and take the edges.
pub struct CwKeyer {
    c: KeyerCfg,
    dit: bool,
    dah: bool,
    dit_mem: bool,
    dah_mem: bool,
    squeeze_seen: bool,
    cur: El,
    last_pressed: El,
    el_end: f64,
    sp_end: f64,
    in_el: bool,
    now: f64,
    key: bool,
    edges: Vec<KeyEdge>,
}

impl CwKeyer {
    pub fn new(c: KeyerCfg) -> Self {
        CwKeyer {
            c,
            dit: false,
            dah: false,
            dit_mem: false,
            dah_mem: false,
            squeeze_seen: false,
            cur: El::None,
            last_pressed: El::None,
            el_end: 0.0,
            sp_end: 0.0,
            in_el: false,
            now: 0.0,
            key: false,
            edges: Vec::new(),
        }
    }
    pub fn config(&mut self) -> &mut KeyerCfg {
        &mut self.c
    }
    pub fn dot_ms(&self) -> f64 {
        self.c.dot()
    }
    pub fn key_down(&self) -> bool {
        self.key
    }
    /// The edges since the last call.
    pub fn take_edges(&mut self) -> Vec<KeyEdge> {
        std::mem::take(&mut self.edges)
    }
    pub fn reset(&mut self) {
        self.dit = false;
        self.dah = false;
        self.dit_mem = false;
        self.dah_mem = false;
        self.squeeze_seen = false;
        self.cur = El::None;
        self.last_pressed = El::None;
        self.in_el = false;
        if self.key {
            self.edge(self.now, false);
        }
        self.edges.clear();
    }

    fn edge(&mut self, ms: f64, down: bool) {
        if down == self.key {
            return;
        }
        self.key = down;
        self.edges.push(KeyEdge { ms, down });
    }

    fn start_element(&mut self, ms: f64, e: El) {
        let (dot, d, ratio) = self.c.shape();
        self.cur = e;
        self.in_el = true;
        self.el_end = ms + if e == El::Dit { dot } else { ratio * dot } + d;
        self.sp_end = self.el_end + dot - d;
        if e == El::Dit {
            self.dit_mem = false;
        } else {
            self.dah_mem = false;
        }
        // a squeeze at the start: the other paddle is already down (iambic B remembers it)
        self.squeeze_seen = self.dit && self.dah;
        if self.c.mode == KeyerMode::IambicB && self.squeeze_seen {
            if e == El::Dit {
                self.dah_mem = true;
            } else {
                self.dit_mem = true;
            }
        }
        self.edge(ms, true);
    }

    fn next_element(&mut self) -> El {
        use El::*;
        // a squeeze from idle starts with the paddle pressed first (the one not pressed last)
        let prev = if self.cur != None {
            self.cur
        } else if self.last_pressed == Dit {
            Dah
        } else {
            Dit
        };
        let other = |p: El| if p == Dit { Dah } else { Dit };
        let (dit, dah) = (self.dit, self.dah);
        let n = match self.c.mode {
            KeyerMode::IambicA => {
                if dit && dah {
                    other(prev)
                } else if dit {
                    Dit
                } else if dah {
                    Dah
                } else {
                    None
                }
            }
            KeyerMode::IambicB => {
                if dit && dah {
                    other(prev)
                } else if prev == Dit && self.dah_mem {
                    Dah
                } else if (prev == Dah && self.dit_mem) || dit {
                    Dit
                } else if dah {
                    Dah
                } else if self.dit_mem {
                    Dit
                } else if self.dah_mem {
                    Dah
                } else {
                    None
                }
            }
            KeyerMode::Ultimatic => {
                if dit && dah {
                    if self.last_pressed == Dah { Dah } else { Dit }
                } else if dit {
                    Dit
                } else if dah || (prev == Dit && self.dah_mem) {
                    Dah
                } else if prev == Dah && self.dit_mem {
                    Dit
                } else {
                    None
                }
            }
            KeyerMode::Bug => {
                if dit {
                    Dit
                } else {
                    None
                }
            }
            KeyerMode::Straight => None,
        };
        if n == None {
            self.dit_mem = false;
            self.dah_mem = false;
        }
        n
    }

    /// Moves the keyer's clock on to `ms` (call it often, for example every 1 ms or at each audio block).
    pub fn run(&mut self, ms: f64) {
        if self.c.mode == KeyerMode::Straight {
            self.now = self.now.max(ms);
            return;
        }
        while self.now < ms || (!self.in_el && self.now <= ms) {
            if !self.in_el {
                let n = self.next_element();
                if n == El::None {
                    self.cur = El::None;
                    self.now = self.now.max(ms);
                    break;
                }
                self.start_element(self.now, n);
                continue;
            }
            if self.key && ms >= self.el_end {
                self.edge(self.el_end, false);
            }
            if ms >= self.sp_end {
                self.in_el = false;
                self.now = self.sp_end;
                continue;
            }
            self.now = ms;
            break;
        }
    }

    /// The paddle contacts at `ms` (before the swap).
    pub fn paddles(&mut self, ms: f64, dit_in: bool, dah_in: bool) {
        self.run(ms);
        let (d, a) = if self.c.swap {
            (dah_in, dit_in)
        } else {
            (dit_in, dah_in)
        };
        if d && !self.dit {
            self.last_pressed = El::Dit;
        }
        if a && !self.dah {
            self.last_pressed = El::Dah;
        }
        if self.c.mode == KeyerMode::Bug {
            // the dah paddle is a straight key
            self.dit = d;
            if a != self.dah {
                self.dah = a;
                if !self.in_el {
                    self.edge(ms, a);
                }
            }
            if !self.in_el && !self.dah {
                self.now = ms;
                self.run(ms);
            }
            return;
        }
        if self.in_el && self.c.mode != KeyerMode::IambicA {
            // memories: the opposite paddle pressed during the element or its gap
            if self.cur == El::Dit && a && !self.dah {
                self.dah_mem = true;
            }
            if self.cur == El::Dah && d && !self.dit {
                self.dit_mem = true;
            }
        }
        self.dit = d;
        self.dah = a;
        if self.dit && self.dah {
            self.squeeze_seen = true;
        }
        if !self.in_el {
            self.now = ms;
            self.run(ms);
        }
    }

    /// A straight key at `ms`.
    pub fn straight(&mut self, ms: f64, down: bool) {
        self.run(ms);
        if self.c.mode == KeyerMode::Straight {
            self.edge(ms, down);
        }
    }
}

/// The edges as keyed audio at `rate` (raised-cosine edges of `rise_ms`, no clicks), from 10 ms before the first edge to 50 ms after
/// the last.
pub fn keyer_audio(e: &[KeyEdge], hz: f64, rate: f64, rise_ms: f64) -> Vec<f32> {
    let (Some(first), Some(last)) = (e.first(), e.last()) else {
        return Vec::new();
    };
    let t0 = first.ms - 10.0;
    let t1 = last.ms + 50.0;
    let n = ((t1 - t0) / 1000.0 * rate).max(0.0) as usize;
    let mut a = vec![0f32; n];
    let rise = rise_ms.max(1.0) / 1000.0 * rate;
    let mut k = 0;
    let mut down = false;
    let (mut edge_at, mut g0, mut g) = (-1e18, 0.0, 0.0);
    let pi = std::f64::consts::PI;
    for (i, out) in a.iter_mut().enumerate() {
        let t = t0 + i as f64 * 1000.0 / rate;
        while k < e.len() && e[k].ms <= t {
            down = e[k].down;
            edge_at = i as f64;
            g0 = g;
            k += 1;
        }
        let x = ((i as f64 - edge_at) / rise).min(1.0);
        let r = 0.5 - 0.5 * (pi * x).cos();
        g = if down {
            g0 + (1.0 - g0) * r
        } else {
            g0 * (1.0 - r)
        };
        *out = (g * (2.0 * pi * hz * i as f64 / rate).sin()) as f32;
    }
    a
}

/// The text as the keyer sends it (a word gap for spaces), from `start_ms`: the "send memory" path.
pub fn keyer_text(text: &str, c: &KeyerCfg, start_ms: f64) -> Vec<KeyEdge> {
    let (dot, d, ratio) = c.shape();
    let mut t = start_ms;
    let mut e = Vec::new();
    let mut any = false;
    for tok in tokenize(text) {
        if tok == " " {
            if any {
                t += 4.0 * dot;
            }
            continue;
        }
        let code = encode_symbol(&tok).as_bytes();
        for (i, &ch) in code.iter().enumerate() {
            e.push(KeyEdge { ms: t, down: true });
            t += if ch == b'-' { ratio * dot } else { dot } + d;
            e.push(KeyEdge { ms: t, down: false });
            t += if i + 1 < code.len() { dot } else { 3.0 * dot } - d;
        }
        any |= !code.is_empty();
    }
    e
}

/// The edges back to text with the timing decoder; also the speed it read (WPM).
pub fn keyer_decode(e: &[KeyEdge]) -> (String, f64) {
    let mut tm = Timing::new();
    for w in e.windows(2) {
        let ms = w[1].ms - w[0].ms;
        if w[0].down && !w[1].down {
            tm.mark(ms);
        } else if !w[0].down && w[1].down {
            tm.space(ms);
        }
    }
    tm.idle(5000.0);
    let wpm = tm.wpm();
    (tm.take(), wpm)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn elements(e: &[KeyEdge], dot: f64) -> String {
        e.windows(2)
            .filter(|w| w[0].down && !w[1].down)
            .map(|w| {
                if w[1].ms - w[0].ms < 2.0 * dot {
                    '.'
                } else {
                    '-'
                }
            })
            .collect()
    }

    fn play(m: KeyerMode, steps: &[(f64, bool, bool)], end_ms: f64) -> (String, Vec<KeyEdge>) {
        let mut k = CwKeyer::new(KeyerCfg {
            mode: m,
            wpm: 20.0,
            ..Default::default()
        });
        for &(t, d, a) in steps {
            k.paddles(t, d, a);
        }
        let mut t = 0.0;
        while t <= end_ms {
            k.run(t);
            t += 1.0;
        }
        let e = k.take_edges();
        (elements(&e, k.dot_ms()), e)
    }

    #[test]
    fn code_table() {
        assert_eq!(decode_symbol(".-"), Some("A"));
        assert_eq!(decode_symbol(".-.-."), Some("<AR>"));
        assert_eq!(encode_symbol("q"), "--.-");
        assert_eq!(encode_symbol("+"), ".-.-.");
        assert_eq!(encode_symbol("#"), "");
        assert_eq!(
            tokenize("cq  de <sk>"),
            vec!["C", "Q", " ", "D", "E", " ", "<SK>"]
        );
    }

    #[test]
    fn paddle_modes() {
        use KeyerMode::*;
        assert_eq!(
            play(
                IambicB,
                &[(0.0, true, false), (290.0, false, false)],
                1000.0
            )
            .0,
            "..."
        );
        assert_eq!(
            play(
                IambicA,
                &[(0.0, false, true), (450.0, false, false)],
                1500.0
            )
            .0,
            "--"
        );
        let sq = [
            (0.0, true, false),
            (20.0, true, true),
            (200.0, false, false),
        ];
        assert_eq!(play(IambicA, &sq, 1500.0).0, ".-");
        assert_eq!(play(IambicB, &sq, 1500.0).0, ".-.");
        let c4 = [
            (0.0, false, true),
            (10.0, true, true),
            (650.0, false, false),
        ];
        assert_eq!(play(IambicA, &c4, 2000.0).0, "-.-.");
        let mem = [
            (0.0, true, false),
            (20.0, true, true),
            (40.0, true, false),
            (50.0, false, false),
        ];
        assert_eq!(play(IambicB, &mem, 1000.0).0, ".-");
        assert_eq!(play(IambicA, &mem, 1000.0).0, ".");
        let u = play(
            Ultimatic,
            &[
                (0.0, true, false),
                (100.0, true, true),
                (900.0, false, false),
            ],
            2000.0,
        )
        .0;
        assert_eq!(&u[..4], ".---");
        let (s, e) = play(
            Bug,
            &[
                (0.0, true, false),
                (170.0, false, false),
                (400.0, false, true),
                (700.0, false, false),
            ],
            1500.0,
        );
        assert_eq!(s, "..-");
        assert_eq!(e.len(), 6);
        assert!((e[5].ms - e[4].ms - 300.0).abs() < 1.0);
    }

    #[test]
    fn straight_and_timing() {
        let mut k = CwKeyer::new(KeyerCfg {
            mode: KeyerMode::Straight,
            ..Default::default()
        });
        k.straight(100.0, true);
        k.straight(150.0, false);
        k.straight(300.0, true);
        k.straight(480.0, false);
        let e = k.take_edges();
        assert_eq!(e.len(), 4);
        assert_eq!(e[0].ms, 100.0);
        assert_eq!(e[3].ms, 480.0);

        let (_, e) = play(
            KeyerMode::IambicB,
            &[(0.0, true, false), (170.0, false, false)],
            1000.0,
        );
        assert_eq!(e.len(), 4);
        assert!((e[1].ms - e[0].ms - 60.0).abs() < 1.01);
        assert!((e[2].ms - e[1].ms - 60.0).abs() < 1.01);
        let t = keyer_text(
            "E E",
            &KeyerCfg {
                weight: 60.0,
                ..Default::default()
            },
            0.0,
        );
        assert_eq!(t.len(), 4);
        assert!((t[1].ms - t[0].ms - 72.0).abs() < 1e-6);
    }

    #[test]
    fn text_round_trip() {
        for wpm in [12.0, 20.0, 28.0, 40.0] {
            let c = KeyerCfg {
                wpm,
                ..Default::default()
            };
            let (d, got) = keyer_decode(&keyer_text("CQ TEST LY1ABC 5NN 15 TU", &c, 0.0));
            assert!(d.contains("LY1ABC 5NN 15"), "{wpm} WPM: {d:?}");
            assert!((got - wpm).abs() < wpm * 0.1, "{wpm} WPM read as {got}");
        }
    }

    #[test]
    fn paddles_typed_cq() {
        let mut k = CwKeyer::new(KeyerCfg {
            wpm: 25.0,
            mode: KeyerMode::IambicB,
            ..Default::default()
        });
        let d = k.dot_ms();
        let mut t = 0.0;
        let run_to = |k: &mut CwKeyer, from: f64, to: f64| {
            let mut u = from;
            while u < to {
                k.run(u);
                u += 1.0;
            }
        };
        for code in ["-.-.", "--.-"] {
            for ch in code.chars() {
                let dah = ch == '-';
                k.paddles(t, !dah, dah);
                let len = if dah { 3.0 * d } else { d };
                run_to(&mut k, t, t + len * 0.6);
                k.paddles(t + len * 0.6, false, false);
                t += len + d;
                run_to(&mut k, t - d - len * 0.4, t);
            }
            t += 2.0 * d;
            run_to(&mut k, t - 2.0 * d, t);
        }
        run_to(&mut k, t, t + 1000.0);
        let (got, _) = keyer_decode(&k.take_edges());
        assert!(got.contains("CQ"), "{got:?}");
    }

    #[test]
    fn audio_without_clicks() {
        let a = keyer_audio(
            &keyer_text("TEST", &KeyerCfg::default(), 0.0),
            700.0,
            48000.0,
            5.0,
        );
        let pk = a.iter().fold(0f32, |m, v| m.max(v.abs()));
        let jump = a.windows(2).fold(0f32, |m, w| m.max((w[1] - w[0]).abs()));
        assert!(pk > 0.95 && pk <= 1.0, "peak {pk}");
        assert!(jump < 0.1, "step {jump}");
    }
}
