// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generator: Morse code with keying impairments.

use super::*;

pub(super) fn morse(c: char) -> &'static str {
    match c {
        'A' => ".-",
        'B' => "-...",
        'C' => "-.-.",
        'D' => "-..",
        'E' => ".",
        'F' => "..-.",
        'G' => "--.",
        'H' => "....",
        'I' => "..",
        'J' => ".---",
        'K' => "-.-",
        'L' => ".-..",
        'M' => "--",
        'N' => "-.",
        'O' => "---",
        'P' => ".--.",
        'Q' => "--.-",
        'R' => ".-.",
        'S' => "...",
        'T' => "-",
        'U' => "..-",
        'V' => "...-",
        'W' => ".--",
        'X' => "-..-",
        'Y' => "-.--",
        'Z' => "--..",
        '0' => "-----",
        '1' => ".----",
        '2' => "..---",
        '3' => "...--",
        '4' => "....-",
        '5' => ".....",
        '6' => "-....",
        '7' => "--...",
        '8' => "---..",
        '9' => "----.",
        _ => "",
    }
}

/// A keyed carrier sending `text` (repeated) at `wpm`, the marks `weight` times their ideal length (the element gaps
/// shorter by the same), raised-cosine edges of `edge` s, a chirp of `chirp` Hz at key-down decaying in 20 ms, at
/// `offset` Hz; noise for `cnr` dB in fs. Keying starts after 1 s of carrier off.
pub struct CwSig {
    pub fs: f64,
    pub text: &'static str,
    pub wpm: f64,
    pub weight: f64,
    pub edge: f64,
    pub chirp: f64,
    pub offset: f64,
    pub cnr: f64,
}

impl CwSig {
    /// The marks as (start, end) in seconds, and the length of one pass of the text.
    pub fn schedule(&self) -> (Vec<(f64, f64)>, f64) {
        let dit = 1.2 / self.wpm;
        let mark_extra = (self.weight - 1.0) * dit;
        let mut t = 1.0;
        let mut v = Vec::new();
        for w in self.text.split(' ').filter(|w| !w.is_empty()) {
            for (ci, c) in w.chars().enumerate() {
                if ci > 0 {
                    t += 3.0 * dit - mark_extra;
                }
                for (ei, e) in morse(c.to_ascii_uppercase()).chars().enumerate() {
                    if ei > 0 {
                        t += dit - mark_extra;
                    }
                    let len = if e == '.' { dit } else { 3.0 * dit } + mark_extra;
                    v.push((t, t + len));
                    t += len;
                }
            }
            t += 7.0 * dit - mark_extra;
        }
        (v, t)
    }

    pub fn make(self, seed: u64) -> Box<dyn Generator> {
        let (marks, period) = self.schedule();
        let mut n = 0u64;
        let mut r = Rng::new(seed);
        let sigma = (0.5 * 10f64.powf(-self.cnr / 10.0)).sqrt();
        let mut ph = 0.0f64;
        let mut i = 0usize;
        Box::new(FnGen {
            id: ID,
            f: move || {
                let tt = n as f64 / self.fs;
                n += 1;
                let t = if tt < 1.0 {
                    tt
                } else {
                    1.0 + (tt - 1.0) % (period - 1.0)
                };
                if t < 1.0 || (i > 0 && t < marks[i - 1].0) {
                    i = 0;
                }
                while i < marks.len() && marks[i].1 + self.edge < t {
                    i += 1;
                }
                let mut env = 0.0;
                let mut since = 1e9;
                if i < marks.len() {
                    let (a, b) = marks[i];
                    let e = self.edge.max(1e-6);
                    env = if t < a || t > b + e {
                        0.0
                    } else if t < a + e {
                        0.5 - 0.5 * (PI * (t - a) / e).cos()
                    } else if t < b {
                        1.0
                    } else {
                        0.5 + 0.5 * (PI * (t - b) / e).cos()
                    };
                    since = t - a;
                }
                let f = self.offset
                    + if since >= 0.0 {
                        self.chirp * (-since / 0.02).exp()
                    } else {
                        0.0
                    };
                ph = wrap_pi(ph + 2.0 * PI * f / self.fs);
                C32::new((env * ph.cos()) as f32, (env * ph.sin()) as f32) + r.cnoise(sigma)
            },
        })
    }
}

pub fn generator() -> Box<dyn Generator> {
    CwSig {
        fs: RATE,
        text: "CQ CQ DE OA1X OA1X K ",
        wpm: 20.0,
        weight: 1.0,
        edge: 0.005,
        chirp: 0.0,
        offset: 600.0,
        cnr: 30.0,
    }
    .make(1)
}
