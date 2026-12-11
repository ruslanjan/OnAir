// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CROWD36: 34-tone MFSK, 40 Bd, tones 40 Hz apart from 1410 to 2730 Hz in the upper sideband (port of
//! `core/src/x40/x40_rivet_crowd36.cpp`). Ported from Rivet (CROWD36.java):
//!   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//!   This program comes with ABSOLUTELY NO WARRANTY.
//! From Rivet: the tone table, the two character tables (letters and figures, the shift tones and the line end) and the
//! sync rule: two tones alternating, the higher one is the sync high tone, tone 24. New: the tone search, tone filters and
//! symbol clock of `rivet.rs`; the shift tones are not printed and a tone outside the table shows as '?'. The output is the
//! raw characters: the traffic is believed to be enciphered, nothing is deciphered.

use crate::common::*;
use crate::rivet::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::collections::VecDeque;

pub const ID: ModeId = ModeId("crowd36");

const BASE: f64 = 1410.0;
const SPACING: f64 = 40.0;
const BAUD: f64 = 40.0;
const K: usize = 34;
const GUARD: i32 = 4;
const SYNC_HIGH: i32 = 24;
const QUALITY_OPEN: f64 = 0.25;

/// Rivet's C36A and F36A tables (index = tone number); "fs" / "ls": figure and letter shift, "cr": a new line.
const LET: [&str; K] = [
    "Q", "X", "W", "V", "E", "K", " ", "B", "R", "J", "<*10>", "G", "T", "F", "fs", "M", "Y", "C",
    "cr", "Z", "U", "L", "<*22>", "D", "I", "H", "ls", "S", "O", "N", "<*30>", "A", "P", "<*33>",
];
const FIG: [&str; K] = [
    "1", "Щ", "2", "=", "3", "(", " ", "?", "4", "Ю", "<*10>", "8", "5", "Э", "fs", ".", "6", ":",
    "cr", "+", "7", ")", "<*22>", " ", "8", "щ", "ls", "", "9", ",", "<*30>", "-", "0", "<*33>",
];

#[derive(Default)]
pub struct Crowd36 {
    bank: ToneBank,
    clk: SymbolClock,
    q: RunMean,
    open: bool,
    fig: bool,
    synced: bool,
    corr: i32,
    in_sync: i32,
    chars: u32,
    line_chars: u32,
    sync_hi: i32,
    sync_lo: i32,
    h: [i32; 6],
    line: String,
    adds: VecDeque<usize>,
}

impl Crowd36 {
    fn new() -> Self {
        Crowd36 {
            q: RunMean::new(16),
            sync_hi: -1,
            sync_lo: -1,
            h: [-99; 6],
            ..Default::default()
        }
    }
    /// n: the tone number as found (before the sync correction).
    fn symbol(&mut self, n: i32, c: &Ctx, out: &mut Sink) {
        self.h.rotate_left(1);
        self.h[5] = n;
        let h = self.h;
        // the sync: two tones alternating for six symbols, at least three tones apart (Rivet: 100 Hz)
        let alt = h[0] == h[2]
            && h[2] == h[4]
            && h[1] == h[3]
            && h[3] == h[5]
            && (h[0] - h[1]).abs() >= 3;
        if alt {
            let (hi, lo) = (h[0].max(h[1]), h[0].min(h[1]));
            if self.in_sync == 0 {
                // the sync symbols read before the pattern was clear
                for _ in 0..5 {
                    let Some(a) = self.adds.pop_back() else { break };
                    let nl = self.line.len().saturating_sub(a);
                    if self.line.is_char_boundary(nl) {
                        self.line.truncate(nl);
                    } else {
                        self.line.clear();
                    }
                    if a > 0 {
                        self.line_chars = self.line_chars.saturating_sub(1);
                    }
                }
                self.flush(c, out);
                self.corr = hi - SYNC_HIGH;
                self.sync_hi = hi - self.corr;
                self.sync_lo = lo - self.corr;
                out.row(
                    "Sync",
                    "CROWD36",
                    format!(
                        "sync tones {} / {}, offset {:+.0} Hz",
                        self.sync_hi,
                        self.sync_lo,
                        c.df + self.corr as f64 * SPACING
                    ),
                    c.snr_db(),
                );
                self.synced = true;
                self.fig = false;
            }
            self.in_sync = 6;
            return;
        }
        if self.in_sync > 0 {
            self.in_sync -= 1;
        }
        if !self.synced {
            // as Rivet: no text before the sync tones (a steady carrier would read as one letter over and over)
            return;
        }
        let k = n - self.corr;
        if k < 0 || k >= K as i32 {
            self.put("?", c, out);
            return;
        }
        let ch = if self.fig {
            FIG[k as usize]
        } else {
            LET[k as usize]
        };
        match ch {
            "ls" => {
                self.fig = false;
                self.put("", c, out);
            }
            "fs" => {
                self.fig = true;
                self.put("", c, out);
            }
            "cr" => {
                self.fig = false;
                self.flush(c, out);
            }
            _ => self.put(ch, c, out),
        }
    }
    fn put(&mut self, s: &str, c: &Ctx, out: &mut Sink) {
        self.adds.push_back(s.len());
        if self.adds.len() > 8 {
            self.adds.pop_front();
        }
        if s.is_empty() {
            return;
        }
        self.line.push_str(s);
        self.line_chars += 1;
        if self.line_chars >= 80 {
            self.flush(c, out);
        }
    }
    fn flush(&mut self, c: &Ctx, out: &mut Sink) {
        let t = self.line.trim_matches(' ');
        if t.len() >= 3 {
            let s = c.snr_db();
            self.chars += self.line_chars;
            out.good(s, c.df);
            out.row("Text", "CROWD36", t.to_owned(), s);
        }
        self.line.clear();
        self.line_chars = 0;
        self.adds.clear();
    }
}

impl ContMode for Crowd36 {
    fn search(&self) -> Search {
        Search {
            tones: (0..K).map(|i| BASE + i as f64 * SPACING).collect(),
            half_w: 0.4 * SPACING,
            guard_step: SPACING,
            guards: 2,
            min_z: 9.0,
            lo: -4500.0,
            hi: 4500.0,
            track: 0.3 * SPACING,
            periodic: true,
            spacing: SPACING,
            replay_sec: 16.0,
            min_ratio: 1.0,
        }
    }
    fn setup(&mut self, rate: f64) {
        let f: Vec<f64> = (0..K as i32 + 2 * GUARD)
            .map(|b| BASE + (b - GUARD) as f64 * SPACING)
            .collect();
        self.bank
            .configure(rate, &f, (rate / BAUD).round() as usize);
        self.clk.configure(rate / BAUD, 32, 12.0);
    }
    fn restart(&mut self) {
        self.bank.reset();
        self.clk.reset();
        self.q.clear();
        self.open = false;
        self.line.clear();
        self.adds.clear();
        self.line_chars = 0;
        self.fig = false;
        self.corr = 0;
        self.synced = false;
        self.in_sync = 0;
        self.h = [-99; 6];
    }
    fn lost(&mut self, c: &Ctx, out: &mut Sink) {
        self.flush(c, out);
    }
    fn sample(&mut self, y: C32, c: &Ctx, out: &mut Sink) {
        self.bank.push(y);
        if !self.clk.push(self.bank.max_e() as f64) {
            return;
        }
        let (b1, e1, e2) = self.bank.best2();
        self.q.push((e1 - e2) / (e1 + e2 + 1e-30));
        if !(self.q.full() && self.q.mean() >= QUALITY_OPEN) {
            if self.open {
                self.flush(c, out);
            }
            self.open = false;
            return;
        }
        self.open = true;
        self.symbol(b1 as i32 - GUARD, c, out);
    }
    fn fill(&self, c: &Ctx, t: &mut Tel) {
        if !c.locked {
            t.headline = if self.chars > 0 {
                format!("CROWD36: {} characters so far, searching", self.chars)
            } else {
                "searching for CROWD36 tones".into()
            };
            return;
        }
        t.headline = if self.synced {
            format!("CROWD36: {} characters", self.chars)
        } else {
            format!(
                "CROWD36 tones found (offset {:+.0} Hz), waiting for the sync tones",
                c.df
            )
        };
        t.fact("tone offset", format!("{:+.1} Hz", c.df));
        if self.sync_hi >= 0 {
            t.fact(
                "sync tones",
                format!(
                    "{} and {} (high tone taken as tone {SYNC_HIGH})",
                    self.sync_hi, self.sync_lo
                ),
            );
        }
        t.fact("signal to noise (3 kHz)", format!("{:.1} dB", c.snr_db()));
        t.fact("characters", format!("{}", self.chars));
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Decoder,
        RATE,
        Box::new(Continuous::new(Crowd36::new())),
    ))
}

/// The tone number of a letter in Rivet's letters table.
fn crowd36_tone(ch: u8) -> usize {
    if ch == b' ' {
        return 6;
    }
    LET.iter()
        .position(|s| s.len() == 1 && s.as_bytes()[0] == ch)
        .unwrap_or(6)
}

pub fn crowd36_signal(groups: &[String], fs: f64, p: &Path, sync_low: usize) -> Vec<C32> {
    let mut seg = Vec::new();
    let tone =
        |seg: &mut Vec<(f64, f64)>, k: usize| seg.push((BASE + SPACING * k as f64, 1.0 / BAUD));
    for _ in 0..20 {
        tone(&mut seg, 24);
        tone(&mut seg, sync_low);
    }
    tone(&mut seg, 26); // letter shift
    for (g, gr) in groups.iter().enumerate() {
        for ch in gr.bytes() {
            tone(&mut seg, crowd36_tone(ch));
        }
        tone(&mut seg, if g % 10 == 9 { 18 } else { 6 }); // a line end every ten groups
    }
    tone(&mut seg, 18);
    tone_seq(&seg, fs, p)
}

pub fn generator() -> Box<dyn Generator> {
    let x = crowd36_signal(&random_groups(1, 40, true), RATE, &Path::at(150.0), 10);
    Box::new(LoopGen::new(ID, x, sigma_3k(12.0, RATE), 1))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;
    use rusty_air_sdr_core::RxOutput;

    fn rows(o: &RxOutput, kind: &str) -> (usize, String) {
        let mut s = String::new();
        let mut n = 0;
        for d in &o.decodes {
            let f = |k: &str| {
                d.fields
                    .iter()
                    .find(|x| x.0 == k)
                    .map(|x| x.1.clone())
                    .unwrap_or_default()
            };
            if f("kind") == kind {
                n += 1;
                s += &f("text");
                s.push('\n');
            }
        }
        (n, s)
    }

    #[test]
    fn reads_groups_with_offsets() {
        let g = random_groups(31, 40, true);
        for p in [
            Path::at(0.0),
            Path::at(13.6),
            Path::at(-800.0),
            Path {
                offset: 17.0,
                drift: 0.2,
                ppm: -500.0,
                ..Default::default()
            },
        ] {
            let mut x = crowd36_signal(&g, RATE, &p, 10);
            add_noise(&mut x, sigma_3k(10.0, RATE), 3);
            let o = run(receiver().as_mut(), &x, 4096);
            let n = groups_found(&g, &rows(&o, "Text").1);
            assert!(n >= g.len() - 1, "{}: {n}", p.offset);
            assert!(rows(&o, "Sync").0 >= 1);
        }
    }

    #[test]
    fn weak_signal() {
        // 90 % of the groups at -2 dB in 3 kHz (dial -7 Hz, clock +100 ppm)
        let (mut ok, mut n) = (0, 0);
        for seed in [1u64, 2] {
            let g = random_groups(300 + seed, 40, true);
            let mut x = crowd36_signal(
                &g,
                RATE,
                &Path {
                    offset: -7.0,
                    ppm: 100.0,
                    ..Default::default()
                },
                10,
            );
            add_noise(&mut x, sigma_3k(-2.0, RATE), 70 + seed);
            ok += groups_found(&g, &rows(&run(receiver().as_mut(), &x, 4096), "Text").1);
            n += g.len();
        }
        assert!(ok as f64 >= 0.9 * n as f64, "{ok} / {n}");
    }

    #[test]
    fn no_false_rows_and_blocks() {
        for seed in [7u64, 8] {
            let mut z = vec![C32::default(); (RATE * 60.0) as usize];
            add_noise(&mut z, 1.0, seed);
            assert!(run(receiver().as_mut(), &z, 4096).decodes.is_empty());
        }
        let mut x = tone_seq(&[(2000.0, 40.0)], RATE, &Path::default());
        add_noise(&mut x, sigma_3k(0.0, RATE), 9);
        assert!(run(receiver().as_mut(), &x, 4096).decodes.is_empty());

        let mut g = generator();
        let x = gen_samples(g.as_mut(), (RATE * 12.0) as usize);
        let s = |o: &RxOutput| {
            o.decodes
                .iter()
                .map(|d| d.summary.clone())
                .collect::<Vec<_>>()
        };
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        let c = run(receiver().as_mut(), &x, 4096);
        assert!(!a.decodes.is_empty());
        assert_eq!(s(&a), s(&b));
        assert_eq!(s(&a), s(&c));
        robustness(receiver(), RATE);
    }
}
