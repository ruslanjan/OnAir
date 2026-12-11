// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FSK200/500 (Enigma designation F01): 200 Bd two-tone FSK with 500 Hz shift (port of
//! `core/src/x40/x40_rivet_f01.cpp`). Asynchronous ITA2 characters: a start bit, five data bits (least significant first)
//! and a stop of one and a half bits; the low tone is the mark. Ported from Rivet (FSK200500.java, FSK.java):
//!   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//!   This program comes with ABSOLUTELY NO WARRANTY.
//! From Rivet: the character frame, the mark / space sense, the ITA2 table it prints (always the figures case) and the line
//! ends (CR, LF, 80 characters). New: the tone-pair search over the whole channel, matched tone filters, the start-bit edge
//! timing of every character, both senses of the shift tried at once (the one whose stop bits hold wins), framing errors.

use crate::common::*;
use crate::rivet::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("fsk200_500");

const SHIFT: f64 = 500.0;
const BAUD: f64 = 200.0;
const RING: usize = 2048;
/// Mean |mark - space| at the bit centres over the last 24 bits; noise gives 0.5, a clean signal 1.
const QUALITY_OPEN: f64 = 0.6;

/// One sense of the shift: async characters from mark minus space.
struct Async {
    low_mark: bool,
    t: f64,
    hunt: f64,
    pend: f64,
    n: i64,
    d: Vec<f32>,
    valid: RunMean,
    q: RunMean,
    got: Vec<(u32, bool)>,
}

impl Async {
    fn new(low_mark: bool) -> Self {
        Async {
            low_mark,
            t: 40.0,
            hunt: 0.0,
            pend: -1.0,
            n: 0,
            d: vec![0.0; RING],
            valid: RunMean::new(24),
            q: RunMean::new(24),
            got: Vec::new(),
        }
    }
    fn configure(&mut self, t: f64) {
        self.t = t;
        self.reset();
    }
    fn reset(&mut self) {
        self.d = vec![0.0; RING];
        self.n = 0;
        self.hunt = 0.0;
        self.pend = -1.0;
        self.got.clear();
        self.valid.clear();
        self.q.clear();
    }
    fn quality(&self) -> f64 {
        if self.q.full() { self.q.mean() } else { 0.0 }
    }
    fn at(&self, i: i64) -> f32 {
        self.d[(i as usize) % RING]
    }
    fn at_t(&self, t: f64) -> f32 {
        let i = t.round() as i64;
        if i >= 0 && i < self.n && self.n - i < RING as i64 {
            self.at(i)
        } else {
            0.0
        }
    }
    fn push(&mut self, e_low: f32, e_high: f32) {
        let (m, s) = if self.low_mark {
            (e_low, e_high)
        } else {
            (e_high, e_low)
        };
        self.d[(self.n as usize) % RING] = (m - s) / (m + s + 1e-30);
        self.n += 1;
        if self.pend >= 0.0 {
            if (self.n - 1) as f64 >= self.pend + 6.5 * self.t + 1.0 {
                self.read();
            }
            return;
        }
        let i = self.n - 1;
        if i < 1 || (i as f64) < self.hunt {
            return;
        }
        let (a, b) = (self.at(i - 1), self.at(i));
        if a >= 0.0 && b < 0.0 {
            // a start bit: the crossing lies half a bit after its edge
            self.pend = (i - 1) as f64 + (a / (a - b)) as f64;
        }
    }
    fn read(&mut self) {
        let tc = self.pend;
        self.pend = -1.0;
        let mut v = 0;
        for k in 1..=5 {
            if self.at_t(tc + (k as f64 + 0.5) * self.t) > 0.0 {
                v |= 1 << (k - 1);
            }
        }
        let stop = self.at_t(tc + 6.5 * self.t) > 0.0;
        for k in 1..=6 {
            let a = self.at_t(tc + (k as f64 + 0.5) * self.t).abs() as f64;
            self.q.push(a);
        }
        self.valid.push(if stop { 1.0 } else { 0.0 });
        if self.got.len() < 4096 {
            self.got.push((v, stop));
        }
        self.hunt = if stop { tc + 7.0 * self.t } else { tc + self.t };
    }
}

pub struct F01 {
    bank: ToneBank,
    a: [Async; 2],
    win: Option<usize>,
    chars: u32,
    ferr: u32,
    line_chars: u32,
    open: bool,
    line: String,
}

impl F01 {
    fn new() -> Self {
        F01 {
            bank: ToneBank::default(),
            a: [Async::new(true), Async::new(false)],
            win: None,
            chars: 0,
            ferr: 0,
            line_chars: 0,
            open: false,
            line: String::new(),
        }
    }
    fn character(&mut self, code: u32, ok: bool, c: &Ctx, out: &mut Sink) {
        if !ok {
            self.ferr += 1;
        }
        let junk = self.line.bytes().filter(|&b| b == b'?').count() as u32 * 2 > self.line_chars;
        if !ok && (self.line_chars < 6 || junk) {
            // the reversals and other noise before a line are not text (nor is a line that is mostly framing errors)
            self.line.clear();
            self.line_chars = 0;
            return;
        }
        if code == 0 || code == 27 || code == 31 {
            return;
        }
        if code == 2 || code == 8 {
            self.flush(c, out);
            return;
        }
        self.line
            .push_str(if ok { baudot_figure(code) } else { "?" });
        self.line_chars += 1;
        if self.line_chars >= 80 {
            self.flush(c, out);
        }
    }
    fn flush(&mut self, c: &Ctx, out: &mut Sink) {
        let t = self.line.trim_matches(' ');
        if self.line_chars >= 4 && !t.is_empty() {
            let s = c.snr_db();
            self.chars += self.line_chars;
            out.good(s, c.df);
            out.row("Text", "FSK200/500", t.to_owned(), s);
        }
        self.line.clear();
        self.line_chars = 0;
    }
}

impl ContMode for F01 {
    fn search(&self) -> Search {
        Search {
            tones: vec![-SHIFT / 2.0, SHIFT / 2.0],
            min_ratio: 1.25,
            half_w: (0.35 * SHIFT).min(BAUD),
            guard_step: SHIFT,
            guards: 0,
            min_z: 9.0,
            lo: -3200.0,
            hi: 3200.0,
            track: 20.0,
            periodic: false,
            spacing: 0.0,
            replay_sec: 16.0,
        }
    }
    fn setup(&mut self, rate: f64) {
        let t = rate / BAUD;
        self.bank
            .configure(rate, &[-SHIFT / 2.0, SHIFT / 2.0], t.round() as usize);
        for a in self.a.iter_mut() {
            a.configure(t);
        }
    }
    fn restart(&mut self) {
        self.bank.reset();
        for a in self.a.iter_mut() {
            a.reset();
        }
        self.win = None;
        self.line.clear();
        self.line_chars = 0;
        self.open = false;
    }
    fn lost(&mut self, c: &Ctx, out: &mut Sink) {
        self.flush(c, out);
    }
    fn sample(&mut self, y: C32, c: &Ctx, out: &mut Sink) {
        self.bank.push(y);
        let (lo, hi) = (self.bank.e(0), self.bank.e(1));
        for a in self.a.iter_mut() {
            a.push(lo, hi);
        }
        let open = self.a[0].quality().max(self.a[1].quality()) >= QUALITY_OPEN;
        if !open && self.open {
            self.flush(c, out);
        }
        self.open = open;
        let w = match self.win {
            Some(w) => w,
            None => {
                for i in 0..2 {
                    let (a, o) = (&self.a[i], &self.a[1 - i]);
                    if a.valid.full()
                        && a.valid.mean() >= 0.85
                        && a.valid.mean() > o.valid.mean() + 0.2
                    {
                        self.win = Some(i);
                        break;
                    }
                }
                match self.win {
                    Some(w) => w,
                    None => {
                        for a in self.a.iter_mut() {
                            if a.got.len() > 64 {
                                let k = a.got.len() - 64;
                                a.got.drain(..k);
                            }
                        }
                        return;
                    }
                }
            }
        };
        self.a[1 - w].got.clear();
        let got = std::mem::take(&mut self.a[w].got);
        for (code, ok) in got {
            if self.open {
                self.character(code, ok, c, out);
            }
        }
    }
    fn fill(&self, c: &Ctx, t: &mut Tel) {
        if !c.locked {
            t.headline = if self.chars > 0 {
                format!("FSK200/500: {} characters so far, searching", self.chars)
            } else {
                "searching for FSK200/500 tones".into()
            };
            return;
        }
        t.headline = if self.win.is_some() {
            format!("FSK200/500: {} characters", self.chars)
        } else {
            format!("FSK200/500 tones found (offset {:+.0} Hz), reading", c.df)
        };
        t.fact(
            "tones",
            format!(
                "{:.0} / {:.0} Hz from the dial ({})",
                c.df - SHIFT / 2.0,
                c.df + SHIFT / 2.0,
                if self.win == Some(1) {
                    "high tone is mark: reversed"
                } else {
                    "low tone is mark"
                }
            ),
        );
        t.fact("signal to noise (3 kHz)", format!("{:.1} dB", c.snr_db()));
        t.fact(
            "characters",
            format!("{} ({} framing errors)", self.chars, self.ferr),
        );
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Decoder,
        RATE,
        Box::new(Continuous::new(F01::new())),
    ))
}

fn ita2_figure(c: u8) -> u32 {
    match c {
        b'0' => 22,
        b'1' => 23,
        b'2' => 19,
        b'3' => 1,
        b'4' => 10,
        b'5' => 16,
        b'6' => 21,
        b'7' => 7,
        b'8' => 6,
        b'9' => 24,
        b'\r' => 8,
        b'\n' => 2,
        _ => 4,
    }
}

/// ITA2 figures, start bit (space, the high tone), five bits least significant first, 1.5 stop bits (mark, the low tone).
pub fn f01_signal(groups: &[String], centre: f64, fs: f64, p: &Path, reversed: bool) -> Vec<C32> {
    let mark = centre + if reversed { 250.0 } else { -250.0 };
    let space = centre + if reversed { -250.0 } else { 250.0 };
    let t = 1.0 / BAUD;
    let mut seg: Vec<(f64, f64)> = (0..200)
        .map(|i| (if i % 2 == 1 { space } else { mark }, t))
        .collect();
    seg.push((mark, 4.0 * t));
    let chr = |seg: &mut Vec<(f64, f64)>, code: u32| {
        seg.push((space, t));
        for b in 0..5 {
            seg.push((if (code >> b) & 1 == 1 { mark } else { space }, t));
        }
        seg.push((mark, 1.5 * t));
    };
    chr(&mut seg, 27);
    for (g, gr) in groups.iter().enumerate() {
        for ch in gr.bytes() {
            chr(&mut seg, ita2_figure(ch));
        }
        if g % 10 == 9 {
            chr(&mut seg, 8);
            chr(&mut seg, 2);
        } else {
            chr(&mut seg, 4);
        }
    }
    chr(&mut seg, 8);
    chr(&mut seg, 2);
    seg.push((mark, 10.0 * t));
    tone_seq(&seg, fs, p)
}

pub fn generator() -> Box<dyn Generator> {
    let x = f01_signal(
        &random_groups(1, 60, false),
        1500.0,
        RATE,
        &Path::default(),
        false,
    );
    Box::new(LoopGen::new(ID, x, sigma_3k(15.0, RATE), 1))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;
    use rusty_air_sdr_core::RxOutput;

    fn text(o: &RxOutput) -> String {
        let mut s = String::new();
        for d in &o.decodes {
            if let Some(t) = d.fields.iter().find(|x| x.0 == "text") {
                s += &t.1;
                s.push('\n');
            }
        }
        s
    }

    #[test]
    fn reads_groups_all_cases() {
        let g = random_groups(41, 60, false);
        for (centre, p, rev) in [
            (1500.0, Path::at(0.0), false),
            (1500.0, Path::at(31.0), false),
            (650.0, Path::at(0.0), false),
            (2600.0, Path::at(0.0), false),
            (
                1500.0,
                Path {
                    offset: -20.0,
                    drift: 0.5,
                    ppm: 10_000.0,
                    ..Default::default()
                },
                false,
            ),
            (
                1500.0,
                Path {
                    offset: 7.0,
                    ppm: -5000.0,
                    ..Default::default()
                },
                false,
            ),
            (1500.0, Path::at(0.0), true),
            (
                -1500.0,
                Path {
                    lower: true,
                    ..Default::default()
                },
                false,
            ),
        ] {
            let mut x = f01_signal(&g, centre, RATE, &p, rev);
            add_noise(&mut x, sigma_3k(15.0, RATE), 3);
            let n = groups_found(&g, &text(&run(receiver().as_mut(), &x, 4096)));
            assert!(n >= g.len() - 1, "{centre} {} {rev}: {n}", p.offset);
        }
    }

    #[test]
    fn weak_signal() {
        // 90 % of the groups at 10 dB in 3 kHz (dial +12 Hz, clock +200 ppm)
        let (mut ok, mut n) = (0, 0);
        for seed in [1u64, 2] {
            let g = random_groups(400 + seed, 60, false);
            let mut x = f01_signal(
                &g,
                1500.0,
                RATE,
                &Path {
                    offset: 12.0,
                    ppm: 200.0,
                    ..Default::default()
                },
                false,
            );
            add_noise(&mut x, sigma_3k(10.0, RATE), 80 + seed);
            ok += groups_found(&g, &text(&run(receiver().as_mut(), &x, 4096)));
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
        let mut x = tone_seq(&[(1250.0, 40.0)], RATE, &Path::default());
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
