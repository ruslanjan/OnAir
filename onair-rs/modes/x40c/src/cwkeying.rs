// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CW keying quality meter (port of `core/src/x40/x40_cwkeying.cpp`): a keyed carrier within +-1.5 kHz of the tuned
//! frequency is found (0.7 s FFTs at 12 ksps) and followed; its envelope (2 ksps, 800 Hz) is cut into marks and spaces
//! (on above 50 % of the recent peak, off under 35 % of the mark's level, judged on a 4 ms smoothing). From the last 60
//! elements: dit and dah by two-means clustering, speed (PARIS, T = (dit + element gap) / 2), dah / dit, the gaps as
//! multiples of the dit, weight, dit scatter, rise and fall times (10 - 90 %) and the chirp (the carrier 5 - 25 ms after
//! key-down against the second half of elements of 50 ms or more). It does not copy the text.

use crate::common::*;
use onair_core::{Generator, ModeId, Receiver};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("cw_keying");
pub const RATE: f64 = 48_000.0;

const WORK: f64 = 12_000.0;
const CUT: f64 = 2_100.0;
const SEARCH_HZ: f64 = 1_500.0;
const ENV_CUT: f64 = 800.0;
const KEEP: usize = 60;

#[derive(Clone, Copy, Default)]
struct Mark {
    dur: f64,
    rise: f64,
    fall: f64,
    chirp: f64,
}

#[derive(Clone, Copy, Default)]
struct Res {
    ok: bool,
    dahs: bool,
    wpm: f64,
    dit: f64,
    dah: f64,
    dah_ratio: f64,
    el_gap: f64,
    char_gap: f64,
    word_gap: f64,
    weight: f64,
    cv: f64,
    rise: f64,
    fall: f64,
    chirp: f64,
    n_char: usize,
    n_word: usize,
    chirp_n: usize,
}

fn ms(v: f64) -> String {
    if v < 0.0 {
        "-".into()
    } else {
        format!("{v:.1} ms")
    }
}

fn mean(v: &[f64]) -> f64 {
    v.iter().sum::<f64>() / v.len().max(1) as f64
}

#[derive(Default)]
pub struct CwDec {
    dec1: Decimator,
    dec2: Decimator,
    r1: f64,
    r2: f64,
    n1: usize,
    win: Vec<f32>,
    buf: Vec<C32>,
    fc: f64,
    have_fc: bool,
    ph: f64,
    t: f64,
    skip: usize,
    n_env: usize,
    det: f32,
    pk: f64,
    nf: f64,
    since_nf: usize,
    recent: VecDeque<f32>,
    pre: VecDeque<f32>,
    pre_f: VecDeque<f32>,
    ea: Vec<f32>,
    ef: Vec<f32>,
    down: bool,
    pend: bool,
    pend_mark: Mark,
    t_start: f64,
    t_end: f64,
    level: f64,
    start_idx: usize,
    end_idx: usize,
    prev_z: C32,
    marks: VecDeque<Mark>,
    gaps: VecDeque<f64>,
    since_eval: u32,
    have: bool,
    last_row: f64,
    last_wpm: f64,
    res: Res,
}

impl CwDec {
    pub fn new() -> Self {
        Self::default()
    }

    fn track(&mut self) {
        self.have = true;
        let n1 = self.n1;
        let mut a: Vec<C32> = (0..n1).map(|i| self.buf[i] * self.win[i]).collect();
        fftx(&mut a);
        let bh = self.r1 / n1 as f64;
        let hw = (SEARCH_HZ / bh) as i64;
        let p: Vec<f32> = a.iter().map(|v| v.norm_sqr()).collect();
        let idx = |d: i64| ((d + n1 as i64) % n1 as i64) as usize;
        let (mut kp, mut pk) = (0usize, 0f32);
        for d in -hw..=hw {
            let k = idx(d);
            if p[k] > pk {
                pk = p[k];
                kp = k;
            }
        }
        let cb = (CUT / bh) as i64;
        let mut nb = Vec::new();
        let mut d = -cb;
        while d <= cb {
            let k = idx(d);
            let dist = ((k as i64 - kp as i64 + n1 as i64 / 2).rem_euclid(n1 as i64)
                - n1 as i64 / 2)
                .abs();
            if dist > 30 {
                nb.push(p[k]);
            }
            d += 2;
        }
        if nb.is_empty() {
            return;
        }
        let noise = (median_f32(&nb) as f64).max(1e-30) / 0.693;
        if (pk as f64) < 60.0 * noise {
            return;
        }
        let off = parabola(
            p[idx(kp as i64 - 1)] as f64,
            p[kp] as f64,
            p[idx(kp as i64 + 1)] as f64,
        );
        let mut f = (kp as f64 + off) * bh;
        if f > self.r1 / 2.0 {
            f -= self.r1;
        }
        self.fc = if self.have_fc {
            0.7 * self.fc + 0.3 * f
        } else {
            f
        };
        self.have_fc = true;
    }

    fn envelope(&mut self, z: C32, out: &mut Sink) {
        if self.n_env < (0.5 * self.r2) as usize {
            self.n_env += 1;
            self.prev_z = z;
            return;
        }
        let now = self.t;
        let amp = z.norm();
        let finst = fm_hz(z, self.prev_z, self.r2) as f32;
        self.prev_z = z;
        self.recent.push_back(self.det);
        if self.recent.len() > (4.0 * self.r2) as usize {
            self.recent.pop_front();
        }
        self.det += (amp - self.det) * (1.0 - (-1.0 / (0.004 * self.r2)).exp()) as f32;
        self.pk = (self.det as f64).max(self.pk * (1.0 - 0.3 / self.r2));
        self.since_nf += 1;
        if self.since_nf >= (0.5 * self.r2) as usize {
            self.since_nf = 0;
            if self.recent.len() > 100 {
                let mut v: Vec<f32> = self.recent.iter().copied().collect();
                let k = v.len() / 5;
                self.nf = rank_f32(&mut v, k) as f64;
            }
        }
        self.pre.push_back(amp);
        self.pre_f.push_back(finst);
        if self.pre.len() > (0.04 * self.r2) as usize {
            self.pre.pop_front();
            self.pre_f.pop_front();
        }
        // (the C++ judged from the first envelope sample, before the floor was known: a mark could start on the noise
        // with a tiny level and then last its full 4 s)
        let signal = self.nf > 0.0 && self.pk > 6.0 * self.nf;
        if !self.down {
            if signal && self.det as f64 > 0.5 * self.pk {
                if self.pend {
                    self.finish_fall(out);
                }
                self.down = true;
                self.t_start = now;
                self.ea.clear();
                self.ea.extend(self.pre.iter());
                self.ef.clear();
                self.ef.extend(self.pre_f.iter());
                self.start_idx = self.ea.len().saturating_sub(1);
                self.level = self.pk;
                let g = self.t_start - self.t_end;
                if self.t_end > 0.0 && g > 0.0 && g < 3.0 {
                    self.gaps.push_back(g);
                    if self.gaps.len() > KEEP {
                        self.gaps.pop_front();
                    }
                }
            }
        } else {
            self.ea.push(amp);
            self.ef.push(finst);
            if (self.det as f64) < 0.35 * self.level || now - self.t_start > 4.0 {
                self.down = false;
                self.t_end = now;
                // the mark ended: keep collecting 30 ms for the fall time
                self.pend_mark = Mark {
                    dur: now - self.t_start,
                    rise: -1.0,
                    fall: -1.0,
                    chirp: -999.0,
                };
                self.pend = self.pend_mark.dur >= 0.004;
                self.end_idx = self.ea.len();
            }
        }
        if self.pend && now - self.t_end >= 0.03 {
            self.finish_fall(out);
        }
        if self.pend && !self.down {
            self.ea.push(amp);
        }
    }

    fn finish_fall(&mut self, out: &mut Sink) {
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

    fn push_mark(&mut self, m: Mark, out: &mut Sink) {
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

    fn evaluate(&mut self, out: &mut Sink) {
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

impl Decoder for CwDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec1.configure(fs, d, CUT) {
            return false;
        }
        self.r1 = self.dec1.out_rate();
        self.n1 = 1;
        while (self.n1 * 2) as f64 <= self.r1 * 0.7 && self.n1 < (1 << 16) {
            self.n1 *= 2;
        }
        self.win = hann(self.n1);
        let d2 = ((self.r1 / 2000.0).floor() as usize).max(1);
        if !self.dec2.configure(self.r1, d2, ENV_CUT) {
            return false;
        }
        self.r2 = self.dec2.out_rate();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec1.reset();
        self.dec2.reset();
        self.buf.clear();
        self.fc = 0.0;
        self.have_fc = false;
        self.ph = 0.0;
        self.t = 0.0;
        self.skip = (0.2 * self.r1) as usize;
        self.n_env = 0;
        self.det = 0.0;
        self.pk = 0.0;
        self.nf = 0.0;
        self.since_nf = 0;
        self.recent.clear();
        self.pre.clear();
        self.pre_f.clear();
        self.ea.clear();
        self.ef.clear();
        self.down = false;
        self.pend = false;
        self.marks.clear();
        self.gaps.clear();
        self.prev_z = C32::new(1.0, 0.0);
        self.have = false;
        self.last_row = -1e9;
        self.last_wpm = 0.0;
        self.res = Res::default();
        self.t_end = 0.0;
        self.t_start = 0.0;
        self.since_eval = 0;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec1.push(s) else { continue };
            self.t += 1.0 / self.r1;
            if self.skip > 0 {
                self.skip -= 1;
                continue;
            }
            self.buf.push(a);
            if self.buf.len() >= self.n1 {
                self.track();
                self.buf.clear();
            }
            if !self.have_fc {
                continue;
            }
            self.ph -= 2.0 * PI * self.fc / self.r1;
            self.ph = wrap_pi(self.ph);
            let m = a * C32::new(self.ph.cos() as f32, self.ph.sin() as f32);
            if let Some(e) = self.dec2.push(m) {
                self.envelope(e, out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        let r = &self.res;
        if !r.ok {
            t.headline = if self.have_fc {
                format!(
                    "listening for keyed elements ({} marks so far)",
                    self.marks.len()
                )
            } else {
                "no carrier in +-1.5 kHz of the tuned frequency".into()
            };
            return;
        }
        t.headline = format!(
            "{:.1} wpm, dah {:.2} x dit, character gap {:.1}, word gap {:.1} dits, weight {:.2}, rise {}, fall {}",
            r.wpm,
            r.dah_ratio,
            r.char_gap,
            r.word_gap,
            r.weight,
            ms(r.rise),
            ms(r.fall)
        );
        t.fact(
            "speed",
            format!(
                "{:.1} wpm (PARIS; T = (dit + element gap) / 2 = {:.1} ms), dit {:.1} ms",
                r.wpm,
                1200.0 / r.wpm,
                r.dit
            ),
        );
        t.fact(
            "dit and dah",
            if r.dahs {
                format!(
                    "dit {:.1} ms, dah {:.1} ms, dah / dit {:.2} (ideal 3.00)",
                    r.dit, r.dah, r.dah_ratio
                )
            } else {
                format!(
                    "dit {:.1} ms (no dahs seen in the last {} elements)",
                    r.dit,
                    self.marks.len()
                )
            },
        );
        let opt = |n: usize, v: f64| if n > 0 { format!("{v:.2}") } else { "-".into() };
        t.fact(
            "gaps (multiples of the dit)",
            format!(
                "element {:.2} (ideal 1), character {} (ideal 3), word {} (ideal 7)",
                r.el_gap,
                opt(r.n_char, r.char_gap),
                opt(r.n_word, r.word_gap)
            ),
        );
        t.fact(
            "weight",
            format!(
                "{:.2} (dit length over element gap length, ideal 1.00)",
                r.weight
            ),
        );
        t.fact(
            "dit scatter",
            format!("{:.1} % (coefficient of variation of the dit length)", r.cv),
        );
        t.fact("rise time (10 - 90 %)", ms(r.rise));
        t.fact("fall time (90 - 10 %)", ms(r.fall));
        t.fact(
            "chirp",
            if r.chirp_n > 0 {
                format!(
                    "{:+.1} Hz (carrier 5 - 25 ms after key-down against the second half of the element)",
                    r.chirp
                )
            } else {
                "-".into()
            },
        );
        t.fact(
            "carrier",
            format!("{:+.1} Hz from the tuned frequency", self.fc),
        );
        t.fact(
            "elements",
            format!(
                "{} marks and {} spaces in the window",
                self.marks.len(),
                self.gaps.len()
            ),
        );
    }
}

pub fn receiver_at(fs: f64) -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Measure, fs, Box::new(CwDec::new())))
}

pub fn receiver() -> Box<dyn Receiver> {
    receiver_at(RATE)
}

fn morse(c: char) -> &'static str {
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    const TEXT: &str = "PARIS PARIS CQ TEST DE OA1X K ";

    #[test]
    fn keyer_speed_ratio_gaps_edges() {
        let sig = CwSig {
            fs: RATE,
            text: TEXT,
            wpm: 20.0,
            weight: 1.0,
            edge: 0.008,
            chirp: 0.0,
            offset: 700.0,
            cnr: 30.0,
        };
        let (_, period) = sig.schedule();
        let mut g = sig.make(1);
        let o = run_gen(
            receiver().as_mut(),
            g.as_mut(),
            (RATE * (period + 2.0)) as usize,
            4096,
        );
        let wpm = fact_num(&o, "speed");
        assert!((wpm - 20.0).abs() < 1.0, "{}", fact(&o, "speed"));
        let dd = fact(&o, "dit and dah");
        let ratio: f64 = dd
            .split("dah / dit ")
            .nth(1)
            .unwrap_or("0")
            .split(' ')
            .next()
            .unwrap()
            .parse()
            .unwrap();
        assert!((ratio - 3.0).abs() < 0.3, "{dd}");
        let gaps = fact(&o, "gaps (multiples of the dit)");
        let num = |key: &str| -> f64 {
            gaps.split(key)
                .nth(1)
                .unwrap_or("-")
                .trim()
                .split(' ')
                .next()
                .unwrap()
                .parse()
                .unwrap_or(-1.0)
        };
        assert!((num("element") - 1.0).abs() < 0.25, "{gaps}");
        assert!((num("character") - 3.0).abs() < 0.5, "{gaps}");
        assert!((num("word") - 7.0).abs() < 1.0, "{gaps}");
        assert!((fact_num(&o, "weight") - 1.0).abs() < 0.25);
        // raised-cosine edges of 8 ms: 10 - 90 % in 4.7 ms
        let rise = fact_num(&o, "rise time (10 - 90 %)");
        let fall = fact_num(&o, "fall time (90 - 10 %)");
        assert!(rise > 3.5 && rise < 7.0, "{rise}");
        assert!(fall > 3.5 && fall < 7.0, "{fall}");
        assert!(fact_num(&o, "dit scatter") < 5.0);
        assert!((fact_num(&o, "carrier") - 700.0).abs() < 5.0);
        assert!(!o.text.is_empty());
    }

    #[test]
    fn heavy_weight_and_chirp() {
        let sig = CwSig {
            fs: RATE,
            text: TEXT,
            wpm: 15.0,
            weight: 1.3,
            edge: 0.005,
            chirp: 60.0,
            offset: -400.0,
            cnr: 30.0,
        };
        let (_, period) = sig.schedule();
        let mut g = sig.make(2);
        let o = run_gen(
            receiver().as_mut(),
            g.as_mut(),
            (RATE * (period + 2.0)) as usize,
            4096,
        );
        let wpm = fact_num(&o, "speed");
        assert!((wpm - 15.0).abs() < 1.0, "{}", fact(&o, "speed"));
        let w = fact_num(&o, "weight");
        // dit 1.3, element gap 0.7: weight 1.86
        assert!(w > 1.5 && w < 2.3, "{w}");
        let ch = fact_num(&o, "chirp");
        assert!(ch > 10.0, "{}", fact(&o, "chirp"));
    }

    #[test]
    fn noise_only() {
        let mut r = Rng::new(5);
        let mut g = FnGen {
            id: ID,
            f: move || r.cnoise(0.3),
        };
        let o = run_gen(receiver().as_mut(), &mut g, (RATE * 10.0) as usize, 4096);
        assert!(o.text.is_empty(), "{:?}", o.text);
    }

    #[test]
    fn blocks_and_robust() {
        let sig = CwSig {
            fs: RATE,
            text: "PARIS PARIS ",
            wpm: 25.0,
            weight: 1.0,
            edge: 0.005,
            chirp: 0.0,
            offset: 300.0,
            cnr: 25.0,
        };
        let (_, period) = sig.schedule();
        let mut g = sig.make(3);
        let x = gen_samples(g.as_mut(), (RATE * (period + 1.0)) as usize);
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        let c = run(receiver().as_mut(), &x, 4096);
        assert!(
            !a.text.is_empty(),
            "{} {}",
            status_text(&c),
            fact(&c, "elements")
        );
        assert_eq!(events(&a), events(&b));
        assert_eq!(events(&a), events(&c));
        robustness(receiver(), RATE);
    }
}
