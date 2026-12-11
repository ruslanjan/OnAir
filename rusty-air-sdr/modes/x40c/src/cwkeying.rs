// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CW keying quality meter (port of `core/src/x40/x40_cwkeying.cpp`): a keyed carrier within +-1.5 kHz of the tuned
//! frequency is found (0.7 s FFTs at 12 ksps) and followed; its envelope (2 ksps, 800 Hz) is cut into marks and spaces
//! (on above 50 % of the recent peak, off under 35 % of the mark's level, judged on a 4 ms smoothing). From the last 60
//! elements: dit and dah by two-means clustering, speed (PARIS, T = (dit + element gap) / 2), dah / dit, the gaps as
//! multiples of the dit, weight, dit scatter, rise and fall times (10 - 90 %) and the chirp (the carrier 5 - 25 ms after
//! key-down against the second half of elements of 50 ms or more). It does not copy the text.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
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

mod generator;
mod keying;
pub use generator::*;

#[cfg(test)]
mod tests;
