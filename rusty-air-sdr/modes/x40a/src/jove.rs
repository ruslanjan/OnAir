// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Radio Jove bursts at 20.1 MHz (port of `core/src/x40/x40_jove.cpp`): a power-versus-time burst finder. Band power in 5 ms
//! blocks; the baseline and its scatter follow the quiet level; a burst is a run of blocks more than 4 scatter widths over
//! it. Bursts of at most 100 ms are short, longer ones long. Terrestrial interference makes bursts too: nothing here tells
//! it from Jupiter or the Sun.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("jove_bursts");
pub const RATE: f64 = 24_000.0;

const WORK: f64 = 12_000.0;
const CUT: f64 = 5_000.0;
const BLOCK: f64 = 0.005;
const SIGMA: f32 = 4.0;

#[derive(Default)]
pub struct JoveDec {
    dec: Decimator,
    rate: f64,
    t: f64,
    start: f64,
    block_n: usize,
    cnt: usize,
    run: i32,
    bursts: i32,
    short_b: i32,
    blocks: u64,
    acc: f32,
    base: f32,
    var: f32,
    peak: f32,
    inb: bool,
    low: u8,
    last_hi: f64,
}

impl JoveDec {
    pub fn new() -> Self {
        JoveDec::default()
    }
    fn scatter_db(&self) -> f32 {
        if self.base > 0.0 {
            4.34 * self.var.sqrt() / self.base
        } else {
            0.0
        }
    }
    fn block(&mut self, p: f32, out: &mut Sink) {
        self.blocks += 1;
        if self.base < 0.0 {
            self.base = p;
            self.var = 0.0;
            return;
        }
        let sd = self.var.sqrt();
        let warm = self.blocks > 400;
        let hi = warm && p > self.base + SIGMA * sd.max(0.02 * self.base);
        if hi {
            self.low = 0;
            self.last_hi = self.t;
            self.run += 1;
            if self.run >= 3 {
                self.inb = true;
                out.energy();
            }
            if self.run == 1 {
                self.start = self.t;
                self.peak = p;
            } else {
                self.peak = self.peak.max(p);
            }
            if self.inb && self.t - self.start > 20.0 {
                // a level step, not a burst: follow it
                self.base = p;
                self.var = 0.0;
                self.inb = false;
                self.run = 0;
                self.blocks = 0;
            }
            return;
        }
        // one quiet 5 ms block inside a burst does not split it (the C++ split weak long bursts in two)
        if self.inb && self.low == 0 {
            self.low = 1;
            return;
        }
        self.low = 0;
        if self.inb {
            let len = self.last_hi - self.start;
            self.bursts += 1;
            let short = len <= 0.1;
            if short {
                self.short_b += 1;
            }
            let up = to_db(self.peak / self.base);
            out.good(up, 0.0);
            out.row(
                if short { "Short burst" } else { "Long burst" },
                format!("{len:.2} s"),
                format!("{up:.1} dB above the baseline"),
                to_db(self.peak),
            );
        }
        self.inb = false;
        self.run = 0;
        let a = 0.002f32;
        let d = p - self.base;
        self.base += a * d;
        self.var += a * (d * d - self.var);
        if !self.base.is_finite() || !self.var.is_finite() {
            self.base = -1.0;
            self.var = 0.0;
        }
    }
}

impl Decoder for JoveDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.block_n = ((self.rate * BLOCK) as usize).max(8);
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.acc = 0.0;
        self.cnt = 0;
        self.t = 0.0;
        self.base = -1.0;
        self.var = 0.0;
        self.run = 0;
        self.inb = false;
        self.low = 0;
        self.last_hi = 0.0;
        self.blocks = 0;
        self.bursts = 0;
        self.short_b = 0;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            self.acc += a.norm_sqr();
            self.t += 1.0 / self.rate;
            self.cnt += 1;
            if self.cnt >= self.block_n {
                let p = self.acc / self.cnt as f32;
                self.acc = 0.0;
                self.cnt = 0;
                self.block(p, out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if self.base < 0.0 {
            t.headline = "waiting for data".into();
            return;
        }
        t.headline = format!(
            "{} bursts, baseline {:.1} dB",
            self.bursts,
            to_db(self.base)
        );
        t.fact(
            "baseline power",
            format!("{:.1} dB (relative)", to_db(self.base)),
        );
        t.fact("baseline scatter", format!("{:.2} dB", self.scatter_db()));
        t.fact(
            "bursts",
            format!(
                "{} ({} short, {} long)",
                self.bursts,
                self.short_b,
                self.bursts - self.short_b
            ),
        );
        t.fact("time resolution", format!("{:.0} ms", BLOCK * 1e3));
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        RATE,
        Box::new(JoveDec::new()),
    ))
}

/// Noise of power 1 with bursts (start s, length s, extra power).
pub fn jove_signal(fs: f64, seconds: f64, b: &[(f64, f64, f64)], seed: u64) -> Vec<C32> {
    let mut r = Rng::new(seed);
    (0..(fs * seconds) as usize)
        .map(|i| {
            let t = i as f64 / fs;
            let mut pw = 1.0;
            for e in b {
                if t >= e.0 && t < e.0 + e.1 {
                    pw += e.2;
                }
            }
            r.cnoise((pw / 2.0f64).sqrt())
        })
        .collect()
}

pub fn generator() -> Box<dyn Generator> {
    let x = jove_signal(RATE, 20.0, &[(6.0, 0.06, 3.0), (12.0, 1.0, 3.0)], 3);
    Box::new(LoopGen::new(ID, x, 0.0, 1))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn count(o: &rusty_air_sdr_core::RxOutput, k: &str) -> usize {
        o.text.iter().filter(|t| t.text.contains(k)).count()
    }

    #[test]
    fn bursts_short_and_long() {
        for extra in [3.0, 1.5] {
            // bursts 6.0 and 4.0 dB over the noise
            let x = jove_signal(
                RATE,
                40.0,
                &[
                    (10.0, 0.06, extra),
                    (18.0, 0.5, extra),
                    (25.0, 3.0, extra),
                    (33.0, 0.08, extra),
                ],
                1,
            );
            let o = run(receiver().as_mut(), &x, 4096);
            assert_eq!(count(&o, "Short burst"), 2, "{extra}: {:?}", events(&o));
            assert_eq!(count(&o, "Long burst"), 2, "{extra}");
        }
    }

    #[test]
    fn drift_offset_and_noise() {
        let mut x = jove_signal(RATE, 60.0, &[(30.0, 0.3, 3.0)], 2);
        let n = x.len();
        for (i, v) in x.iter_mut().enumerate() {
            *v *= (1.0 + 0.4 * i as f64 / n as f64) as f32;
        }
        let o = run(receiver().as_mut(), &x, 4096);
        assert_eq!(o.text.len(), 1, "{:?}", o.text);
        let x = jove_signal(RATE, 300.0, &[], 77);
        let o = run(receiver().as_mut(), &x, 4096);
        assert!(o.text.len() <= 1, "{:?}", o.text);
    }

    #[test]
    fn blocks_and_robust() {
        let x = jove_signal(RATE, 15.0, &[(8.0, 0.3, 3.0)], 4);
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        assert_eq!(a.text.len(), 1);
        assert_eq!(events(&a), events(&b));
        robustness(receiver(), RATE);
    }
}
