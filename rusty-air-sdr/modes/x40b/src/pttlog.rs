// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! PTT and duty-cycle logger for one 12.5 kHz channel (port of `core/src/x40/x40_pttlog.cpp`). The channel power in 5 ms
//! blocks; the noise floor is the 10th percentile of the last minute; a transmission starts 6 dB over the floor and ends
//! after 0.3 s under 3 dB over it. Each finished transmission is a row (start, length, strength, gap); under 0.5 s is a
//! kerchunk; over 3 minutes is flagged once as a stuck key. Duty cycle (run and last 10 min), lengths and rate per hour.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::collections::VecDeque;

pub const ID: ModeId = ModeId("ptt_log");
pub const RATE: f64 = 16_000.0;

const WORK: f64 = 16_000.0;
const CUT: f64 = 6_000.0;
const BLOCK_SEC: f64 = 0.005;
const ON_DB: f64 = 6.0;
const OFF_DB: f64 = 3.0;
const HANG_SEC: f64 = 0.3;
const KERCHUNK_SEC: f64 = 0.5;
const STUCK_SEC: f64 = 180.0;
const FLOOR_WINDOW_SEC: f64 = 60.0;
const WARM_SEC: f64 = 5.0;

#[derive(Default)]
pub struct PttLogDec {
    dec: Decimator,
    rate: f64,
    acc: f64,
    t: f64,
    floor_db: f64,
    below_since: f64,
    start: f64,
    sum_db: f64,
    busy_sec: f64,
    last_end: f64,
    longest: f64,
    block_n: usize,
    n_acc: usize,
    skip: usize,
    blocks: u64,
    n_db: u32,
    n_tx: u32,
    n_ker: u32,
    have_floor: bool,
    on: bool,
    stuck_flagged: bool,
    have: bool,
    hist: VecDeque<f32>,
    lens: VecDeque<f64>,
    recent: VecDeque<(f64, f64)>,
}

impl PttLogDec {
    pub fn new() -> Self {
        PttLogDec::default()
    }
    fn block(&mut self, db: f64, out: &mut Sink) {
        self.t += self.block_n as f64 / self.rate;
        self.blocks += 1;
        self.have = true;
        self.hist.push_back(db as f32);
        if self.hist.len() > (FLOOR_WINDOW_SEC / BLOCK_SEC) as usize {
            self.hist.pop_front();
        }
        if (self.blocks.is_multiple_of(200) || !self.have_floor) && self.t >= 1.0 {
            let mut v: Vec<f32> = self.hist.iter().copied().collect();
            let k = v.len() / 10;
            v.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
            let q = v[k] as f64;
            if !self.on || !self.have_floor {
                self.floor_db = if self.have_floor {
                    0.9 * self.floor_db + 0.1 * q
                } else {
                    q
                };
                self.have_floor = true;
            }
        }
        if !self.have_floor || self.t < WARM_SEC {
            return;
        }
        let over = db - self.floor_db;
        if !self.on {
            if over > ON_DB {
                self.on = true;
                self.start = self.t - BLOCK_SEC;
                self.below_since = -1.0;
                self.sum_db = 0.0;
                self.n_db = 0;
                self.stuck_flagged = false;
                out.good(0.0, 0.0);
            }
        } else {
            self.sum_db += over;
            self.n_db += 1;
            if over < OFF_DB {
                if self.below_since < 0.0 {
                    self.below_since = self.t;
                }
                if self.t - self.below_since >= HANG_SEC {
                    self.end_tx(self.below_since, out);
                }
            } else {
                self.below_since = -1.0;
            }
            if self.on && !self.stuck_flagged && self.t - self.start > STUCK_SEC {
                self.stuck_flagged = true;
                out.row(
                    "Stuck key",
                    format!("{:.0} s", self.t - self.start),
                    format!(
                        "keyed since {:.1} s, still keyed after {STUCK_SEC:.0} s",
                        self.start
                    ),
                    db as f32,
                );
            }
            if self.on {
                out.good(0.0, 0.0);
            }
        }
        if !self.on {
            out.energy();
        }
    }
    fn end_tx(&mut self, end: f64, out: &mut Sink) {
        self.on = false;
        let len = end - self.start;
        self.n_tx += 1;
        self.lens.push_back(len);
        if self.lens.len() > 100_000 {
            self.lens.pop_front();
        }
        self.longest = self.longest.max(len);
        self.busy_sec += len;
        self.recent.push_back((self.start, end));
        while self.recent.front().is_some_and(|r| r.1 < self.t - 600.0) {
            self.recent.pop_front();
        }
        if len < KERCHUNK_SEC {
            self.n_ker += 1;
        }
        let gap = if self.last_end >= 0.0 {
            format!(", gap {:.1} s", self.start - self.last_end)
        } else {
            String::new()
        };
        self.last_end = end;
        let mean = if self.n_db > 0 {
            self.sum_db / self.n_db as f64
        } else {
            0.0
        };
        out.row_with(
            if len < KERCHUNK_SEC {
                "Kerchunk"
            } else {
                "Transmission"
            },
            format!("#{}", self.n_tx),
            format!(
                "start {:.1} s, length {len:.2} s, {mean:.1} dB over the floor{gap}",
                self.start
            ),
            (self.floor_db + mean) as f32,
            vec![
                ("start_s".into(), format!("{:.2}", self.start)),
                ("length_s".into(), format!("{len:.2}")),
            ],
        );
    }
}

impl Decoder for PttLogDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.block_n = ((BLOCK_SEC * self.rate) as usize).max(8);
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.acc = 0.0;
        self.n_acc = 0;
        self.t = 0.1;
        self.hist.clear();
        self.floor_db = -120.0;
        self.have_floor = false;
        self.on = false;
        self.below_since = -1.0;
        self.start = 0.0;
        self.sum_db = 0.0;
        self.n_db = 0;
        self.stuck_flagged = false;
        self.lens.clear();
        self.n_tx = 0;
        self.n_ker = 0;
        self.busy_sec = 0.0;
        self.recent.clear();
        self.last_end = -1.0;
        self.longest = 0.0;
        self.blocks = 0;
        self.have = false;
        self.skip = (0.1 * self.rate) as usize;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            if self.skip > 0 {
                self.skip -= 1;
                continue;
            }
            self.acc += a.norm_sqr() as f64;
            self.n_acc += 1;
            if self.n_acc < self.block_n {
                continue;
            }
            let db = 10.0 * (self.acc / self.n_acc as f64).max(1e-18).log10();
            self.acc = 0.0;
            self.n_acc = 0;
            self.block(db, out);
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have || self.t < WARM_SEC {
            t.headline = "measuring the noise floor".into();
            return;
        }
        let el = (self.t - WARM_SEC).max(1e-9);
        let busy = self.busy_sec + if self.on { self.t - self.start } else { 0.0 };
        let duty = 100.0 * busy / el;
        t.headline = if self.on {
            format!(
                "keyed for {:.1} s, {} transmissions, duty {duty:.1} %",
                self.t - self.start,
                self.n_tx
            )
        } else {
            format!("idle, {} transmissions, duty {duty:.1} %", self.n_tx)
        };
        t.fact(
            "channel",
            if self.on {
                format!("keyed for {:.1} s", self.t - self.start)
            } else {
                "idle".into()
            },
        );
        t.fact(
            "noise floor",
            format!(
                "{:.1} dB (relative); keyed above +{ON_DB:.0} dB",
                self.floor_db
            ),
        );
        t.fact(
            "transmissions",
            format!("{} ({} under {KERCHUNK_SEC:.1} s)", self.n_tx, self.n_ker),
        );
        t.fact("duty cycle", format!("{duty:.1} % of {el:.0} s"));
        let w = el.min(600.0);
        let mut rb = 0.0;
        for r in &self.recent {
            let a = r.0.max(self.t - w);
            let b = r.1.min(self.t);
            if b > a {
                rb += b - a;
            }
        }
        if self.on {
            rb += self.t - self.start.max(self.t - w);
        }
        t.fact(
            "duty cycle, last 10 min",
            format!("{:.1} % of {w:.0} s", 100.0 * rb / w.max(1e-9)),
        );
        if !self.lens.is_empty() {
            let mut s: Vec<f64> = self.lens.iter().copied().collect();
            s.sort_by(|a, b| a.total_cmp(b));
            let sum: f64 = s.iter().sum();
            t.fact(
                "length",
                format!(
                    "mean {:.2} s, median {:.2} s, longest {:.2} s",
                    sum / s.len() as f64,
                    s[s.len() / 2],
                    self.longest
                ),
            );
            t.fact(
                "rate",
                format!(
                    "{:.1} transmissions per hour",
                    self.n_tx as f64 * 3600.0 / el.max(1.0)
                ),
            );
        }
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        RATE,
        Box::new(PttLogDec::new()),
    ))
}

/// Noise of power 1 plus FM-like carriers of the given level (dB over the noise in the channel) at (start, length) spans.
pub fn overs(fs: f64, seconds: f64, spans: &[(f64, f64)], cnr_db: f64, seed: u64) -> Vec<C32> {
    let mut r = Rng::new(seed);
    // noise in the 12 kHz of the channel is 12/16 of the total at 16 ksps
    let a = (10f64.powf(cnr_db / 10.0) * 12_000.0 / fs).sqrt();
    let mut fm = FmMod::default();
    (0..(fs * seconds) as usize)
        .map(|i| {
            let t = i as f64 / fs;
            let mut v = r.cnoise((0.5f64).sqrt());
            let c = fm.step(1500.0 * (2.0 * std::f64::consts::PI * 700.0 * t).sin(), fs);
            if spans.iter().any(|s| t >= s.0 && t < s.0 + s.1) {
                v += c * a as f32;
            }
            v
        })
        .collect()
}

pub fn generator() -> Box<dyn Generator> {
    let x = overs(RATE, 30.0, &[(8.0, 4.0), (15.0, 0.3), (20.0, 6.0)], 20.0, 1);
    Box::new(LoopGen::new(ID, x, 0.0, 1))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn rows(o: &rusty_air_sdr_core::RxOutput) -> Vec<String> {
        events(o)
    }

    #[test]
    fn transmissions_and_kerchunks() {
        let spans = [
            (8.0, 3.0),
            (14.0, 0.25),
            (17.0, 5.0),
            (25.0, 0.4),
            (28.0, 2.0),
        ];
        for cnr in [20.0, 12.0] {
            let x = overs(RATE, 35.0, &spans, cnr, 2);
            let o = run(receiver().as_mut(), &x, 4096);
            let ev = rows(&o);
            assert_eq!(
                ev.iter().filter(|e| e.starts_with("Transmission")).count(),
                3,
                "{cnr}: {ev:?}"
            );
            assert_eq!(
                ev.iter().filter(|e| e.starts_with("Kerchunk")).count(),
                2,
                "{ev:?}"
            );
            let lens: Vec<f64> = o
                .text
                .iter()
                .filter_map(|t| t.text.split("length ").nth(1))
                .map(|s| s.split(' ').next().unwrap().parse::<f64>().unwrap())
                .collect();
            for (l, s) in lens.iter().zip(spans.iter()) {
                assert!((l - s.1).abs() < 0.08, "{l} want {}", s.1);
            }
            let duty = fact_num(&o, "duty cycle");
            let want = 100.0 * 10.65 / 30.0;
            assert!((duty - want).abs() < 2.0, "duty {duty} want {want}");
        }
    }

    #[test]
    fn short_fade_does_not_split_and_stuck_key() {
        // a 0.15 s drop inside one over
        let x = overs(RATE, 20.0, &[(8.0, 3.0), (11.15, 3.0)], 20.0, 3);
        let ev = rows(&run(receiver().as_mut(), &x, 4096));
        assert_eq!(ev.len(), 1, "{ev:?}");
        let x = overs(RATE, 200.0, &[(8.0, 1e9)], 20.0, 4);
        let ev = rows(&run(receiver().as_mut(), &x, 4096));
        assert_eq!(
            ev.iter().filter(|e| e.starts_with("Stuck key")).count(),
            1,
            "{ev:?}"
        );
    }

    #[test]
    fn noise_only_blocks_robust() {
        let x = overs(RATE, 60.0, &[], 0.0, 5);
        assert!(run(receiver().as_mut(), &x, 4096).text.is_empty());
        let mut g = generator();
        let x = gen_samples(g.as_mut(), (RATE * 30.0) as usize);
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        assert_eq!(events(&a).len(), 3, "{:?}", events(&a));
        assert_eq!(events(&a), events(&b));
        robustness(receiver(), RATE);
    }
}
