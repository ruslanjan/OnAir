// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Transmitter frequency stability meter (port of `core/src/x40/x40_txstability.cpp`) for one 12.5 / 25 kHz channel. The
//! channel power in 20 ms blocks finds the transmissions (on 10 dB over the floor, the 10th percentile of the last minute; off
//! after 0.3 s under 5 dB over); during one the mean instantaneous frequency is read every 50 ms. For each transmission of
//! 1 s or more: the frequency at the start (50 - 200 ms) and at the end (last 400 ms), the key-up step, the settling time
//! (within the larger of 10 Hz and 10 % of the step of the final value), the drift over the second half (straight-line fit),
//! the mean offset (and in ppm when the tuned frequency is known) and the scatter.

use crate::common::*;
use onair_core::{Generator, ModeId, Receiver};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("tx_stability");
pub const RATE: f64 = 48_000.0;

const WORK: f64 = 24_000.0;
const CUT: f64 = 8_000.0;
const BLOCK_SEC: f64 = 0.02;
const STEP_SEC: f64 = 0.05;
const ON_DB: f64 = 10.0;
const OFF_DB: f64 = 5.0;
const HANG_SEC: f64 = 0.3;
const MIN_TX_SEC: f64 = 1.0;

#[derive(Clone, Copy, Default)]
struct Res {
    ok: bool,
    len: f64,
    start: f64,
    fin: f64,
    settle: f64,
    band: f64,
    drift: f64,
    mean: f64,
    sd: f64,
    n: usize,
}

#[derive(Default)]
pub struct TxStabDec {
    dec: Decimator,
    rate: f64,
    block_n: usize,
    step_n: usize,
    prev: C32,
    skip: usize,
    acc_p: f64,
    n_p: usize,
    acc_f: f64,
    n_f: usize,
    hist: VecDeque<f32>,
    floor_db: f64,
    have_floor: bool,
    on: bool,
    below_since: f64,
    start_t: f64,
    pts: Vec<(f64, f64)>,
    t: f64,
    n_tx: u32,
    have: bool,
    blocks: u64,
    centre: f64,
    res: Res,
}

impl TxStabDec {
    pub fn new() -> Self {
        Self::default()
    }

    fn ppm(&self, hz: f64) -> String {
        if self.centre > 0.0 {
            format!(" ({:+.2} ppm)", hz / self.centre * 1e6)
        } else {
            String::new()
        }
    }

    fn block(&mut self, out: &mut Sink) {
        self.have = true;
        self.blocks += 1;
        let db = 10.0 * (self.acc_p / self.n_p as f64).max(1e-18).log10();
        self.acc_p = 0.0;
        self.n_p = 0;
        self.t += BLOCK_SEC;
        self.hist.push_back(db as f32);
        if self.hist.len() > (60.0 / BLOCK_SEC) as usize {
            self.hist.pop_front();
        }
        if (self.blocks.is_multiple_of(50) || !self.have_floor) && self.t >= 1.0 {
            let mut v: Vec<f32> = self.hist.iter().copied().collect();
            let k = v.len() / 10;
            let q = rank_f32(&mut v, k) as f64;
            if !self.on || !self.have_floor {
                self.floor_db = if self.have_floor {
                    0.9 * self.floor_db + 0.1 * q
                } else {
                    q
                };
                self.have_floor = true;
            }
        }
        if !self.have_floor || self.t < 3.0 {
            return;
        }
        let over = db - self.floor_db;
        if !self.on {
            if over > ON_DB {
                self.on = true;
                self.start_t = self.t - BLOCK_SEC;
                self.below_since = -1.0;
                self.pts.clear();
                self.acc_f = 0.0;
                self.n_f = 0;
                out.good(0.0, 0.0);
            } else {
                out.energy();
            }
            return;
        }
        if over < OFF_DB {
            if self.below_since < 0.0 {
                self.below_since = self.t;
            }
            if self.t - self.below_since >= HANG_SEC {
                let e = self.below_since;
                self.end_tx(e, out);
                return;
            }
        } else {
            self.below_since = -1.0;
        }
        if self.n_f >= self.step_n {
            let f = self.acc_f / self.n_f as f64 * self.rate / (2.0 * PI);
            if self.pts.len() < 200_000 {
                self.pts
                    .push((self.t - 0.5 * self.n_f as f64 / self.rate - self.start_t, f));
            }
            self.acc_f = 0.0;
            self.n_f = 0;
        }
    }

    fn end_tx(&mut self, end_t: f64, out: &mut Sink) {
        self.on = false;
        self.n_tx += 1;
        let len = end_t - self.start_t;
        // a reading that reaches into the hang time holds noise
        while self.pts.last().is_some_and(|p| p.0 + 0.05 > len) {
            self.pts.pop();
        }
        if len < MIN_TX_SEC || self.pts.len() < 12 {
            return;
        }
        let pts = &self.pts;
        let mean_of = |t0: f64, t1: f64| {
            let (mut s, mut c) = (0.0, 0);
            for p in pts.iter().filter(|p| p.0 >= t0 && p.0 < t1) {
                s += p.1;
                c += 1;
            }
            if c > 0 { s / c as f64 } else { 0.0 }
        };
        let mut r = Res {
            ok: true,
            len,
            n: pts.len(),
            start: mean_of(0.05, 0.2),
            fin: mean_of(len - 0.4, len + 1.0),
            mean: pts.iter().map(|p| p.1).sum::<f64>() / pts.len() as f64,
            ..Res::default()
        };
        let step = (r.start - r.fin).abs();
        r.band = (0.1 * step).max(10.0);
        r.settle = pts
            .iter()
            .filter(|p| (p.1 - r.fin).abs() > r.band)
            .map(|p| p.0 + STEP_SEC)
            .fold(0.0, f64::max);
        let (mut st, mut sy, mut stt, mut sty, mut c) = (0.0, 0.0, 0.0, 0.0, 0usize);
        for p in pts.iter().filter(|p| p.0 >= 0.5 * len) {
            st += p.0;
            sy += p.1;
            stt += p.0 * p.0;
            sty += p.0 * p.1;
            c += 1;
        }
        let cf = c as f64;
        let den = cf * stt - st * st;
        if c > 3 && den > 0.0 {
            r.drift = (cf * sty - st * sy) / den;
            let a0 = (sy - r.drift * st) / cf;
            let rs: f64 = pts
                .iter()
                .filter(|p| p.0 >= 0.5 * len)
                .map(|p| (p.1 - (a0 + r.drift * p.0)).powi(2))
                .sum();
            r.sd = (rs / cf).sqrt();
        }
        self.res = r;
        let ppm = if self.centre > 0.0 {
            format!(" = {:+.2} ppm", r.mean / self.centre * 1e6)
        } else {
            String::new()
        };
        out.row(
            "Transmission",
            format!("{len:.1} s"),
            format!(
                "start {:+.0} Hz, final {:+.0} Hz, settled in {:.2} s (within {:.0} Hz), drift {:+.1} Hz/s, mean {:+.0} Hz{}, scatter {:.1} Hz",
                r.start, r.fin, r.settle, r.band, r.drift, r.mean, ppm, r.sd
            ),
            0.0,
        );
    }
}

impl Decoder for TxStabDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT.min(0.45 * fs / d as f64)) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.block_n = ((BLOCK_SEC * self.rate) as usize).max(1);
        self.step_n = ((STEP_SEC * self.rate) as usize).max(1);
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.prev = C32::new(1.0, 0.0);
        self.skip = (0.1 * self.rate) as usize;
        self.acc_p = 0.0;
        self.n_p = 0;
        self.acc_f = 0.0;
        self.n_f = 0;
        self.hist.clear();
        self.floor_db = -120.0;
        self.have_floor = false;
        self.on = false;
        self.below_since = -1.0;
        self.pts.clear();
        self.t = 0.1;
        self.n_tx = 0;
        self.have = false;
        self.res = Res::default();
        self.blocks = 0;
    }
    fn set_center_hz(&mut self, hz: f64) {
        self.centre = hz;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            let d = a * self.prev.conj();
            self.prev = a;
            if self.skip > 0 {
                self.skip -= 1;
                continue;
            }
            self.acc_p += a.norm_sqr() as f64;
            self.n_p += 1;
            if self.on {
                self.acc_f += (d.im as f64).atan2(d.re as f64);
                self.n_f += 1;
            }
            if self.n_p >= self.block_n {
                self.block(out);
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
            t.headline = if self.on {
                format!("transmitting for {:.1} s", self.t - self.start_t)
            } else if self.n_tx > 0 {
                format!("{} transmissions, none of 1 s or more analysed", self.n_tx)
            } else {
                "waiting for a transmission of 1 s or more".into()
            };
            return;
        }
        t.headline = format!(
            "last transmission {:.1} s: start {:+.0} Hz, final {:+.0} Hz, settled in {:.2} s, drift {:+.1} Hz/s, mean {:+.0} Hz{}",
            r.len,
            r.start,
            r.fin,
            r.settle,
            r.drift,
            r.mean,
            self.ppm(r.mean)
        );
        t.fact(
            "transmission",
            format!(
                "{:.1} s, {} readings of {:.0} ms",
                r.len,
                r.n,
                STEP_SEC * 1000.0
            ),
        );
        t.fact(
            "frequency at the start",
            format!("{:+.0} Hz from the tuned frequency (first 200 ms)", r.start),
        );
        t.fact(
            "frequency at the end",
            format!("{:+.0} Hz (last 400 ms)", r.fin),
        );
        t.fact(
            "key-up step",
            format!("{:+.0} Hz (start minus end)", r.start - r.fin),
        );
        t.fact(
            "settling time",
            format!(
                "{:.2} s to within {:.0} Hz of the final frequency",
                r.settle, r.band
            ),
        );
        t.fact("drift (second half)", format!("{:+.2} Hz/s", r.drift));
        t.fact(
            "mean offset",
            if self.centre > 0.0 {
                format!(
                    "{:+.0} Hz = {:+.2} ppm of {:.4} MHz",
                    r.mean,
                    r.mean / self.centre * 1e6,
                    self.centre / 1e6
                )
            } else {
                format!("{:+.0} Hz", r.mean)
            },
        );
        t.fact(
            "scatter",
            format!(
                "{:.1} Hz RMS about the straight line of the second half",
                r.sd
            ),
        );
        t.fact("transmissions seen", format!("{}", self.n_tx));
    }
}

pub fn receiver_at(fs: f64) -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        fs,
        Box::new(TxStabDec::new()),
    ))
}

pub fn receiver() -> Box<dyn Receiver> {
    receiver_at(RATE)
}

/// A keyed carrier: `len` s on every `period` s (starting at `first` s); its frequency is `fin + step * exp(-t / tau)
/// + drift * t` Hz (t from key-up); noise for a carrier to noise of `cnr` dB in fs.
pub struct TxSig {
    pub fs: f64,
    pub first: f64,
    pub len: f64,
    pub period: f64,
    pub fin: f64,
    pub step: f64,
    pub tau: f64,
    pub drift: f64,
    pub cnr: f64,
}

impl TxSig {
    pub fn make(self, seed: u64) -> Box<dyn Generator> {
        let mut m = FmMod::default();
        let mut n = 0u64;
        let mut r = Rng::new(seed);
        let sigma = (0.5 * 10f64.powf(-self.cnr / 10.0)).sqrt();
        Box::new(FnGen {
            id: ID,
            f: move || {
                let t = n as f64 / self.fs;
                n += 1;
                let noise = r.cnoise(sigma);
                if t < self.first {
                    return noise;
                }
                let tt = (t - self.first) % self.period;
                if tt >= self.len {
                    return noise;
                }
                let f = self.fin + self.step * (-tt / self.tau).exp() + self.drift * tt;
                m.step(f, self.fs) + noise
            },
        })
    }
}

pub fn generator() -> Box<dyn Generator> {
    TxSig {
        fs: RATE,
        first: 3.5,
        len: 4.0,
        period: 6.0,
        fin: 120.0,
        step: 300.0,
        tau: 0.3,
        drift: 2.0,
        cnr: 30.0,
    }
    .make(1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    #[test]
    fn warm_up_step_settle_drift() {
        let sig = TxSig {
            fs: RATE,
            first: 4.0,
            len: 5.0,
            period: 8.0,
            fin: -250.0,
            step: 400.0,
            tau: 0.4,
            drift: 3.0,
            cnr: 25.0,
        };
        let mut g = sig.make(1);
        let mut rx = receiver();
        rx.set_tuning(146.52e6, 0.0);
        let o = run_gen(rx.as_mut(), g.as_mut(), (RATE * 20.0) as usize, 4096);
        let ev = events(&o);
        assert_eq!(ev.len(), 2, "{ev:?}");
        let start = fact_num(&o, "frequency at the start");
        let fin = fact_num(&o, "frequency at the end");
        // at 0.125 s: -250 + 400 e^(-0.31) + 0.4 = +43; at 4.8 s: -250 + 14.4 = -236
        assert!((start - 43.0).abs() < 30.0, "{start}");
        assert!((fin + 236.0).abs() < 10.0, "{fin}");
        let st = fact_num(&o, "settling time");
        // within 10 % of a 280 Hz step of the drifting final value: about 1.6 s with the drift
        assert!(st > 0.6 && st < 3.0, "{st}");
        let dr = fact_num(&o, "drift (second half)");
        assert!((dr - 3.0).abs() < 1.0, "{dr}");
        assert!(fact(&o, "mean offset").contains("ppm of 146.5200 MHz"));
    }

    #[test]
    fn short_and_none() {
        let mut g = TxSig {
            fs: RATE,
            first: 4.0,
            len: 0.6,
            period: 3.0,
            fin: 0.0,
            step: 0.0,
            tau: 1.0,
            drift: 0.0,
            cnr: 25.0,
        }
        .make(2);
        let o = run_gen(
            receiver().as_mut(),
            g.as_mut(),
            (RATE * 12.0) as usize,
            4096,
        );
        assert!(o.text.is_empty(), "{:?}", o.text);
        assert!(
            status_text(&o).contains("none of 1 s or more"),
            "{}",
            status_text(&o)
        );
        let mut r = Rng::new(3);
        let mut g = FnGen {
            id: ID,
            f: move || r.cnoise(0.1),
        };
        let o = run_gen(receiver().as_mut(), &mut g, (RATE * 10.0) as usize, 4096);
        assert!(o.text.is_empty());
    }

    #[test]
    fn blocks_and_robust() {
        let mut g = TxSig {
            fs: RATE,
            first: 3.5,
            len: 2.0,
            period: 10.0,
            fin: 50.0,
            step: 100.0,
            tau: 0.2,
            drift: 0.0,
            cnr: 25.0,
        }
        .make(4);
        let x = gen_samples(g.as_mut(), (RATE * 6.5) as usize);
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        let c = run(receiver().as_mut(), &x, 4096);
        assert_eq!(a.text.len(), 1);
        assert_eq!(events(&a), events(&b));
        assert_eq!(events(&a), events(&c));
        robustness(receiver(), RATE);
    }
}
