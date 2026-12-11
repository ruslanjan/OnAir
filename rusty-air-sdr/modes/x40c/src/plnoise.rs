// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Power-line and impulse noise locator (port of `core/src/x40/x40_plnoise.cpp`): impulses are peaks of the envelope (about
//! 50 ksps) over a robust level + 6.5 spreads of the noise; the spacings between impulses of the last 10 s (up to 60 ms) are
//! searched for a repetition: near twice the mains (100 / 120 Hz) is a power-line fault, near the mains (50 / 60 Hz) a
//! half-wave one, any other steady rate a switching supply or a clock; impulses without a rate are static or lightning.
//! A pattern is logged once it holds for two reports (2 s apart) and as gone after three without it.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::collections::VecDeque;

pub const ID: ModeId = ModeId("plnoise");
pub const RATE: f64 = 250_000.0;

const WORK: f64 = 48_000.0;
const CUT: f64 = 10_000.0;
const REPORT_SEC: f64 = 2.0;
const WINDOW_SEC: f64 = 10.0;
const SIGMAS: f32 = 6.5;
const MAX_LAG: f64 = 0.060;
const BIN: f64 = 0.0001;
const MAX_IMP: usize = 20_000;

#[derive(Default)]
pub struct PlDec {
    dec: Decimator,
    rate: f64,
    n: u64,
    warm: u64,
    mean: f32,
    var: f32,
    init: bool,
    inside: bool,
    pk: f32,
    pk_t: f64,
    imp: VecDeque<(f64, f32)>,
    next_report: f64,
    have_rep: bool,
    pattern: bool,
    f_hz: f32,
    cls: String,
    cnt: u32,
    cand: bool,
    cand_f: f64,
    lost: u32,
    rate10: f32,
    med_db: f32,
    spread_db: f32,
    n_peaks: u64,
    strength: f32,
}

impl PlDec {
    pub fn new() -> Self {
        Self::default()
    }

    fn step(&mut self, e: f32, out: &mut Sink) {
        self.n += 1;
        let t = self.n as f64 / self.rate;
        if !self.init {
            self.init = true;
            self.mean = e;
            self.var = 0.0;
            return;
        }
        if t < 0.2 {
            // filter start-up
            self.mean = e;
            self.var = 0.0;
            return;
        }
        if self.warm < (0.3 * self.rate) as u64 {
            // learn the noise first
            self.warm += 1;
            let a0 = 1.0 / self.warm as f32;
            let d0 = e - self.mean;
            self.mean += a0 * d0;
            self.var += a0 * (d0 * d0 - self.var);
            return;
        }
        let thr = self.mean + SIGMAS * self.var.max(0.0).sqrt() + 1e-12;
        if e > thr {
            if !self.inside {
                self.inside = true;
                self.pk_t = t;
                self.pk = e;
            } else if e > self.pk {
                self.pk = e;
                self.pk_t = t;
            }
            return;
        }
        if self.inside {
            // the impulse ended
            self.inside = false;
            self.n_peaks += 1;
            let db = 20.0 * (self.pk.max(1e-12) / self.mean.max(1e-12)).log10();
            self.imp.push_back((self.pk_t, db));
            if self.imp.len() > MAX_IMP {
                self.imp.pop_front();
            }
            out.energy();
        }
        self.warm += 1;
        // noise level and spread, about 0.5 s (faster while it is first learned)
        let a = (1.0 / (0.5 * self.rate) as f32).max(1.0 / self.warm as f32);
        let d = e - self.mean;
        self.mean += a * d;
        self.var += a * (d * d - self.var);
        while self.imp.front().is_some_and(|i| i.0 < t - WINDOW_SEC) {
            self.imp.pop_front();
        }
        if t >= self.next_report {
            self.next_report = t + REPORT_SEC;
            self.report(t, out);
        }
    }

    fn report(&mut self, t: f64, out: &mut Sink) {
        self.have_rep = true;
        let span = WINDOW_SEC.min(t - 0.2);
        let n = self.imp.len();
        self.rate10 = (n as f64 / span) as f32;
        let mut lv: Vec<f32> = self.imp.iter().map(|i| i.1).collect();
        self.med_db = 0.0;
        self.spread_db = 0.0;
        if !lv.is_empty() {
            lv.sort_by(f32::total_cmp);
            self.med_db = lv[lv.len() / 2];
            self.spread_db = lv[lv.len() * 3 / 4] - lv[lv.len() / 4];
        }
        // histogram of all spacings up to 60 ms
        let (mut found, mut f, mut strength) = (false, 0.0, 0.0);
        let imp: Vec<f64> = self.imp.iter().map(|i| i.0).collect();
        if n >= 30 {
            let nb = (MAX_LAG / BIN) as usize;
            let mut h = vec![0u32; nb + 1];
            let mut pairs = 0u64;
            for i in 0..n {
                for j in i + 1..n {
                    let dt = imp[j] - imp[i];
                    if dt > MAX_LAG {
                        break;
                    }
                    if dt >= 0.0015 {
                        h[((dt / BIN) as usize).min(nb)] += 1;
                        pairs += 1;
                    }
                }
            }
            if pairs > 0 {
                // smooth over three bins, the strongest, then the smallest lag with at least 60 % of it (the fundamental)
                let mut s = vec![0.0; nb + 1];
                for i in 1..nb {
                    s[i] = (h[i - 1] as f64 + 2.0 * h[i] as f64 + h[i + 1] as f64) / 4.0;
                }
                let mean_bin = pairs as f64 / nb as f64;
                let (mut best, mut bi) = (0.0, 0usize);
                for i in 15..nb {
                    if s[i] > best {
                        best = s[i];
                        bi = i;
                    }
                }
                let mut pick = bi;
                for i in 30..bi {
                    if s[i] >= 0.6 * best && s[i] >= s[i - 1] && s[i] >= s[i + 1] {
                        pick = i;
                        break;
                    }
                }
                if best > 4.0 * mean_bin && best >= 12.0 {
                    // refine: the mean of the spacings within 4 % of the pick
                    let c = (pick as f64 + 0.5) * BIN;
                    let (mut sum, mut k) = (0.0, 0u64);
                    for i in 0..n {
                        for j in i + 1..n {
                            let dt = imp[j] - imp[i];
                            if dt > c * 1.04 {
                                break;
                            }
                            if dt > c * 0.96 {
                                sum += dt;
                                k += 1;
                            }
                        }
                    }
                    if k > 0 {
                        f = 1.0 / (sum / k as f64);
                        found = true;
                        strength = (k as f64 / n as f64).min(1.0);
                    }
                }
            }
        }
        self.strength = strength as f32;
        let near = |v: f64, c: f64| (v - c).abs() < 0.02 * c + 0.3;
        let cls = if !found {
            String::new()
        } else if near(f, 100.0) || near(f, 120.0) {
            format!(
                "power-line noise (twice the {:.0} Hz mains)",
                if f > 110.0 { 60.0 } else { 50.0 }
            )
        } else if near(f, 50.0) || near(f, 60.0) {
            format!(
                "half-wave power-line noise (the {:.0} Hz mains)",
                if f > 55.0 { 60.0 } else { 50.0 }
            )
        } else {
            "steady impulses (a switching supply or a clock)".to_owned()
        };
        // a pattern must hold for two reports before it is logged; it is lost after three without it
        if found {
            self.lost = 0;
            let same = self.pattern && near(f, self.f_hz as f64);
            if !self.pattern || !same {
                if self.cand && (f - self.cand_f).abs() < 0.02 * self.cand_f + 0.3 {
                    self.cnt += 1;
                } else {
                    self.cnt = 1;
                    self.cand_f = f;
                }
                self.cand = true;
                if self.cnt >= 2 {
                    self.pattern = true;
                    self.f_hz = f as f32;
                    self.cls = cls.clone();
                    self.cnt = 0;
                    self.cand = false;
                    out.good(self.med_db, 0.0);
                    out.row(
                        "Pattern",
                        format!("{f:.2} Hz"),
                        format!(
                            "{}: {:.1} impulses/s, {:.0} dB over the noise (median), {:.0} % of the impulses on this rate",
                            cls,
                            self.rate10,
                            self.med_db,
                            strength * 100.0
                        ),
                        self.med_db,
                    );
                }
            } else {
                self.f_hz += 0.2 * (f as f32 - self.f_hz);
                self.cls = cls;
                out.good(self.med_db, 0.0);
            }
        } else {
            self.cnt = 0;
            self.cand = false;
            if self.pattern {
                self.lost += 1;
                if self.lost >= 3 {
                    self.pattern = false;
                    out.row(
                        "Pattern",
                        "gone",
                        format!(
                            "the repetition at {:.2} Hz is no longer there ({:.1} impulses/s)",
                            self.f_hz, self.rate10
                        ),
                        self.med_db,
                    );
                }
            }
        }
    }
}

impl Decoder for PlDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        let (dec, rate) = (std::mem::take(&mut self.dec), self.rate);
        *self = PlDec {
            dec,
            rate,
            next_report: REPORT_SEC,
            ..PlDec::default()
        };
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            if let Some(a) = self.dec.push(s) {
                self.step(a.norm(), out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have_rep {
            t.headline = "waiting for data".into();
            return;
        }
        t.headline = if self.pattern {
            format!(
                "{} at {:.2} Hz, {:.1} impulses/s, {:.0} dB over the noise",
                self.cls, self.f_hz, self.rate10, self.med_db
            )
        } else if self.rate10 >= 0.5 {
            format!(
                "impulses without a repetition ({:.1} /s, {:.0} dB): static or lightning",
                self.rate10, self.med_db
            )
        } else {
            "no impulses".into()
        };
        t.fact(
            "impulse rate",
            format!("{:.1} per second (last {:.0} s)", self.rate10, WINDOW_SEC),
        );
        t.fact(
            "impulse level",
            if self.rate10 > 0.0 {
                format!(
                    "{:.1} dB over the noise (median), spread {:.1} dB",
                    self.med_db, self.spread_db
                )
            } else {
                "none".into()
            },
        );
        t.fact(
            "repetition",
            if self.pattern {
                format!(
                    "{:.2} Hz ({}), {:.0} % of the impulses fall on it",
                    self.f_hz,
                    self.cls,
                    self.strength * 100.0
                )
            } else {
                "none found".into()
            },
        );
        t.fact("impulses counted", format!("{}", self.n_peaks));
    }
}

pub fn receiver_at(fs: f64) -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Measure, fs, Box::new(PlDec::new())))
}

pub fn receiver() -> Box<dyn Receiver> {
    receiver_at(RATE)
}

/// Noise of power 1 with impulses `db` dB over it (a 20 us burst of wideband noise): every 1 / `rep` s with a jitter of
/// `jitter` s (rep 0: at random, `random_rate` per second), from `start` s to `stop` s.
pub fn pl_gen(
    fs: f64,
    rep: f64,
    jitter: f64,
    random_rate: f64,
    db: f64,
    start: f64,
    stop: f64,
    seed: u64,
) -> Box<dyn Generator> {
    let mut r = Rng::new(seed);
    let mut q = Rng::new(seed ^ 0x77);
    let mut n = 0u64;
    let len = (20e-6 * fs).ceil().max(1.0) as u64;
    let amp = 10f64.powf(db / 20.0) * 0.5f64.sqrt();
    let mut next = start;
    let mut left = 0u64;
    Box::new(FnGen {
        id: ID,
        f: move || {
            let t = n as f64 / fs;
            n += 1;
            if t >= next && t < stop {
                left = len;
                next += if rep > 0.0 {
                    1.0 / rep + jitter * (q.uniform() - 0.5) * 2.0
                } else {
                    -(q.uniform().max(1e-12)).ln() / random_rate
                };
            }
            let mut v = r.cnoise(0.5f64.sqrt());
            if left > 0 {
                left -= 1;
                v += r.cnoise(amp);
            }
            v
        },
    })
}

pub fn generator() -> Box<dyn Generator> {
    pl_gen(RATE, 100.0, 0.0002, 0.0, 25.0, 0.5, 1e9, 1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    const FS: f64 = 100_000.0;

    #[test]
    fn power_line_and_half_wave() {
        let mut g = pl_gen(FS, 100.0, 0.0002, 0.0, 20.0, 0.5, 9.0, 1);
        let o = run_gen(
            receiver_at(FS).as_mut(),
            g.as_mut(),
            (FS * 26.0) as usize,
            4096,
        );
        let ev = events(&o);
        assert!(
            ev[0].starts_with("Pattern 100.0") || ev[0].starts_with("Pattern 99.9"),
            "{ev:?}"
        );
        assert!(
            ev[0].contains("power-line noise (twice the 50 Hz mains)"),
            "{ev:?}"
        );
        assert!(ev.iter().any(|e| e.starts_with("Pattern gone")), "{ev:?}");
        assert_eq!(ev.len(), 2, "{ev:?}");
        let mut g = pl_gen(FS, 60.0, 0.0002, 0.0, 15.0, 0.5, 1e9, 2);
        let o = run_gen(
            receiver_at(FS).as_mut(),
            g.as_mut(),
            (FS * 8.0) as usize,
            4096,
        );
        assert!(
            fact(&o, "repetition").contains("half-wave power-line noise (the 60 Hz mains)"),
            "{}",
            fact(&o, "repetition")
        );
        let lvl = fact_num(&o, "impulse level");
        assert!(lvl > 10.0 && lvl < 25.0, "{lvl}");
        let mut g = pl_gen(FS, 230.0, 0.0, 0.0, 20.0, 0.5, 1e9, 3);
        let o = run_gen(
            receiver_at(FS).as_mut(),
            g.as_mut(),
            (FS * 8.0) as usize,
            4096,
        );
        assert!(
            fact(&o, "repetition").contains("switching supply"),
            "{}",
            fact(&o, "repetition")
        );
        assert!((fact_num(&o, "repetition") - 230.0).abs() < 2.0);
    }

    #[test]
    fn static_and_quiet() {
        let mut g = pl_gen(FS, 0.0, 0.0, 30.0, 20.0, 0.5, 1e9, 4);
        let o = run_gen(
            receiver_at(FS).as_mut(),
            g.as_mut(),
            (FS * 12.0) as usize,
            4096,
        );
        assert!(o.text.is_empty(), "{:?}", o.text);
        assert!(
            status_text(&o).starts_with("impulses without a repetition"),
            "{}",
            status_text(&o)
        );
        let mut g = pl_gen(FS, 0.0, 0.0, 1e-9, 20.0, 1e9, 1e9, 5);
        let o = run_gen(
            receiver_at(FS).as_mut(),
            g.as_mut(),
            (FS * 12.0) as usize,
            4096,
        );
        assert!(o.text.is_empty(), "{:?}", o.text);
        assert_eq!(status_text(&o), "no impulses");
    }

    #[test]
    fn blocks_and_robust() {
        let mut g = pl_gen(FS, 120.0, 0.0001, 0.0, 20.0, 0.5, 1e9, 6);
        let x = gen_samples(g.as_mut(), (FS * 4.5) as usize);
        let a = run(receiver_at(FS).as_mut(), &x, 1);
        let b = run(receiver_at(FS).as_mut(), &x, 37);
        let c = run(receiver_at(FS).as_mut(), &x, 4096);
        assert_eq!(a.text.len(), 1);
        assert_eq!(events(&a), events(&b));
        assert_eq!(events(&a), events(&c));
        robustness(receiver(), RATE);
    }
}
