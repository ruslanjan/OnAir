// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Noise figure (Y-factor) meter (port of `core/src/x40/x40_yfactor.cpp` and `core/include/dect2/x40/enr_table.h`): switch
//! a noise source on and off in front of the receiver and read the step. The power of the middle 200 kHz is taken every
//! 25 ms; 0.25 s windows of those make plateaus (windows within 0.15 dB of each other); two plateaus of two windows or more
//! that differ by 0.3 dB or more are a hot and a cold state. Y = P_hot / P_cold; NF = ENR - 10 log10(Y - 1), listed for
//! ENR 5, 6.5, 15 and 25 dB and for the user's own source (the setting "enr": one value in dB or "MHz:dB" pairs, linear
//! between them, at the tuned frequency). The average of the last four steps is shown with its spread.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Param, ParamKind, Receiver};

pub const ID: ModeId = ModeId("yfactor");
pub const RATE: f64 = 250_000.0;

const WORK: f64 = 250_000.0;
const CUT: f64 = 100_000.0;
const BLOCK_SEC: f64 = 0.025;
const WIN_SEC: f64 = 0.25;
const AGREE_DB: f64 = 0.15;
const STEP_DB: f64 = 0.3;
const ENR: [f64; 4] = [5.0, 6.5, 15.0, 25.0];

/// ENR (dB) at `mhz` from (MHz, dB) points: linear between them, flat beyond the ends; NaN for none.
pub fn enr_at(pts: &[(f64, f64)], mhz: f64) -> f64 {
    let mut p = pts.to_vec();
    if p.is_empty() {
        return f64::NAN;
    }
    p.sort_by(|a, b| a.0.total_cmp(&b.0));
    if mhz <= p[0].0 {
        return p[0].1;
    }
    let last = p[p.len() - 1];
    if mhz >= last.0 {
        return last.1;
    }
    for w in p.windows(2) {
        let (a, b) = (w[0], w[1]);
        if mhz > b.0 {
            continue;
        }
        let span = b.0 - a.0;
        return if span <= 0.0 {
            b.1
        } else {
            a.1 + (b.1 - a.1) * (mhz - a.0) / span
        };
    }
    last.1
}

/// NF = ENR - 10 log10(Y - 1), Y linear; NaN when Y <= 1.
pub fn nf_from_y(enr_db: f64, y: f64) -> f64 {
    let v = y - 1.0;
    if !(v > 0.0) {
        return f64::NAN;
    }
    enr_db - 10.0 * v.log10()
}

/// "15" or "144:5.2, 433:5.4" (MHz:dB pairs, comma separated); items that do not read are skipped.
pub fn parse_enr_points(s: &str) -> Vec<(f64, f64)> {
    let num = |t: &str| t.trim().parse::<f64>().ok().filter(|v| v.is_finite());
    s.split(',')
        .filter_map(|item| match item.split_once(':') {
            None => num(item).map(|e| (0.0, e)),
            Some((m, e)) => match (num(m), num(e)) {
                (Some(m), Some(e)) if m >= 0.0 => Some((m, e)),
                _ => None,
            },
        })
        .collect()
}

fn nf_str(enr: f64, y: f64) -> String {
    let nf = nf_from_y(enr, y);
    if nf.is_nan() {
        "-".into()
    } else if nf < 0.0 {
        format!("{nf:.2} dB (negative: the source's ENR is lower than this step implies)")
    } else {
        format!("{nf:.2} dB")
    }
}

#[derive(Clone, Copy, Default)]
struct Plat {
    db: f64,
    n: u32,
}

#[derive(Default)]
pub struct YFactorDec {
    dec: Decimator,
    rate: f64,
    block_n: usize,
    win_blocks: usize,
    acc: f64,
    n_acc: usize,
    skip: usize,
    blk: Vec<f64>,
    steps: Vec<f64>,
    plats: Vec<Plat>,
    cur: Plat,
    have_cur: bool,
    have: bool,
    n_steps: u32,
    enr_text: String,
    enr_pts: Vec<(f64, f64)>,
    centre: f64,
}

impl YFactorDec {
    pub fn new() -> Self {
        Self::default()
    }

    fn block(&mut self, db: f64, out: &mut Sink) {
        self.blk.push(db);
        if self.blk.len() < self.win_blocks {
            return;
        }
        let m = self.blk.iter().sum::<f64>() / self.blk.len() as f64;
        self.blk.clear();
        self.have = true;
        if !self.have_cur {
            self.cur = Plat { db: m, n: 1 };
            self.have_cur = true;
            return;
        }
        if (m - self.cur.db).abs() <= AGREE_DB {
            self.cur.db = (self.cur.db * self.cur.n as f64 + m) / (self.cur.n + 1) as f64;
            self.cur.n += 1;
            return;
        }
        // a different level: the plateau that ended counts if it lasted at least 2 windows
        if self.cur.n >= 2 {
            if let Some(last) = self.plats.last().copied() {
                let y = (self.cur.db - last.db).abs();
                if y >= STEP_DB {
                    self.steps.push(y);
                    if self.steps.len() > 4 {
                        self.steps.remove(0);
                    }
                    self.n_steps += 1;
                    out.good(y as f32, 0.0);
                    out.row(
                        "Step",
                        format!("{y:.2} dB"),
                        format!(
                            "{}: from {:.2} to {:.2} dB (relative power), Y = {:.3}",
                            if self.cur.db > last.db {
                                "source on"
                            } else {
                                "source off"
                            },
                            last.db,
                            self.cur.db,
                            10f64.powf(y / 10.0)
                        ),
                        self.cur.db as f32,
                    );
                }
            }
            if self
                .plats
                .last()
                .is_none_or(|l| (self.cur.db - l.db).abs() >= AGREE_DB)
            {
                self.plats.push(self.cur);
            }
            if self.plats.len() > 8 {
                self.plats.remove(0);
            }
        }
        self.cur = Plat { db: m, n: 1 };
    }
}

impl Decoder for YFactorDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.block_n = ((BLOCK_SEC * self.rate) as usize).max(16);
        self.win_blocks = ((WIN_SEC / BLOCK_SEC).round() as usize).max(2);
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.acc = 0.0;
        self.n_acc = 0;
        self.blk.clear();
        self.plats.clear();
        self.steps.clear();
        self.skip = (0.1 * self.rate) as usize;
        self.have = false;
        self.n_steps = 0;
        self.cur = Plat::default();
        self.have_cur = false;
    }
    fn set_center_hz(&mut self, hz: f64) {
        self.centre = hz;
    }
    fn params(&self) -> Vec<Param> {
        vec![Param::new(
            "enr",
            "Noise source ENR (dB, or MHz:dB pairs)",
            &self.enr_text,
            ParamKind::Text,
        )]
    }
    fn set_param(&mut self, key: &str, value: &str) -> rusty_air_sdr_core::Result<()> {
        if key != "enr" {
            return Err(rusty_air_sdr_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            )));
        }
        let pts = parse_enr_points(value);
        if pts.is_empty() && !value.trim().is_empty() {
            return Err(rusty_air_sdr_core::Error::Unsupported(format!(
                "ENR \"{value}\" does not read: give dB or MHz:dB pairs"
            )));
        }
        self.enr_text = value.trim().to_owned();
        self.enr_pts = pts;
        Ok(())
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
            if self.n_acc >= self.block_n {
                let db = 10.0 * (self.acc / self.n_acc as f64).max(1e-20).log10();
                self.acc = 0.0;
                self.n_acc = 0;
                self.block(db, out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        t.fact(
            "power now",
            format!(
                "{:.2} dB (relative, the middle 200 kHz)",
                if self.have_cur { self.cur.db } else { 0.0 }
            ),
        );
        if self.steps.is_empty() {
            t.headline =
                "no hot / cold step yet: switch the noise source on and off (a step of 0.3 dB or more)".into();
            return;
        }
        let n = self.steps.len() as f64;
        let m = self.steps.iter().sum::<f64>() / n;
        let sd = if self.steps.len() > 1 {
            (self.steps.iter().map(|v| (v - m).powi(2)).sum::<f64>() / (n - 1.0)).sqrt()
        } else {
            0.0
        };
        let y = 10f64.powf(m / 10.0);
        t.headline = format!(
            "Y = {:.2} dB ({:.3}), {} steps seen; NF for ENR 15 dB: {}",
            m,
            y,
            self.n_steps,
            nf_str(15.0, y)
        );
        t.fact(
            "Y-factor",
            format!(
                "{:.3} dB (linear {:.4}), spread {:.3} dB over the last {} steps",
                m,
                y,
                sd,
                self.steps.len()
            ),
        );
        for e in ENR {
            t.fact(
                &format!("noise figure if the source is ENR {e:.1} dB"),
                nf_str(e, y),
            );
        }
        if !self.enr_pts.is_empty() {
            let mhz = self.centre / 1e6;
            let enr = enr_at(&self.enr_pts, mhz);
            t.fact(
                &format!("noise figure for your source (ENR {enr:.2} dB at {mhz:.3} MHz)"),
                nf_str(enr, y),
            );
        }
        t.fact("steps", format!("{} seen", self.n_steps));
    }
}

pub fn receiver_at(fs: f64) -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        fs,
        Box::new(YFactorDec::new()),
    ))
}

pub fn receiver() -> Box<dyn Receiver> {
    receiver_at(RATE)
}

/// White noise of power 1 (cold) and `y_db` dB more (hot), switching every `half` s (cold first).
pub fn yfactor_gen(fs: f64, y_db: f64, half: f64, seed: u64) -> Box<dyn Generator> {
    let mut r = Rng::new(seed);
    let mut n = 0u64;
    let (c, h) = ((0.5f64).sqrt(), (0.5 * 10f64.powf(y_db / 10.0)).sqrt());
    Box::new(FnGen {
        id: ID,
        f: move || {
            let t = n as f64 / fs;
            n += 1;
            r.cnoise(if ((t / half) as u64).is_multiple_of(2) {
                c
            } else {
                h
            })
        },
    })
}

pub fn generator() -> Box<dyn Generator> {
    yfactor_gen(RATE, 5.0, 2.0, 1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    #[test]
    fn steps_y_and_nf() {
        let mut rx = receiver();
        rx.set_param("enr", "100:14, 200:16").unwrap();
        rx.set_tuning(150e6, 0.0);
        assert!(rx.set_param("enr", "x:y").is_err());
        let mut g = yfactor_gen(RATE, 6.0, 1.5, 1);
        let o = run_gen(rx.as_mut(), g.as_mut(), (RATE * 10.0) as usize, 4096);
        let ev = events(&o);
        assert!(ev.len() >= 4 && ev.len() <= 6, "{ev:?}");
        assert!(
            ev.iter().any(|e| e.contains("source on"))
                && ev.iter().any(|e| e.contains("source off"))
        );
        let y = fact_num(&o, "Y-factor");
        assert!((y - 6.0).abs() < 0.08, "{y}");
        // ENR 15: 15 - 10 log10(3.98 - 1) = 10.26 dB
        let nf = fact_num(&o, "noise figure if the source is ENR 15.0 dB");
        assert!((nf - 10.26).abs() < 0.1, "{nf}");
        let own = fact(
            &o,
            "noise figure for your source (ENR 15.00 dB at 150.000 MHz)",
        );
        assert!(own.starts_with("10.2") || own.starts_with("10.3"), "{own}");
    }

    #[test]
    fn steady_noise_and_helpers() {
        let mut r = Rng::new(3);
        let mut g = FnGen {
            id: ID,
            f: move || r.cnoise(0.3),
        };
        let o = run_gen(receiver().as_mut(), &mut g, (RATE * 10.0) as usize, 4096);
        assert!(o.text.is_empty(), "{:?}", o.text);
        assert!(status_text(&o).starts_with("no hot / cold step"));
        assert_eq!(parse_enr_points("15"), vec![(0.0, 15.0)]);
        assert_eq!(
            parse_enr_points(" 144:5.2, bad, 433:5.4"),
            vec![(144.0, 5.2), (433.0, 5.4)]
        );
        assert!((enr_at(&[(433.0, 5.4), (144.0, 5.2)], 288.5) - 5.3).abs() < 1e-9);
        assert_eq!(enr_at(&[(144.0, 5.2)], 10.0), 5.2);
        assert!(nf_from_y(15.0, 1.0).is_nan());
    }

    #[test]
    fn blocks_and_robust() {
        let mut g = yfactor_gen(RATE, 3.0, 1.0, 4);
        let x = gen_samples(g.as_mut(), (RATE * 4.2) as usize);
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        let c = run(receiver().as_mut(), &x, 4096);
        assert!(!a.text.is_empty());
        assert_eq!(events(&a), events(&b));
        assert_eq!(events(&a), events(&c));
        robustness(receiver(), RATE);
        // a 2 Msps input is decimated to the same 250 ksps
        let mut g = yfactor_gen(2e6, 4.0, 1.0, 5);
        let o = run_gen(
            receiver_at(2e6).as_mut(),
            g.as_mut(),
            (2e6 * 5.0) as usize,
            65536,
        );
        assert!(
            (fact_num(&o, "Y-factor") - 4.0).abs() < 0.1,
            "{}",
            fact(&o, "Y-factor")
        );
    }
}
