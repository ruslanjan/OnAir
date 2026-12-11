// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Crest factor (PAPR / CCDF) meter (port of `core/src/x40/x40_papr.cpp`) for the whole captured span: the distribution
//! of the instantaneous power against its mean over the last 64 blocks of 16384 samples (about a million): crest factor,
//! and the levels exceeded 10, 1, 0.1 and 0.01 % of the time, beside Gaussian theory (3.6, 6.6, 8.4, 9.6 dB), with a
//! plain reading (constant envelope, Gaussian-like, less or more peaky than Gaussian) and the CCDF curve.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("papr");
pub const RATE: f64 = 1_000_000.0;

const BLOCK: usize = 1 << 14;
const KEEP_BLOCKS: usize = 64;
/// CCDF histogram: 0.1 dB bins from -30 to +20 dB over the mean.
const H_LO: f64 = -30.0;
const H_BINS: usize = 500;

#[derive(Clone, Copy, Default)]
struct Res {
    crest: f64,
    peak_db: f64,
    mean_db: f64,
    l10: f64,
    l1: f64,
    l01: f64,
    l001: f64,
    n: usize,
}

#[derive(Default)]
pub struct PaprDec {
    fs: f64,
    buf: Vec<f32>,
    hist: VecDeque<Vec<f32>>,
    have: bool,
    have2: bool,
    res: Res,
    t: f64,
    last_row: f64,
    n_tot: u64,
    ccdf: Vec<(f64, f64)>,
    scratch: Vec<f32>,
}

impl PaprDec {
    pub fn new() -> Self {
        Self::default()
    }

    fn block(&mut self, out: &mut Sink) {
        self.have = true;
        self.t += BLOCK as f64 / self.fs;
        let b = std::mem::take(&mut self.buf);
        self.hist.push_back(b);
        if self.hist.len() > KEEP_BLOCKS
            && let Some(old) = self.hist.pop_front()
        {
            self.buf = old;
        }
        self.buf.clear();
        self.n_tot += 1;
        // the statistics of a million samples are done every 16 blocks
        if !self.n_tot.is_multiple_of(16) && self.have2 {
            return;
        }
        self.have2 = true;
        let all = &mut self.scratch;
        all.clear();
        for b in &self.hist {
            all.extend_from_slice(b);
        }
        let n = all.len();
        let mean = all.iter().map(|&v| v as f64).sum::<f64>() / n as f64;
        let pk = all.iter().copied().fold(0f32, f32::max) as f64;
        if !(mean >= 1e-18) || !mean.is_finite() {
            return;
        }
        let mut h = vec![0u32; H_BINS];
        for &v in all.iter() {
            let db = 10.0 * (v as f64 / mean).max(1e-30).log10();
            let i = ((db - H_LO) * 10.0).floor();
            if i >= 0.0 {
                h[(i as usize).min(H_BINS - 1)] += 1;
            }
        }
        let mut q = |tail: f64| {
            let i = (((1.0 - tail) * n as f64) as usize).min(n - 1);
            10.0 * (rank_f32(all, i) as f64).max(1e-20).log10() - 10.0 * mean.log10()
        };
        let r = Res {
            mean_db: 10.0 * mean.log10(),
            peak_db: 10.0 * pk.max(1e-20).log10(),
            crest: 10.0 * pk.max(1e-20).log10() - 10.0 * mean.log10(),
            l10: q(0.1),
            l1: q(0.01),
            l01: q(0.001),
            l001: q(0.0001),
            n,
        };
        // the CCDF curve: percent of the samples over x dB, from 0 dB up to the peak
        self.ccdf.clear();
        let mut above = 0u64;
        for i in (0..H_BINS).rev() {
            above += h[i] as u64;
            let x = H_LO + i as f64 * 0.1;
            if x >= 0.0 && above > 0 && i % 2 == 0 {
                self.ccdf
                    .push((x, (100.0 * above as f64 / n as f64).log10()));
            }
        }
        self.ccdf.reverse();
        self.res = r;
        out.good(r.crest as f32, 0.0);
        if self.t - self.last_row >= 10.0 {
            self.last_row = self.t;
            out.row(
                "CCDF",
                format!("1 %: {:.1} dB", r.l1),
                format!(
                    "crest {:.1} dB; over the mean power 10 % {:.1}, 1 % {:.1}, 0.1 % {:.1}, 0.01 % {:.1} dB ({:.2} M samples)",
                    r.crest,
                    r.l10,
                    r.l1,
                    r.l01,
                    r.l001,
                    r.n as f64 / 1e6
                ),
                r.mean_db as f32,
            );
        }
    }

    fn reading(r: &Res) -> &'static str {
        if r.crest < 2.0 {
            "near constant envelope (FM, FSK, a carrier)"
        } else if r.l1 > 5.5 && r.l1 < 7.5 && r.l01 > 7.3 {
            "Gaussian-like (OFDM, multi-carrier, noise)"
        } else if r.l01 < 7.0 {
            "less peaky than Gaussian (single carrier, compressed or clipped)"
        } else {
            "peakier than Gaussian (bursty, or a carrier plus impulses)"
        }
    }
}

impl Decoder for PaprDec {
    fn configure(&mut self, fs: f64) -> bool {
        self.fs = fs;
        self.reset();
        fs > 0.0
    }
    fn reset(&mut self) {
        self.buf.clear();
        self.hist.clear();
        self.have = false;
        self.have2 = false;
        self.res = Res::default();
        self.t = 0.0;
        self.last_row = -1e9;
        self.n_tot = 0;
        self.ccdf.clear();
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &v in x {
            self.buf.push(v.norm_sqr());
            if self.buf.len() == BLOCK {
                self.block(out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "collecting".into();
            return;
        }
        let r = &self.res;
        t.headline = format!(
            "crest factor {:.1} dB, CCDF 1 %: {:.1} dB, 0.1 %: {:.1} dB over the mean power (Gaussian: 6.6 and 8.4)",
            r.crest, r.l1, r.l01
        );
        t.fact(
            "crest factor (peak over RMS)",
            format!(
                "{:.2} dB (peak {:.1} dB, mean {:.1} dB re full scale)",
                r.crest, r.peak_db, r.mean_db
            ),
        );
        t.fact(
            "CCDF 10 %",
            format!("{:.2} dB over the mean power (Gaussian 3.6)", r.l10),
        );
        t.fact("CCDF 1 %", format!("{:.2} dB (Gaussian 6.6)", r.l1));
        t.fact("CCDF 0.1 %", format!("{:.2} dB (Gaussian 8.4)", r.l01));
        t.fact(
            "CCDF 0.01 %",
            if r.n >= 1_000_000 {
                format!("{:.2} dB (Gaussian 9.6)", r.l001)
            } else {
                "needs one million samples".into()
            },
        );
        t.fact(
            "samples",
            format!(
                "{:.2} million in the last {} blocks",
                r.n as f64 / 1e6,
                self.hist.len()
            ),
        );
        t.fact("reading", Self::reading(r));
        if self.ccdf.len() >= 2 {
            let mut p = Plot::new(
                "CCDF",
                "dB over the mean power",
                "log10 percent of samples over",
            );
            p.add("signal", self.ccdf.clone());
            let g: Vec<(f64, f64)> = (0..=100)
                .map(|i| {
                    let x = i as f64 * 0.1;
                    (x, (100.0 * (-(10f64.powf(x / 10.0))).exp()).log10())
                })
                .filter(|q| q.1 > -4.5)
                .collect();
            p.add("Gaussian", g);
            t.plots.push(p);
        }
    }
}

pub fn receiver_at(fs: f64) -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Measure, fs, Box::new(PaprDec::new())))
}

pub fn receiver() -> Box<dyn Receiver> {
    receiver_at(RATE)
}

/// Test signals: 0 Gaussian noise (OFDM-like), 1 an FM tone (constant envelope) with a little noise, 2 Gaussian noise
/// clipped at 1.5 x its RMS, 3 a carrier with a strong impulse every 300 samples.
pub fn papr_gen(fs: f64, kind: u32, seed: u64) -> Box<dyn Generator> {
    let mut r = Rng::new(seed);
    let mut m = FmMod::default();
    let mut n = 0u64;
    Box::new(FnGen {
        id: ID,
        f: move || {
            let t = n as f64 / fs;
            n += 1;
            match kind {
                0 => r.cnoise(0.3),
                1 => m.step(5000.0 * (2.0 * PI * 1000.0 * t).sin(), fs) * 0.5 + r.cnoise(0.005),
                2 => {
                    let v = r.cnoise(0.3);
                    let a = v.norm();
                    let lim = 1.5 * 0.3 * 2f32.sqrt();
                    if a > lim { v * (lim / a) } else { v }
                }
                _ => {
                    let c = C32::new(0.3, 0.0) + r.cnoise(0.01);
                    if n.is_multiple_of(300) { c * 10.0 } else { c }
                }
            }
        },
    })
}

pub fn generator() -> Box<dyn Generator> {
    papr_gen(RATE, 0, 1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn run_kind(kind: u32, secs: f64) -> rusty_air_sdr_core::RxOutput {
        let mut g = papr_gen(RATE, kind, 3 + kind as u64);
        run_gen(
            receiver().as_mut(),
            g.as_mut(),
            (RATE * secs) as usize,
            65536,
        )
    }

    #[test]
    fn gaussian_and_constant_envelope() {
        let o = run_kind(0, 2.2);
        assert!(
            (fact_num(&o, "CCDF 10 %") - 3.6).abs() < 0.15,
            "{}",
            fact(&o, "CCDF 10 %")
        );
        assert!(
            (fact_num(&o, "CCDF 1 %") - 6.6).abs() < 0.15,
            "{}",
            fact(&o, "CCDF 1 %")
        );
        assert!((fact_num(&o, "CCDF 0.1 %") - 8.4).abs() < 0.2);
        assert!(
            (fact_num(&o, "CCDF 0.01 %") - 9.6).abs() < 0.4,
            "{}",
            fact(&o, "CCDF 0.01 %")
        );
        assert!(fact(&o, "reading").starts_with("Gaussian-like"));
        assert!(o.images.iter().any(|i| i.key == "papr-plot0" && i.rgba.len() == (i.width * i.height * 4) as usize));
        let o = run_kind(1, 1.2);
        assert!(fact_num(&o, "crest factor (peak over RMS)") < 1.0);
        assert!(fact(&o, "reading").starts_with("near constant envelope"));
    }

    #[test]
    fn clipped_and_impulsive() {
        let o = run_kind(2, 1.2);
        assert!(
            fact(&o, "reading").starts_with("less peaky"),
            "{}",
            fact(&o, "reading")
        );
        let o = run_kind(3, 1.2);
        assert!(
            fact(&o, "reading").starts_with("peakier"),
            "{}",
            fact(&o, "reading")
        );
        assert!(fact_num(&o, "crest factor (peak over RMS)") > 15.0);
    }

    #[test]
    fn blocks_and_robust() {
        let mut g = papr_gen(RATE, 0, 9);
        let x = gen_samples(g.as_mut(), 300_000);
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        let c = run(receiver().as_mut(), &x, 4096);
        assert_eq!(a.text.len(), 1);
        assert_eq!(events(&a), events(&b));
        assert_eq!(events(&a), events(&c));
        robustness(receiver(), RATE);
    }
}
