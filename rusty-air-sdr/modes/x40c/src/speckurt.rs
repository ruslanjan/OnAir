// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Spectral kurtosis RFI finder (port of `core/src/x40/x40_speckurt.cpp`; the estimator of Nita and Gary): a 1024-point
//! Hann spectrum per frame; per bin over M = 128 frames SK = (M + 1) / (M - 1) (M S2 / S1^2 - 1), averaged over 8 blocks.
//! Gaussian noise gives 1 +- 0.06; a bin outside 1 +- 4.5 sigma is flagged: under (a steady carrier) or over (pulsed: SK is
//! about 1 / q - 1 for a strong signal on in a share q of the frames). Adjacent flagged bins make regions; a region is logged
//! once it held for three evaluations, and when it goes. The share of the band that is clean is reported.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("spec_kurt");
pub const RATE: f64 = 2_000_000.0;

const FFT: usize = 1024;
const M: usize = 128;
const BLOCKS: usize = 8;
const SIGMA: f64 = 4.5;

#[derive(Clone, Copy, Default)]
struct Region {
    lo: f64,
    hi: f64,
    sk: f64,
    over: f64,
    kind: i32,
    stable: u32,
    reported: bool,
}

#[derive(Default)]
pub struct SpecKurtDec {
    fs: f64,
    bin_hz: f64,
    win: Vec<f32>,
    buf: Vec<C32>,
    s1: Vec<f64>,
    s2: Vec<f64>,
    sk_acc: Vec<f64>,
    p_acc: Vec<f64>,
    n_fr: usize,
    n_bl: usize,
    have: bool,
    regs: Vec<Region>,
    clean: f64,
    centre: f64,
    sk_plot: Vec<(f64, f64)>,
}

fn sigma() -> f64 {
    (4.0 / M as f64 / BLOCKS as f64).sqrt()
}

impl SpecKurtDec {
    pub fn new() -> Self {
        Self::default()
    }

    fn f(&self, hz: f64) -> String {
        freq_str(self.centre, hz, 4, 1)
    }

    fn frame(&mut self, out: &mut Sink) {
        let mut a: Vec<C32> = self.buf.iter().zip(&self.win).map(|(v, w)| v * w).collect();
        fftx(&mut a);
        for k in 0..FFT {
            let p = a[k].norm_sqr() as f64;
            self.s1[k] += p;
            self.s2[k] += p * p;
        }
        self.n_fr += 1;
        if self.n_fr < M {
            return;
        }
        self.n_fr = 0;
        let m = M as f64;
        for k in 0..FFT {
            let sk = (m + 1.0) / (m - 1.0)
                * (m * self.s2[k] / (self.s1[k] * self.s1[k]).max(1e-300) - 1.0);
            self.sk_acc[k] += sk;
            self.p_acc[k] += self.s1[k] / m;
            self.s1[k] = 0.0;
            self.s2[k] = 0.0;
        }
        self.n_bl += 1;
        if self.n_bl < BLOCKS {
            return;
        }
        self.n_bl = 0;
        self.have = true;
        self.evaluate(out);
        self.sk_acc.iter_mut().for_each(|v| *v = 0.0);
        self.p_acc.iter_mut().for_each(|v| *v = 0.0);
    }

    fn evaluate(&mut self, out: &mut Sink) {
        let sk: Vec<f64> = self.sk_acc.iter().map(|v| v / BLOCKS as f64).collect();
        let pw: Vec<f64> = self.p_acc.iter().map(|v| v / BLOCKS as f64).collect();
        // the median of an average of M x BLOCKS periodograms is very nearly the mean (the C++ divided by 0.693)
        let noise_p = median_f64(&pw).max(1e-30);
        let sg = sigma();
        let (lo, hi) = (1.0 - SIGMA * sg, 1.0 + SIGMA * sg);
        let lim = (0.45 * FFT as f64) as i64;
        let idx = |j: i64| ((j + FFT as i64) % FFT as i64) as usize;
        // flag bins (the middle 90 % of the span, not the DC bins)
        let mut flag = vec![0i32; FFT];
        let (mut used, mut bad) = (0, 0);
        for j in -lim..=lim {
            if j.abs() < 3 {
                continue;
            }
            let k = idx(j);
            used += 1;
            if sk[k] > hi {
                flag[k] = 1;
                bad += 1;
            } else if sk[k] < lo {
                flag[k] = -1;
                bad += 1;
            }
        }
        self.clean = if used > 0 {
            1.0 - bad as f64 / used as f64
        } else {
            1.0
        };
        self.sk_plot = (-lim..=lim)
            .step_by(2)
            .map(|j| (j as f64 * self.bin_hz / 1000.0, sk[idx(j)].min(20.0)))
            .collect();
        let mut regs = Vec::new();
        let mut j = -lim;
        while j <= lim {
            let k = idx(j);
            if flag[k] == 0 {
                j += 1;
                continue;
            }
            let kind = flag[k];
            let (mut e, mut skm, mut pm, mut c, mut gap) = (j, 0.0, 0.0, 0, 0);
            for q in j..=lim {
                let kk = idx(q);
                if flag[kk] == kind {
                    e = q;
                    gap = 0;
                    skm += sk[kk];
                    pm += pw[kk];
                    c += 1;
                } else {
                    gap += 1;
                    if gap > 2 {
                        break;
                    }
                }
            }
            if c >= 2 {
                regs.push(Region {
                    lo: (j as f64 - 0.5) * self.bin_hz,
                    hi: (e as f64 + 0.5) * self.bin_hz,
                    sk: skm / c as f64,
                    kind,
                    over: 10.0 * (pm / c as f64 / noise_p).max(1e-9).log10(),
                    ..Region::default()
                });
            }
            j = e + 1;
        }
        regs.sort_by(|a, b| (b.sk - 1.0).abs().total_cmp(&(a.sk - 1.0).abs()));
        regs.truncate(64);
        let near = |a: &Region, b: &Region| {
            a.kind == b.kind
                && (0.5 * (a.lo + a.hi) - 0.5 * (b.lo + b.hi)).abs() < 4.0 * self.bin_hz
        };
        for r in regs.iter_mut() {
            if let Some(o) = self.regs.iter().find(|o| near(o, r)) {
                r.stable = o.stable + 1;
                r.reported = o.reported;
            }
            if r.stable >= 2 && !r.reported {
                r.reported = true;
                let duty = if r.kind > 0 && r.sk > 1.5 {
                    format!(
                        ", strong in about {:.0} % of the frames",
                        100.0 / (r.sk + 1.0)
                    )
                } else {
                    String::new()
                };
                out.row_at(
                    if r.kind > 0 { "Pulsed" } else { "Steady" },
                    self.f(0.5 * (r.lo + r.hi)),
                    format!(
                        "{} to {}: SK {:.2}{}, {:.1} dB over the noise",
                        self.f(r.lo),
                        self.f(r.hi),
                        r.sk,
                        duty,
                        r.over
                    ),
                    r.over as f32,
                    0.5 * (r.lo + r.hi),
                );
            }
        }
        for o in self.regs.iter().filter(|o| o.reported) {
            if !regs.iter().any(|r| near(o, r)) {
                out.row_at(
                    "Gone",
                    self.f(0.5 * (o.lo + o.hi)),
                    "no longer flagged",
                    0.0,
                    0.5 * (o.lo + o.hi),
                );
            }
        }
        self.regs = regs;
        if !self.regs.is_empty() {
            out.bad();
        } else {
            out.good((100.0 * self.clean) as f32, 0.0);
        }
    }
}

impl Decoder for SpecKurtDec {
    fn configure(&mut self, fs: f64) -> bool {
        if !(fs > 0.0) {
            return false;
        }
        self.fs = fs;
        self.bin_hz = fs / FFT as f64;
        self.win = hann(FFT);
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.buf.clear();
        self.s1 = vec![0.0; FFT];
        self.s2 = vec![0.0; FFT];
        self.sk_acc = vec![0.0; FFT];
        self.p_acc = vec![0.0; FFT];
        self.n_fr = 0;
        self.n_bl = 0;
        self.have = false;
        self.regs.clear();
        self.clean = 1.0;
        self.sk_plot.clear();
    }
    fn set_center_hz(&mut self, hz: f64) {
        self.centre = hz;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &v in x {
            self.buf.push(v);
            if self.buf.len() == FFT {
                self.frame(out);
                self.buf.clear();
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "collecting".into();
            return;
        }
        t.headline = format!(
            "{:.1} % of the band is Gaussian-clean; {} flagged region(s)",
            100.0 * self.clean,
            self.regs.len()
        );
        t.fact(
            "clean part of the band",
            format!(
                "{:.1} % of the bins within SK = 1 +- {:.1} standard deviations ({:.3})",
                100.0 * self.clean,
                SIGMA,
                SIGMA * sigma()
            ),
        );
        for (i, r) in self.regs.iter().take(8).enumerate() {
            t.fact(
                &format!("region {}", i + 1),
                format!(
                    "{} to {}: {}, SK {:.2}{}, {:.1} dB over the noise (mean)",
                    self.f(r.lo),
                    self.f(r.hi),
                    if r.kind > 0 {
                        "pulsed"
                    } else {
                        "steady carrier"
                    },
                    r.sk,
                    if r.kind > 0 && r.sk > 1.5 {
                        format!(
                            " (strong in about {:.0} % of the {:.2} ms frames)",
                            100.0 / (r.sk + 1.0),
                            1000.0 * FFT as f64 / self.fs
                        )
                    } else {
                        String::new()
                    },
                    r.over
                ),
            );
        }
        t.fact(
            "estimator",
            format!(
                "M = {} frames of {} points, {} blocks averaged, {:.0} ms per block",
                M,
                FFT,
                BLOCKS,
                1000.0 * (M * FFT) as f64 / self.fs
            ),
        );
        if self.sk_plot.len() > 1 {
            let mut p = Plot::new(
                "Spectral kurtosis",
                "kHz from the centre",
                "SK (1 for noise)",
            );
            p.add("", self.sk_plot.clone());
            t.plots.push(p);
        }
    }
}

pub fn receiver_at(fs: f64) -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        fs,
        Box::new(SpecKurtDec::new()),
    ))
}

pub fn receiver() -> Box<dyn Receiver> {
    receiver_at(RATE)
}

/// White noise of power 1, a steady carrier at `car_hz` (`car_db` dB over the noise of its bin; none if NaN) and a pulsed
/// carrier at `pul_hz`, `pul_db` dB over the noise of its bin while on, on for `on` s every `period` s.
pub fn sk_gen(
    fs: f64,
    car_hz: f64,
    car_db: f64,
    pul_hz: f64,
    pul_db: f64,
    on: f64,
    period: f64,
    seed: u64,
) -> Box<dyn Generator> {
    let mut r = Rng::new(seed);
    let bin_noise = 1.0 / FFT as f64 * 1.5; // noise power in a Hann bin, against the carrier's power
    let ca = if car_db.is_finite() {
        (10f64.powf(car_db / 10.0) * bin_noise).sqrt() as f32
    } else {
        0.0
    };
    let pa = if pul_db.is_finite() {
        (10f64.powf(pul_db / 10.0) * bin_noise).sqrt() as f32
    } else {
        0.0
    };
    let (mut p1, mut p2) = (0.0f64, 0.0f64);
    let mut n = 0u64;
    let tau = std::f64::consts::TAU;
    Box::new(FnGen {
        id: ID,
        f: move || {
            let t = n as f64 / fs;
            n += 1;
            p1 = wrap_pi(p1 + tau * car_hz / fs);
            p2 = wrap_pi(p2 + tau * pul_hz / fs);
            let mut v =
                r.cnoise(0.5f64.sqrt()) + C32::new(ca * p1.cos() as f32, ca * p1.sin() as f32);
            if t % period < on {
                v += C32::new(pa * p2.cos() as f32, pa * p2.sin() as f32);
            }
            v * 0.01
        },
    })
}

pub fn generator() -> Box<dyn Generator> {
    sk_gen(RATE, 300_000.0, 20.0, -500_000.0, 25.0, 0.0005, 0.005, 1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    const FS: f64 = 250_000.0;

    #[test]
    fn steady_and_pulsed() {
        // bins of 244 Hz; frames of 4.1 ms: a pulse of 4 ms every 41 ms covers about 2 frames in 10
        let mut rx = receiver_at(FS);
        rx.set_tuning(145e6, 0.0);
        let mut g = sk_gen(FS, 40_000.0, 20.0, -60_000.0, 25.0, 0.004, 0.041, 1);
        let o = run_gen(rx.as_mut(), g.as_mut(), (FS * 22.0) as usize, 8192);
        let ev = events(&o);
        let st: Vec<&String> = ev.iter().filter(|e| e.starts_with("Steady")).collect();
        let pu: Vec<&String> = ev.iter().filter(|e| e.starts_with("Pulsed")).collect();
        assert_eq!(st.len(), 1, "{ev:?}");
        assert_eq!(pu.len(), 1, "{ev:?}");
        assert!(st[0].starts_with("Steady 145.04"), "{ev:?}");
        assert!(pu[0].starts_with("Pulsed 144.94"), "{ev:?}");
        let sk: f64 = pu[0]
            .split("SK ")
            .nth(1)
            .unwrap()
            .split(',')
            .next()
            .unwrap()
            .parse()
            .unwrap();
        assert!(sk > 2.0 && sk < 9.0, "{sk}");
        assert!(ev.len() == 2, "{ev:?}");
        assert!(fact_num(&o, "clean part of the band") > 97.0);
        assert!(o.images.iter().any(|i| i.key == "spec_kurt-plot0"));
    }

    #[test]
    fn noise_is_clean() {
        let mut r = Rng::new(9);
        let mut g = FnGen {
            id: ID,
            f: move || r.cnoise(0.05),
        };
        let o = run_gen(receiver_at(FS).as_mut(), &mut g, (FS * 22.0) as usize, 8192);
        assert!(o.text.is_empty(), "{:?}", o.text);
        assert!(
            fact_num(&o, "clean part of the band") > 99.0,
            "{}",
            fact(&o, "clean part of the band")
        );
    }

    #[test]
    fn blocks_and_robust() {
        let fs = 64_000.0;
        let mut g = sk_gen(fs, 10_000.0, 20.0, f64::NAN, f64::NAN, 0.0, 1.0, 3);
        // three evaluations of a million samples each
        let x = gen_samples(g.as_mut(), 3 * 1_048_576 + 1000);
        let a = run(receiver_at(fs).as_mut(), &x, 1);
        let b = run(receiver_at(fs).as_mut(), &x, 37);
        let c = run(receiver_at(fs).as_mut(), &x, 4096);
        assert_eq!(a.text.len(), 1);
        assert_eq!(events(&a), events(&b));
        assert_eq!(events(&a), events(&c));
        robustness(receiver(), RATE);
    }
}
