// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Intermodulation finder (port of `core/src/x40/x40_intermod.cpp`) for a wide capture: the strong signals (tracks present
//! most of the time, 20 dB over the noise), the peaks at 2 f1 - f2, 2 f2 - f1 and f2 - f1, and whether such a peak follows
//! the law of a product as the signals fade (a third-order product moves 2 dB per dB of f1 and 1 dB per dB of f2: slope 1
//! against 2 L1 + L2, read from 0.25 s snapshots) or is a transmitter of its own. With steady inputs it cannot tell. A verdict
//! is logged once it held for two evaluations (2 s apart).

use crate::common::*;
use crate::tracks::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("intermod");
pub const RATE: f64 = 2_000_000.0;

const SNAP_SEC: f64 = 0.25;
const THR_DB: f64 = 10.0;
const TOL_BINS: f64 = 2.5;
const MIN_SNAPS: i64 = 16;
const EVERY: i64 = 8;

#[derive(Clone, Copy, Default)]
struct Prod {
    hz: f64,
    fa: f64,
    fb: f64,
    lv_a: f32,
    kind: u8,
    cls: i32,
    fit: Fit,
    below: f32,
    stable: u32,
    reported: i32,
}

#[derive(Default)]
pub struct IntermodDec {
    fs: f64,
    tr: PeakTracker,
    prods: Vec<Prod>,
    inputs: Vec<(f64, f32)>,
    centre: f64,
}

impl IntermodDec {
    pub fn new() -> Self {
        Self::default()
    }

    fn f(&self, hz: f64) -> String {
        freq_str(self.centre, hz, 4, 1)
    }

    fn formula(&self, p: &Prod) -> String {
        match p.kind {
            0 => format!("2 x {} - {}", self.f(p.fa), self.f(p.fb)),
            1 => format!("2 x {} - {}", self.f(p.fb), self.f(p.fa)),
            _ => format!("{} - {}", self.f(p.fb), self.f(p.fa)),
        }
    }

    fn verdict(&self, p: &Prod) -> String {
        let c = match p.cls {
            1 => "follows the intermod law",
            0 => "independent of the signals (a transmitter of its own)",
            2 => "unclear",
            _ => "the signals stayed steady, cannot tell",
        };
        format!(
            "{}, {:.0} dB below the weaker signal, {}{}",
            self.formula(p),
            p.below,
            c,
            if p.cls == 3 {
                String::new()
            } else {
                format!(" (slope {:.2}, correlation {:.2})", p.fit.slope, p.fit.corr)
            }
        )
    }

    fn evaluate(&mut self, snap: i64, out: &mut Sink) {
        let t = self.tr.tracks();
        // the inputs: the strongest tracks that were there most of the time
        let mut idx: Vec<usize> = (0..t.len())
            .filter(|&i| {
                t[i].count() as f64 >= (0.6 * (t[i].lv.len() as i64).min(snap) as f64).floor()
                    && t[i].last_seen >= snap - 3
                    && t[i].mean() > 20.0
            })
            .collect();
        idx.sort_by(|&a, &b| t[b].mean().total_cmp(&t[a].mean()));
        idx.truncate(8);
        self.inputs = idx.iter().map(|&i| (t[i].hz, t[i].mean())).collect();
        let bh = self.tr.bin_hz();
        let tol = TOL_BINS * bh;
        let lim = self.fs / 2.0 * 0.98;
        let mut found: Vec<Prod> = Vec::new();
        for &a in &idx {
            for &b in &idx {
                let (fa, fb) = (t[a].hz, t[b].hz);
                if a == b || fa >= fb {
                    continue;
                }
                for kind in 0..3u8 {
                    let fp = match kind {
                        0 => 2.0 * fa - fb,
                        1 => 2.0 * fb - fa,
                        _ => fb - fa,
                    };
                    if fp.abs() > lim || fp.abs() < 5.0 * bh {
                        continue;
                    }
                    for (q, tq) in t.iter().enumerate() {
                        if q == a
                            || q == b
                            || tq.last_seen < snap - 3
                            || tq.count() < 6
                            || (tq.hz - fp).abs() > tol
                        {
                            continue;
                        }
                        let weaker = t[a].mean().min(t[b].mean());
                        // a product is weaker than its parents
                        if tq.mean() > weaker - 3.0 {
                            continue;
                        }
                        let (wa, wb) = match kind {
                            0 => (2.0, 1.0),
                            1 => (1.0, 2.0),
                            _ => (1.0, 1.0),
                        };
                        let (ta, tb) = (&t[a], &t[b]);
                        let fit = fit_levels(
                            |k| wa * ta.at(k) + wb * tb.at(k),
                            |k| tq.at(k),
                            (snap - 200).max(0),
                            snap,
                        );
                        let p = Prod {
                            hz: tq.hz,
                            fa,
                            fb,
                            kind,
                            lv_a: weaker,
                            below: weaker - tq.mean(),
                            cls: judge(&fit),
                            fit,
                            stable: 0,
                            reported: -1,
                        };
                        // the same peak may match several pairs: keep the pair whose parents are strongest
                        if let Some(o) = found.iter_mut().find(|o| (o.hz - p.hz).abs() < 30.0) {
                            if p.below > o.below {
                                *o = p;
                            }
                        } else {
                            found.push(p);
                        }
                    }
                }
            }
        }
        found.sort_by(|x, y| x.below.total_cmp(&y.below));
        // log a verdict once it has held for two evaluations
        for i in 0..found.len() {
            let mut p = found[i];
            for o in &self.prods {
                if (o.hz - p.hz).abs() < 30.0 {
                    p.stable = if o.cls == p.cls { o.stable + 1 } else { 0 };
                    p.reported = o.reported;
                }
            }
            if p.stable >= 1 && p.reported != p.cls {
                out.row_at("Product", self.f(p.hz), self.verdict(&p), p.lv_a, p.hz);
                p.reported = p.cls;
            }
            found[i] = p;
        }
        self.prods = found;
        if self.prods.iter().any(|p| p.cls == 1) {
            out.good(0.0, 0.0);
        } else if !self.prods.is_empty() || !self.inputs.is_empty() {
            out.energy();
        }
    }
}

impl Decoder for IntermodDec {
    fn configure(&mut self, fs: f64) -> bool {
        self.fs = fs;
        self.tr.configure(fs, SNAP_SEC, THR_DB)
    }
    fn reset(&mut self) {
        self.tr.reset();
        self.prods.clear();
        self.inputs.clear();
    }
    fn set_center_hz(&mut self, hz: f64) {
        self.centre = hz;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &v in x {
            if self.tr.feed(v) {
                let s = self.tr.snapshots();
                if s >= MIN_SNAPS && (s - MIN_SNAPS) % EVERY == 0 {
                    self.evaluate(s, out);
                }
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if self.tr.snapshots() < MIN_SNAPS {
            t.headline = "collecting spectra".into();
            return;
        }
        let n_im = self.prods.iter().filter(|p| p.cls == 1).count();
        let n_ind = self.prods.iter().filter(|p| p.cls == 0).count();
        let n_un = self.prods.len() - n_im - n_ind;
        t.headline = if self.inputs.is_empty() {
            "no strong signals".into()
        } else if self.prods.is_empty() {
            format!(
                "{} strong signals, nothing at an intermodulation frequency",
                self.inputs.len()
            )
        } else {
            format!(
                "{} strong signals, {} peaks at intermodulation frequencies: {} follow the law, {} are independent, {} cannot be told",
                self.inputs.len(),
                self.prods.len(),
                n_im,
                n_ind,
                n_un
            )
        };
        for (i, s) in self.inputs.iter().take(4).enumerate() {
            t.fact(
                &format!("signal {}", i + 1),
                format!("{}, {:.0} dB over the noise", self.f(s.0), s.1),
            );
        }
        for (i, p) in self.prods.iter().take(6).enumerate() {
            t.fact(
                &format!("peak {}", i + 1),
                format!("{}: {}", self.f(p.hz), self.verdict(p)),
            );
        }
        t.fact(
            "snapshots",
            format!("{} of {:.2} s", self.tr.snapshots(), SNAP_SEC),
        );
    }
}

pub fn receiver_at(fs: f64) -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        fs,
        Box::new(IntermodDec::new()),
    ))
}

pub fn receiver() -> Box<dyn Receiver> {
    receiver_at(RATE)
}

/// A carrier for the test signals: frequency, level in dB over the noise of a 16384-point bin, and a slow fade of
/// `fade_db` dB peak with a period of `fade_sec` s.
#[derive(Clone, Copy)]
pub struct Carrier {
    pub hz: f64,
    pub db: f64,
    pub fade_db: f64,
    pub fade_sec: f64,
}

/// White noise with carriers, and optionally a third-order product of the first two at 2 f1 - f2 whose level is
/// `2 L1 + L2 + im_db` (all in dB, so it follows them).
pub fn carriers_gen(
    fs: f64,
    cs: Vec<Carrier>,
    im_db: Option<f64>,
    seed: u64,
) -> Box<dyn Generator> {
    let mut r = Rng::new(seed);
    let bin_p = 1.5 / FFT as f64;
    let mut ph = vec![0.0f64; cs.len() + 1];
    let mut n = 0u64;
    let tau = std::f64::consts::TAU;
    Box::new(FnGen {
        id: ID,
        f: move || {
            let t = n as f64 / fs;
            n += 1;
            let mut v = r.cnoise(0.5f64.sqrt());
            let mut lv = Vec::with_capacity(cs.len());
            for (i, c) in cs.iter().enumerate() {
                let l = c.db + c.fade_db * (tau * t / c.fade_sec.max(1e-3)).sin();
                lv.push(l);
                let a = (10f64.powf(l / 10.0) * bin_p).sqrt() as f32;
                ph[i] = wrap_pi(ph[i] + tau * c.hz / fs);
                v += C32::new(a * ph[i].cos() as f32, a * ph[i].sin() as f32);
            }
            if let (Some(k), true) = (im_db, cs.len() >= 2) {
                let l = 2.0 * lv[0] + lv[1] + k;
                let a = (10f64.powf(l / 10.0) * bin_p).sqrt() as f32;
                let i = cs.len();
                ph[i] = wrap_pi(ph[i] + tau * (2.0 * cs[0].hz - cs[1].hz) / fs);
                v += C32::new(a * ph[i].cos() as f32, a * ph[i].sin() as f32);
            }
            v * 0.01
        },
    })
}

pub fn generator() -> Box<dyn Generator> {
    carriers_gen(
        RATE,
        vec![
            Carrier {
                hz: 200_000.0,
                db: 50.0,
                fade_db: 4.0,
                fade_sec: 5.0,
            },
            Carrier {
                hz: 260_000.0,
                db: 48.0,
                fade_db: 3.0,
                fade_sec: 3.7,
            },
        ],
        Some(-120.0),
        1,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    const FS: f64 = 500_000.0;

    fn two(f1: f64, f2: f64, fade: f64) -> Vec<Carrier> {
        vec![
            Carrier {
                hz: f1,
                db: 50.0,
                fade_db: 4.0 * fade,
                fade_sec: 5.0,
            },
            Carrier {
                hz: f2,
                db: 48.0,
                fade_db: 3.0 * fade,
                fade_sec: 3.7,
            },
        ]
    }

    #[test]
    fn product_follows_and_independent_does_not() {
        // f1 = 60 kHz, f2 = 90 kHz: a product at 30 kHz (2 f1 - f2) about 20 dB under, an independent carrier at 120 kHz
        // (2 f2 - f1) with its own fade
        let mut cs = two(60_000.0, 90_000.0, 1.0);
        cs.push(Carrier {
            hz: 120_000.0,
            db: 28.0,
            fade_db: 3.0,
            fade_sec: 2.3,
        });
        let mut rx = receiver_at(FS);
        rx.set_tuning(145e6, 0.0);
        let mut g = carriers_gen(FS, cs, Some(-128.0), 1);
        let o = run_gen(rx.as_mut(), g.as_mut(), (FS * 16.0) as usize, 16384);
        let ev = events(&o);
        let last = |hz: &str| {
            ev.iter()
                .rev()
                .find(|e| e.starts_with(&format!("Product {hz}")))
                .cloned()
                .unwrap_or_default()
        };
        assert!(
            last("145.0300").contains("follows the intermod law"),
            "{ev:?}"
        );
        assert!(
            last("145.0300").contains("2 x 145.0600 MHz - 145.0900 MHz"),
            "{ev:?}"
        );
        assert!(last("145.1200").contains("independent"), "{ev:?}");
        assert!(fact(&o, "signal 1").starts_with("145.0600 MHz"));
    }

    #[test]
    fn steady_signals_cannot_tell() {
        let mut g = carriers_gen(FS, two(-50_000.0, 20_000.0, 0.0), Some(-130.0), 2);
        let o = run_gen(
            receiver_at(FS).as_mut(),
            g.as_mut(),
            (FS * 10.0) as usize,
            16384,
        );
        let ev = events(&o);
        assert_eq!(ev.len(), 1, "{ev:?}");
        assert!(
            ev[0].contains("+-120.0 kHz") || ev[0].contains("-120.0 kHz"),
            "{ev:?}"
        );
        assert!(ev[0].contains("cannot tell"), "{ev:?}");
        let mut r = Rng::new(5);
        let mut g = FnGen {
            id: ID,
            f: move || r.cnoise(0.01),
        };
        let o = run_gen(receiver_at(FS).as_mut(), &mut g, (FS * 6.0) as usize, 16384);
        assert!(o.text.is_empty());
        assert_eq!(status_text(&o), "no strong signals");
    }

    #[test]
    fn blocks_and_robust() {
        let fs = 100_000.0;
        let mut g = carriers_gen(fs, two(10_000.0, 25_000.0, 0.0), Some(-130.0), 3);
        let x = gen_samples(g.as_mut(), (fs * 10.0) as usize);
        let a = run(receiver_at(fs).as_mut(), &x, 1);
        let b = run(receiver_at(fs).as_mut(), &x, 37);
        let c = run(receiver_at(fs).as_mut(), &x, 4096);
        assert_eq!(a.text.len(), 1);
        assert_eq!(events(&a), events(&b));
        assert_eq!(events(&a), events(&c));
        robustness(receiver(), RATE);
    }
}
