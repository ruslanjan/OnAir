// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Persistent carrier ("birdie") finder (port of `core/src/x40/x40_birdie.cpp`): the same peak tracks as the intermod finder
//! (0.5 s snapshots, peaks 10 dB over the noise). A track is listed when it was there in 90 % of the last minute (and 10 s
//! at least): frequency, level and its steadiness, drift in Hz per minute (straight-line fit), scatter, and bare carrier
//! (75 % of the power within +-8 bins lies within +-2 bins) or modulated. A new carrier, a returning one and a vanished one
//! (missing three evaluations in a row) are logged.

use crate::common::*;
use crate::tracks::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("birdie");
pub const RATE: f64 = 2_000_000.0;

const SNAP_SEC: f64 = 0.5;
const THR_DB: f64 = 10.0;
const MIN_SNAPS: i64 = 20;
const WINDOW: usize = 120;
const EVERY: i64 = 4;
const MAX_REPS: usize = 500;

#[derive(Clone, Copy)]
struct Rep {
    hz: f64,
    active: bool,
    missing: u32,
}

#[derive(Clone, Copy, Default)]
struct Item {
    hz: f64,
    level: f64,
    sd_level: f64,
    drift_min: f64,
    jitter: f64,
    narrow: f64,
    seen: usize,
    of: usize,
}

#[derive(Default)]
pub struct BirdieDec {
    tr: PeakTracker,
    reps: Vec<Rep>,
    items: Vec<Item>,
    centre: f64,
}

impl BirdieDec {
    pub fn new() -> Self {
        Self::default()
    }

    fn f(&self, hz: f64) -> String {
        freq_str(self.centre, hz, 6, 2)
    }

    fn kind(x: &Item) -> &'static str {
        if x.narrow >= 0.75 {
            "bare carrier"
        } else {
            "modulated or wide"
        }
    }

    fn evaluate(&mut self, snap: i64, out: &mut Sink) {
        let mut items = Vec::new();
        for t in self.tr.tracks() {
            let n = t.lv.len().min(WINDOW);
            if (n as i64) < MIN_SNAPS || t.last_seen < snap - 2 {
                continue;
            }
            let (mut seen, mut sl, mut sll) = (0usize, 0.0f64, 0.0f64);
            let mut xy = Vec::new();
            for i in t.lv.len() - n..t.lv.len() {
                let (v, q) = (t.lv[i], t.fq[i]);
                if v.is_nan() {
                    continue;
                }
                seen += 1;
                sl += v as f64;
                sll += (v as f64).powi(2);
                xy.push((i as f64 * SNAP_SEC, q as f64));
            }
            if (seen as f64) < (0.9 * n as f64).floor() || seen == 0 {
                continue;
            }
            let level = sl / seen as f64;
            let m = xy.len() as f64;
            let (sx, sy) = (
                xy.iter().map(|p| p.0).sum::<f64>(),
                xy.iter().map(|p| p.1).sum::<f64>(),
            );
            let sxx: f64 = xy.iter().map(|p| p.0 * p.0).sum();
            let sxy: f64 = xy.iter().map(|p| p.0 * p.1).sum();
            let den = m * sxx - sx * sx;
            let slope = if den > 0.0 {
                (m * sxy - sx * sy) / den
            } else {
                0.0
            };
            let rs: f64 = xy
                .iter()
                .map(|p| (p.1 - (sy / m + slope * (p.0 - sx / m))).powi(2))
                .sum();
            items.push(Item {
                hz: t.hz,
                level,
                sd_level: (sll / seen as f64 - level * level).max(0.0).sqrt(),
                drift_min: slope * 60.0,
                jitter: (rs / m).sqrt(),
                narrow: t.narrow as f64,
                seen,
                of: n,
            });
        }
        items.sort_by(|a, b| b.level.total_cmp(&a.level));
        let tol = 3.0 * self.tr.bin_hz();
        for x in &items {
            let mut known = false;
            for i in 0..self.reps.len() {
                if (self.reps[i].hz - x.hz).abs() < tol {
                    known = true;
                    self.reps[i].hz = x.hz;
                    self.reps[i].missing = 0;
                    if !self.reps[i].active {
                        self.reps[i].active = true;
                        out.row_at("Carrier", self.f(x.hz), "returned", x.level as f32, x.hz);
                    }
                }
            }
            if !known && self.reps.len() < MAX_REPS {
                self.reps.push(Rep {
                    hz: x.hz,
                    active: true,
                    missing: 0,
                });
                out.row_at(
                    "Carrier",
                    self.f(x.hz),
                    format!(
                        "{:.0} dB over the noise, {}, drift {:+.1} Hz/min, scatter {:.1} Hz",
                        x.level,
                        Self::kind(x),
                        x.drift_min,
                        x.jitter
                    ),
                    x.level as f32,
                    x.hz,
                );
            }
        }
        for i in 0..self.reps.len() {
            let r = self.reps[i];
            let there = items.iter().any(|x| (r.hz - x.hz).abs() < tol);
            if !there && r.active {
                self.reps[i].missing += 1;
                if self.reps[i].missing >= 3 {
                    self.reps[i].active = false;
                    out.row_at("Gone", self.f(r.hz), "no longer there", -120.0, r.hz);
                }
            }
        }
        self.items = items;
        if let Some(x) = self.items.first() {
            out.good(x.level as f32, 0.0);
        } else {
            out.energy();
        }
    }
}

impl Decoder for BirdieDec {
    fn configure(&mut self, fs: f64) -> bool {
        self.tr.configure(fs, SNAP_SEC, THR_DB)
    }
    fn reset(&mut self) {
        self.tr.reset();
        self.reps.clear();
        self.items.clear();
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
        t.headline = match self.items.first() {
            None => "no persistent narrow carriers".into(),
            Some(x) => format!(
                "{} persistent carriers; strongest {} at {:.0} dB over the noise",
                self.items.len(),
                self.f(x.hz),
                x.level
            ),
        };
        for (i, x) in self.items.iter().take(10).enumerate() {
            t.fact(
                &format!("carrier {}", i + 1),
                format!(
                    "{}, {:.0} dB over the noise (+-{:.1} dB), {}, drift {:+.1} Hz/min, scatter {:.1} Hz, present {} of {} snapshots",
                    self.f(x.hz),
                    x.level,
                    x.sd_level,
                    Self::kind(x),
                    x.drift_min,
                    x.jitter,
                    x.seen,
                    x.of
                ),
            );
        }
        t.fact(
            "snapshots",
            format!(
                "{} of {:.1} s, bins of {:.1} Hz",
                self.tr.snapshots(),
                SNAP_SEC,
                self.tr.bin_hz()
            ),
        );
    }
}

pub fn receiver_at(fs: f64) -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        fs,
        Box::new(BirdieDec::new()),
    ))
}

pub fn receiver() -> Box<dyn Receiver> {
    receiver_at(RATE)
}

/// A carrier of a birdie test signal: `hz` drifting `drift` Hz/min, `db` over the noise of a 16384-point bin, FM with a
/// 20 Hz tone of `fm_dev` Hz (0: bare), present from `on` s to `off` s.
#[derive(Clone, Copy)]
pub struct Bird {
    pub hz: f64,
    pub drift: f64,
    pub db: f64,
    pub fm_dev: f64,
    pub on: f64,
    pub off: f64,
}

pub fn birdie_gen(fs: f64, birds: Vec<Bird>, seed: u64) -> Box<dyn Generator> {
    let mut r = Rng::new(seed);
    let bin_p = 1.5 / FFT as f64;
    let tau = std::f64::consts::TAU;
    let mut ph = vec![0.0f64; birds.len()];
    let mut n = 0u64;
    Box::new(FnGen {
        id: ID,
        f: move || {
            let t = n as f64 / fs;
            n += 1;
            let mut v = r.cnoise(0.5f64.sqrt());
            for (i, b) in birds.iter().enumerate() {
                if t < b.on || t >= b.off {
                    continue;
                }
                let f = b.hz + b.drift * t / 60.0 + b.fm_dev * (tau * 20.0 * t).sin();
                ph[i] = wrap_pi(ph[i] + tau * f / fs);
                let a = (10f64.powf(b.db / 10.0) * bin_p).sqrt() as f32;
                v += C32::new(a * ph[i].cos() as f32, a * ph[i].sin() as f32);
            }
            v * 0.01
        },
    })
}

pub fn generator() -> Box<dyn Generator> {
    birdie_gen(
        RATE,
        vec![
            Bird {
                hz: 123_456.0,
                drift: 20.0,
                db: 25.0,
                fm_dev: 0.0,
                on: 0.0,
                off: 1e9,
            },
            Bird {
                hz: -432_100.0,
                drift: 0.0,
                db: 30.0,
                fm_dev: 20.0,
                on: 0.0,
                off: 1e9,
            },
        ],
        1,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    const FS: f64 = 100_000.0;

    #[test]
    fn carriers_drift_kind_and_gone() {
        let mut rx = receiver_at(FS);
        rx.set_tuning(145e6, 0.0);
        let birds = vec![
            Bird {
                hz: 12_345.0,
                drift: 30.0,
                db: 25.0,
                fm_dev: 0.0,
                on: 0.0,
                off: 1e9,
            },
            // FM with a 20 Hz tone, 20 Hz deviation: wider than +-2 bins of 6.1 Hz
            Bird {
                hz: -20_000.0,
                drift: 0.0,
                db: 35.0,
                fm_dev: 20.0,
                on: 0.0,
                off: 1e9,
            },
            Bird {
                hz: 31_000.0,
                drift: 0.0,
                db: 20.0,
                fm_dev: 0.0,
                on: 0.0,
                off: 18.0,
            },
        ];
        let mut g = birdie_gen(FS, birds, 1);
        let o = run_gen(rx.as_mut(), g.as_mut(), (FS * 34.0) as usize, 16384);
        let ev = events(&o);
        let a = ev
            .iter()
            .find(|e| e.starts_with("Carrier 145.0123"))
            .cloned()
            .unwrap_or_default();
        assert!(a.contains("bare carrier"), "{ev:?}");
        let drift: f64 = a
            .split("drift ")
            .nth(1)
            .unwrap()
            .split(' ')
            .next()
            .unwrap()
            .parse()
            .unwrap();
        assert!((drift - 30.0).abs() < 5.0, "{a}");
        let b = ev
            .iter()
            .find(|e| e.starts_with("Carrier 144.98"))
            .cloned()
            .unwrap_or_default();
        assert!(b.contains("modulated or wide"), "{ev:?}");
        assert!(
            ev.iter().any(|e| e.starts_with("Carrier 145.031")),
            "{ev:?}"
        );
        assert!(ev.iter().any(|e| e.starts_with("Gone 145.031")), "{ev:?}");
        assert_eq!(ev.len(), 4, "{ev:?}");
        // the frequency to a few Hz
        let c1 = fact(&o, "carrier 2");
        assert!(c1.starts_with("145.01"), "{c1}");
    }

    #[test]
    fn noise_has_no_birdies() {
        let mut r = Rng::new(4);
        let mut g = FnGen {
            id: ID,
            f: move || r.cnoise(0.01),
        };
        let o = run_gen(
            receiver_at(FS).as_mut(),
            &mut g,
            (FS * 14.0) as usize,
            16384,
        );
        assert!(o.text.is_empty(), "{:?}", o.text);
        assert_eq!(status_text(&o), "no persistent narrow carriers");
    }

    #[test]
    fn blocks_and_robust() {
        let fs = 50_000.0;
        let mut g = birdie_gen(
            fs,
            vec![Bird {
                hz: 5_000.0,
                drift: 0.0,
                db: 25.0,
                fm_dev: 0.0,
                on: 0.0,
                off: 1e9,
            }],
            3,
        );
        let x = gen_samples(g.as_mut(), (fs * 16.0) as usize);
        let a = run(receiver_at(fs).as_mut(), &x, 1);
        let b = run(receiver_at(fs).as_mut(), &x, 37);
        let c = run(receiver_at(fs).as_mut(), &x, 4096);
        assert_eq!(a.text.len(), 1);
        assert_eq!(events(&a), events(&b));
        assert_eq!(events(&a), events(&c));
        robustness(receiver(), RATE);
    }
}
