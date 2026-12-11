// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Beacon propagation monitor (port of `core/src/x40/x40_beacon.cpp`): one narrow beacon is followed and the path classified
//! from the level over the noise, the Doppler spread of the line (aurora smears a CW line over tens to hundreds of Hz) and
//! the slow swing of the level (sporadic-E and tropospheric fading): steady, fading, aurora-like or none. A change of class
//! is logged. A reading of the signal, not a forecast.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("beacon_prop");
pub const RATE: f64 = 24_000.0;

const N: usize = 2048;
const WORK: f64 = 2400.0;
const CUT: f64 = 1000.0;
const EVAL: usize = 5;

fn class_name(c: i32) -> &'static str {
    match c {
        1 => "steady",
        2 => "fading",
        3 => "aurora-like",
        _ => "none",
    }
}

#[derive(Default)]
pub struct BeaconDec {
    dec: Decimator,
    buf: Vec<C32>,
    win: Vec<f32>,
    levels: Vec<f32>,
    spreads: Vec<f32>,
    fill_n: usize,
    cls: i32,
    pending: i32,
    pend_n: i32,
    changes: i32,
    peak_bin: i64,
    frames: u64,
    rate: f64,
    bin_hz: f64,
    last_db: f32,
    last_spread: f32,
    swing: f32,
    peak_hz: f32,
}

impl BeaconDec {
    pub fn new() -> Self {
        BeaconDec {
            peak_bin: -1,
            ..BeaconDec::default()
        }
    }

    fn frame(&mut self, out: &mut Sink) {
        let mut a: Vec<C32> = self.buf.iter().zip(&self.win).map(|(v, w)| v * w).collect();
        fftx(&mut a);
        let p: Vec<f32> = a.iter().map(|v| v.norm_sqr()).collect();
        self.frames += 1;
        let mut s = p.clone();
        s.select_nth_unstable_by(N / 2, |a, b| a.total_cmp(b));
        let noise = s[N / 2].max(1e-20) / 0.693;
        let n = N as i64;
        let mut pb: usize = 0;
        if self.peak_bin >= 0 {
            let mut best = 0f32;
            for d in -40..=40i64 {
                let i = ((self.peak_bin + d + n) % n) as usize;
                if p[i] > best {
                    best = p[i];
                    pb = i;
                }
            }
        }
        let mut gb = 0;
        for i in 1..N {
            if p[i] > p[gb] {
                gb = i;
            }
        }
        if self.peak_bin < 0 || p[gb] > 4.0 * p[pb] {
            pb = gb;
        }
        self.peak_bin = pb as i64;
        let db = to_db(p[pb] / noise);
        self.last_db = db;
        let sb = if pb >= N / 2 {
            pb as i64 - n
        } else {
            pb as i64
        };
        self.peak_hz = (sb as f64 * self.bin_hz) as f32;
        if db < 10.0 {
            self.push(db, 0.0, false, out);
            return;
        }
        let w = (300.0 / self.bin_hz) as i64;
        let q: Vec<f32> = (0..N)
            .map(|i| {
                let mut v = 0.0;
                for d in -4..=4i64 {
                    v += p[((i as i64 + d + n) % n) as usize];
                }
                v / 9.0
            })
            .collect();
        let (mut sum, mut m1, mut m2) = (0f64, 0f64, 0f64);
        for dir in [-1i64, 1] {
            let mut gap = 0;
            let mut d: i64 = if dir < 0 { 0 } else { 1 };
            while d.abs() <= w && gap < 12 {
                let i = ((pb as i64 + d + n) % n) as usize;
                if q[i] > 2.2 * noise {
                    gap = 0;
                    let e = (q[i] - noise) as f64;
                    sum += e;
                    m1 += e * d as f64;
                    m2 += e * (d * d) as f64;
                } else {
                    gap += 1;
                }
                d += dir;
            }
        }
        let mean = if sum > 0.0 { m1 / sum } else { 0.0 };
        let var = if sum > 0.0 {
            (m2 / sum - mean * mean).max(0.0)
        } else {
            0.0
        };
        self.last_spread = (2.355 * var.sqrt() * self.bin_hz) as f32;
        out.energy();
        self.push(db, self.last_spread, true, out);
    }

    fn push(&mut self, db: f32, spread: f32, present: bool, out: &mut Sink) {
        self.levels.push(if present { db } else { -1.0 });
        self.spreads.push(spread);
        if self.levels.len() < EVAL {
            return;
        }
        let lv = std::mem::take(&mut self.levels);
        let mut sp = std::mem::take(&mut self.spreads);
        let l2: Vec<f32> = lv.iter().copied().filter(|v| *v >= 0.0).collect();
        let mut c = 0;
        if l2.len() >= 3 {
            let mx = l2.iter().copied().fold(f32::MIN, f32::max);
            let mn = l2.iter().copied().fold(f32::MAX, f32::min);
            let swing = mx - mn;
            sp.sort_by(|a, b| a.total_cmp(b));
            let ms = sp[sp.len() / 2];
            self.swing = swing;
            c = if ms > 40.0 {
                3
            } else if swing > 6.0 {
                2
            } else {
                1
            };
        } else {
            self.swing = 0.0;
        }
        if c == self.cls {
            self.pending = c;
            self.pend_n = 0;
            return;
        }
        if c == self.pending {
            self.pend_n += 1;
        } else {
            self.pending = c;
            self.pend_n = 1;
        }
        if self.pend_n >= 2 {
            let old = self.cls;
            self.cls = c;
            self.pend_n = 0;
            self.changes += 1;
            if c != 0 {
                out.good(self.last_db, self.peak_hz as f64);
            } else {
                out.bad();
            }
            out.row(
                "Path change",
                class_name(c),
                format!(
                    "{} to {}: {:.0} dB over the noise, spread {:.0} Hz, swing {:.1} dB",
                    class_name(old),
                    class_name(c),
                    self.last_db,
                    self.last_spread,
                    self.swing
                ),
                self.last_db,
            );
        }
    }
}

impl Decoder for BeaconDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.bin_hz = self.rate / N as f64;
        self.win = (0..N)
            .map(|i| {
                let x = 2.0 * PI * i as f64 / (N - 1) as f64;
                (0.35875 - 0.48829 * x.cos() + 0.14128 * (2.0 * x).cos()
                    - 0.01168 * (3.0 * x).cos()) as f32
            })
            .collect();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.buf = vec![C32::default(); N];
        self.fill_n = 0;
        self.levels.clear();
        self.spreads.clear();
        self.cls = 0;
        self.pending = 0;
        self.pend_n = 0;
        self.frames = 0;
        self.peak_bin = -1;
        self.peak_hz = 0.0;
        self.changes = 0;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            self.buf[self.fill_n] = a;
            self.fill_n += 1;
            if self.fill_n == N {
                self.frame(out);
                self.fill_n = 0;
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        t.headline = if self.frames == 0 {
            "waiting for data".into()
        } else if self.cls == 0 {
            "no beacon".into()
        } else {
            format!(
                "{}, {:.0} dB over the noise",
                class_name(self.cls),
                self.last_db
            )
        };
        if self.frames > 0 {
            t.fact("path", class_name(self.cls));
            t.fact(
                "beacon level",
                format!("{:.1} dB over the noise in a bin", self.last_db),
            );
            t.fact("Doppler spread", format!("{:.1} Hz", self.last_spread));
            t.fact("level swing", format!("{:.1} dB", self.swing));
            t.fact(
                "line offset",
                format!("{:+.1} Hz from the tuned frequency", self.peak_hz),
            );
            t.fact("class changes", format!("{}", self.changes));
        }
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        RATE,
        Box::new(BeaconDec::new()),
    ))
}

/// A beacon at `off` Hz: slow fading (`fade_hz`, depth in dB) or an aurora-like phase smear over `spread_hz`.
pub fn beacon_signal(
    fs: f64,
    sec: f64,
    off: f64,
    fade_hz: f64,
    fade_db: f64,
    spread_hz: f64,
    seed: u64,
) -> Vec<C32> {
    let mut r = Rng::new(seed);
    let ph: Vec<f64> = (0..24).map(|_| r.gauss() * PI).collect();
    let fr: Vec<f64> = (0..24)
        .map(|k| spread_hz * (k as f64 - 12.0) / 12.0)
        .collect();
    let a0 = r.gauss();
    let a1 = r.gauss();
    let mut p = 0f64;
    (0..(fs * sec) as usize)
        .map(|i| {
            let t = i as f64 / fs;
            let mut ph2 = 0.0;
            if spread_hz > 0.0 {
                for k in 0..24 {
                    ph2 += 0.35 * (2.0 * PI * fr[k] * t + ph[k]).sin();
                }
            }
            let mut g = 1.0;
            if fade_hz > 0.0 {
                let f1 = (2.0 * PI * fade_hz * t + a0).sin()
                    + 0.6 * (2.0 * PI * fade_hz * 1.7 * t + a1).sin();
                g = 10f64.powf(fade_db / 20.0 * 0.5 * f1 / 1.6);
            }
            p = (p + 2.0 * PI * off / fs).rem_euclid(2.0 * PI);
            C32::new((g * (p + ph2).cos()) as f32, (g * (p + ph2).sin()) as f32)
        })
        .collect()
}

/// Noise sigma per quadrature for a unit line `snr_bin` dB over the noise in a bin.
pub fn noise_sigma(fs: f64, snr_bin: f64) -> f64 {
    (510.0 * 2.0 / 10f64.powf(snr_bin / 10.0) * fs / 2202.0 / 2.0).sqrt()
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(LoopGen::new(
        ID,
        beacon_signal(RATE, 30.0, 150.0, 0.0, 0.0, 0.0, 3),
        noise_sigma(RATE, 30.0),
        5,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn last_class(o: &rusty_air_sdr_core::RxOutput) -> String {
        last_table(o, "-events")
            .and_then(|t| t.rows.first().map(|r| r[2].clone()))
            .unwrap_or_else(|| "none".into())
    }

    #[test]
    fn classes() {
        for off in [0.0, 180.0, -420.0] {
            let mut x = beacon_signal(RATE, 30.0, off, 0.0, 0.0, 0.0, 3);
            add_noise(&mut x, noise_sigma(RATE, 30.0), 1);
            let o = run(receiver().as_mut(), &x, 4096);
            assert_eq!(last_class(&o), "steady", "off {off}");
            let lo = fact_num(&o, "line offset");
            assert!((lo - off).abs() < 3.0, "{lo}");
            let mut x = beacon_signal(RATE, 50.0, off, 0.12, 14.0, 0.0, 4);
            add_noise(&mut x, noise_sigma(RATE, 30.0), 2);
            assert_eq!(
                last_class(&run(receiver().as_mut(), &x, 4096)),
                "fading",
                "off {off}"
            );
            let mut x = beacon_signal(RATE, 30.0, off, 0.0, 0.0, 120.0, 5);
            add_noise(&mut x, noise_sigma(RATE, 30.0), 3);
            assert_eq!(
                last_class(&run(receiver().as_mut(), &x, 4096)),
                "aurora-like",
                "off {off}"
            );
        }
    }

    #[test]
    fn gap_noise_blocks() {
        let mut a = beacon_signal(RATE, 25.0, 0.0, 0.0, 0.0, 0.0, 7);
        a.extend(vec![C32::default(); (RATE * 25.0) as usize]);
        a.extend(beacon_signal(RATE, 25.0, 0.0, 0.0, 0.0, 0.0, 8));
        add_noise(&mut a, noise_sigma(RATE, 30.0), 5);
        let o = run(receiver().as_mut(), &a, 4096);
        assert!(o.text.len() >= 3, "{:?}", o.text);
        let b = run(receiver().as_mut(), &a, 37);
        assert_eq!(events(&o), events(&b));
        let mut z = vec![C32::default(); (RATE * 120.0) as usize];
        add_noise(&mut z, 1.0, 9);
        assert!(run(receiver().as_mut(), &z, 4096).text.is_empty());
        robustness(receiver(), RATE);
    }
}
