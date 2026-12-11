// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Noise floor logger (port of `core/src/x40/x40_noisefloor.cpp`) for a wide capture: the floor in 16 sub-bands (the
//! middle 90 % of the span), once a second: the median bin power of a 4096-point Hann spectrum (so narrow signals do not
//! count), averaged over the second. Per sub-band the last hour's 10th, 50th and 90th percentiles; the baseline is the 20th
//! percentile of the last 10 minutes. A rise of 3 dB over the baseline lasting 3 s is logged, and its end (under 1.5 dB);
//! 12 or more sub-bands moving together is one "whole band" row (a gain change). Relative dB, not calibrated.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::collections::VecDeque;

pub const ID: ModeId = ModeId("noise_floor");
pub const RATE: f64 = 2_000_000.0;

const FFT: usize = 4096;
const BANDS: usize = 16;
const HIST: usize = 3600;
const BASE_SEC: usize = 600;
const EDGE: f64 = 0.45;
const RISE_DB: f32 = 3.0;
const HOLD_SEC: f64 = 3.0;
const REPORT_SEC: f64 = 1.0;

#[derive(Clone, Default)]
struct Band {
    h: VecDeque<f32>,
    acc: f64,
    n_acc: u32,
    rising: bool,
    rise_since: f64,
    rise_start: f64,
    peak: f32,
}

fn baseline(b: &Band) -> f32 {
    let n = b.h.len().min(BASE_SEC);
    let mut v: Vec<f32> = b.h.iter().skip(b.h.len() - n).copied().collect();
    let k = v.len() / 5;
    rank_f32(&mut v, k)
}

#[derive(Default)]
pub struct NoiseFloorDec {
    fs: f64,
    bin_hz: f64,
    sw2: f64,
    win: Vec<f32>,
    buf: Vec<C32>,
    band_of: Vec<i32>,
    bands: Vec<Band>,
    frames_per_sec: usize,
    fr: usize,
    t: f64,
    have: bool,
    wide_now: f64,
    wide_hist: VecDeque<f32>,
    last_wide: f64,
    centre: f64,
}

impl NoiseFloorDec {
    pub fn new() -> Self {
        Self::default()
    }

    fn f(&self, hz: f64) -> String {
        freq_str(self.centre, hz, 3, 0)
    }

    fn per() -> (i64, i64) {
        let half = (EDGE * FFT as f64) as i64;
        (half, (2 * half / BANDS as i64).max(1))
    }

    fn band_centre(&self, b: usize) -> f64 {
        let (half, per) = Self::per();
        ((b as i64 * per + per / 2) - half) as f64 * self.bin_hz
    }

    fn n_raised(&self) -> usize {
        self.bands.iter().filter(|b| b.rising).count()
    }

    fn frame(&mut self, out: &mut Sink) {
        self.have = true;
        let mut a: Vec<C32> = self.buf.iter().zip(&self.win).map(|(v, w)| v * w).collect();
        fftx(&mut a);
        let mut pb: Vec<Vec<f32>> = vec![Vec::new(); BANDS];
        let norm = (FFT as f64 * self.sw2) as f32;
        for k in 0..FFT {
            if self.band_of[k] >= 0 {
                pb[self.band_of[k] as usize].push(a[k].norm_sqr() / norm);
            }
        }
        for (b, v) in pb.iter_mut().enumerate() {
            if v.is_empty() {
                continue;
            }
            let k = v.len() / 2;
            self.bands[b].acc += rank_f32(v, k) as f64 / 0.693;
            self.bands[b].n_acc += 1;
        }
        self.fr += 1;
        if self.fr < self.frames_per_sec {
            return;
        }
        self.fr = 0;
        self.t += REPORT_SEC;
        let mut now = [-200f32; BANDS];
        for (b, x) in self.bands.iter_mut().enumerate() {
            if x.n_acc == 0 {
                continue;
            }
            now[b] = (10.0 * (x.acc / x.n_acc as f64).max(1e-20).log10()) as f32;
            x.acc = 0.0;
            x.n_acc = 0;
            x.h.push_back(now[b]);
            if x.h.len() > HIST {
                x.h.pop_front();
            }
        }
        let mut s = now;
        s.sort_by(f32::total_cmp);
        self.wide_now = s[BANDS / 2] as f64;
        self.wide_hist.push_back(self.wide_now as f32);
        if self.wide_hist.len() > BASE_SEC {
            self.wide_hist.pop_front();
        }
        if self.t < 30.0 {
            return;
        }
        let moved = self
            .bands
            .iter()
            .filter(|x| {
                x.h.len() > 20 && x.h.back().copied().unwrap_or(0.0) - baseline(x) >= RISE_DB
            })
            .count();
        if moved >= 12 {
            if self.t - self.last_wide > 120.0 {
                self.last_wide = self.t;
                let front = if self.wide_hist.len() > 30 {
                    self.wide_hist[0] as f64
                } else {
                    self.wide_now
                };
                out.row(
                    "Whole band",
                    format!("{:+.1} dB", self.wide_now - front),
                    "gain or whole-band change: 12 or more of the 16 sub-bands moved together",
                    self.wide_now as f32,
                );
            }
            for x in self.bands.iter_mut() {
                x.rising = false;
                x.rise_since = -1.0;
            }
            return;
        }
        for b in 0..BANDS {
            if self.bands[b].h.len() < 30 {
                continue;
            }
            let base = baseline(&self.bands[b]);
            let centre = self.f(self.band_centre(b));
            let t = self.t;
            let x = &mut self.bands[b];
            let last = *x.h.back().unwrap_or(&0.0);
            let over = last - base;
            if !x.rising {
                if over >= RISE_DB {
                    if x.rise_since < 0.0 {
                        x.rise_since = t;
                    }
                    if t - x.rise_since >= HOLD_SEC {
                        x.rising = true;
                        x.rise_start = x.rise_since;
                        x.peak = over;
                        out.row_at(
                            "Noise rise",
                            centre,
                            format!(
                                "sub-band {}: {:.1} dB over its baseline since {:.0} s (now {:.1} dB, baseline {:.1})",
                                b + 1,
                                over,
                                x.rise_start,
                                last,
                                base
                            ),
                            last,
                            self.band_centre(b),
                        );
                        out.bad();
                    }
                } else {
                    x.rise_since = -1.0;
                }
            } else {
                x.peak = x.peak.max(over);
                if over < 1.5 {
                    x.rising = false;
                    x.rise_since = -1.0;
                    out.row_at(
                        "Noise back",
                        centre,
                        format!(
                            "sub-band {}: back to its baseline after {:.0} s, the largest rise {:.1} dB",
                            b + 1,
                            t - x.rise_start,
                            x.peak
                        ),
                        last,
                        self.band_centre(b),
                    );
                }
            }
        }
        if self.n_raised() == 0 {
            out.good(self.wide_now as f32, 0.0);
        }
    }
}

impl Decoder for NoiseFloorDec {
    fn configure(&mut self, fs: f64) -> bool {
        if !(fs > 0.0) {
            return false;
        }
        self.fs = fs;
        self.bin_hz = fs / FFT as f64;
        self.win = hann(FFT);
        self.sw2 = self.win.iter().map(|&w| (w as f64) * (w as f64)).sum();
        let (half, per) = Self::per();
        self.band_of = (0..FFT)
            .map(|k| {
                let j = if k < FFT / 2 {
                    k as i64
                } else {
                    k as i64 - FFT as i64
                };
                if j.abs() < 3 || j.abs() > half {
                    return -1;
                }
                let b = (j + half) / per;
                if (0..BANDS as i64).contains(&b) {
                    b as i32
                } else {
                    -1
                }
            })
            .collect();
        self.frames_per_sec = ((REPORT_SEC * fs / FFT as f64).round() as usize).max(1);
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.buf.clear();
        self.bands = vec![
            Band {
                rise_since: -1.0,
                ..Band::default()
            };
            BANDS
        ];
        self.fr = 0;
        self.t = 0.0;
        self.have = false;
        self.wide_now = 0.0;
        self.last_wide = -1e9;
        self.wide_hist.clear();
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
        if !self.have || self.t < 10.0 {
            t.headline = "measuring the noise floor".into();
            return;
        }
        let w = self.wide_now;
        let wb = self.wide_hist.front().map(|v| *v as f64).unwrap_or(w);
        t.headline = format!(
            "floor {:.1} dB re full scale per bin ({:+.1} dB over the last 10 min), {} of {} sub-bands raised",
            w,
            w - wb,
            self.n_raised(),
            BANDS
        );
        t.fact(
            "band-wide floor",
            format!(
                "{:.2} dB re full scale per bin ({:+.2} dB against 10 minutes ago)",
                w,
                w - wb
            ),
        );
        let mut plot = Plot::new(
            "Noise floor per sub-band",
            "s before now",
            "dB re full scale",
        );
        for (b, x) in self.bands.iter().enumerate() {
            if x.h.is_empty() {
                continue;
            }
            let mut v: Vec<f32> = x.h.iter().copied().collect();
            v.sort_by(f32::total_cmp);
            let q = |f: f64| v[((f * v.len() as f64) as usize).min(v.len() - 1)];
            t.fact(
                &format!("sub-band {}, {}", b + 1, self.f(self.band_centre(b))),
                format!(
                    "now {:.1} dB, baseline {:.1}, 10 / 50 / 90 % over {:.0} min: {:.1} / {:.1} / {:.1} dB{}",
                    x.h.back().copied().unwrap_or(0.0),
                    baseline(x),
                    v.len() as f64 / 60.0,
                    q(0.1),
                    q(0.5),
                    q(0.9),
                    if x.rising { ", RAISED" } else { "" }
                ),
            );
            if x.h.len() >= 2 {
                let n = x.h.len().min(BASE_SEC);
                let step = (n / 120).max(1);
                let mut pts: Vec<(f64, f64)> = (0..n)
                    .step_by(step)
                    .map(|k| (-(k as f64), x.h[x.h.len() - 1 - k] as f64))
                    .collect();
                pts.reverse();
                plot.add(self.f(self.band_centre(b)), pts);
            }
        }
        if !plot.series.is_empty() {
            t.plots.push(plot);
        }
        t.fact(
            "note",
            "relative numbers (dB re full scale), not calibrated; a gain change moves all sub-bands",
        );
    }
}

pub fn receiver_at(fs: f64) -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        fs,
        Box::new(NoiseFloorDec::new()),
    ))
}

pub fn receiver() -> Box<dyn Receiver> {
    receiver_at(RATE)
}

/// White noise of power 1, a carrier 30 dB over the floor of a bin at +fs/5, and noise `rise_db` dB over the floor in the
/// band (`lo`, `hi`) Hz from `t0` to `t1` s; from `gain_t` s every sample is `gain_db` dB stronger.
pub fn nf_gen(
    fs: f64,
    lo: f64,
    hi: f64,
    rise_db: f64,
    t0: f64,
    t1: f64,
    gain_t: f64,
    gain_db: f64,
    seed: u64,
) -> Box<dyn Generator> {
    let mut r = Rng::new(seed);
    let bw = hi - lo;
    // white noise of power 1 has power bw / fs in the band; the extra noise is 10^(rise/10) - 1 of that
    let extra = (10f64.powf(rise_db / 10.0) - 1.0) * bw / fs;
    let mut band = BandNoise::new(fs, bw, 0.5 * (lo + hi), extra.max(0.0), seed + 1);
    let mut n = 0u64;
    let mut ph = 0.0f64;
    let car = (10f64.powf(3.0) / 4096.0).sqrt() as f32;
    let g = 10f32.powf(gain_db as f32 / 20.0);
    Box::new(FnGen {
        id: ID,
        f: move || {
            let t = n as f64 / fs;
            n += 1;
            ph = wrap_pi(ph + 2.0 * std::f64::consts::PI * 0.2);
            let mut v =
                r.cnoise(0.5f64.sqrt()) + C32::new(car * ph.cos() as f32, car * ph.sin() as f32);
            let b = band.sample();
            if t >= t0 && t < t1 {
                v += b;
            }
            if t >= gain_t {
                v *= g;
            }
            v * 0.01
        },
    })
}

pub fn generator() -> Box<dyn Generator> {
    nf_gen(RATE, 100_000.0, 220_000.0, 6.0, 40.0, 60.0, 1e9, 0.0, 1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    const FS: f64 = 128_000.0;

    #[test]
    fn rise_and_fall_of_one_sub_band() {
        // sub-bands are 7.2 kHz wide from -57.6 kHz; a 6 dB rise over 14 kHz around +18 kHz (sub-bands 11 and 12)
        let mut rx = receiver_at(FS);
        rx.set_tuning(145e6, 0.0);
        let mut g = nf_gen(FS, 11_000.0, 25_000.0, 6.0, 40.0, 55.0, 1e9, 0.0, 1);
        let o = run_gen(rx.as_mut(), g.as_mut(), (FS * 65.0) as usize, 8192);
        let ev = events(&o);
        let rises: Vec<&String> = ev.iter().filter(|e| e.starts_with("Noise rise")).collect();
        let backs: Vec<&String> = ev.iter().filter(|e| e.starts_with("Noise back")).collect();
        assert!(!rises.is_empty() && rises.len() <= 3, "{ev:?}");
        assert_eq!(rises.len(), backs.len(), "{ev:?}");
        assert!(
            rises
                .iter()
                .all(|e| e.contains("145.01") || e.contains("145.02")),
            "{ev:?}"
        );
        assert!(
            rises
                .iter()
                .any(|e| e.contains("sub-band 11") || e.contains("sub-band 12")),
            "{ev:?}"
        );
        assert!(
            rises.iter().any(|e| e.contains(" 5.") || e.contains(" 6.")),
            "{ev:?}"
        );
        assert!(o.images.iter().any(|i| i.key == "noise_floor-plot0"));
        assert!(fact(&o, "band-wide floor").starts_with('-'));
    }

    #[test]
    fn gain_change_is_one_whole_band_row() {
        let mut g = nf_gen(FS, 0.0, 1.0, 0.0, 1e9, 1e9, 40.0, 6.0, 2);
        let o = run_gen(
            receiver_at(FS).as_mut(),
            g.as_mut(),
            (FS * 50.0) as usize,
            8192,
        );
        let ev = events(&o);
        assert_eq!(ev.len(), 1, "{ev:?}");
        assert!(ev[0].starts_with("Whole band"), "{ev:?}");
    }

    #[test]
    fn blocks_and_robust() {
        let fs = 32_000.0;
        let mut g = nf_gen(fs, 2_000.0, 6_000.0, 8.0, 33.0, 1e9, 1e9, 0.0, 3);
        let x = gen_samples(g.as_mut(), (fs * 40.0) as usize);
        let a = run(receiver_at(fs).as_mut(), &x, 1);
        let b = run(receiver_at(fs).as_mut(), &x, 37);
        let c = run(receiver_at(fs).as_mut(), &x, 4096);
        assert!(!a.text.is_empty());
        assert_eq!(events(&a), events(&b));
        assert_eq!(events(&a), events(&c));
        robustness(receiver(), RATE);
    }
}
