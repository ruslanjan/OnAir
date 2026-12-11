// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Station finder (port of the station search in `core/src/fm/fm_rx.cpp`,
//! `findFeed`): a recording made beside the station, or a radio tuned off
//! it. Averaged spectra of the wide input; the score of a frequency is the
//! median power over the inner part of a station's width around it (a
//! broadcast channel is flat there; a DC spike or a narrow carrier is not).
//! The station is moved to only when the channel now in use holds none.

use crate::util::Sample;
use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

/// FFT size of the finder.
const FIND_N: usize = 4096;
/// Spectra averaged before the decision.
const FIND_FRAMES: usize = 16;

/// See the module text.
pub struct StationFinder {
    rate: f64,
    width: f64,
    fft: Arc<dyn Fft<f32>>,
    win: Vec<f32>,
    buf: Vec<Complex32>,
    pow: Vec<f32>,
    frames: usize,
}

impl std::fmt::Debug for StationFinder {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("StationFinder")
            .field("rate", &self.rate)
            .field("width", &self.width)
            .field("frames", &self.frames)
            .finish()
    }
}

impl StationFinder {
    /// A finder for stations `width` Hz wide in input at `rate` samples per
    /// second.
    pub fn new(rate: f64, width: f64) -> StationFinder {
        let win = (0..FIND_N)
            .map(|k| (0.5 - 0.5 * (std::f64::consts::TAU * k as f64 / FIND_N as f64).cos()) as f32)
            .collect();
        StationFinder {
            rate: if rate.is_finite() && rate > 0.0 {
                rate
            } else {
                1.0
            },
            width: if width.is_finite() && width > 0.0 {
                width
            } else {
                200e3
            },
            fft: FftPlanner::new().plan_fft_forward(FIND_N),
            win,
            buf: vec![Complex32::default(); FIND_N],
            pow: vec![0.0; FIND_N],
            frames: 0,
        }
    }

    /// Forget the spectra (a new search).
    pub fn restart(&mut self) {
        self.pow.fill(0.0);
        self.frames = 0;
    }

    /// Feed a block (DC = the centre of the capture). The first
    /// `FIND_N` samples of a block are used. When enough spectra are in,
    /// returns `Some(result)`: `Some(hz)` is the offset of the station from
    /// the centre when one must be tuned to, `None` when the channel at
    /// `current` Hz holds a station or none was found.
    pub fn feed(&mut self, x: &[Complex32], current: f64) -> Option<Option<f64>> {
        if x.len() < FIND_N {
            return None;
        }
        for ((b, &v), &w) in self.buf.iter_mut().zip(x).zip(&self.win) {
            *b = if v.finite() {
                v * w
            } else {
                Complex32::default()
            };
        }
        self.fft.process(&mut self.buf);
        for (k, v) in self.buf.iter().enumerate() {
            self.pow[(k + FIND_N / 2) % FIND_N] += v.norm_sqr();
        }
        self.frames += 1;
        if self.frames < FIND_FRAMES {
            return None;
        }
        let r = self.decide(current);
        self.restart();
        Some(r)
    }

    fn decide(&self, current: f64) -> Option<f64> {
        let n = FIND_N as i64;
        let bin_hz = self.rate / FIND_N as f64;
        // +-75 kHz of a 200 kHz station
        let half = ((0.375 * self.width / bin_hz) as i64).max(2);
        let lim = ((self.rate / 2.0 - 0.55 * self.width) / bin_hz) as i64;
        if lim < 0 {
            return None;
        }
        let mut win = Vec::with_capacity(2 * half as usize + 1);
        let mut score = |k: i64| {
            win.clear();
            for j in k - half..=k + half {
                let b = j + n / 2;
                if (0..n).contains(&b) {
                    win.push(self.pow[b as usize]);
                }
            }
            if win.is_empty() {
                return 0.0;
            }
            let m = win.len() / 2;
            *win.select_nth_unstable_by(m, f32::total_cmp).1
        };
        let step = (half / 8).max(1);
        let (mut best, mut bk) = (-1.0f32, 0i64);
        let mut k = -lim;
        while k <= lim {
            let v = score(k);
            if v > best {
                best = v;
                bk = k;
            }
            k += step;
        }
        let mut all = self.pow.clone();
        let m = all.len() / 2;
        let floor = *all.select_nth_unstable_by(m, f32::total_cmp).1;
        let cur = (current / bin_hz).round() as i64;
        let centre = score(cur.clamp(-n / 2, n / 2));
        // 1.6x the median floor is enough: the score is a median over a few
        // hundred bins of 16 spectra, so noise alone stays within 10 % of it
        if !(best > 1.6 * floor && best > 1.6 * centre && centre < 10.0 * floor) {
            return None;
        }
        // the centre of the station: the power centroid over the station's
        // width around the best window
        let w = (0.5 * self.width / bin_hz) as i64;
        let (mut sp, mut sf) = (0.0f64, 0.0f64);
        for j in bk - w..=bk + w {
            let b = j + n / 2;
            if !(0..n).contains(&b) {
                continue;
            }
            let p = (f64::from(self.pow[b as usize]) - f64::from(floor)).max(0.0);
            sp += p;
            sf += p * j as f64;
        }
        let hz = if sp > 0.0 { sf / sp } else { bk as f64 } * bin_hz;
        ((hz - current).abs() > 0.1 * self.width).then_some(hz)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// White noise plus a band of noise `width` wide at `at` Hz.
    fn capture(rate: f64, at: f64, width: f64, snr_db: f32, n: usize) -> Vec<Complex32> {
        let mut seed = 0x1234_5678u64;
        let mut rnd = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f32 / (1u64 << 53) as f32 - 0.5
        };
        // the band: a sum of carriers spread over the width
        let k = 40;
        let amp = 10f32.powf(snr_db / 20.0) * 0.3 / (k as f32).sqrt();
        let freqs: Vec<f64> = (0..k)
            .map(|i| at - width / 2.0 + width * (i as f64 + 0.5) / k as f64)
            .collect();
        (0..n)
            .map(|i| {
                let mut v = Complex32::new(rnd(), rnd());
                for (j, f) in freqs.iter().enumerate() {
                    let p = std::f64::consts::TAU * f * i as f64 / rate + j as f64;
                    v += Complex32::new(p.cos() as f32, p.sin() as f32) * amp;
                }
                v
            })
            .collect()
    }

    fn run(f: &mut StationFinder, x: &[Complex32], current: f64) -> Option<f64> {
        for c in x.chunks(FIND_N) {
            if let Some(r) = f.feed(c, current) {
                return r;
            }
        }
        panic!("no decision");
    }

    #[test]
    fn finds_a_station_off_the_centre() {
        let rate = 2.56e6;
        let x = capture(rate, -350e3, 180e3, 20.0, FIND_N * FIND_FRAMES);
        let mut f = StationFinder::new(rate, 200e3);
        let hz = run(&mut f, &x, 0.0).expect("a station");
        assert!((hz + 350e3).abs() < 10e3, "found at {hz}");
    }

    #[test]
    fn stays_on_a_station_in_the_channel() {
        let rate = 2.4e6;
        let x = capture(rate, 300e3, 180e3, 10.0, FIND_N * FIND_FRAMES);
        let mut f = StationFinder::new(rate, 200e3);
        assert_eq!(run(&mut f, &x, 300e3), None);
        // near it (a click 20 kHz off): no move either, the fine tuning of
        // the receiver does the rest
        assert_eq!(run(&mut f, &x, 280e3), None);
    }

    #[test]
    fn noise_alone_moves_nothing() {
        let rate = 2.4e6;
        let x = capture(rate, 0.0, 180e3, -60.0, FIND_N * FIND_FRAMES);
        let mut f = StationFinder::new(rate, 200e3);
        assert_eq!(run(&mut f, &x, 0.0), None);
    }
}
