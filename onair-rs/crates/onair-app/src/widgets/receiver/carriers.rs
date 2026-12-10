// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The carriers in the span, found in the power spectrum that the engine
//! already makes (no extra DSP): each run of bins above the noise floor is
//! one carrier, with its level, SNR and width. A carrier that goes off the
//! air is held for a short time, as in the C++ list.

use onair_core::Hz;
use std::time::{Duration, Instant};

/// Most carriers listed (the strongest stay).
pub const MAX_CARRIERS: usize = 8;
/// A carrier this far above the noise floor is listed, dB.
pub const THRESHOLD_DB: f32 = 10.0;
/// A new carrier is listed after it was seen in this many spectra (a noise
/// peak or the edge of a filter is seen once or twice).
pub const CONFIRM: u32 = 8;
/// A carrier that is off the air stays in the list this long.
pub const HOLD: Duration = Duration::from_secs(10);
/// Runs are joined over a gap of this many bins.
const GAP_BINS: usize = 2;

#[derive(Debug, Clone, PartialEq)]
pub struct Carrier {
    pub id: u32,
    pub freq: Hz,
    pub level_db: f32,
    pub snr_db: f32,
    pub width_hz: f64,
    pub first: Instant,
    pub last: Instant,
    pub on_air: bool,
    /// Spectra in which it was seen, up to [`CONFIRM`].
    hits: u32,
}

#[derive(Default)]
pub struct Carriers {
    /// All candidates; `shown` holds the confirmed ones.
    found: Vec<Carrier>,
    shown: Vec<Carrier>,
    avg: Vec<f32>,
    band: (Hz, f64),
    seq: Option<u64>,
    noise_db: f32,
    next_id: u32,
    scratch: Vec<f32>,
}

/// One run of bins above the threshold: (frequency, level, width in Hz).
fn runs(avg: &[f32], noise: f32, center: Hz, rate: f64) -> Vec<(Hz, f32, f64)> {
    let n = avg.len();
    let bin = rate / n as f64;
    let thr = noise + THRESHOLD_DB;
    let mut out = Vec::new();
    let mut i = 0;
    while i < n {
        if avg[i] <= thr {
            i += 1;
            continue;
        }
        let start = i;
        let mut end = i;
        let mut gap = 0;
        while i < n && gap <= GAP_BINS {
            if avg[i] > thr {
                end = i;
                gap = 0;
            } else {
                gap += 1;
            }
            i += 1;
        }
        let peak = avg[start..=end].iter().copied().fold(f32::MIN, f32::max);
        // the width at 20 dB under the peak, but never under the threshold
        let edge = thr.max(peak - 20.0);
        let (mut lo, mut hi, mut sum, mut moment) = (end, start, 0.0f64, 0.0f64);
        for (k, &v) in avg.iter().enumerate().take(end + 1).skip(start) {
            if v > edge {
                lo = lo.min(k);
                hi = hi.max(k);
                let p = 10f64.powf(f64::from(v) / 10.0);
                sum += p;
                moment += p * k as f64;
            }
        }
        if sum <= 0.0 || hi < lo {
            continue;
        }
        let bins = hi - lo + 1;
        // one bin alone is a spur or the DC spike of the radio
        let over_dc = lo <= n / 2 && n / 2 <= hi && bins <= 3;
        // a weak run of a few bins is a noise peak or the edge of a strong signal
        let weak = bins < 4 && peak - noise < THRESHOLD_DB + 5.0;
        if bins < 2 || over_dc || weak {
            continue;
        }
        let k = moment / sum;
        out.push((
            center - rate / 2.0 + (k + 0.5) * bin,
            peak,
            bins as f64 * bin,
        ));
    }
    out
}

impl Carriers {
    pub fn list(&self) -> &[Carrier] {
        &self.shown
    }

    pub fn noise_db(&self) -> f32 {
        self.noise_db
    }

    /// Take a new spectrum (`seq` says when it is new). `spectrum` is dBFS
    /// per bin, the centre in the middle.
    pub fn update(&mut self, spectrum: &[f32], seq: u64, center: Hz, rate: f64, now: Instant) {
        if self.seq == Some(seq)
            || spectrum.len() < 64
            || rate.is_nan()
            || rate <= 0.0
            || !center.is_finite()
        {
            return;
        }
        self.seq = Some(seq);
        if self.avg.len() != spectrum.len() || self.band != (center, rate) {
            self.avg = spectrum.to_vec();
            self.band = (center, rate);
            self.found.clear();
            self.shown.clear();
        } else {
            for (a, &s) in self.avg.iter_mut().zip(spectrum) {
                if s.is_finite() {
                    *a += 0.3 * (s - *a);
                }
            }
        }
        self.scratch.clear();
        self.scratch
            .extend(self.avg.iter().copied().filter(|v| v.is_finite()));
        if self.scratch.len() < 64 {
            return;
        }
        let mid = self.scratch.len() / 2;
        self.scratch.select_nth_unstable_by(mid, f32::total_cmp);
        self.noise_db = self.scratch[mid];

        for c in &mut self.found {
            c.on_air = false;
        }
        let bin = rate / spectrum.len() as f64;
        for (freq, level, width) in runs(&self.avg, self.noise_db, center, rate) {
            let snr = level - self.noise_db;
            let near =
                |c: &Carrier| (c.freq - freq).abs() <= (0.5 * width.max(c.width_hz)).max(3.0 * bin);
            match self.found.iter_mut().find(|c| near(c)) {
                Some(c) => {
                    c.freq += 0.3 * (freq - c.freq);
                    c.width_hz += 0.3 * (width - c.width_hz);
                    c.level_db = level;
                    c.snr_db = snr;
                    c.last = now;
                    c.on_air = true;
                    c.hits = (c.hits + 1).min(CONFIRM);
                }
                None => {
                    self.next_id += 1;
                    self.found.push(Carrier {
                        id: self.next_id,
                        freq,
                        level_db: level,
                        snr_db: snr,
                        width_hz: width,
                        first: now,
                        last: now,
                        on_air: true,
                        hits: 1,
                    });
                }
            }
        }
        // a candidate that is gone before it was confirmed is dropped at once
        self.found
            .retain(|c| c.on_air || (c.hits >= CONFIRM && now.duration_since(c.last) <= HOLD));
        self.found.truncate(64);
        self.shown.clear();
        self.shown
            .extend(self.found.iter().filter(|c| c.hits >= CONFIRM).cloned());
        if self.shown.len() > MAX_CARRIERS {
            self.shown
                .sort_by(|a, b| b.on_air.cmp(&a.on_air).then(b.snr_db.total_cmp(&a.snr_db)));
            self.shown.truncate(MAX_CARRIERS);
        }
        self.shown.sort_by(|a, b| a.freq.total_cmp(&b.freq));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 1024 bins over 1 MHz at 100 MHz: noise at -90 dB and carriers of (centre Hz, width Hz, level dB).
    fn spectrum(carriers: &[(f64, f64, f32)]) -> Vec<f32> {
        (0..1024)
            .map(|k| {
                let f = 100e6 - 0.5e6 + (k as f64 + 0.5) * 1e6 / 1024.0;
                let noise = -90.0 + ((k * 7919) % 13) as f32 * 0.2;
                carriers
                    .iter()
                    .filter(|c| (f - c.0).abs() <= c.1 / 2.0)
                    .map(|c| c.2)
                    .fold(noise, f32::max)
            })
            .collect()
    }

    #[test]
    fn finds_level_snr_and_width() {
        let mut c = Carriers::default();
        let t = Instant::now();
        let s = spectrum(&[
            (99.8e6, 12_500.0, -50.0),
            (100.2e6, 25_000.0, -70.0),
            (100.0e6, 1_000.0, -40.0),
        ]);
        c.update(&s, 1, 100e6, 1e6, t);
        assert!(
            c.list().is_empty(),
            "one spectrum does not confirm a carrier"
        );
        for k in 2..=CONFIRM as u64 {
            c.update(&s, k, 100e6, 1e6, t);
        }
        let l = c.list();
        assert_eq!(l.len(), 2, "the DC spike is not a carrier: {l:?}");
        assert!(
            (l[0].freq - 99.8e6).abs() < 1_000.0 && (l[1].freq - 100.2e6).abs() < 1_000.0,
            "{l:?}"
        );
        assert!(
            (l[0].width_hz - 12_500.0).abs() < 2_500.0
                && (l[1].width_hz - 25_000.0).abs() < 2_500.0,
            "{l:?}"
        );
        assert!((c.noise_db() + 89.0).abs() < 2.0);
        assert!(
            (l[0].snr_db - 39.0).abs() < 2.5 && l[0].level_db == -50.0,
            "{l:?}"
        );
        // the same frame again changes nothing
        c.update(&spectrum(&[]), CONFIRM as u64, 100e6, 1e6, t);
        assert_eq!(c.list().len(), 2);
    }

    #[test]
    fn a_carrier_off_the_air_is_held_then_dropped() {
        let mut c = Carriers::default();
        let t = Instant::now();
        for k in 0..CONFIRM as u64 {
            c.update(
                &spectrum(&[(99.8e6, 12_500.0, -50.0)]),
                1 + k,
                100e6,
                1e6,
                t,
            );
        }
        let id = c.list()[0].id;
        let empty = spectrum(&[]);
        for k in 0..30 {
            c.update(&empty, 20 + k, 100e6, 1e6, t + Duration::from_secs(1));
        }
        assert_eq!(c.list().len(), 1);
        assert!(!c.list()[0].on_air);
        // it comes back: the same row
        c.update(
            &spectrum(&[(99.8e6, 12_500.0, -50.0)]),
            60,
            100e6,
            1e6,
            t + Duration::from_secs(2),
        );
        for k in 0..10 {
            c.update(
                &spectrum(&[(99.8e6, 12_500.0, -50.0)]),
                61 + k,
                100e6,
                1e6,
                t + Duration::from_secs(2),
            );
        }
        assert!(c.list()[0].on_air && c.list()[0].id == id);
        for k in 0..30 {
            c.update(&empty, 100 + k, 100e6, 1e6, t + Duration::from_secs(20));
        }
        assert!(!c.list()[0].on_air);
        c.update(&empty, 150, 100e6, 1e6, t + Duration::from_secs(40));
        assert!(c.list().is_empty());
        // a retune starts again; bad input is ignored
        c.update(&spectrum(&[(99.8e6, 12_500.0, -50.0)]), 200, 100e6, 1e6, t);
        c.update(&spectrum(&[]), 201, 101e6, 1e6, t);
        assert!(c.list().is_empty());
        c.update(&[f32::NAN; 1024], 202, 101e6, 1e6, t);
        c.update(&[0.0; 8], 203, 101e6, 1e6, t);
        c.update(&spectrum(&[]), 204, 101e6, f64::NAN, t);
    }

    #[test]
    fn only_the_strongest_are_kept() {
        let many: Vec<(f64, f64, f32)> = (0..12)
            .map(|i| {
                (
                    99.6e6 + 60e3 * f64::from(i) + 7e3,
                    12_500.0,
                    -70.0 + i as f32,
                )
            })
            .collect();
        let mut c = Carriers::default();
        for k in 0..CONFIRM as u64 {
            c.update(&spectrum(&many), 1 + k, 100e6, 1e6, Instant::now());
        }
        assert_eq!(c.list().len(), MAX_CARRIERS);
        assert!(
            c.list().iter().all(|k| k.level_db >= -66.0),
            "{:?}",
            c.list()
        );
    }
}
