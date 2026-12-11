// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The decode margin: how many dB the signal is above the point where the
//! mode stops decoding (`Snapshot::margin`).
//!
//! The SNR is measured the same way for every mode, from the spectrum of
//! the capture ([`ChannelMeter`]): the power in the mode's channel over the
//! noise floor beside it, in the mode's bandwidth. The threshold of each
//! mode is in `rusty_air_sdr_modes::margin`; it was measured with the same
//! definition of the SNR. When the channel fills the capture (no noise
//! beside it to measure), the receiver's own SNR estimate is used.

use rusty_air_sdr_core::RxStatus;
use rusty_air_sdr_modes::margin::{Basis, Threshold};
use std::collections::VecDeque;

/// Where the SNR of a [`Margin`] comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SnrSource {
    /// The spectrum of the capture: the channel over the noise beside it.
    Channel,
    /// The receiver's own estimate (`RxStatus::snr_db`).
    Receiver,
}

/// The decode margin of the tuned mode.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Margin {
    /// The SNR now, dB.
    pub snr_db: f32,
    /// The SNR the mode needs, dB (same definition as `snr_db`).
    pub required_db: f32,
    /// `snr_db - required_db`: the dB to spare. Below 0 the mode is not
    /// expected to decode.
    pub margin_db: f32,
    pub source: SnrSource,
    /// What the threshold stands for (decodes, text, lock, published).
    pub basis: Basis,
    /// The signal is not above the noise: `snr_db` is the lowest the meter
    /// reads, the true SNR is at or below it.
    pub below_noise: bool,
}

/// The lowest SNR the channel meter reads, dB. Below it the channel is not
/// told from the noise.
pub const METER_FLOOR_DB: f32 = -12.0;
/// The frames kept for the signal power (about 4 s at 25 frames per second).
const FRAMES: usize = 100;
/// Weight of a new frame in the smooth spectrum that the noise floor is read from.
const SMOOTH: f32 = 0.1;
/// The noise floor is this percentile of the bins beside the channel, so
/// neighbour signals on up to two thirds of them do not raise it.
const FLOOR_PERCENTILE: f64 = 0.3;
/// The 30th percentile of the smooth noise bins is this far below their mean, dB.
const FLOOR_BIAS_DB: f32 = 0.5;
/// The share at each end of the capture that is not used (the filter of the radio falls there).
const EDGE: f64 = 0.05;
/// Fewest bins of a channel for the burst rule of [`ChannelMeter::snr_db`].
const BURST_BINS: usize = 8;
/// Fewest noise bins for a reading.
const MIN_NOISE_BINS: usize = 24;

/// Measures the SNR of the tuned channel from the spectrum frames of the
/// engine (dBFS per bin, DC in the middle).
#[derive(Debug, Default)]
pub struct ChannelMeter {
    /// What the state belongs to: bins, the channel's bins, the tuning.
    key: (usize, usize, usize, u64),
    smooth: Vec<f32>,
    /// Mean power of the channel's bins, one per frame (the frame alone,
    /// without the averaging of the spectrum).
    chan: VecDeque<f32>,
    /// The same of the last frame, with the averaging.
    last_mean: Option<f32>,
    scratch: Vec<f32>,
    /// Noise power per bin, linear.
    floor: Option<f32>,
}

impl ChannelMeter {
    pub fn reset(&mut self) {
        *self = ChannelMeter::default();
    }

    /// A new spectrum frame of a capture at `rate`. The channel is centred
    /// `offset_hz` from the middle of the capture and `width_hz` wide;
    /// `tuned` is any number that changes when the radio tunes. `alpha` is
    /// the weight of a new frame in the spectrum's average (1: none).
    pub fn frame(&mut self, db: &[f32], alpha: f32, rate: f64, offset_hz: f64, width_hz: f64, tuned: f64) {
        let n = db.len();
        if n < 64 || !(rate > 0.0 && width_hz > 0.0 && offset_hz.is_finite()) {
            self.reset();
            return;
        }
        let bin = rate / n as f64;
        let pos = |hz: f64| (hz / bin + n as f64 / 2.0).round();
        let (lo, hi) = (pos(offset_hz - width_hz / 2.0), pos(offset_hz + width_hz / 2.0));
        let (edge_lo, edge_hi) = ((n as f64 * EDGE) as usize, n - (n as f64 * EDGE) as usize);
        if lo < edge_lo as f64 || hi > edge_hi as f64 {
            // the channel is not whole in the capture
            self.reset();
            return;
        }
        let (lo, hi) = (lo as usize, (hi as usize).max(lo as usize + 1));
        let key = (n, lo, hi, tuned.to_bits());
        if key != self.key {
            self.reset();
            self.key = key;
        }
        let lin = |v: f32| 10f32.powf(v.clamp(-200.0, 60.0) / 10.0);
        if self.smooth.len() != n {
            self.smooth = db.iter().map(|v| lin(*v)).collect();
        } else {
            for (s, v) in self.smooth.iter_mut().zip(db) {
                *s += SMOOTH * (lin(*v) - *s);
            }
        }
        let width = hi - lo;
        // the noise is read beside the channel, a guard away from it
        let guard = (width / 4).max(2);
        let span = (4 * width).max(64);
        let left = (lo.saturating_sub(guard + span)).max(edge_lo)..lo.saturating_sub(guard).max(edge_lo);
        let right = (hi + guard).min(edge_hi)..(hi + guard + span).min(edge_hi);
        self.scratch.clear();
        self.scratch.extend_from_slice(&self.smooth[left]);
        self.scratch.extend_from_slice(&self.smooth[right]);
        if self.scratch.len() < MIN_NOISE_BINS {
            self.floor = None;
            self.chan.clear();
            self.last_mean = None;
            return;
        }
        let k = ((self.scratch.len() as f64 * FLOOR_PERCENTILE) as usize).min(self.scratch.len() - 1);
        let (_, p, _) = self.scratch.select_nth_unstable_by(k, f32::total_cmp);
        self.floor = Some(*p * 10f32.powf(FLOOR_BIAS_DB / 10.0));
        let mean = db[lo..hi].iter().map(|v| lin(*v)).sum::<f32>() / width as f32;
        // The spectrum is an average over frames (new = alpha * frame + (1 -
        // alpha) * old), which spreads a burst over the frames after it.
        // The power of this frame alone comes back from two averages.
        let alpha = if alpha.is_finite() { alpha.clamp(0.05, 1.0) } else { 1.0 };
        let alone = self.last_mean.map_or(mean, |old| ((mean - (1.0 - alpha) * old) / alpha).max(0.0));
        self.last_mean = Some(mean);
        let mean = alone;
        if self.chan.len() == FRAMES {
            self.chan.pop_front();
        }
        self.chan.push_back(mean);
    }

    /// The SNR of the channel in its own width, dB, and whether the signal
    /// is in the noise (the number is then [`METER_FLOOR_DB`]). None when
    /// the noise beside the channel cannot be read. The signal power is
    /// that of the frames near the strongest of the last seconds, so a
    /// signal of bursts reads as its bursts (when the bursts are well above
    /// the noise and the channel is some bins wide).
    pub fn snr_db(&self) -> Option<(f32, bool)> {
        let floor = self.floor.filter(|f| *f > 0.0)?;
        if self.chan.len() < 5 {
            return None;
        }
        // "on" is within 6 dB of the strong frames (the 95th percentile, not
        // one peak). A channel of a few bins moves that much with noise
        // alone, so there all frames count.
        let mut sorted: Vec<f32> = self.chan.iter().copied().collect();
        sorted.sort_by(f32::total_cmp);
        let top = sorted[(sorted.len() * 19 / 20).min(sorted.len() - 1)];
        let gate = if self.key.2 - self.key.1 >= BURST_BINS { top * 0.25 } else { 0.0 };
        let (sum, count) = sorted.iter().filter(|v| **v >= gate).fold((0.0, 0), |(s, c), v| (s + v, c + 1));
        let snr = (sum / count.max(1) as f32 - floor) / floor;
        let db = if snr > 0.0 { 10.0 * snr.log10() } else { f32::NEG_INFINITY };
        Some(if db > METER_FLOOR_DB { (db, false) } else { (METER_FLOOR_DB, true) })
    }
}

/// The margin from what is known: the mode's threshold, the channel SNR of
/// the meter, the status of the receiver.
pub fn margin(th: Option<Threshold>, channel: Option<(f32, bool)>, status: &RxStatus) -> Option<Margin> {
    let th = th?;
    // The receiver's own SNR counts only against what it read at the
    // threshold (the estimates of the receivers differ too much).
    let from_rx = status.snr_db.filter(|s| s.is_finite() && status.locked).zip(th.receiver_db).map(|(snr, required_db)| Margin {
        snr_db: snr,
        required_db,
        margin_db: snr - required_db,
        source: SnrSource::Receiver,
        basis: th.basis,
        below_noise: false,
    });
    match channel {
        // a mode that decodes under the noise: the meter cannot see its signal, the receiver may
        Some((_, true)) if th.required_db < METER_FLOOR_DB => from_rx,
        Some((snr, below_noise)) => {
            Some(Margin { snr_db: snr, required_db: th.required_db, margin_db: snr - th.required_db, source: SnrSource::Channel, basis: th.basis, below_noise })
        }
        None => from_rx,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rusty_air_sdr_core::Complex32;
    use rusty_air_sdr_dsp::spectrum::Spectrum;

    const RATE: f64 = 480e3;

    /// White noise of power `sigma2` with a signal of power 1 that fills
    /// `width` Hz at `offset` (many tones), on for `duty` of each 0.2 s;
    /// through the engine's spectrum into a meter tuned to `tune`.
    fn read(sigma2: f64, signal: Option<(f64, f64)>, duty: f64, tune: (f64, f64)) -> Option<(f32, bool)> {
        let mut spec = Spectrum::new(2048, RATE, 25.0);
        spec.set_averaging(0.5);
        let mut meter = ChannelMeter::default();
        let mut seed = 0x1234_5678_9abc_def1_u64;
        let mut unit = move || {
            seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
            ((seed >> 11) as f64 + 0.5) / (1u64 << 53) as f64
        };
        let tones: Vec<(f64, f64)> = signal
            .map(|(offset, width)| (0..64).map(|k| (offset - width / 2.0 + width * (k as f64 + 0.5) / 64.0, unit() * std::f64::consts::TAU)).collect())
            .unwrap_or_default();
        let amp = (1.0 / 64.0_f64).sqrt();
        let mut t = 0u64;
        let mut block = vec![Complex32::new(0.0, 0.0); 4096];
        for _ in 0..(3.0 * RATE / 4096.0) as usize {
            for s in &mut block {
                let r = (-unit().ln() * sigma2).sqrt();
                let a = std::f64::consts::TAU * unit();
                let (mut re, mut im) = (r * a.cos(), r * a.sin());
                let sec = t as f64 / RATE;
                if (sec / 0.2).fract() < duty {
                    for (f, ph) in &tones {
                        let w = std::f64::consts::TAU * f * sec + ph;
                        re += amp * w.cos();
                        im += amp * w.sin();
                    }
                }
                *s = Complex32::new(re as f32, im as f32);
                t += 1;
            }
            spec.push(&block);
            if let Some(db) = spec.take() {
                meter.frame(&db, 0.5, RATE, tune.0, tune.1, 100e6);
            }
        }
        meter.snr_db()
    }

    /// Noise power for an SNR in `width`.
    fn sigma2(snr_db: f64, width: f64) -> f64 {
        RATE / width / 10f64.powf(snr_db / 10.0)
    }

    #[test]
    fn reads_the_snr_in_the_channel_width() {
        for (snr, width, offset) in [(10.0, 25e3, 60e3), (3.0, 25e3, -150e3), (20.0, 50e3, 0.0), (6.0, 12.5e3, 100e3), (0.0, 6.25e3, 30e3)] {
            let (db, below) = read(sigma2(snr, width), Some((offset, width)), 1.0, (offset, width)).unwrap();
            assert!(!below && (f64::from(db) - snr).abs() < 1.5, "{snr} dB in {width} Hz read {db}");
        }
    }

    #[test]
    fn bursts_read_as_bursts_and_noise_as_noise() {
        // on for 30 % of the time: still the SNR of the bursts
        let (db, _) = read(sigma2(12.0, 25e3), Some((60e3, 25e3)), 0.3, (60e3, 25e3)).unwrap();
        assert!((db - 12.0).abs() < 2.0, "bursts read {db}");
        // no signal: far below any threshold
        let (db, below) = read(1.0, None, 1.0, (60e3, 25e3)).unwrap();
        assert!(below || db < -3.0, "noise read {db}");
        // a neighbour 50 kHz away does not change the reading of an empty channel
        let (db, below) = read(sigma2(20.0, 25e3), Some((110e3, 25e3)), 1.0, (60e3, 25e3)).unwrap();
        assert!(below || db < -3.0, "beside a neighbour read {db}");
    }

    #[test]
    fn no_reading_without_noise_beside_the_channel() {
        // the channel fills the capture, or is partly outside it
        assert_eq!(read(1.0, None, 1.0, (0.0, 440e3)), None);
        assert_eq!(read(1.0, None, 1.0, (235e3, 25e3)), None);
        let mut m = ChannelMeter::default();
        m.frame(&[], 0.5, RATE, 0.0, 25e3, 0.0);
        m.frame(&[f32::NAN; 2048], 0.5, RATE, f64::NAN, 25e3, 0.0);
        m.frame(&[f32::NAN; 2048], 0.5, RATE, 0.0, 25e3, 0.0);
        assert!(m.snr_db().is_none());
    }

    #[test]
    fn the_margin_rules() {
        let th = |required_db, receiver_db| Some(Threshold { required_db, receiver_db, basis: Basis::Decodes });
        let st = |locked, snr_db| RxStatus { locked, snr_db, ..RxStatus::default() };
        // the channel meter first
        let m = margin(th(5.0, Some(14.0)), Some((19.5, false)), &st(true, Some(30.0))).unwrap();
        assert!(m.source == SnrSource::Channel && (m.margin_db - 14.5).abs() < 1e-4 && m.required_db == 5.0);
        // no meter: the receiver's SNR against its own reading at the threshold
        let m = margin(th(5.0, Some(14.0)), None, &st(true, Some(20.0))).unwrap();
        assert!(m.source == SnrSource::Receiver && (m.margin_db - 6.0).abs() < 1e-4);
        // no such reading, or not locked: the receiver's SNR is not used
        assert!(margin(th(5.0, None), None, &st(true, Some(20.0))).is_none());
        assert!(margin(th(5.0, Some(14.0)), None, &st(false, Some(20.0))).is_none());
        assert!(margin(th(5.0, Some(14.0)), None, &st(true, Some(f32::NAN))).is_none());
        assert!(margin(None, Some((19.5, false)), &st(true, Some(20.0))).is_none());
        // in the noise: a negative margin, but nothing for a mode that decodes under the noise
        let m = margin(th(5.0, None), Some((METER_FLOOR_DB, true)), &st(false, None)).unwrap();
        assert!(m.below_noise && m.margin_db < -16.0);
        assert!(margin(th(-21.0, None), Some((METER_FLOOR_DB, true)), &st(false, None)).is_none());
        let m = margin(th(-21.0, Some(-21.0)), Some((METER_FLOOR_DB, true)), &st(true, Some(-15.0))).unwrap();
        assert!(m.source == SnrSource::Receiver && (m.margin_db - 6.0).abs() < 1e-4);
    }
}
