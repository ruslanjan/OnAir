// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The example plugin of RustyAirSDR (`rusty-air-sdr/docs/PLUGINS.md`).
//!
//! * The mode `example_tone` finds bursts of a carrier in the channel. For each burst it
//!   reports the length, the level and the frequency from the channel centre.
//! * The codec `example_ulaw` decodes G.711 mu-law speech (one byte for each sample).
//!
//! The signature of the example is in `plugin.toml`; a signature has no code.

mod ulaw;

use rusty_air_sdr_plugin_sdk::{Iq, Mode, export_codec, export_mode};
use std::f64::consts::TAU;

/// A burst must be this long to be reported, seconds.
const MIN_BURST: f64 = 0.005;
/// The power is smoothed over this time, seconds.
const SMOOTH: f64 = 0.001;

struct ToneFinder {
    rate: f64,
    /// Burst power / noise power at which a burst starts (from the setting `threshold_db`).
    threshold: f64,
    /// Smoothed power of the signal and of the noise.
    power: f64,
    noise: f64,
    /// Samples seen; the first 20 ms measure the noise.
    seen: u64,
    prev: Iq,
    in_burst: bool,
    burst_len: u64,
    burst_power: f64,
    /// Sum of conj(previous) * sample over the burst: its angle is the phase step of a sample.
    step_re: f64,
    step_im: f64,
    bursts: u32,
}

impl ToneFinder {
    fn end_burst(&mut self) {
        self.in_burst = false;
        let seconds = self.burst_len as f64 / self.rate;
        if seconds < MIN_BURST {
            return;
        }
        self.bursts += 1;
        let hz = self.step_im.atan2(self.step_re) * self.rate / TAU;
        let level_db = 10.0
            * (self.burst_power / self.burst_len as f64)
                .max(1e-12)
                .log10();
        let snr_db =
            10.0 * (self.burst_power / self.burst_len as f64 / self.noise.max(1e-12)).log10();
        let (ms, hz_text, level) = (
            format!("{:.0}", seconds * 1e3),
            format!("{hz:.0}"),
            format!("{level_db:.1}"),
        );
        rusty_air_sdr_plugin_sdk::decode(&format!("burst {ms} ms at {hz_text} Hz, {level} dBFS"))
            .field("length_ms", &ms)
            .field("offset_hz", &hz_text)
            .field("level_dbfs", &level)
            .send();
        rusty_air_sdr_plugin_sdk::table_row(
            "bursts",
            &format!("{}\t{ms}\t{hz_text}\t{level}", self.bursts),
        );
        rusty_air_sdr_plugin_sdk::status(
            &format!("{} bursts, last at {hz_text} Hz", self.bursts),
            true,
            Some(snr_db as f32),
        );
    }
}

impl Mode for ToneFinder {
    fn open(_index: u32, sample_rate: f64) -> Option<Self> {
        rusty_air_sdr_plugin_sdk::table_define(
            "bursts",
            "Bursts",
            "No.\tLength, ms\tOffset, Hz\tLevel, dBFS",
        );
        rusty_air_sdr_plugin_sdk::status("waiting for a burst", false, None);
        Some(ToneFinder {
            rate: sample_rate,
            threshold: 10.0,
            power: 0.0,
            noise: 0.0,
            seen: 0,
            prev: Iq::default(),
            in_burst: false,
            burst_len: 0,
            burst_power: 0.0,
            step_re: 0.0,
            step_im: 0.0,
            bursts: 0,
        })
    }

    fn process(&mut self, iq: &[Iq]) {
        let fast = 1.0 / (SMOOTH * self.rate);
        let slow = fast / 100.0;
        let warm_up = (0.02 * self.rate) as u64;
        for s in iq {
            let p = f64::from(s.re * s.re + s.im * s.im);
            self.power += (p - self.power) * fast;
            self.seen += 1;
            if self.seen <= warm_up {
                // the first 20 ms: the mean power is the first estimate of the noise
                self.noise += (p - self.noise) / self.seen as f64;
            } else if !self.in_burst && self.power > self.noise * self.threshold {
                self.in_burst = true;
                self.burst_len = 0;
                self.burst_power = 0.0;
                (self.step_re, self.step_im) = (0.0, 0.0);
            } else if self.in_burst && self.power < self.noise * self.threshold * 0.5 {
                self.end_burst();
            } else if !self.in_burst {
                self.noise += (p - self.noise) * slow;
            }
            if self.in_burst {
                self.burst_len += 1;
                self.burst_power += p;
                self.step_re += f64::from(self.prev.re * s.re + self.prev.im * s.im);
                self.step_im += f64::from(self.prev.re * s.im - self.prev.im * s.re);
            }
            self.prev = *s;
        }
    }

    fn param(&mut self, key: &str, value: &str) -> bool {
        match (key, value.parse::<f64>()) {
            ("threshold_db", Ok(db)) => {
                self.threshold = 10f64.powf(db / 10.0);
                true
            }
            _ => false,
        }
    }

    fn reset(&mut self) {
        (self.power, self.noise, self.seen, self.in_burst) = (0.0, 0.0, 0, false);
    }

    fn flush(&mut self) {
        if self.in_burst {
            self.end_burst();
        }
    }
}

export_mode!(ToneFinder);
export_codec!(ulaw::Ulaw);
