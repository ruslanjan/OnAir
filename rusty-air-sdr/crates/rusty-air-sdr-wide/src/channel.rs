// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The path of one channel from the span to its receiver's rate: either a
//! bin of the polyphase bank (then a small mixer for the rest of the offset
//! and a resampler from the bin rate), or the direct path for a channel too
//! wide for the bank (a mixer on the whole span and a resampler).
//! This replaces the C++ `ChannelFilter` (channelizer.cpp) and the capture
//! shifter of the second mode (engine_secondary.cpp).

use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::{Mixer, Resampler};

/// Where a channel takes its samples.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Source {
    /// Bin `index` of the bank (the bin's centre is `centre_hz` from the span centre).
    Bin { index: usize, centre_hz: f64 },
    /// The whole span.
    Direct,
}

/// Mixer and resampler of one channel.
#[derive(Debug)]
pub struct ChannelPath {
    pub source: Source,
    mixer: Mixer,
    rs: Resampler,
    mixed: Vec<Complex32>,
    in_rate: f64,
    out_rate: f64,
}

impl ChannelPath {
    /// A path that brings `offset_hz` (from the span centre) to 0 Hz at
    /// `out_rate`. `in_rate` is the rate of the source (the bin rate or the
    /// span rate); for a bin, the mixer shifts by the rest of the offset.
    pub fn new(source: Source, in_rate: f64, offset_hz: f64, out_rate: f64) -> ChannelPath {
        let shift = match source {
            Source::Bin { centre_hz, .. } => -(offset_hz - centre_hz),
            Source::Direct => -offset_hz,
        };
        ChannelPath {
            source,
            mixer: Mixer::new(in_rate, shift),
            rs: Resampler::new(in_rate, out_rate),
            mixed: Vec::new(),
            in_rate,
            out_rate,
        }
    }

    pub fn in_rate(&self) -> f64 {
        self.in_rate
    }

    pub fn out_rate(&self) -> f64 {
        self.out_rate
    }

    /// Move the channel within the same source (a small retune, a drift):
    /// the phase stays continuous.
    pub fn retune(&mut self, offset_hz: f64) {
        let shift = match self.source {
            Source::Bin { centre_hz, .. } => -(offset_hz - centre_hz),
            Source::Direct => -offset_hz,
        };
        self.mixer.set_shift(shift);
    }

    /// Mix and resample `input` into `out` (cleared first).
    pub fn process(&mut self, input: &[Complex32], out: &mut Vec<Complex32>) {
        self.mixer.process(input, &mut self.mixed);
        self.rs.process(&self.mixed, out);
    }

    pub fn reset(&mut self) {
        self.rs.reset();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn direct_path_moves_a_tone_to_dc() {
        let fs = 1e6;
        let f = 123_456.0;
        let x: Vec<Complex32> = (0..100_000)
            .map(|i| {
                let a = std::f64::consts::TAU * f * i as f64 / fs;
                Complex32::new(a.cos() as f32, a.sin() as f32)
            })
            .collect();
        let mut p = ChannelPath::new(Source::Direct, fs, f, 50e3);
        let mut out = Vec::new();
        p.process(&x, &mut out);
        assert!((out.len() as i64 - 5000).abs() < 50);
        let tail = &out[500..];
        for w in tail.windows(2) {
            assert!((w[1] * w[0].conj()).arg().abs() < 1e-2);
        }
    }
}
