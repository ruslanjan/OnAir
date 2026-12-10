// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The sound card target (the "Sound card" destination of `app/panels/tx_ui.cpp`): the transmission as audio.
//! Two forms: IQ on two channels (left I, right Q, for a radio or a program with an IQ audio input), or the real
//! part on both channels (the audio of an upper-sideband signal whose tones sit above the centre: FT8, PSK,
//! RTTY into the data input of a transceiver). The device is behind [`AudioOut`], so that the app gives its own
//! output and the tests a memory.

use super::SinkCounters;
use rusty_air_sdr_core::{Complex32, Hz, Result, Sink};
use std::sync::Arc;
use std::sync::atomic::Ordering;

/// An audio output that takes stereo frames at its rate.
pub trait AudioOut: Send {
    /// Frames a second.
    fn rate(&self) -> f64;
    /// Queue frames; return the count taken (fewer when the queue is full).
    fn push(&mut self, frames: &[[f32; 2]]) -> usize;
    fn name(&self) -> String;
}

/// What the sound card gets.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum SoundMode {
    /// Left I, right Q.
    #[default]
    IqStereo,
    /// The real part on both channels (audio).
    Audio,
}

impl SoundMode {
    pub const ALL: [SoundMode; 2] = [SoundMode::IqStereo, SoundMode::Audio];
    pub fn name(self) -> &'static str {
        match self {
            SoundMode::IqStereo => "IQ (left I, right Q)",
            SoundMode::Audio => "audio (the upper sideband)",
        }
    }
}

/// The samples of a transmission into an [`AudioOut`]. Its rate is the device rate; the session brings the
/// signal to it.
pub struct SoundCardSink {
    out: Box<dyn AudioOut>,
    mode: SoundMode,
    level: f32,
    center: Hz,
    frames: Vec<[f32; 2]>,
    pub counters: Arc<SinkCounters>,
}

impl SoundCardSink {
    /// `level`: the scale of full scale, 0 ..= 1.
    pub fn new(out: Box<dyn AudioOut>, mode: SoundMode, level: f32) -> SoundCardSink {
        let level = if level.is_finite() {
            level.clamp(0.0, 1.0)
        } else {
            0.7
        };
        SoundCardSink {
            out,
            mode,
            level,
            center: 0.0,
            frames: Vec::new(),
            counters: Arc::default(),
        }
    }
}

/// The frames of IQ samples for a mode and level.
pub fn to_frames(iq: &[Complex32], mode: SoundMode, level: f32, out: &mut Vec<[f32; 2]>) {
    out.clear();
    out.extend(iq.iter().map(|c| match mode {
        SoundMode::IqStereo => [c.re * level, c.im * level],
        SoundMode::Audio => [c.re * level, c.re * level],
    }));
}

impl Sink for SoundCardSink {
    fn sample_rate(&self) -> f64 {
        self.out.rate()
    }
    fn center_frequency(&self) -> Hz {
        self.center
    }
    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        self.center = f;
        Ok(f)
    }
    fn set_gain(&mut self, _db: f32) -> Result<()> {
        Ok(())
    }
    fn write(&mut self, iq: &[Complex32]) -> Result<usize> {
        to_frames(iq, self.mode, self.level, &mut self.frames);
        let n = self.out.push(&self.frames);
        self.counters.samples.fetch_add(n as u64, Ordering::Relaxed);
        self.counters
            .bytes
            .fetch_add(8 * n as u64, Ordering::Relaxed);
        Ok(n)
    }
    fn finish(&mut self) -> Result<()> {
        Ok(())
    }
    fn describe(&self) -> String {
        format!("sound card {} ({})", self.out.name(), self.mode.name())
    }
}
