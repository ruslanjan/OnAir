// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The saved settings of the Transmit page, its presets and its log.

use onair_tx::msg::{self, Values};
use onair_tx::safety::{SafetyConfig, Target};
use onair_tx::sink::{self, FileFormat, SoundMode};
use onair_tx::voice::Modulation;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::PathBuf;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub(super) enum What {
    Mode,
    Voice,
    Dtmf,
    Carrier,
}

/// Where the voice comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub(super) enum AudioIn {
    Microphone,
    Wav,
    Tone,
    Silence,
}

impl AudioIn {
    pub(super) const ALL: [AudioIn; 4] = [
        AudioIn::Microphone,
        AudioIn::Wav,
        AudioIn::Tone,
        AudioIn::Silence,
    ];
    pub(super) fn name(self) -> &'static str {
        match self {
            AudioIn::Microphone => "Microphone",
            AudioIn::Wav => "WAV file",
            AudioIn::Tone => "Tone",
            AudioIn::Silence => "Silence",
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub(super) struct Saved {
    pub safety: SafetyConfig,
    pub what: What,
    pub mode: Option<String>,
    /// Send the message of the form (false: the mode's test signal).
    pub message: bool,
    /// The form values of each mode.
    pub msg: BTreeMap<String, Values>,
    pub audio: AudioIn,
    pub wav: Option<PathBuf>,
    pub modulation: Modulation,
    pub looped: bool,
    pub tone_hz: f64,
    pub mic_device: String,
    pub mic_gain: f32,
    /// Transmit only while the push-to-talk button is held.
    pub ptt_hold: bool,
    pub keys: String,
    pub target: Target,
    pub folder: Option<PathBuf>,
    pub format: FileFormat,
    pub rate: f64,
    pub net_tcp: bool,
    pub net_addr: String,
    pub radio_driver: String,
    pub radio_args: String,
    pub radio_name: String,
    pub sound_device: String,
    pub sound_mode: SoundMode,
    pub sound_level: f32,
    pub center_mhz: f64,
    pub offset_khz: f64,
    pub power_w: f64,
    /// The output level, dB (0 = full scale).
    pub level_db: f64,
    pub seconds: f64,
    pub endless: bool,
    pub audit_file: Option<PathBuf>,
    pub presets: Vec<Preset>,
}

impl Default for Saved {
    fn default() -> Self {
        Saved {
            safety: SafetyConfig::default(),
            what: What::Mode,
            mode: None,
            message: true,
            msg: BTreeMap::new(),
            audio: AudioIn::Tone,
            wav: None,
            modulation: Modulation::Nfm,
            looped: false,
            tone_hz: 1000.0,
            mic_device: String::new(),
            mic_gain: 1.0,
            ptt_hold: true,
            keys: String::new(),
            target: Target::DummyLoad,
            folder: None,
            format: FileFormat::SigmfCf32,
            rate: 1_000_000.0,
            net_tcp: false,
            net_addr: format!("127.0.0.1:{}", sink::NET_PORT),
            radio_driver: String::new(),
            radio_args: String::new(),
            radio_name: String::new(),
            sound_device: String::new(),
            sound_mode: SoundMode::Audio,
            sound_level: 0.7,
            center_mhz: 145.5,
            offset_khz: 0.0,
            power_w: 5.0,
            level_db: 0.0,
            seconds: 10.0,
            endless: false,
            audit_file: None,
            presets: Vec::new(),
        }
    }
}

impl Saved {
    /// The form values of a mode (the defaults the first time).
    pub(super) fn values(&mut self, mode: &str) -> Option<&mut Values> {
        let f = msg::form(mode)?;
        Some(
            self.msg
                .entry(mode.to_owned())
                .or_insert_with(|| f.defaults()),
        )
    }

    /// The settings without the safety and the presets: what a preset keeps.
    pub(super) fn preset_body(&self) -> Saved {
        Saved {
            safety: SafetyConfig::default(),
            presets: Vec::new(),
            ..self.clone()
        }
    }

    /// Use a preset: everything but the safety settings and the presets.
    pub(super) fn apply(&mut self, p: &Saved) {
        let keep = (
            std::mem::take(&mut self.safety),
            std::mem::take(&mut self.presets),
        );
        *self = Saved {
            safety: keep.0,
            presets: keep.1,
            ..p.clone()
        };
    }
}

/// A named set of the Transmit settings (never the safety settings).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub(super) struct Preset {
    pub name: String,
    pub body: Box<Saved>,
}

/// One line of the TX log: what was sent in this run of the program.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct LogEntry {
    pub utc: String,
    pub label: String,
    pub what: String,
    pub target: Target,
    pub mhz: f64,
    pub seconds: f64,
    pub ended: String,
}

pub(super) fn target_name(t: Target) -> &'static str {
    match t {
        Target::Radio => "Radio",
        Target::DummyLoad => "Dummy load",
        Target::IqFile => "IQ file",
        Target::Network => "Network",
        Target::SoundCard => "Sound card",
    }
}

impl LogEntry {
    /// One CSV line (for the clipboard).
    pub(super) fn csv(&self) -> String {
        let q = |s: &str| format!("\"{}\"", s.replace('"', "\"\""));
        format!(
            "{},{},{},{},{:.6},{:.1},{}",
            self.utc,
            q(&self.label),
            q(&self.what),
            target_name(self.target),
            self.mhz,
            self.seconds,
            q(&self.ended)
        )
    }
}
