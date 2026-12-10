// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The file of an audio recording: WAV or MP3.

use super::mp3::Mp3Writer;
use crate::wav::{WAV_MAX_DATA, WavWriter};

type Result<T> = std::result::Result<T, String>;
use std::io::Error;
use std::path::{Path, PathBuf};

/// The file format of "Record audio".
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum AudioFormat {
    /// 16-bit PCM.
    #[default]
    Wav,
    /// Through the LAME library; see [`super::mp3_available`].
    Mp3,
}

impl AudioFormat {
    pub const ALL: [AudioFormat; 2] = [AudioFormat::Wav, AudioFormat::Mp3];

    pub fn name(self) -> &'static str {
        match self {
            AudioFormat::Wav => "WAV",
            AudioFormat::Mp3 => "MP3",
        }
    }

    pub fn ext(self) -> &'static str {
        match self {
            AudioFormat::Wav => "wav",
            AudioFormat::Mp3 => "mp3",
        }
    }

    /// `path` with the extension of this format.
    pub fn path(self, path: &Path) -> PathBuf {
        path.with_extension(self.ext())
    }
}

fn text(e: Error) -> String {
    e.to_string()
}

pub(super) enum Sink {
    Wav(WavWriter),
    Mp3(Mp3Writer),
}

impl Sink {
    pub fn create(path: &Path, rate: u32, channels: u16, format: AudioFormat) -> Result<Sink> {
        Ok(match format {
            AudioFormat::Wav => {
                Sink::Wav(WavWriter::create(path, rate, channels).map_err(|e| e.to_string())?)
            }
            AudioFormat::Mp3 => Sink::Mp3(Mp3Writer::create(path, rate, channels).map_err(text)?),
        })
    }

    pub fn channels(&self) -> u16 {
        match self {
            Sink::Wav(w) => w.channels(),
            Sink::Mp3(w) => w.channels(),
        }
    }

    pub fn bytes(&self) -> u64 {
        match self {
            Sink::Wav(w) => w.bytes(),
            Sink::Mp3(w) => w.bytes(),
        }
    }

    pub fn write_f32(&mut self, samples: &[f32]) -> Result<()> {
        match self {
            Sink::Wav(w) => w.write_f32(samples).map_err(|e| e.to_string()),
            Sink::Mp3(w) => w.write_f32(samples).map_err(text),
        }
    }

    /// True when the file cannot grow more (WAV ends at 4 GB).
    pub fn full(&self) -> bool {
        matches!(self, Sink::Wav(w) if w.bytes() > WAV_MAX_DATA)
    }

    /// Closes the file; gives its number of data bytes.
    pub fn finish(self) -> Result<u64> {
        let wav_bytes = self.bytes();
        match self {
            Sink::Wav(w) => w.finish().map(|_| wav_bytes).map_err(|e| e.to_string()),
            Sink::Mp3(w) => w.finish().map_err(text),
        }
    }
}
