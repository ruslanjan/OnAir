// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Audio devices, audio and IQ recording, time machine, audio clean-up.
//!
//! Owned by the platform package `audio` (see `docs/PLATFORM_PLAN.md`).
//! The recorders and the time machine are engine taps: they copy on the
//! engine thread into bounded queues or rings and do the disk work on their
//! own threads. Drops are counted, never waited for.

pub mod device;
pub mod out_ring;
pub mod wav;

pub use device::{AudioOutput, OutputCtl, OutputDevice, output_devices};
/// The clean-up chain lives in `rusty-air-sdr-dsp` (the engine applies it too).
pub use rusty_air_sdr_dsp::cleanup;
pub use wav::{WavAudio, WavWriter, read_wav, wav_info};
pub mod recorder;
pub mod timefmt;

pub use cleanup::{
    AudioProfile, CleanupBank, CleanupChain, CleanupChoice, CleanupSettings, CleanupStats,
};
pub use recorder::{
    AudioFormat, AudioRecOptions, AudioRecStats, AudioRecorder, MP3_KBPS, audio_file_name,
    mp3_available,
};
pub mod iqrec;
pub use iqrec::{IqRecOptions, IqRecStats, IqRecorder, IqTapPoint, iq_file_name};
pub mod time_machine;
pub use time_machine::{TimeMachine, TimeMachineStats};
pub mod listen;
pub use listen::{ListenStats, Listener, StereoRateChanger};
