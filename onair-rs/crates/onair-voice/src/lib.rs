// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Voice channels: voice monitor, clips, transcripts, conversations, speech
//! codecs, voice keys.
//!
//! Owned by the platform package `audio` (see `docs/PLATFORM_PLAN.md`).
//! Slow work runs on own threads; engine taps only copy into bounded queues.

pub mod callsign;
pub mod captions;
pub mod clips;
pub mod codec;
pub mod conversation;
pub mod keys;
pub mod models;
pub mod monitor;
pub mod segmenter;
pub mod tap;
pub mod transcribe;
pub mod transcript;

pub use clips::{ClipHistory, ClipPolicy, ClipRing};
pub use codec::{CodecRegistry, SpeechCodec};
pub use keys::{KeyStore, VoiceKey};
pub use monitor::{CallInfo, Monitor, MonitorSettings, Verdict};
pub use segmenter::{SegmenterOptions, VoiceSegment, VoiceSegmenter};
pub use tap::{MonitorLink, VOICE_MODES, call_from_decode};
pub use transcribe::{
    ExternalEngine, Route, SpeechEngine, TranscribeConfig, Transcriber, WhisperCli,
};
pub use transcript::{TranscriptEntry, TranscriptFilter, TranscriptStore};
