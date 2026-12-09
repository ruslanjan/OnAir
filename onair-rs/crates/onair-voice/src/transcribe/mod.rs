// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Live transcription frame (port of the shape of the C++ `transcribe`):
//! voice audio in, transcript entries out. An engine tap copies the
//! receiver's audio into a bounded queue; a cutter thread runs the
//! [`VoiceSegmenter`]; each transmission goes into a short queue (the oldest
//! is dropped when the speech engine cannot keep up); a speech thread runs
//! the [`SpeechEngine`], the hallucination filters and the callsign reader.
//!
//! The C++ links whisper.cpp (a C/C++ library). This port does not: the
//! speech engine is a trait, and [`ExternalEngine`] runs a speech program
//! the user installed (for example the whisper.cpp command line program) on
//! a temporary 16 kHz WAV file and reads the text it prints.

use crate::callsign::{CallsignHit, find_callsigns, guess_speaker};
use crate::segmenter::{SegmenterOptions, VoiceSegment, VoiceSegmenter};
use crossbeam_channel::{Receiver, Sender, bounded};
use onair_audio::recorder::to_stereo;
use onair_audio::wav::WavWriter;
use onair_engine::{Tap, TapCtx, TapEvent, TapMask};
use std::collections::VecDeque;
use std::path::PathBuf;
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

mod engine;
mod transcriber;

pub use engine::filter_hallucination;
#[cfg(test)]
use engine::strip_times;
use engine::wall_ms;

/// Options for one transcription.
#[derive(Debug, Clone, PartialEq)]
pub struct SpeechOptions {
    /// "en"; "auto" detects.
    pub language: String,
    /// Biases the words (initial prompt).
    pub prompt: String,
    pub threads: u32,
}

/// What a speech engine gave.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SpeechResult {
    pub text: String,
    /// The engine's own probability that there was no speech (0 when not known).
    pub no_speech_prob: f32,
    /// Mean log probability of the tokens (0 when not known).
    pub avg_logprob: f32,
}

/// A speech-to-text engine. May be called from one thread at a time.
pub trait SpeechEngine: Send + Sync {
    fn name(&self) -> &str;
    /// `pcm16k`: mono, 16 kHz.
    fn transcribe(&self, pcm16k: &[f32], o: &SpeechOptions) -> Result<SpeechResult, String>;
}

/// Runs a speech program on a temporary WAV file. In the arguments,
/// `{wav}` is the file, `{lang}` the language, `{prompt}` the prompt and
/// `{threads}` the thread count. The program's standard output is the text
/// (lines that look like "[00:00:00.000 --> 00:00:02.000]" lose that part).
///
/// Example (whisper.cpp): program `whisper-cli`, arguments
/// `-m /path/ggml-base.en.bin -f {wav} -l {lang} -t {threads} -nt -np`.
#[derive(Debug, Clone)]
pub struct ExternalEngine {
    pub program: PathBuf,
    pub args: Vec<String>,
    /// The longest a transcription may take.
    pub timeout: Duration,
}

static TMP_N: AtomicU64 = AtomicU64::new(0);

// ---------------------------------------------------------------- filters

/// What the filters decide on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FilterConfig {
    pub no_speech_max: f32,
    pub min_logprob: f32,
}

const JUNK: &[&str] = &[
    "thank you",
    "thanks",
    "thank you very much",
    "thanks for watching",
    "thank you for watching",
    "thank you so much",
    "you",
    "bye",
    "bye bye",
    "goodbye",
    "the end",
    "please subscribe",
    "like and subscribe",
    "subscribe",
    "see you next time",
    "see you in the next video",
    "i",
    "uh",
    "um",
    "hmm",
    "mm",
    "mmm",
    "oh",
    "ah",
    "so",
    "yeah",
    "you you",
    "thank you thank you",
    "subtitles by the amaraorg community",
    "transcribed by",
    "www",
    "music",
    "applause",
    "silence",
    "blank audio",
];

// ---------------------------------------------------------------- the transcriber

/// One transcribed transmission.
#[derive(Debug, Clone, PartialEq)]
pub struct TranscriptEntry {
    pub start_ms: i64,
    pub dur_sec: f64,
    pub freq_hz: f64,
    pub mode: String,
    pub text: String,
    pub callsigns: Vec<CallsignHit>,
    /// "ATC", "Aircraft" or "".
    pub speaker: String,
    pub level_db: f32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TranscribeConfig {
    pub enabled: bool,
    /// Transmissions waiting; the oldest is dropped beyond.
    pub queue_max: usize,
    pub speech: SpeechOptions,
    pub filter: FilterConfig,
    pub segmenter: SegmenterOptions,
    /// Entries kept in memory.
    pub keep: usize,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct TranscriberStats {
    pub segments: u64,
    /// Transmissions thrown away because the queue was full.
    pub dropped: u64,
    /// Audio blocks lost before the cutter.
    pub audio_dropped: u64,
    pub done: u64,
    pub kept: u64,
    pub filtered: u64,
    pub errors: u64,
    pub queued: usize,
    pub busy: bool,
    /// Engine time / audio time of the last transmission.
    pub last_rtf: f64,
    pub last_filter: String,
    pub error: String,
}

struct AudioMsg {
    mono: Vec<f32>,
    rate: u32,
    freq: f64,
    mode: String,
    wall_ms: i64,
}

struct State {
    cfg: TranscribeConfig,
    engine: Option<Arc<dyn SpeechEngine>>,
    queue: VecDeque<(VoiceSegment, f64, String)>,
    entries: VecDeque<TranscriptEntry>,
    stats: TranscriberStats,
    stop: bool,
}

struct Shared {
    st: Mutex<State>,
    cv: Condvar,
    enabled: AtomicBool,
    audio_dropped: AtomicU64,
    /// Audio blocks sent to the cutter and not yet handled (for `wait_idle`).
    in_flight: AtomicU64,
}

/// The transcriber: make one, attach its tap, set an engine.
pub struct Transcriber {
    shared: Arc<Shared>,
    tx: Sender<AudioMsg>,
    threads: Vec<JoinHandle<()>>,
}

struct TranscribeTap {
    tx: Sender<AudioMsg>,
    shared: Arc<Shared>,
    freq: f64,
    mode: String,
}

#[cfg(test)]
mod tests;
