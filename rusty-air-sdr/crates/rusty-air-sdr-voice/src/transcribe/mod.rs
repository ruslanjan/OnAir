// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Live transcription (port of the C++ `transcribe/transcriber`): voice
//! audio in, transcript entries out. An engine tap copies the receiver's
//! audio into a bounded queue; a cutter thread runs a [`VoiceSegmenter`]
//! for each source; each transmission goes into a short queue (the oldest
//! is dropped when the speech engine cannot keep up); a speech thread runs
//! the [`SpeechEngine`], the hallucination filters and the callsign reader,
//! and adds the entry to the [`TranscriptStore`]. While no transmission is
//! going on nothing runs, so an idle channel costs no processor time.
//!
//! The C++ links whisper.cpp (a C/C++ library). This port does not: the
//! speech engine is a trait. [`WhisperCli`] runs the whisper.cpp command
//! line program that the user installed, with a model of the models folder;
//! [`ExternalEngine`] runs any other speech program. Both read a temporary
//! 16 kHz WAV file.

use crate::callsign::{CallsignHit, CallsignKind, find_callsigns, guess_speaker};
use crate::captions::CaptionTrack;
use crate::segmenter::{SegmenterOptions, VoiceSegment, VoiceSegmenter};
use crate::transcript::{TranscriptEntry, TranscriptStore};
use crossbeam_channel::{Receiver, Sender, bounded};
use rusty_air_sdr_audio::recorder::to_stereo;
use rusty_air_sdr_audio::wav::WavWriter;
use rusty_air_sdr_engine::{Tap, TapCtx, TapEvent, TapMask};
use std::collections::{HashMap, VecDeque};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

mod engine;
mod filter;
mod tap;
mod transcriber;
mod whisper_cli;

pub use filter::filter_hallucination;
pub use whisper_cli::WhisperCli;

/// Options for one transcription.
#[derive(Debug, Clone, PartialEq)]
pub struct SpeechOptions {
    /// "en"; "auto" detects (multilingual models only).
    pub language: String,
    /// The text comes out in English (multilingual models only).
    pub translate: bool,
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
    /// Mean probability of the tokens, 0..1.
    pub confidence: f32,
    /// False for engines that give no token probabilities.
    pub confidence_available: bool,
    /// The language the engine detected or was told ("de"), "" when not known.
    pub lang: String,
}

/// A speech-to-text engine. May be called from one thread at a time.
pub trait SpeechEngine: Send + Sync {
    fn name(&self) -> &str;
    /// True when the engine can do English only: it gets the language "en"
    /// and no translation pass.
    fn english_only(&self) -> bool {
        false
    }
    /// `pcm16k`: mono, 16 kHz.
    fn transcribe(&self, pcm16k: &[f32], o: &SpeechOptions) -> Result<SpeechResult, String>;
    /// The program ends: a transcription in progress returns as soon as it can.
    fn abort(&self) {}
}

/// Runs a speech program on a temporary WAV file. In the arguments,
/// `{wav}` is the file, `{lang}` the language, `{prompt}` the prompt,
/// `{threads}` the thread count and `{task}` "translate" or "transcribe".
/// The program's standard output is the text (lines that look like
/// "[00:00:00.000 --> 00:00:02.000]" lose that part).
///
/// Example (whisper.cpp): program `whisper-cli`, arguments
/// `-m /path/ggml-base.en.bin -f {wav} -l {lang} -t {threads} -nt -np`.
#[derive(Debug)]
pub struct ExternalEngine {
    pub program: PathBuf,
    pub args: Vec<String>,
    /// The longest a transcription may take.
    pub timeout: Duration,
    abort: AtomicBool,
}

/// What the filters decide on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FilterConfig {
    pub no_speech_max: f32,
    pub min_logprob: f32,
}

/// Where a piece of audio comes from.
#[derive(Debug, Clone, PartialEq)]
pub struct SourceInfo {
    /// Identifies the channel (the segmenter state lives under it).
    pub key: i64,
    pub freq_hz: f64,
    /// "airband", "marine", "audio".
    pub mode: String,
    /// "118.700 Tower".
    pub channel: String,
    /// Selects the prompt: "aviation", "marine", "general".
    pub domain: String,
    /// Skip transmissions with no speech rhythm (music, tones).
    pub reject_music: bool,
}

/// A rule of the tap: what to do with the sound of a mode.
#[derive(Debug, Clone, PartialEq)]
pub struct Route {
    /// The mode id of the receiver ("airband"); "*" is every mode.
    pub mode_id: String,
    /// False: the sound of this mode is not transcribed.
    pub feed: bool,
    /// The `mode`, `domain` and `channel` of the entries. An empty channel
    /// becomes the frequency ("118.700").
    pub mode: String,
    pub domain: String,
    pub channel: String,
    pub reject_music: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TranscribeConfig {
    pub enabled: bool,
    /// Transmissions waiting; the oldest is dropped beyond.
    pub queue_max: usize,
    /// "en"; "auto" detects.
    pub language: String,
    /// Also keep an English translation next to the original text (a
    /// second pass, about 1.5 times the cost; multilingual models only).
    pub translate: bool,
    /// Above this average speed (engine time / audio time) the translation
    /// pass is skipped.
    pub translate_max_rtf: f64,
    /// Processor threads of the speech engine for one transmission.
    pub threads: u32,
    /// Added to the built-in prompt of the domain.
    pub extra_prompt: String,
    pub filter: FilterConfig,
    pub segmenter: SegmenterOptions,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct TranscriberStats {
    /// Transmissions cut.
    pub segments: u64,
    /// Transmissions thrown away because the queue was full.
    pub dropped: u64,
    /// Audio blocks lost before the cutter.
    pub audio_dropped: u64,
    pub done: u64,
    pub kept: u64,
    pub filtered: u64,
    pub errors: u64,
    /// Transmissions left out because they were music or a tone.
    pub music_skipped: u64,
    pub translated: u64,
    /// Translation passes that the performance guard skipped.
    pub translate_skipped: u64,
    pub queued: usize,
    pub busy: bool,
    /// Engine time / audio time of the last transmission.
    pub last_rtf: f64,
    pub avg_rtf: f64,
    pub last_filter: String,
    pub error: String,
}

/// Called for each kept entry (after it is in the store), on the speech thread.
pub type OnEntry = Box<dyn Fn(&TranscriptEntry) + Send + Sync>;
/// Which aircraft on the screen a callsign belongs to: the ICAO address
/// (hex) or the callsign; None when none.
pub type Resolver = Box<dyn Fn(&CallsignHit) -> Option<String> + Send + Sync>;

enum Msg {
    Audio {
        src: Arc<SourceInfo>,
        mono: Vec<f32>,
        rate: u32,
        wall_ms: i64,
    },
    /// The channel went away: finish its transmission.
    End { key: i64, wall_ms: i64 },
}

struct Job {
    src: Arc<SourceInfo>,
    seg: VoiceSegment,
    turn: u32,
}

struct State {
    cfg: TranscribeConfig,
    engine: Option<Arc<dyn SpeechEngine>>,
    queue: VecDeque<Job>,
    stats: TranscriberStats,
    routes: Arc<Vec<Route>>,
    clock: Option<Arc<CaptionTrack>>,
    on_entry: Option<Arc<OnEntry>>,
    resolver: Option<Arc<Resolver>>,
    stop: bool,
}

struct Shared {
    st: Mutex<State>,
    cv: Condvar,
    store: Arc<TranscriptStore>,
    /// The switch is on and an engine is set.
    live: AtomicBool,
    /// Grows when the routes or the clock change (the tap reads them again).
    routes_ver: AtomicU64,
    /// A transmission is being cut now.
    cutting: AtomicBool,
    audio_dropped: AtomicU64,
    /// Messages sent to the cutter and not yet handled (for `wait_idle`).
    in_flight: AtomicU64,
}

/// The transcriber: make one, attach its tap, set the routes and an engine.
pub struct Transcriber {
    shared: Arc<Shared>,
    tx: Sender<Msg>,
    threads: Vec<JoinHandle<()>>,
}

fn wall_ms() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_millis() as i64)
}

#[cfg(test)]
mod tests;
