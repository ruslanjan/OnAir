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

/// Options for one transcription.
#[derive(Debug, Clone, PartialEq)]
pub struct SpeechOptions {
    /// "en"; "auto" detects.
    pub language: String,
    /// Biases the words (initial prompt).
    pub prompt: String,
    pub threads: u32,
}

impl Default for SpeechOptions {
    fn default() -> Self {
        SpeechOptions {
            language: "en".into(),
            prompt: String::new(),
            threads: 2,
        }
    }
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

impl ExternalEngine {
    pub fn new(program: impl Into<PathBuf>, args: &[&str]) -> ExternalEngine {
        ExternalEngine {
            program: program.into(),
            args: args.iter().map(|s| s.to_string()).collect(),
            timeout: Duration::from_secs(120),
        }
    }
}

/// Removes "[00:00:00.000 --> 00:00:02.000]" time stamps.
fn strip_times(line: &str) -> &str {
    let t = line.trim();
    if t.starts_with('[')
        && let Some(e) = t.find(']')
        && t[..e].contains("-->")
    {
        return t[e + 1..].trim();
    }
    t
}

static TMP_N: AtomicU64 = AtomicU64::new(0);

impl SpeechEngine for ExternalEngine {
    fn name(&self) -> &str {
        "external program"
    }
    fn transcribe(&self, pcm16k: &[f32], o: &SpeechOptions) -> Result<SpeechResult, String> {
        let wav = std::env::temp_dir().join(format!(
            "onair-stt-{}-{}.wav",
            std::process::id(),
            TMP_N.fetch_add(1, Ordering::Relaxed)
        ));
        let mut w = WavWriter::create(&wav, 16000, 1).map_err(|e| e.to_string())?;
        w.write_f32(pcm16k).map_err(|e| e.to_string())?;
        w.finish().map_err(|e| e.to_string())?;
        let args: Vec<String> = self
            .args
            .iter()
            .map(|a| {
                a.replace("{wav}", &wav.to_string_lossy())
                    .replace("{lang}", &o.language)
                    .replace("{prompt}", &o.prompt)
                    .replace("{threads}", &o.threads.to_string())
            })
            .collect();
        let child = Command::new(&self.program)
            .args(&args)
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn();
        let mut child = match child {
            Ok(c) => c,
            Err(e) => {
                let _ = std::fs::remove_file(&wav);
                return Err(format!("cannot start {}: {e}", self.program.display()));
            }
        };
        let t0 = Instant::now();
        let status = loop {
            match child.try_wait() {
                Ok(Some(s)) => break Ok(s),
                Ok(None) if t0.elapsed() > self.timeout => {
                    let _ = child.kill();
                    let _ = child.wait();
                    break Err("the speech program took too long".to_owned());
                }
                Ok(None) => std::thread::sleep(Duration::from_millis(10)),
                Err(e) => break Err(e.to_string()),
            }
        };
        let mut out = String::new();
        if let Some(mut so) = child.stdout.take() {
            use std::io::Read;
            let _ = so.read_to_string(&mut out);
        }
        let _ = std::fs::remove_file(&wav);
        let status = status?;
        if !status.success() {
            return Err(format!("the speech program failed ({status})"));
        }
        let text = out
            .lines()
            .map(strip_times)
            .filter(|l| !l.is_empty())
            .collect::<Vec<_>>()
            .join(" ");
        Ok(SpeechResult {
            text,
            ..Default::default()
        })
    }
}

// ---------------------------------------------------------------- filters

/// What the filters decide on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FilterConfig {
    pub no_speech_max: f32,
    pub min_logprob: f32,
}

impl Default for FilterConfig {
    fn default() -> Self {
        FilterConfig {
            no_speech_max: 0.6,
            min_logprob: -1.0,
        }
    }
}

fn letters_only(s: &str) -> String {
    let mut o = String::new();
    for c in s.chars() {
        if c.is_alphanumeric() {
            o.extend(c.to_lowercase());
        } else if c.is_whitespace() && !o.is_empty() && !o.ends_with(' ') {
            o.push(' ');
        }
    }
    o.trim_end().to_owned()
}

/// Removes [BLANK_AUDIO], (music), *sigh* and music notes.
fn strip_sound_tags(s: &str) -> String {
    let (mut b, mut p, mut star) = (0, 0, false);
    let mut o = String::new();
    for c in s.chars() {
        match c {
            '[' => b += 1,
            ']' => b = 0.max(b - 1),
            '(' => p += 1,
            ')' => p = 0.max(p - 1),
            '*' => star = !star,
            '♪' | '♫' => {}
            _ if b > 0 || p > 0 || star => {}
            _ => o.push(c),
        }
    }
    o.trim().to_owned()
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

fn is_number_word(w: &str) -> bool {
    [
        "zero", "one", "two", "three", "tree", "four", "fower", "five", "fife", "six", "seven",
        "eight", "nine", "niner",
    ]
    .contains(&w)
        || (!w.is_empty() && w.bytes().all(|c| c.is_ascii_digit()))
}

/// A phrase (1..8 words) repeated back to back: marks the repeats; returns
/// how many words they cover.
fn mark_repeats(w: &[String], drop: &mut Vec<bool>) -> usize {
    let mut covered = 0;
    drop.clear();
    drop.resize(w.len(), false);
    for n in 1..=8 {
        let mut i = 0;
        while i + n * 2 <= w.len() {
            let mut k = 1;
            while i + (k + 1) * n <= w.len() && w[i..i + n] == w[i + k * n..i + (k + 1) * n] {
                k += 1;
            }
            let nums = w[i..i + n].iter().all(|x| is_number_word(x));
            let need = if n == 1 { 6 } else { 3 };
            if k >= need && !nums {
                for d in drop.iter_mut().take(i + k * n).skip(i + n) {
                    if !*d {
                        *d = true;
                        covered += 1;
                    }
                }
                i += k * n;
            } else {
                i += 1;
            }
        }
    }
    covered
}

/// None keeps the text (it may be shortened: a loop is cut to one phrase);
/// Some(reason) drops it ("empty", "junk", "no speech", "repeat", "too
/// fast", "low confidence").
pub fn filter_hallucination(
    text: &mut String,
    r: &SpeechResult,
    dur_sec: f64,
    c: &FilterConfig,
) -> Option<&'static str> {
    let mut t = strip_sound_tags(text.trim());
    if t.is_empty() {
        return Some(if text.trim().is_empty() {
            "empty"
        } else {
            "junk"
        });
    }
    let norm = letters_only(&t);
    if norm.is_empty() || JUNK.contains(&norm.as_str()) {
        return Some("junk");
    }
    if r.avg_logprob < -1.5 && r.avg_logprob != 0.0 {
        return Some("low confidence");
    }
    if r.no_speech_prob > c.no_speech_max && r.avg_logprob < c.min_logprob {
        return Some("no speech");
    }
    let w: Vec<&str> = t.split_whitespace().collect();
    let wl: Vec<String> = w.iter().map(|x| letters_only(x)).collect();
    let mut drop = Vec::new();
    let covered = mark_repeats(&wl, &mut drop);
    if covered > 0 {
        if covered * 10 >= wl.len() * 6 || wl.len() - covered <= 2 {
            return Some("repeat");
        }
        t = w
            .iter()
            .zip(&drop)
            .filter(|(_, d)| !**d)
            .map(|(x, _)| *x)
            .collect::<Vec<_>>()
            .join(" ");
    }
    if dur_sec > 0.0 && norm.len() as f64 / dur_sec > 30.0 && norm.len() > 40 {
        return Some("too fast");
    }
    *text = t;
    None
}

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

impl Default for TranscribeConfig {
    fn default() -> Self {
        TranscribeConfig {
            enabled: false,
            queue_max: 6,
            speech: SpeechOptions::default(),
            filter: FilterConfig::default(),
            segmenter: SegmenterOptions::default(),
            keep: 500,
        }
    }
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

impl Shared {
    fn send(&self, tx: &Sender<AudioMsg>, m: AudioMsg) {
        self.in_flight.fetch_add(1, Ordering::AcqRel);
        if tx.try_send(m).is_err() {
            self.in_flight.fetch_sub(1, Ordering::AcqRel);
            self.audio_dropped.fetch_add(1, Ordering::Relaxed);
        }
    }
}

/// The transcriber: make one, attach its tap, set an engine.
pub struct Transcriber {
    shared: Arc<Shared>,
    tx: Sender<AudioMsg>,
    threads: Vec<JoinHandle<()>>,
}

fn wall_ms() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_millis() as i64)
}

impl Transcriber {
    pub fn new(cfg: TranscribeConfig) -> Transcriber {
        let (tx, rx) = bounded::<AudioMsg>(256);
        let shared = Arc::new(Shared {
            enabled: AtomicBool::new(cfg.enabled),
            st: Mutex::new(State {
                cfg,
                engine: None,
                queue: VecDeque::new(),
                entries: VecDeque::new(),
                stats: TranscriberStats::default(),
                stop: false,
            }),
            cv: Condvar::new(),
            audio_dropped: AtomicU64::new(0),
            in_flight: AtomicU64::new(0),
        });
        let s1 = shared.clone();
        let s2 = shared.clone();
        let mut threads = Vec::new();
        if let Ok(h) = std::thread::Builder::new()
            .name("onair-stt-cut".into())
            .spawn(move || cutter(s1, rx))
        {
            threads.push(h);
        }
        if let Ok(h) = std::thread::Builder::new()
            .name("onair-stt".into())
            .spawn(move || speech(s2))
        {
            threads.push(h);
        }
        Transcriber {
            shared,
            tx,
            threads,
        }
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, State> {
        self.shared.st.lock().unwrap_or_else(|e| e.into_inner())
    }

    pub fn configure(&self, c: TranscribeConfig) {
        self.shared.enabled.store(c.enabled, Ordering::Relaxed);
        let mut g = self.lock();
        if !c.enabled {
            g.queue.clear();
        }
        g.cfg = c;
    }

    pub fn config(&self) -> TranscribeConfig {
        self.lock().cfg.clone()
    }

    pub fn set_engine(&self, e: Option<Arc<dyn SpeechEngine>>) {
        let mut g = self.lock();
        if e.is_none() {
            g.queue.clear();
        }
        g.engine = e;
    }

    pub fn has_engine(&self) -> bool {
        self.lock().engine.is_some()
    }

    /// A tap that feeds the receiver's audio (`mode` and frequency come
    /// from the tuning events).
    pub fn tap(&self) -> Box<dyn Tap> {
        Box::new(TranscribeTap {
            tx: self.tx.clone(),
            shared: self.shared.clone(),
            freq: 0.0,
            mode: String::new(),
        })
    }

    /// Feeds mono audio directly (tests, other sources). Never waits.
    pub fn feed(&self, mono: &[f32], rate: u32, freq: f64, mode: &str, wall_ms: i64) {
        let m = AudioMsg {
            mono: mono.to_vec(),
            rate,
            freq,
            mode: mode.into(),
            wall_ms,
        };
        self.shared.send(&self.tx, m);
    }

    /// Newest last.
    pub fn entries(&self) -> Vec<TranscriptEntry> {
        self.lock().entries.iter().cloned().collect()
    }

    pub fn clear(&self) {
        self.lock().entries.clear();
    }

    pub fn stats(&self) -> TranscriberStats {
        let g = self.lock();
        let mut s = g.stats.clone();
        s.queued = g.queue.len();
        s.audio_dropped = self.shared.audio_dropped.load(Ordering::Relaxed);
        s
    }

    /// Waits until the audio queue and the transmission queue are empty and
    /// nothing runs (tests), at most `max`.
    pub fn wait_idle(&self, max: Duration) -> bool {
        let t0 = Instant::now();
        while t0.elapsed() < max {
            {
                let g = self.lock();
                if self.shared.in_flight.load(Ordering::Acquire) == 0
                    && g.queue.is_empty()
                    && !g.stats.busy
                {
                    return true;
                }
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        false
    }

    /// Plain text of the entries ("2026-10-17 10:15:00 118.700 MHz: text").
    pub fn export_text(&self) -> String {
        self.entries()
            .iter()
            .map(|e| {
                format!(
                    "{} {:.3} MHz: {}\n",
                    onair_audio::timefmt::Utc::from_unix(e.start_ms / 1000).text(),
                    e.freq_hz / 1e6,
                    e.text
                )
            })
            .collect()
    }
}

impl Drop for Transcriber {
    fn drop(&mut self) {
        self.lock().stop = true;
        self.shared.cv.notify_all();
        // the cutter ends when every sender is gone or it sees `stop`
        for t in self.threads.drain(..) {
            let _ = t.join();
        }
    }
}

struct TranscribeTap {
    tx: Sender<AudioMsg>,
    shared: Arc<Shared>,
    freq: f64,
    mode: String,
}

impl Tap for TranscribeTap {
    fn name(&self) -> &str {
        "transcriber"
    }
    fn wants(&self) -> TapMask {
        TapMask::AUDIO | TapMask::STATE
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        match ev {
            TapEvent::Tuned(t) => {
                self.freq = t.center + t.offset;
                if self.mode != t.mode.0 {
                    self.mode = t.mode.0.to_owned();
                }
            }
            TapEvent::Audio(a) if self.shared.enabled.load(Ordering::Relaxed) && a.rate > 0 => {
                let st = to_stereo(a);
                let mono = st.chunks_exact(2).map(|f| 0.5 * (f[0] + f[1])).collect();
                let m = AudioMsg {
                    mono,
                    rate: a.rate,
                    freq: self.freq,
                    mode: self.mode.clone(),
                    wall_ms: wall_ms(),
                };
                self.shared.send(&self.tx, m);
            }
            _ => {}
        }
    }
}

fn cutter(sh: Arc<Shared>, rx: Receiver<AudioMsg>) {
    let mut seg: Option<VoiceSegmenter> = None;
    let mut cur = (0.0f64, String::new());
    loop {
        let m = match rx.recv_timeout(Duration::from_millis(50)) {
            Ok(m) => m,
            Err(crossbeam_channel::RecvTimeoutError::Timeout) => {
                if sh.st.lock().unwrap_or_else(|e| e.into_inner()).stop {
                    return;
                }
                continue;
            }
            Err(_) => return,
        };
        let opts = sh
            .st
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .cfg
            .segmenter
            .clone();
        let mut out = Vec::new();
        // a new rate, channel or mode ends what is going on
        if seg.as_ref().is_some_and(|s| s.rate() != m.rate.max(1000))
            || (m.freq, &m.mode) != (cur.0, &cur.1)
        {
            if let Some(s) = &mut seg {
                s.flush(m.wall_ms, &mut |g| out.push((g, cur.0, cur.1.clone())));
            }
            seg = None;
            cur = (m.freq, m.mode.clone());
        }
        let s = seg.get_or_insert_with(|| VoiceSegmenter::new(m.rate, opts));
        s.push(&m.mono, m.wall_ms, &mut |g| {
            out.push((g, m.freq, m.mode.clone()))
        });
        if out.is_empty() {
            sh.in_flight.fetch_sub(1, Ordering::AcqRel);
            continue;
        }
        let mut g = sh.st.lock().unwrap_or_else(|e| e.into_inner());
        for o in out {
            g.stats.segments += 1;
            if g.engine.is_none() || !g.cfg.enabled {
                continue;
            }
            g.queue.push_back(o);
            while g.queue.len() > g.cfg.queue_max.max(1) {
                g.queue.pop_front();
                g.stats.dropped += 1;
            }
        }
        drop(g);
        sh.in_flight.fetch_sub(1, Ordering::AcqRel);
        sh.cv.notify_all();
    }
}

fn speech(sh: Arc<Shared>) {
    loop {
        let (job, engine, cfg) = {
            let mut g = sh.st.lock().unwrap_or_else(|e| e.into_inner());
            loop {
                if g.stop {
                    return;
                }
                if let (Some(_), Some(_)) = (g.queue.front(), &g.engine) {
                    break;
                }
                g = sh
                    .cv
                    .wait_timeout(g, Duration::from_millis(100))
                    .map(|r| r.0)
                    .unwrap_or_else(|e| e.into_inner().0);
            }
            let job = g.queue.pop_front().expect("checked");
            g.stats.busy = true;
            (job, g.engine.clone().expect("checked"), g.cfg.clone())
        };
        let (seg, freq, mode) = job;
        let t0 = Instant::now();
        let r = engine.transcribe(&seg.pcm16k, &cfg.speech);
        let rtf = t0.elapsed().as_secs_f64() / seg.dur_sec.max(0.1);
        let mut g = sh.st.lock().unwrap_or_else(|e| e.into_inner());
        g.stats.busy = false;
        g.stats.done += 1;
        g.stats.last_rtf = rtf;
        match r {
            Err(e) => {
                g.stats.errors += 1;
                g.stats.error = e;
            }
            Ok(r) => {
                let mut text = r.text.clone();
                match filter_hallucination(&mut text, &r, seg.dur_sec, &cfg.filter) {
                    Some(why) => {
                        g.stats.filtered += 1;
                        g.stats.last_filter = why.into();
                    }
                    None => {
                        let hits = find_callsigns(&text);
                        let e = TranscriptEntry {
                            start_ms: seg.start_ms,
                            dur_sec: seg.dur_sec,
                            freq_hz: freq,
                            mode,
                            speaker: guess_speaker(&hits).into(),
                            callsigns: hits,
                            text,
                            level_db: seg.level_db,
                        };
                        g.stats.kept += 1;
                        g.entries.push_back(e);
                        while g.entries.len() > cfg.keep.max(1) {
                            g.entries.pop_front();
                        }
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Fake(&'static str);
    impl SpeechEngine for Fake {
        fn name(&self) -> &str {
            "fake"
        }
        fn transcribe(&self, pcm: &[f32], _o: &SpeechOptions) -> Result<SpeechResult, String> {
            assert!(!pcm.is_empty());
            Ok(SpeechResult {
                text: self.0.into(),
                ..Default::default()
            })
        }
    }

    #[test]
    fn filters() {
        let r = SpeechResult::default();
        let c = FilterConfig::default();
        let mut t = " [BLANK_AUDIO] ".to_owned();
        assert_eq!(filter_hallucination(&mut t, &r, 1.0, &c), Some("junk"));
        let mut t = "Thank you.".to_owned();
        assert_eq!(filter_hallucination(&mut t, &r, 1.0, &c), Some("junk"));
        let mut t = "go around go around go around go around".to_owned();
        assert_eq!(filter_hallucination(&mut t, &r, 3.0, &c), Some("repeat"));
        let mut t =
            "Lufthansa 123 climb to five thousand, line up line up line up and wait".to_owned();
        assert_eq!(filter_hallucination(&mut t, &r, 5.0, &c), None);
        assert_eq!(t, "Lufthansa 123 climb to five thousand, line up and wait");
        let mut t = "one one one one one one one".to_owned(); // numbers repeat in real speech
        assert_eq!(filter_hallucination(&mut t, &r, 3.0, &c), None);
        let mut t = "a".repeat(100);
        assert_eq!(filter_hallucination(&mut t, &r, 1.0, &c), Some("too fast"));
        let mut t = "hello there".to_owned();
        let bad = SpeechResult {
            avg_logprob: -2.0,
            ..Default::default()
        };
        assert_eq!(
            filter_hallucination(&mut t, &bad, 1.0, &c),
            Some("low confidence")
        );
        let ns = SpeechResult {
            avg_logprob: -1.2,
            no_speech_prob: 0.9,
            ..Default::default()
        };
        assert_eq!(
            filter_hallucination(&mut t, &ns, 1.0, &c),
            Some("no speech")
        );
        assert_eq!(
            strip_times("[00:00:00.000 --> 00:00:02.000]   Hello"),
            "Hello"
        );
    }

    #[test]
    fn end_to_end_with_a_fake_engine() {
        let t = Transcriber::new(TranscribeConfig {
            enabled: true,
            ..Default::default()
        });
        t.set_engine(Some(Arc::new(Fake("Speedbird 4 7 2 contact London"))));
        let tone: Vec<f32> = (0..16000).map(|i| 0.3 * (i as f32 * 0.3).sin()).collect();
        t.feed(&vec![0.0; 8000], 8000, 118.7e6, "airband", 1000);
        t.feed(&tone, 8000, 118.7e6, "airband", 3000);
        t.feed(&vec![0.0; 16000], 8000, 118.7e6, "airband", 5000);
        assert!(t.wait_idle(Duration::from_secs(10)));
        let e = t.entries();
        assert_eq!(e.len(), 1, "{:?}", t.stats());
        assert_eq!(e[0].callsigns[0].key, "BAW472");
        assert_eq!(e[0].speaker, "ATC");
        assert_eq!(e[0].freq_hz, 118.7e6);
        assert!(t.export_text().contains("118.700 MHz: Speedbird"));
        assert_eq!(t.stats().kept, 1);
    }

    #[cfg(unix)]
    #[test]
    fn external_program() {
        let e = ExternalEngine::new(
            "/bin/sh",
            &[
                "-c",
                "test -s \"$0\" && echo '[00:00:00.000 --> 00:00:01.000]  hello {lang}'",
                "{wav}",
            ],
        );
        let r = e
            .transcribe(&[0.1; 1600], &SpeechOptions::default())
            .unwrap();
        assert_eq!(r.text, "hello en");
        let bad = ExternalEngine::new("/nonexistent/whisper", &[]);
        assert!(
            bad.transcribe(&[0.0; 10], &SpeechOptions::default())
                .is_err()
        );
        let fail = ExternalEngine::new("/bin/sh", &["-c", "exit 3"]);
        assert!(
            fail.transcribe(&[0.0; 10], &SpeechOptions::default())
                .is_err()
        );
    }
}
