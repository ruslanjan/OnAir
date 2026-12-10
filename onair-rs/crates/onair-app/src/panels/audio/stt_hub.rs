// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Transcripts and captions: the settings and the working parts that the
//! Transcripts window, the Captions window and the recorder share (port of
//! the state of the C++ `app/transcribe/transcribe_app`).

use super::*;
use onair_voice::captions::{
    CAPTION_STANDARDS, CaptionSource, CaptionStandard, CaptionStyle, CaptionText, CaptionTrack,
    caption_standard_of,
};
use onair_voice::models::{ModelDownloader, auto_pick_model, model_file, model_present};
use onair_voice::transcribe::TranscriberStats;
use onair_voice::{Route, TranscriptStore, WhisperCli};
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Instant;

/// The speech engine of the settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub(super) enum EngineKind {
    /// The whisper.cpp command line program with a model of the models folder.
    #[default]
    Whisper,
    /// Another speech program with the user's arguments.
    Custom,
}

/// The saved settings (the names of the C++ settings are in the comments).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub(super) struct SttSaved {
    /// txEnabled: the master switch.
    pub enabled: bool,
    /// txAirband, txMarine, txOther.
    pub airband: bool,
    pub marine: bool,
    pub other: bool,
    pub engine: EngineKind,
    /// txModel: a catalogue id, or "file:<name>".
    pub model: String,
    pub whisper_program: String,
    pub custom_program: String,
    pub custom_args: String,
    /// txLang: "auto" needs a multilingual model.
    pub lang: String,
    /// txTranslate
    pub translate: bool,
    /// txThreads, 1..8
    pub threads: u32,
    /// txDays
    pub days: i64,
    /// txColumns: bit 0 UTC, 1 local time, 2 channel, 3 frequency, 4 text,
    /// 5 aircraft, 6 confidence.
    pub columns: u32,
    /// capOn
    pub cap: bool,
    /// capModes: the keys of the ticked caption sources.
    pub cap_modes: Vec<String>,
    /// capSource
    pub cap_source: CaptionSource,
    /// capSize, capBg, capLines, capTop
    pub cap_style: CaptionStyle,
    /// capShow
    pub cap_text: CaptionText,
    /// capSave
    pub cap_save: bool,
    pub privacy_accepted: bool,
    pub show_settings: bool,
}

impl Default for SttSaved {
    fn default() -> Self {
        SttSaved {
            enabled: true,
            airband: true,
            marine: true,
            other: true,
            engine: EngineKind::Whisper,
            model: "tiny.en".into(),
            whisper_program: "whisper-cli".into(),
            custom_program: String::new(),
            custom_args: "-f {wav} -l {lang} -t {threads}".into(),
            lang: "en".into(),
            translate: false,
            threads: 2,
            days: 7,
            columns: 0x75,
            cap: true,
            cap_modes: CAPTION_STANDARDS.iter().map(|s| s.key.to_owned()).collect(),
            cap_source: CaptionSource::Auto,
            cap_style: CaptionStyle::default(),
            cap_text: CaptionText::AsSpoken,
            cap_save: true,
            privacy_accepted: false,
            show_settings: false,
        }
    }
}

impl SttSaved {
    pub(super) fn clamp(&mut self) {
        self.threads = self.threads.clamp(1, 8);
        self.days = self.days.clamp(1, 365);
        self.columns &= 0x7f;
        self.cap_style = self.cap_style.clamped();
        self.cap_modes
            .retain(|k| CAPTION_STANDARDS.iter().any(|s| s.key == k));
    }

    pub(super) fn cap_ticked(&self, s: &CaptionStandard) -> bool {
        self.cap_modes.iter().any(|k| k == s.key)
    }

    pub(super) fn set_cap_ticked(&mut self, s: &CaptionStandard, on: bool) {
        self.cap_modes.retain(|k| k != s.key);
        if on {
            self.cap_modes.push(s.key.to_owned());
        }
    }
}

pub(super) fn models_dir() -> PathBuf {
    home().join("RustyAirSDR").join("models")
}

/// True when a program name is a file, or is found in the PATH folders.
pub(super) fn program_found(name: &str) -> bool {
    let name = name.trim();
    if name.is_empty() {
        return false;
    }
    let p = Path::new(name);
    let exe = |p: &Path| p.is_file() || (cfg!(windows) && p.with_extension("exe").is_file());
    if p.components().count() > 1 {
        return exe(p);
    }
    std::env::var_os("PATH").is_some_and(|v| std::env::split_paths(&v).any(|d| exe(&d.join(name))))
}

/// What the other windows read each frame.
#[derive(Default)]
struct Live {
    cap_on: bool,
    cap_save: bool,
    cap_text: CaptionText,
    cap_style: CaptionStyle,
    /// The caption source of the tuned mode, when captions run for it.
    cap_std: Option<&'static CaptionStandard>,
    freq_hz: f64,
    status: (u8, String),
}

/// The working parts. One for the program.
pub(super) struct SttHub {
    pub store: Arc<TranscriptStore>,
    /// Transcripts: airband, marine and "what I am listening to".
    pub tr: Transcriber,
    /// Captions: in memory only, never written to a file.
    pub cap: Transcriber,
    pub track: Arc<CaptionTrack>,
    /// Caption lines are transcripts too ("Audio" is ticked).
    copy_captions: Arc<AtomicBool>,
    live: Mutex<Live>,
}

impl SttHub {
    pub(super) fn new() -> Arc<SttHub> {
        let store = Arc::new(TranscriptStore::new());
        let cap_store = Arc::new(TranscriptStore::new());
        cap_store.set_limits(2000, 1);
        let track = Arc::new(CaptionTrack::new());
        let copy = Arc::new(AtomicBool::new(false));
        let tr = Transcriber::new(TranscribeConfig::default(), store.clone());
        let cap = Transcriber::new(TranscribeConfig::default(), cap_store);
        cap.set_clock(Some(track.clone()));
        let (t2, s2, c2) = (track.clone(), store.clone(), copy.clone());
        cap.set_on_entry(Some(Box::new(move |e| {
            t2.add(e);
            // one speech engine run for both: the line is a transcript too
            if c2.load(Ordering::Relaxed) {
                let mut t = e.clone();
                t.mode = "audio".into();
                t.channel = "Audio".into();
                s2.add(t);
            }
        })));
        Arc::new(SttHub {
            store,
            tr,
            cap,
            track,
            copy_captions: copy,
            live: Mutex::new(Live::default()),
        })
    }

    fn live(&self) -> std::sync::MutexGuard<'_, Live> {
        self.live.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// (level, text): 0 information, 1 working, 2 a problem the user can fix.
    pub(super) fn status(&self) -> (u8, String) {
        self.live().status.clone()
    }

    /// The caption source that runs now, the text choice and the look.
    pub(super) fn captions_now(
        &self,
    ) -> Option<(&'static CaptionStandard, CaptionText, CaptionStyle)> {
        let g = self.live();
        g.cap_std.map(|s| (s, g.cap_text, g.cap_style))
    }

    /// An audio recording started: its time 0 is now.
    pub(super) fn record_start(&self) {
        self.track.mark_origin();
    }

    /// An audio recording ended: saves name.srt and name.vtt beside it
    /// when captions ran. Returns the SRT path when it was written.
    pub(super) fn record_stop(&self, recording: &Path) -> Option<PathBuf> {
        let (on, text) = {
            let g = self.live();
            (g.cap_on && g.cap_save && g.cap_std.is_some(), g.cap_text)
        };
        if !on || recording.as_os_str().is_empty() {
            return None;
        }
        let o = self.track.origin();
        let srt = self.track.srt(o, 0.0, text);
        if srt.is_empty() {
            return None;
        }
        let p = recording.with_extension("srt");
        std::fs::write(&p, srt).ok()?;
        let _ = std::fs::write(
            recording.with_extension("vtt"),
            self.track.vtt(o, 0.0, text),
        );
        Some(p)
    }

    /// Saves all the cues of the track in the captions folder.
    pub(super) fn export_captions(&self, vtt: bool) -> Result<PathBuf, String> {
        if self.track.is_empty() {
            return Err("captions: nothing to save yet".into());
        }
        let (text, freq) = {
            let g = self.live();
            (g.cap_text, g.freq_hz)
        };
        let dir = home().join("RustyAirSDR").join("captions");
        std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
        let p = dir.join(format!(
            "rustyairsdr_captions_{:.3}MHz_{}.{}",
            freq / 1e6,
            Utc::now().stamp(),
            if vtt { "vtt" } else { "srt" }
        ));
        let body = if vtt {
            self.track.vtt(0.0, 0.0, text)
        } else {
            self.track.srt(0.0, 0.0, text)
        };
        std::fs::write(&p, body).map_err(|e| format!("cannot write {}: {e}", p.display()))?;
        Ok(p)
    }
}

/// What the Transcripts panel keeps next to the saved settings.
pub(super) struct SttRun {
    pub hub: Arc<SttHub>,
    pub dl: ModelDownloader,
    /// What the engine in use was made from.
    engine_key: String,
    last: Option<Instant>,
    ticks: u64,
    /// The mode and the frequency of the captions that run.
    cap_ctx: (String, f64),
    seg_seen: u64,
    seg_at: Option<Instant>,
    pub program_ok: bool,
}

impl SttRun {
    pub(super) fn new(hub: Arc<SttHub>) -> SttRun {
        SttRun {
            hub,
            dl: ModelDownloader::new(),
            engine_key: "?".into(),
            last: None,
            ticks: 0,
            cap_ctx: (String::new(), 0.0),
            seg_seen: 0,
            seg_at: None,
            program_ok: false,
        }
    }

    /// True when the model can translate: a multilingual model and a
    /// language other than English.
    pub(super) fn translation_supported(s: &SttSaved) -> bool {
        match s.engine {
            EngineKind::Custom => s.lang != "en",
            EngineKind::Whisper => {
                s.lang != "en"
                    && model_file(&s.model)
                        .is_some_and(|f| !onair_voice::models::english_only_file(&f))
            }
        }
    }

    /// True when the settings name an engine that can run.
    pub(super) fn engine_present(s: &SttSaved) -> bool {
        match s.engine {
            EngineKind::Whisper => model_present(&models_dir(), &s.model),
            EngineKind::Custom => !s.custom_program.trim().is_empty(),
        }
    }

    /// Sends the settings to the two transcribers.
    pub(super) fn apply(&mut self, s: &SttSaved) {
        let translate = s.translate && Self::translation_supported(s);
        let mut c = self.hub.tr.config();
        c.enabled = s.enabled;
        c.threads = s.threads;
        c.language = s.lang.clone();
        c.translate = translate;
        c.queue_max = 6;
        self.hub.tr.configure(c);
        self.hub.store.set_limits(20000, s.days);
        // captions: the same language and processor budget, no music, a
        // short queue (late captions are of no use), shorter pieces
        let mut k = self.hub.cap.config();
        k.enabled = s.cap;
        k.threads = s.threads;
        k.language = s.lang.clone();
        k.translate = translate;
        k.queue_max = 3;
        k.segmenter.reject_music = true;
        k.segmenter.max_sec = 12.0;
        k.segmenter.hang_sec = 0.5;
        self.hub.cap.configure(k);
        self.ensure_engine(s);
    }

    fn ensure_engine(&mut self, s: &SttSaved) {
        let dir = models_dir();
        let want = (s.enabled || s.cap) && Self::engine_present(s);
        let key = match (want, s.engine) {
            (false, _) => String::new(),
            (true, EngineKind::Whisper) => format!("w|{}|{}", s.whisper_program, s.model),
            (true, EngineKind::Custom) => format!("c|{}|{}", s.custom_program, s.custom_args),
        };
        self.program_ok = match s.engine {
            EngineKind::Whisper => program_found(&s.whisper_program),
            EngineKind::Custom => program_found(&s.custom_program),
        };
        if key == self.engine_key {
            return;
        }
        self.engine_key = key;
        let e: Option<Arc<dyn SpeechEngine>> = match (want, s.engine) {
            (false, _) => None,
            (true, EngineKind::Whisper) => model_file(&s.model).map(|f| {
                Arc::new(WhisperCli::new(s.whisper_program.trim(), dir.join(f)))
                    as Arc<dyn SpeechEngine>
            }),
            (true, EngineKind::Custom) => {
                let args: Vec<&str> = s.custom_args.split_whitespace().collect();
                Some(Arc::new(ExternalEngine::new(
                    s.custom_program.trim(),
                    &args,
                )))
            }
        };
        self.hub.tr.set_engine(e.clone());
        self.hub.cap.set_engine(e);
    }

    fn routes(&self, s: &SttSaved, cap_live: bool) {
        let route = |id: &str, feed: bool, mode: &str, domain: &str, channel: &str| Route {
            mode_id: id.into(),
            feed,
            mode: mode.into(),
            domain: domain.into(),
            channel: channel.into(),
            reject_music: mode == "captions",
        };
        let ticked = || {
            CAPTION_STANDARDS
                .iter()
                .filter(|c| s.cap_ticked(c))
                .flat_map(|c| c.modes.iter())
        };
        let mut tr = vec![
            route("airband", s.airband, "airband", "aviation", ""),
            route("marine_vhf", s.marine, "marine", "marine", "Marine VHF"),
        ];
        let mut cap = Vec::new();
        if cap_live {
            for m in ticked() {
                // the caption engine reads this sound; its lines go to the
                // transcripts too
                tr.push(route(m, false, "", "", ""));
                cap.push(route(m, true, "captions", "general", "cap"));
            }
        }
        tr.push(route("*", s.other, "audio", "general", "Audio"));
        self.hub.tr.set_routes(tr);
        self.hub.cap.set_routes(cap);
        self.hub
            .copy_captions
            .store(s.enabled && s.other, Ordering::Relaxed);
    }

    /// Each frame; the work is done about once a second. True when the
    /// settings changed (a model was chosen).
    pub(super) fn tick(&mut self, s: &mut SttSaved, cx: &PanelCtx<'_>) -> bool {
        if self.last.is_some_and(|t| t.elapsed().as_secs_f64() < 1.0) {
            return false;
        }
        self.last = Some(Instant::now());
        self.ticks += 1;
        if self.ticks.is_multiple_of(600) {
            self.hub.store.prune(onair_audio::timefmt::unix_now());
        }
        let mut changed = false;
        let dir = models_dir();
        if s.engine == EngineKind::Whisper && (s.enabled || s.cap) {
            // a model that was downloaded or copied works with no visit to
            // the settings
            if let Some(m) = auto_pick_model(&dir, &s.model) {
                s.model = m;
                changed = true;
            }
        }
        self.apply(s);
        let ready = self.hub.tr.has_engine();
        let mode = cx.mode.0;
        let freq = cx.center + cx.offset;
        let running = cx.snapshot.running;
        let cap_std = caption_standard_of(mode).filter(|c| s.cap && ready && s.cap_ticked(c));
        self.routes(s, s.cap && ready);
        // another station: the cues start again
        let ctx = (
            cap_std.map_or(String::new(), |_| mode.to_owned()),
            if cap_std.is_some() { freq } else { 0.0 },
        );
        if ctx.0 != self.cap_ctx.0 || (ctx.1 - self.cap_ctx.1).abs() > 1.0 {
            self.hub.track.reset();
            self.cap_ctx = ctx;
        }
        let (a, b) = (self.hub.tr.stats(), self.hub.cap.stats());
        if a.segments + b.segments != self.seg_seen {
            self.seg_seen = a.segments + b.segments;
            self.seg_at = Some(Instant::now());
        }
        let status = self.status_line(s, mode, running, &a, &b);
        let mut g = self.hub.live();
        g.cap_on = s.cap;
        g.cap_save = s.cap_save;
        g.cap_text = s.cap_text;
        g.cap_style = s.cap_style.clamped();
        g.cap_std = cap_std.filter(|_| running);
        g.freq_hz = freq;
        g.status = status;
        changed
    }

    /// What the transcription does, in plain words.
    fn status_line(
        &self,
        s: &SttSaved,
        mode: &str,
        running: bool,
        a: &TranscriberStats,
        b: &TranscriberStats,
    ) -> (u8, String) {
        if !s.enabled && !s.cap {
            return (0, "Transcription is off.".into());
        }
        if !Self::engine_present(s) {
            return (
                2,
                match s.engine {
                    EngineKind::Whisper => {
                        "Model missing: download a speech model (Show settings > Speech model)."
                            .into()
                    }
                    EngineKind::Custom => {
                        "No speech program: set one (Show settings > Speech model).".into()
                    }
                },
            );
        }
        if !self.program_ok {
            let p = if s.engine == EngineKind::Whisper {
                &s.whisper_program
            } else {
                &s.custom_program
            };
            return (
                2,
                format!(
                    "The speech program \"{}\" was not found: install it or set its path (Show settings > Speech model).",
                    p.trim()
                ),
            );
        }
        if !running {
            return (0, "Waiting for a receiver that plays sound.".into());
        }
        let covered = caption_standard_of(mode).is_some_and(|c| s.cap && s.cap_ticked(c))
            || (s.enabled
                && match mode {
                    "marine_vhf" => s.marine,
                    "airband" => s.airband,
                    _ => s.other,
                });
        if !covered {
            return (2, "This mode is not transcribed: tick 'Audio (transcribe what I am listening to)' in the settings.".into());
        }
        if a.errors + b.errors > 0 && a.kept + b.kept == 0 {
            let e = if a.error.is_empty() {
                &b.error
            } else {
                &a.error
            };
            return (2, format!("The speech engine failed: {e}"));
        }
        if a.busy || b.busy || a.queued + b.queued > 0 {
            return (1, "Transcribing speech ...".into());
        }
        if self.hub.tr.active() || self.hub.cap.active() {
            return (1, "Hearing speech ...".into());
        }
        let recent = self.seg_at.is_some_and(|t| t.elapsed().as_secs() < 10);
        if a.segments + b.segments > 0 && a.kept + b.kept == 0 && recent {
            let why = if a.last_filter.is_empty() {
                "noise"
            } else {
                &a.last_filter
            };
            return (
                0,
                format!("Speech heard, nothing readable in it yet ({why})"),
            );
        }
        if !recent {
            return (0, "No speech heard in the last 10 s.".into());
        }
        (0, "Listening for speech.".into())
    }
}
