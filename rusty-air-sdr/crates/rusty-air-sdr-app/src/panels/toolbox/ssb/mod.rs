// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tools > Conversations (SSB) (port of `app/ssbconv/ssbconv_ui.cpp`): SSB
//! voice found on the captured span, put into conversations to listen to.
//! The finding and the grouping are in `rusty_air_sdr_tools::ssbconv`.
//!
//! An engine tap copies the source IQ into a bounded queue while "Find SSB
//! conversations" is on and the search is in use (`SsbPanel::in_use`: the
//! window is open, or it listens or records by itself); a worker thread
//! feeds the scanner and the book. A search that nobody looks at costs a
//! large part of a processor core at a wide capture, so it does not run.
//! When the worker falls behind, blocks are dropped (the radio never waits).
//! Listen tunes the receiver to the conversation in USB or LSB.

#[cfg(test)]
mod tests;
mod ui;

use super::now_unix;
use crate::panels::{EngineHost, Panel, PanelCtx, PanelGroup};
use egui::Ui;
use rusty_air_sdr_core::ModeId;
use rusty_air_sdr_engine::{Tap, TapCtx, TapEvent, TapMask};
use rusty_air_sdr_tools::ssbconv::{
    AutoListen, BookEvent, BookOptions, Cf as Complex32, Conversation, ConversationBook, EventType, Filter, Scanner, ScannerOptions, Side,
    SortBy, synth, wav_bytes,
};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, SyncSender as Sender, TrySendError, sync_channel as bounded};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

/// Blocks in the queue between the tap and the worker.
const QUEUE_BLOCKS: usize = 64;
/// The most audio kept for one recorded conversation, seconds.
const MAX_REC_SEC: f64 = 600.0;
/// The window counts as open for this long after it was drawn (it is drawn
/// with each frame, and a hidden app window draws two frames per second).
const OPEN_FOR: Duration = Duration::from_secs(3);

/// One block of source IQ.
struct Block {
    x: Vec<Complex32>,
    rate: f64,
    centre: f64,
    t: f64,
}

/// The scanner, the book and the recordings (the worker and the window share them).
pub(super) struct Core {
    pub(super) scanner: Scanner,
    pub(super) book: ConversationBook,
    pub(super) auto_record: bool,
    /// The audio of the conversations that record: (rate, samples).
    rec: HashMap<u32, (f64, Vec<f32>)>,
    /// The folder of the clip files.
    clip_dir: PathBuf,
    /// The clips written (the newest last).
    pub(super) clips: Vec<PathBuf>,
}

impl Core {
    fn new(clip_dir: PathBuf) -> Self {
        Core {
            scanner: Scanner::new(ScannerOptions::default()),
            book: ConversationBook::new(BookOptions::default()),
            auto_record: false,
            rec: HashMap::new(),
            clip_dir,
            clips: Vec::new(),
        }
    }

    /// Feed one block; returns the events of the book.
    pub(super) fn process(&mut self, x: &[Complex32], rate: f64, centre: f64, t: f64) -> Vec<BookEvent> {
        let dets = self.scanner.feed(x, rate, centre, t);
        let mut ev = self.book.update(t, &dets);
        if dets.is_empty() {
            ev.extend(self.book.tick(t));
        }
        for e in &ev {
            match e.kind {
                EventType::New if self.auto_record => self.book.set_recording(e.id, true),
                EventType::Ended => self.finish(e.id),
                _ => {}
            }
        }
        for d in dets.iter().filter(|d| d.voice_now && !d.audio.is_empty()) {
            let Some(id) = self.book.conv_for_track(d.track_id) else { continue };
            if !self.book.find(id).is_some_and(|c| c.recording) {
                continue;
            }
            let (r, pcm) = self.rec.entry(id).or_insert((d.audio_rate, Vec::new()));
            if (pcm.len() as f64) < MAX_REC_SEC * *r && *r == d.audio_rate {
                pcm.extend_from_slice(&d.audio);
            }
        }
        ev
    }

    /// Write the clip of a conversation (if it recorded any audio).
    pub(super) fn finish(&mut self, id: u32) {
        let Some((rate, pcm)) = self.rec.remove(&id) else { return };
        let Some(c) = self.book.find(id) else { return };
        if pcm.is_empty() || rate < 1.0 {
            return;
        }
        let name = format!("ssb_{:.0}_{}_{}.wav", c.dial_hz, c.side.name(), c.start_t as i64);
        let path = self.clip_dir.join(name);
        let _ = std::fs::create_dir_all(&self.clip_dir);
        if std::fs::write(&path, wav_bytes(&pcm, rate.round() as u32)).is_ok() {
            self.clips.push(path);
        }
    }

    pub(super) fn clear(&mut self) {
        self.book.clear();
        self.scanner.reset();
        self.rec.clear();
    }
}

pub(super) type Shared = Arc<Mutex<Core>>;

pub(super) fn lock(m: &Shared) -> MutexGuard<'_, Core> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

/// The engine tap: copies the source blocks while the scan is on.
struct SsbTap {
    on: Arc<AtomicBool>,
    tx: Sender<Block>,
}

impl Tap for SsbTap {
    fn name(&self) -> &str {
        "ssb conversations"
    }
    fn wants(&self) -> TapMask {
        // off: the engine does not call the tap
        if self.on.load(Ordering::Relaxed) { TapMask::IQ } else { TapMask::NONE }
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        let TapEvent::Iq { samples, tuning } = ev else { return };
        if !self.on.load(Ordering::Relaxed) || tuning.source_rate <= 0.0 {
            return;
        }
        let b = Block { x: samples.to_vec(), rate: tuning.source_rate, centre: tuning.center, t: now_unix() };
        if let Err(TrySendError::Full(_)) = self.tx.try_send(b) {
            // The worker is behind: drop the block.
        }
    }
}

/// The worker: it ends when the tap (the engine) is gone.
fn worker(rx: Receiver<Block>, core: Shared) {
    while let Ok(b) = rx.recv() {
        lock(&core).process(&b.x, b.rate, b.centre, b.t);
    }
}

/// The settings that the app saves.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub(super) struct Saved {
    pub(super) scan_on: bool,
    pub(super) auto_record: bool,
    pub(super) gap_sec: f64,
    pub(super) over_gap_sec: f64,
    pub(super) tol_hz: f64,
    /// The starred and the ignored frequencies, Hz.
    pub(super) favorites: Vec<f64>,
    pub(super) ignored: Vec<f64>,
}

impl Default for Saved {
    fn default() -> Self {
        Saved {
            scan_on: true,
            auto_record: false,
            gap_sec: 30.0,
            over_gap_sec: 2.0,
            tol_hz: 100.0,
            favorites: Vec::new(),
            ignored: Vec::new(),
        }
    }
}

/// The filters and the sort of the list (not saved).
#[derive(Debug, Clone, Default)]
pub(super) struct View {
    pub(super) band: usize,
    pub(super) side: usize,
    pub(super) min_s: usize,
    pub(super) active_only: bool,
    pub(super) hide_ended: bool,
    pub(super) fav_only: bool,
    pub(super) show_muted: bool,
    pub(super) hide_short: f64,
    pub(super) sort: SortBy,
    pub(super) tab: usize,
    pub(super) timeline_hours: f64,
}

pub(super) const BANDS: [&str; 21] = [
    "All bands",
    "160 m",
    "80 m",
    "60 m",
    "40 m",
    "30 m",
    "20 m",
    "17 m",
    "15 m",
    "12 m",
    "10 m",
    "CB",
    "2 MHz",
    "4 MHz",
    "6 MHz",
    "8 MHz",
    "12 MHz",
    "16 MHz",
    "3 MHz",
    "5 MHz",
    "HF",
];

impl View {
    pub(super) fn filter(&self) -> Filter {
        Filter {
            band: if self.band > 0 { BANDS[self.band].to_string() } else { String::new() },
            min_snr_db: (self.min_s > 0).then_some((self.min_s as f64 - 1.0) * 6.0),
            active_only: self.active_only,
            hide_short_sec: self.hide_short,
            hide_ended: self.hide_ended,
            favorites_only: self.fav_only,
            show_muted: self.show_muted,
            side: [Side::Unknown, Side::Usb, Side::Lsb][self.side.min(2)],
            service: String::new(),
        }
    }
}

pub(crate) struct SsbPanel {
    pub(super) s: Saved,
    pub(super) v: View,
    pub(super) core: Shared,
    on: Arc<AtomicBool>,
    /// When the window was drawn last (None: not in this run).
    pub(super) drawn: Option<Instant>,
    /// The search was in use at the last look (`in_use`).
    used: bool,
    pub(super) auto: AutoListen,
    /// The conversation that the receiver is tuned to.
    pub(super) listening: Option<u32>,
    pub(super) note: String,
    /// The demo runs (no radio is used).
    pub(super) demo: bool,
    pub(super) demo_busy: Arc<AtomicBool>,
    /// The frozen clock of the demo.
    pub(super) demo_now: Arc<Mutex<f64>>,
    data_dir: PathBuf,
}

impl SsbPanel {
    pub(crate) fn new(data_dir: PathBuf) -> Self {
        SsbPanel {
            s: Saved::default(),
            v: View { timeline_hours: 1.0, ..View::default() },
            core: Arc::new(Mutex::new(Core::new(data_dir.join("ssb-conversations")))),
            on: Arc::new(AtomicBool::new(false)),
            drawn: None,
            used: false,
            auto: AutoListen::default(),
            listening: None,
            note: String::new(),
            demo: false,
            demo_busy: Arc::new(AtomicBool::new(false)),
            demo_now: Arc::new(Mutex::new(0.0)),
            data_dir,
        }
    }

    pub(super) fn now(&self) -> f64 {
        let d = *self.demo_now.lock().unwrap_or_else(|e| e.into_inner());
        if self.demo && d > 0.0 { d } else { now_unix() }
    }

    /// Somebody uses the search: the window is open, or the panel listens
    /// or records by itself (those work with the window closed).
    pub(super) fn in_use(&self) -> bool {
        self.drawn.is_some_and(|t| t.elapsed() < OPEN_FOR) || self.auto.enabled || self.s.auto_record || self.recording()
    }

    /// Give the settings to the book and the scanner.
    pub(super) fn apply(&mut self) {
        self.used = self.in_use();
        self.on.store(self.s.scan_on && !self.demo && self.used, Ordering::Relaxed);
        let mut c = lock(&self.core);
        let mut bo = c.book.o;
        bo.conversation_gap_sec = if self.demo { 10.0 } else { self.s.gap_sec.clamp(5.0, 300.0) };
        bo.over_gap_sec = self.s.over_gap_sec.clamp(0.5, 6.0);
        bo.freq_tol_hz = self.s.tol_hz.clamp(30.0, 300.0);
        c.book.o = bo;
        let mut so = c.scanner.options().clone();
        so.freq_tol_hz = self.s.tol_hz.clamp(30.0, 300.0);
        c.scanner.set_options(so);
        c.auto_record = self.s.auto_record;
    }

    /// Keep the stars and the ignored frequencies in the settings.
    pub(super) fn keep_lists(&mut self) {
        let c = lock(&self.core);
        self.s.favorites = c.book.favorites().to_vec();
        self.s.ignored = c.book.ignored().to_vec();
    }

    /// Run the demo signals through the scanner on a thread.
    pub(super) fn start_demo(&mut self) {
        self.demo = true;
        lock(&self.core).clear();
        self.demo_busy.store(true, Ordering::SeqCst);
        *self.demo_now.lock().unwrap_or_else(|e| e.into_inner()) = 0.0;
        self.apply();
        let (core, busy, dnow) = (self.core.clone(), self.demo_busy.clone(), self.demo_now.clone());
        let r = std::thread::Builder::new().name("ssbconv-demo".into()).spawn(move || run_demo(&core, &busy, &dnow, 40.0));
        if r.is_err() {
            self.demo_busy.store(false, Ordering::SeqCst);
        }
    }

    pub(super) fn stop_demo(&mut self) {
        self.demo = false;
        *self.demo_now.lock().unwrap_or_else(|e| e.into_inner()) = 0.0;
        lock(&self.core).clear();
        self.apply();
    }

    /// Tune the receiver to a conversation (USB or LSB on its dial frequency).
    pub(super) fn listen(&mut self, id: u32, cx: &mut PanelCtx<'_>) -> bool {
        let Some(c) = lock(&self.core).book.find(id).cloned() else { return false };
        if self.demo {
            self.note = "Demo signals: there is nothing to tune. Start a radio on the shortwave bands to listen.".into();
            self.listening = Some(id);
            return false;
        }
        if !cx.snapshot.running {
            self.note = "Start the radio first.".into();
            return false;
        }
        cx.set_mode(listen_mode(&c));
        let (centre, rate) = (cx.snapshot.center, cx.snapshot.sample_rate);
        if (c.dial_hz - centre).abs() > rate / 2.0 - 3500.0 {
            let nc = if rate >= 150_000.0 { c.dial_hz - 25_000.0 } else { c.dial_hz };
            cx.tune(Some(nc), Some(c.dial_hz - nc));
            self.note = "The conversation was outside the captured span: the radio was retuned.".into();
        } else {
            cx.tune(None, Some(c.dial_hz - centre));
            self.note.clear();
        }
        self.listening = Some(id);
        true
    }
}

/// The receiver mode for a conversation.
pub(super) fn listen_mode(c: &Conversation) -> ModeId {
    if c.side == Side::Lsb { ModeId("lsb") } else { ModeId("usb") }
}

/// Feed the demo signals; the clock of the demo stops at their end.
pub(super) fn run_demo(core: &Shared, busy: &AtomicBool, dnow: &Mutex<f64>, seconds: f64) {
    let d = synth::demo(48_000.0);
    let iq = synth::make(d.rate, seconds, &d.stations, d.noise_power, 3);
    let t0 = now_unix() - seconds;
    for (i, b) in iq.chunks(8192).enumerate() {
        let t = t0 + ((i * 8192 + b.len()) as f64) / d.rate;
        lock(core).process(b, d.rate, d.centre_hz, t);
    }
    lock(core).book.tick(t0 + seconds);
    *dnow.lock().unwrap_or_else(|e| e.into_inner()) = t0 + seconds;
    busy.store(false, Ordering::SeqCst);
}

impl Panel for SsbPanel {
    fn id(&self) -> &'static str {
        "toolbox_ssb_conversations"
    }
    fn title(&self) -> &str {
        "Conversations (SSB)"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Tools
    }
    fn attach(&mut self, engine: &mut EngineHost<'_>) {
        let (tx, rx) = bounded(QUEUE_BLOCKS);
        let core = self.core.clone();
        if std::thread::Builder::new().name("ssbconv".into()).spawn(move || worker(rx, core)).is_ok() {
            engine.add_tap(Box::new(SsbTap { on: self.on.clone(), tx }));
        }
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        // the window closed, or the last recording ended: the search stops
        if self.in_use() != self.used {
            self.apply();
        }
        let now = self.now();
        let want = {
            let c = lock(&self.core);
            self.auto.update(&c.book, now)
        };
        if self.auto.enabled
            && let Some(id) = want
            && Some(id) != self.listening
        {
            self.listen(id, cx);
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        self.drawn = Some(Instant::now());
        if !self.used {
            self.apply();
        }
        self.draw(ui, cx);
    }
    fn recording(&self) -> bool {
        !lock(&self.core).rec.is_empty()
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        let Ok(s) = serde_json::from_str::<Saved>(saved) else { return };
        self.s = s;
        {
            let mut c = lock(&self.core);
            for &f in &self.s.favorites {
                c.book.favorite_hz(f, true);
            }
            for &f in &self.s.ignored {
                c.book.ignore_hz(f, true);
            }
        }
        self.apply();
    }
}

impl SsbPanel {
    pub(super) fn data_dir(&self) -> &PathBuf {
        &self.data_dir
    }
}
