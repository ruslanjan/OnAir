// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The engine thread (port of `core/src/engine/engine_loops.cpp`,
//! `engine_start.cpp`, `engine_tune.cpp` and `engine_watch.cpp`, simplified:
//! one thread, no locks shared with the UI).

use crate::audio::{AudioCtl, AudioOut};
use crate::deps::{self, AudioResampler, Mixer, Resampler, Spectrum};
use crate::tap::{Tap, TapCtx, TapEvent, TapId, TapMask, Tuning};
use crate::{
    Command, EngineConfig, MAX_IMAGES, MAX_TABLE_ROWS, MAX_TABLES, MAX_TAPS, MAX_TEXT_PIECE,
    Snapshot,
};
use crossbeam_channel::{
    Receiver as ChanRx, RecvTimeoutError, Sender as ChanTx, TryRecvError, TrySendError,
};
use onair_core::{
    Complex32, Decode, Error, Hz, ImageOut, ModeId, ModeInfo, Param, Receiver, Result,
    RetuneRequest, RxOutput, RxStatus, Source, SourceKind, Station, TableOut, TextOut,
};
use onair_modes::registry;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const BACKOFF_FIRST: Duration = Duration::from_secs(1);
const BACKOFF_MAX: Duration = Duration::from_secs(10);
/// Snapshots are published at least this often while running.
const PUBLISH_EVERY: Duration = Duration::from_millis(100);
/// Wait for commands at most this long when idle.
const IDLE_WAIT: Duration = Duration::from_millis(100);
/// Weight of a new FFT frame in the published spectrum (onair-dsp averaging).
const SPECTRUM_AVERAGING: f32 = 0.5;
/// A paced source that is this far behind real time restarts its clock.
const PACE_SLACK: Duration = Duration::from_millis(500);

/// Opens a source; the mode tells a radio which sample rate to use.
pub(crate) type OpenFn = Box<dyn Fn(&SourceKind, ModeId) -> Result<Box<dyn Source>> + Send>;
/// Makes the receiver of a mode; None for an unknown mode.
pub(crate) type RxFn = Box<dyn Fn(ModeId) -> Option<Box<dyn Receiver>> + Send>;

/// How the engine makes sources and receivers (the tests give fakes).
pub(crate) struct Factories {
    pub open_source: OpenFn,
    pub make_receiver: RxFn,
    /// True when a mode change must reopen the source to change its rate.
    pub rate_follows_mode: fn(&SourceKind) -> bool,
}

impl Default for Factories {
    fn default() -> Self {
        Factories {
            open_source: Box::new(deps::open_source),
            make_receiver: Box::new(deps::make_receiver),
            rate_follows_mode: deps::rate_follows_mode,
        }
    }
}

/// State shared between the engine thread and the handle.
pub(crate) struct Shared {
    snap: Mutex<Arc<Snapshot>>,
    pub dropped: AtomicU64,
    pub idle: AtomicBool,
    /// f64 bits: seconds of signal read.
    pub seconds: AtomicU64,
}

impl Shared {
    pub fn new(cfg: &EngineConfig, start_now: bool) -> Shared {
        let snap = Snapshot {
            mode: Some(cfg.mode),
            offset: cfg.offset,
            dc_removal: true,
            ..Snapshot::default()
        };
        Shared {
            snap: Mutex::new(Arc::new(snap)),
            dropped: AtomicU64::new(0),
            idle: AtomicBool::new(!start_now),
            seconds: AtomicU64::new(0f64.to_bits()),
        }
    }

    pub fn snapshot(&self) -> Arc<Snapshot> {
        self.snap.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }

    fn publish(&self, s: Snapshot) {
        let s = Arc::new(s);
        let old = std::mem::replace(&mut *self.snap.lock().unwrap_or_else(|e| e.into_inner()), s);
        drop(old); // freed outside the lock
    }

    /// The thread could not start.
    pub fn fail(&self, msg: String) {
        let mut s = (*self.snapshot()).clone();
        s.running = false;
        s.error = Some(msg);
        self.publish(s);
        self.idle.store(true, Ordering::Release);
    }
}

/// Mixer + resampler + receiver for one mode at one input rate.
struct Pipeline {
    mixer: Mixer,
    resampler: Resampler,
    rx: Box<dyn Receiver>,
    mixed: Vec<Complex32>,
    resampled: Vec<Complex32>,
    out: RxOutput,
}

impl Pipeline {
    fn new(rx: Box<dyn Receiver>, info: &ModeInfo, in_rate: f64, offset: Hz) -> Pipeline {
        Pipeline {
            mixer: Mixer::new(in_rate, -offset),
            resampler: Resampler::new(in_rate, info.sample_rate),
            rx,
            mixed: Vec::new(),
            resampled: Vec::new(),
            out: RxOutput::default(),
        }
    }
}

enum Flow {
    Go,
    Quit,
}

/// The output queues to the handle (both ends: the engine drops the oldest
/// item itself when a queue is full), and the input queues of taps and
/// injected decodes.
pub(crate) struct Queues {
    pub dec_tx: ChanTx<Decode>,
    pub dec_rx: ChanRx<Decode>,
    pub text_tx: ChanTx<TextOut>,
    pub text_rx: ChanRx<TextOut>,
    pub tap_rx: ChanRx<TapMsg>,
    pub inject_rx: ChanRx<Decode>,
}

/// Messages from `Engine::add_tap` and `Engine::remove_tap`.
pub(crate) enum TapMsg {
    Add(TapId, Box<dyn Tap>),
    Remove(TapId),
}

struct TapEntry {
    id: TapId,
    name: String,
    mask: TapMask,
    tap: Box<dyn Tap>,
}

/// Most injected decodes handled per loop.
const INJECT_PER_LOOP: usize = 1000;

/// Give `ev` to the taps that want it. A tap that panics is removed; the
/// result is the commands the taps asked for and the error text.
fn dispatch(
    taps: &mut Vec<TapEntry>,
    ev: &TapEvent<'_>,
    commands: &mut Vec<Command>,
) -> Option<String> {
    let bit = ev.mask();
    let mut err = None;
    taps.retain_mut(|t| {
        if !t.mask.contains(bit) {
            return true;
        }
        let mut ctx = TapCtx::default();
        let tap = &mut t.tap;
        match catch_unwind(AssertUnwindSafe(|| tap.event(ev, &mut ctx))) {
            Ok(()) => {
                commands.append(&mut ctx.commands);
                true
            }
            Err(e) => {
                err = Some(format!(
                    "tap {} failed ({}); removed it",
                    t.name,
                    panic_text(e.as_ref())
                ));
                false
            }
        }
    });
    err
}

pub(crate) struct Worker {
    cfg: EngineConfig,
    f: Factories,
    cmd_rx: ChanRx<Command>,
    q: Queues,
    shared: Arc<Shared>,

    kind: SourceKind,
    mode: ModeId,
    offset: Hz,
    center: Option<Hz>,
    gain: Option<f32>,

    /// The user wants the engine to run.
    running: bool,
    finished: bool,
    source: Option<Box<dyn Source>>,
    retry_at: Option<Instant>,
    backoff: Duration,
    error: Option<String>,
    source_name: String,
    rate: f64,

    pipeline: Option<Pipeline>,
    spectrum: Spectrum,
    spec_out: Vec<f32>,
    spec_seq: u64,
    status: RxStatus,
    buf: Vec<Complex32>,
    /// Running mean of the input, removed from every sample (the DC spike of
    /// most radios). The C++ engine does the same in `IqCorrector`.
    dc: Complex32,
    /// Remove the DC spike (`Command::SetDcRemoval`).
    dc_remove: bool,
    /// Antenna power and ppm the user asked for (None: never asked; the
    /// radio keeps its own setting).
    bias_tee: Option<bool>,
    ppm: Option<f64>,
    /// Highest sample magnitude since the last publish (linear, full scale 1).
    adc_peak: Option<f32>,
    pace: Option<(Instant, f64)>,
    seconds: f64,

    audio_ctl: Arc<AudioCtl>,
    audio: Option<(AudioOut, AudioResampler)>,
    audio_error: Option<String>,
    audio_tried: bool,
    audio_frames: Vec<[f32; 2]>,

    /// The receiver's settings (read after each build and `SetParam`).
    params: Vec<Param>,
    /// Settings the user changed for the current mode, applied again after
    /// the receiver is rebuilt.
    param_values: Vec<(String, String)>,
    images: Vec<Arc<ImageOut>>,
    tables: Vec<Arc<TableOut>>,
    images_out: Arc<Vec<Arc<ImageOut>>>,
    tables_out: Arc<Vec<Arc<TableOut>>>,

    dirty: bool,
    last_publish: Instant,

    taps: Vec<TapEntry>,
    /// The union of the taps' masks (to skip work no tap wants).
    tap_mask: TapMask,
    tap_names: Arc<Vec<String>>,
    /// Commands from taps, run at the top of the next loop.
    tap_commands: Vec<Command>,
    /// A receiver's retune request, run at the top of the next loop.
    retune: Option<RetuneRequest>,
    station: Station,
    tune_seq: u64,
    last_tuning: Option<Tuning>,
    was_reading: bool,
}

impl Worker {
    pub fn new(
        cfg: EngineConfig,
        start_now: bool,
        f: Factories,
        cmd_rx: ChanRx<Command>,
        q: Queues,
        shared: Arc<Shared>,
    ) -> Worker {
        let fft = fft_size(cfg.fft_size);
        let error = registry::info(cfg.mode)
            .is_none()
            .then(|| format!("unknown mode \"{}\"", cfg.mode));
        Worker {
            kind: cfg.source.clone(),
            mode: cfg.mode,
            offset: cfg.offset,
            center: None,
            gain: None,
            running: start_now,
            finished: false,
            source: None,
            retry_at: None,
            backoff: BACKOFF_FIRST,
            error,
            source_name: describe_kind(&cfg.source),
            rate: 0.0,
            pipeline: None,
            spectrum: {
                let mut s = Spectrum::new(fft, 1.0, cfg.spectrum_fps);
                s.set_averaging(SPECTRUM_AVERAGING);
                s
            },
            spec_out: Vec::new(),
            spec_seq: 0,
            status: RxStatus::default(),
            buf: Vec::new(),
            dc: Complex32::default(),
            dc_remove: true,
            bias_tee: None,
            ppm: None,
            adc_peak: None,
            pace: None,
            seconds: 0.0,
            audio_ctl: AudioCtl::new(),
            audio: None,
            audio_error: None,
            audio_tried: false,
            audio_frames: Vec::new(),
            params: Vec::new(),
            param_values: Vec::new(),
            images: Vec::new(),
            tables: Vec::new(),
            images_out: Arc::default(),
            tables_out: Arc::default(),
            dirty: true,
            last_publish: Instant::now(),
            taps: Vec::new(),
            tap_mask: TapMask::NONE,
            tap_names: Arc::default(),
            tap_commands: Vec::new(),
            retune: None,
            station: Station::default(),
            tune_seq: 0,
            last_tuning: None,
            was_reading: false,
            cfg,
            f,
            cmd_rx,
            q,
            shared,
        }
    }

    pub fn run(mut self) {
        loop {
            if let Flow::Quit = self.service() {
                return self.quit();
            }
            // Commands between blocks. A slider sends a command for each
            // frame; only the last gain, centre, offset and volume of a batch
            // are applied, because a gain change on a USB radio can take
            // 100 ms.
            let mut batch = Vec::new();
            let mut gone = false;
            loop {
                match self.cmd_rx.try_recv() {
                    Ok(c) => batch.push(c),
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => {
                        gone = true;
                        break;
                    }
                }
            }
            for c in coalesce(batch) {
                if let Flow::Quit = self.handle(c) {
                    return self.quit();
                }
            }
            if gone {
                return self.quit();
            }
            if self.running
                && self.source.is_none()
                && self.retry_at.is_none_or(|t| Instant::now() >= t)
            {
                self.open();
            }
            if self.running && self.source.is_some() {
                self.ensure_audio();
                if let Flow::Quit = self.step() {
                    return self.quit();
                }
                if self.dirty || self.last_publish.elapsed() >= PUBLISH_EVERY {
                    self.publish();
                }
                continue;
            }
            // Stopped, or waiting to retry.
            self.publish();
            self.shared.idle.store(!self.running, Ordering::Release);
            let wait = self.retry_at.map_or(IDLE_WAIT, |t| {
                t.saturating_duration_since(Instant::now()).min(IDLE_WAIT)
            });
            match self.cmd_rx.recv_timeout(wait) {
                Ok(c) => {
                    if let Flow::Quit = self.handle(c) {
                        return self.quit();
                    }
                }
                Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => return self.quit(),
            }
        }
    }

    fn quit(mut self) {
        self.running = false;
        self.source = None;
        self.audio = None;
        if self.was_reading {
            self.emit_state(&TapEvent::Stopped);
        }
        self.taps.clear();
        self.publish();
        self.shared.idle.store(true, Ordering::Release);
    }

    /// Between blocks: add and remove taps, run the taps' commands and the
    /// receiver's retune request, take the injected decodes, and tell the
    /// taps about a new tuning or a start or stop.
    fn service(&mut self) -> Flow {
        while let Ok(m) = self.q.tap_rx.try_recv() {
            match m {
                TapMsg::Add(id, tap) => {
                    if self.taps.len() >= MAX_TAPS {
                        self.error = Some(format!("too many taps; {} refused", tap.name()));
                        continue;
                    }
                    let entry = catch_unwind(AssertUnwindSafe(|| TapEntry {
                        id,
                        name: tap.name().to_owned(),
                        mask: tap.wants(),
                        tap,
                    }));
                    match entry {
                        Ok(e) => self.taps.push(e),
                        Err(e) => {
                            self.error =
                                Some(format!("tap failed to start ({})", panic_text(e.as_ref())))
                        }
                    }
                    // a new tap learns the tuning at once
                    self.last_tuning = None;
                    self.was_reading = false;
                }
                TapMsg::Remove(id) => self.taps.retain(|t| t.id != id),
            }
            self.taps_changed();
        }
        for c in std::mem::take(&mut self.tap_commands) {
            if matches!(c, Command::SetCenter(_) | Command::SetOffset(_)) {
                self.tune_seq += 1;
            }
            if let Flow::Quit = self.handle(c) {
                return Flow::Quit;
            }
        }
        if let Some(r) = self.retune.take() {
            self.apply_retune(r);
        }
        for d in self
            .q
            .inject_rx
            .try_iter()
            .take(INJECT_PER_LOOP)
            .collect::<Vec<_>>()
        {
            self.deliver_decode(d);
        }
        if self.taps.is_empty() {
            return Flow::Go;
        }
        let reading = self.running && self.source.is_some();
        if reading != self.was_reading {
            self.was_reading = reading;
            self.emit_state(if reading {
                &TapEvent::Started
            } else {
                &TapEvent::Stopped
            });
        }
        let t = self.tuning();
        if self.last_tuning != Some(t) {
            self.last_tuning = Some(t);
            self.emit_state(&TapEvent::Tuned(&t));
        }
        Flow::Go
    }

    fn taps_changed(&mut self) {
        self.tap_mask = TapMask(self.taps.iter().fold(0, |m, t| m | t.mask.0));
        self.tap_names = Arc::new(self.taps.iter().map(|t| t.name.clone()).collect());
        self.dirty = true;
    }

    /// Give an event that does not borrow the worker to the taps.
    fn emit_state(&mut self, ev: &TapEvent<'_>) {
        let mut taps = std::mem::take(&mut self.taps);
        let err = dispatch(&mut taps, ev, &mut self.tap_commands);
        self.taps = taps;
        self.after_dispatch(err);
    }

    fn after_dispatch(&mut self, err: Option<String>) {
        if let Some(e) = err {
            self.error = Some(e);
            self.taps_changed();
        }
    }

    /// Where the engine is tuned now.
    fn tuning(&self) -> Tuning {
        Tuning {
            mode: self.mode,
            center: self.tuned_center(),
            offset: self.offset,
            source_rate: self.rate,
            channel_rate: registry::info(self.mode).map_or(0.0, |i| i.sample_rate),
        }
    }

    /// A decode: to the taps, then to the queue of the handle.
    fn deliver_decode(&mut self, d: Decode) {
        if self.tap_mask.contains(TapMask::DECODES) {
            let mut taps = std::mem::take(&mut self.taps);
            let err = dispatch(&mut taps, &TapEvent::Decode(&d), &mut self.tap_commands);
            self.taps = taps;
            self.after_dispatch(err);
        }
        push_drop_oldest(&self.q.dec_tx, &self.q.dec_rx, &self.shared.dropped, d);
    }

    /// A receiver's `RxOutput::retune`. The receiver is not reset (it asked
    /// for the change and keeps its state, for example a Doppler loop).
    fn apply_retune(&mut self, r: RetuneRequest) {
        self.dirty = true;
        self.tune_seq += 1;
        let half = self.rate * 0.45;
        match r {
            RetuneRequest::Offset(o) => self.move_offset(o),
            RetuneRequest::Center(c) => self.move_center(c),
            RetuneRequest::Channel(f) => {
                if !f.is_finite() {
                    return;
                }
                let center = self.tuned_center();
                if (f - center).abs() > half {
                    self.move_center(f - self.offset);
                }
                let center = self.tuned_center();
                if self.rate > 0.0 && (f - center).abs() <= half {
                    self.move_offset(f - center);
                } else {
                    self.error = Some(format!(
                        "retune: {:.6} MHz is out of the band of the source",
                        f / 1e6
                    ));
                }
            }
        }
    }

    fn move_offset(&mut self, o: Hz) {
        if !o.is_finite() {
            return;
        }
        self.offset = o;
        if let Some(p) = self.pipeline.as_mut() {
            p.mixer.set_shift(-o);
        }
        self.tune_receiver();
    }

    fn move_center(&mut self, c: Hz) {
        if !c.is_finite() {
            return;
        }
        self.center = Some(c);
        if let Some(s) = self.source.as_mut() {
            match s.set_center_frequency(c) {
                Ok(used) => self.center = Some(used),
                Err(e) => self.error = Some(format!("retune: {e}")),
            }
        }
        self.tune_receiver();
    }

    fn handle(&mut self, c: Command) -> Flow {
        self.dirty = true;
        match c {
            Command::Shutdown => return Flow::Quit,
            Command::SetSource(k) => {
                self.source_name = describe_kind(&k);
                self.kind = k;
                self.close_source();
                self.finished = false;
                self.error = None;
                self.backoff = BACKOFF_FIRST;
            }
            Command::SetMode(m) => {
                self.mode = m;
                self.error = None;
                self.pipeline = None;
                self.status = RxStatus::default();
                self.params.clear();
                self.param_values.clear();
                self.images.clear();
                self.tables.clear();
                self.images_out = Arc::default();
                self.tables_out = Arc::default();
                self.audio_tried = false;
                if registry::info(m).is_none() {
                    self.error = Some(format!("unknown mode \"{m}\""));
                }
                let reopen = (self.f.rate_follows_mode)(&self.kind)
                    && self
                        .source
                        .as_ref()
                        .is_some_and(|s| (s.sample_rate() - deps::source_rate(m)).abs() > 0.5);
                if reopen {
                    // the radio needs another rate: open() asks for it and
                    // rebuilds the pipeline
                    self.close_source();
                } else if self.rate > 0.0 {
                    self.build_pipeline();
                }
            }
            Command::SetCenter(f) => {
                if !f.is_finite() {
                    return Flow::Go;
                }
                self.center = Some(f);
                if let Some(s) = self.source.as_mut() {
                    match s.set_center_frequency(f) {
                        Ok(used) => {
                            self.center = Some(used);
                            if let Some(p) = self.pipeline.as_mut() {
                                p.rx.reset();
                            }
                            self.tune_receiver();
                        }
                        Err(e) => self.error = Some(format!("tune: {e}")),
                    }
                }
            }
            Command::SetOffset(o) => {
                if !o.is_finite() {
                    return Flow::Go;
                }
                self.offset = o;
                if let Some(p) = self.pipeline.as_mut() {
                    p.mixer.set_shift(-o);
                    p.rx.reset();
                }
                self.tune_receiver();
            }
            Command::SetParam { key, value } => self.set_param(key, value),
            Command::SetGain(g) => {
                self.gain = g;
                if let Some(s) = self.source.as_mut()
                    && let Err(e) = s.set_gain(g)
                {
                    self.error = Some(format!("gain: {e}"));
                }
            }
            Command::Start => {
                if !self.running {
                    self.running = true;
                    self.finished = false;
                    self.retry_at = None;
                    self.backoff = BACKOFF_FIRST;
                    self.audio_tried = false;
                    self.shared.idle.store(false, Ordering::Release);
                }
            }
            Command::Stop => {
                self.running = false;
                self.close_source();
            }
            Command::SetDcRemoval(on) => {
                self.dc_remove = on;
                self.dc = Complex32::default();
            }
            Command::SetBiasTee(on) => {
                self.bias_tee = Some(on);
                if let Some(s) = self.source.as_mut()
                    && let Err(e) = s.set_bias_tee(on)
                {
                    self.error = Some(format!("antenna power: {e}"));
                }
            }
            Command::SetPpm(p) => {
                if !p.is_finite() {
                    return Flow::Go;
                }
                self.ppm = Some(p);
                if let Some(s) = self.source.as_mut() {
                    // 0 ppm on a source without the setting is no error
                    let r = if s.controls().ppm || p != 0.0 {
                        s.set_ppm(p)
                    } else {
                        Ok(())
                    };
                    if let Err(e) = r {
                        self.error = Some(format!("frequency correction: {e}"));
                    }
                }
            }
            Command::SetVolume(v) => self.audio_ctl.set_volume(v),
            Command::SetMute(m) => self.audio_ctl.set_muted(m),
            Command::SetStation(st) => {
                self.station = st;
                if let Some(p) = self.pipeline.as_mut() {
                    let (rx, st) = (&mut p.rx, &self.station);
                    let _ = catch_unwind(AssertUnwindSafe(|| rx.set_station(st)));
                }
            }
            Command::SetFftSize(n) => {
                let n = fft_size(n);
                if n != self.spectrum.size() {
                    self.spectrum = Spectrum::new(n, self.rate.max(1.0), self.cfg.spectrum_fps);
                    self.spectrum.set_averaging(SPECTRUM_AVERAGING);
                    self.spec_out.clear();
                }
            }
        }
        Flow::Go
    }

    fn close_source(&mut self) {
        self.source = None;
        self.retry_at = None;
        self.pace = None;
    }

    fn retryable(&self) -> bool {
        matches!(
            self.kind,
            SourceKind::RtlTcp { .. } | SourceKind::RtlUsb { .. } | SourceKind::Device { .. }
        )
    }

    fn schedule_retry(&mut self) {
        self.retry_at = Some(Instant::now() + self.backoff);
        self.backoff = (self.backoff * 2).min(BACKOFF_MAX);
    }

    fn open(&mut self) {
        self.dirty = true;
        let (open, mode) = (&self.f.open_source, self.mode);
        let opened =
            guarded(mode, || open(&self.kind, mode)).unwrap_or_else(|e| Err(Error::Unsupported(e)));
        match opened {
            Ok(mut s) => {
                if let Some(c) = self.center {
                    match s.set_center_frequency(c) {
                        Ok(used) => self.center = Some(used),
                        Err(e) => self.error = Some(format!("tune: {e}")),
                    }
                }
                if self.gain.is_some()
                    && let Err(e) = s.set_gain(self.gain)
                {
                    self.error = Some(format!("gain: {e}"));
                }
                let controls = s.controls();
                if let Some(on) = self.bias_tee
                    && controls.bias_tee
                    && let Err(e) = s.set_bias_tee(on)
                {
                    self.error = Some(format!("antenna power: {e}"));
                }
                if let Some(p) = self.ppm
                    && controls.ppm
                    && let Err(e) = s.set_ppm(p)
                {
                    self.error = Some(format!("frequency correction: {e}"));
                }
                self.source_name = s.describe();
                let rate = s.sample_rate();
                self.retry_at = None;
                self.pace = None;
                self.finished = false;
                if rate.is_finite() && rate > 0.0 {
                    if rate != self.rate || self.pipeline.is_none() {
                        self.rate = rate;
                        self.spectrum.set_rate(rate, self.cfg.spectrum_fps);
                        self.build_pipeline();
                    }
                    let block = (rate * 0.01).clamp(256.0, 131_072.0) as usize;
                    self.buf.resize(block, Complex32::default());
                    let center = s.center_frequency();
                    if let Some(p) = self.pipeline.as_mut() {
                        let o = self.offset;
                        let _ = catch_unwind(AssertUnwindSafe(|| p.rx.set_tuning(center, o)));
                    }
                    if self
                        .error
                        .as_deref()
                        .is_some_and(|e| e.starts_with("source"))
                    {
                        self.error = None;
                    }
                    self.source = Some(s);
                } else {
                    self.error = Some(format!("source: bad sample rate {rate}"));
                    self.running = false;
                }
            }
            Err(Error::Unsupported(e)) => {
                // a generator that does not exist yet: retrying cannot help
                self.error = Some(format!("source: {e}"));
                self.running = false;
            }
            Err(e) => {
                self.error = Some(format!("source: {e}"));
                if self.retryable() {
                    self.schedule_retry();
                } else {
                    self.running = false;
                }
            }
        }
    }

    /// Make the receiver of the current mode, apply the settings the user
    /// changed and the tuning, and read its settings. An unknown mode, or a
    /// constructor that panics (a mode not written yet), leaves no receiver
    /// and an error.
    fn new_receiver(&mut self) -> Option<Box<dyn Receiver>> {
        let make = &self.f.make_receiver;
        let mode = self.mode;
        let made = guarded(mode, || make(mode));
        let mut rx = match made {
            Ok(Some(rx)) => rx,
            Ok(None) => {
                self.error = Some(format!("unknown mode \"{mode}\""));
                self.dirty = true;
                return None;
            }
            Err(e) => {
                self.error = Some(e);
                self.dirty = true;
                return None;
            }
        };
        let center = self.tuned_center();
        let offset = self.offset;
        let values = &mut self.param_values;
        let station = &self.station;
        let mut refused = None;
        let applied = catch_unwind(AssertUnwindSafe(|| {
            rx.set_station(station);
            values.retain(|(k, v)| match rx.set_param(k, v) {
                Ok(()) => true,
                Err(e) => {
                    refused = Some(format!("setting {k}: {e}"));
                    false
                }
            });
            rx.set_tuning(center, offset);
            rx.params()
        }));
        match applied {
            Ok(p) => {
                self.params = p;
                if refused.is_some() {
                    self.error = refused;
                }
            }
            Err(e) => {
                self.error = Some(format!(
                    "{}: settings failed ({})",
                    registry::name(mode),
                    panic_text(e.as_ref())
                ));
                self.params.clear();
            }
        }
        self.dirty = true;
        Some(rx)
    }

    fn build_pipeline(&mut self) {
        let Some(info) = registry::info(self.mode) else {
            self.pipeline = None;
            self.params.clear();
            self.error = Some(format!("unknown mode \"{}\"", self.mode));
            self.dirty = true;
            return;
        };
        self.pipeline = self
            .new_receiver()
            .map(|rx| Pipeline::new(rx, info, self.rate, self.offset));
    }

    /// The centre frequency in use: the source's, or the one asked for.
    fn tuned_center(&self) -> Hz {
        match (self.source.as_ref(), self.center) {
            (Some(s), _) => s.center_frequency(),
            (None, Some(c)) => c,
            (None, None) => 0.0,
        }
    }

    /// Tell the receiver the centre and the offset (after a retune).
    fn tune_receiver(&mut self) {
        let (center, offset) = (self.tuned_center(), self.offset);
        if let Some(p) = self.pipeline.as_mut() {
            let rx = &mut p.rx;
            let _ = catch_unwind(AssertUnwindSafe(|| rx.set_tuning(center, offset)));
        }
    }

    /// `Command::SetParam`: change it in the receiver and remember it.
    fn set_param(&mut self, key: String, value: String) {
        let Some(p) = self.pipeline.as_mut() else {
            // no receiver now: keep it for the next one
            self.param_values.retain(|(k, _)| *k != key);
            self.param_values.push((key, value));
            return;
        };
        let rx = &mut p.rx;
        let r = catch_unwind(AssertUnwindSafe(|| {
            let r = rx.set_param(&key, &value);
            (r, rx.params())
        }));
        match r {
            Ok((Ok(()), params)) => {
                self.params = params;
                self.param_values.retain(|(k, _)| *k != key);
                self.param_values.push((key, value));
                if self
                    .error
                    .as_deref()
                    .is_some_and(|e| e.starts_with("setting"))
                {
                    self.error = None;
                }
            }
            Ok((Err(e), params)) => {
                self.params = params;
                self.error = Some(format!("setting {key}: {e}"));
            }
            Err(e) => {
                self.error = Some(format!(
                    "{}: setting {key} failed ({})",
                    registry::name(self.mode),
                    panic_text(e.as_ref())
                ));
            }
        }
    }

    /// Everything a receiver gave in one block (or in `flush`): decodes and
    /// text to the taps and the queues, audio to the taps and the device,
    /// the latest image and table of each key to the snapshot, and the
    /// retune request for the next loop.
    fn deliver(&mut self, out: &mut RxOutput) {
        if let Some(r) = out.retune.take() {
            self.retune = Some(r);
        }
        for d in out.decodes.drain(..) {
            self.deliver_decode(d);
        }
        if let Some(a) = out.audio.as_ref() {
            if self.tap_mask.contains(TapMask::AUDIO) {
                let mut taps = std::mem::take(&mut self.taps);
                let err = dispatch(&mut taps, &TapEvent::Audio(a), &mut self.tap_commands);
                self.taps = taps;
                self.after_dispatch(err);
            }
            if let Some((dev, rs)) = self.audio.as_mut() {
                self.audio_frames.clear();
                rs.process(a, &mut self.audio_frames);
                if !dev.push(&self.audio_frames) {
                    self.shared.dropped.fetch_add(1, Ordering::Relaxed);
                }
            }
        }
        if self.tap_mask.contains(TapMask::TEXT) || self.tap_mask.contains(TapMask::PICTURES) {
            let mut taps = std::mem::take(&mut self.taps);
            let mut err = None;
            for t in &out.text {
                err = dispatch(&mut taps, &TapEvent::Text(t), &mut self.tap_commands).or(err);
            }
            for i in out.images.iter().filter(|i| i.is_valid()) {
                err = dispatch(&mut taps, &TapEvent::Image(i), &mut self.tap_commands).or(err);
            }
            for t in &out.tables {
                err = dispatch(&mut taps, &TapEvent::Table(t), &mut self.tap_commands).or(err);
            }
            self.taps = taps;
            self.after_dispatch(err);
        }
        self.collect_outputs(out);
    }

    /// Keep the latest image and table of each key; queue the text.
    fn collect_outputs(&mut self, out: &mut RxOutput) {
        for t in out.text.drain(..) {
            let mut t = t;
            if t.text.len() > MAX_TEXT_PIECE {
                let mut end = MAX_TEXT_PIECE;
                while !t.text.is_char_boundary(end) {
                    end -= 1;
                }
                t.text.truncate(end);
            }
            push_drop_oldest(&self.q.text_tx, &self.q.text_rx, &self.shared.dropped, t);
        }
        if !out.images.is_empty() {
            for img in out.images.drain(..) {
                if !img.is_valid() {
                    self.shared.dropped.fetch_add(1, Ordering::Relaxed);
                    continue;
                }
                keep_latest(&mut self.images, Arc::new(img), MAX_IMAGES, |i| &i.key);
            }
            self.images_out = Arc::new(self.images.clone());
            self.dirty = true;
        }
        if !out.tables.is_empty() {
            for mut t in out.tables.drain(..) {
                t.rows.truncate(MAX_TABLE_ROWS);
                keep_latest(&mut self.tables, Arc::new(t), MAX_TABLES, |t| &t.key);
            }
            self.tables_out = Arc::new(self.tables.clone());
            self.dirty = true;
        }
    }

    fn ensure_audio(&mut self) {
        let audio = registry::info(self.mode).is_some_and(|i| i.audio);
        if !self.cfg.audio || self.audio_tried || !audio {
            return;
        }
        self.audio_tried = true;
        match AudioOut::open(self.audio_ctl.clone()) {
            Ok(a) => {
                let rs = AudioResampler::new(a.rate());
                self.audio = Some((a, rs));
                self.audio_error = None;
            }
            Err(e) => {
                log::warn!("audio: {e}");
                self.audio_error = Some(format!("audio: {e}"));
            }
        }
        self.dirty = true;
    }

    /// One block: read, spectrum, mix, resample, receiver, outputs.
    fn step(&mut self) -> Flow {
        let Some(src) = self.source.as_mut() else {
            return Flow::Go;
        };
        let realtime = src.is_realtime();
        let n = match src.read(&mut self.buf) {
            Ok(n) => n.min(self.buf.len()),
            Err(Error::EndOfStream) => {
                self.flush_receiver();
                self.finished = true;
                self.running = false;
                self.close_source();
                self.dirty = true;
                self.emit_state(&TapEvent::EndOfInput);
                return Flow::Go;
            }
            Err(e) => {
                self.error = Some(format!("source: {e}"));
                self.close_source();
                self.dirty = true;
                if realtime || self.retryable() {
                    self.schedule_retry();
                } else {
                    self.running = false;
                }
                return Flow::Go;
            }
        };
        if n == 0 {
            // no data now: wait a little, but keep answering commands
            return self.wait_until(Instant::now() + Duration::from_millis(2));
        }
        self.backoff = BACKOFF_FIRST;
        let peak = peak_magnitude(&self.buf[..n]);
        self.adc_peak = Some(self.adc_peak.map_or(peak, |p| p.max(peak)));
        if self.dc_remove {
            remove_dc(&mut self.buf[..n], &mut self.dc);
        }
        let block = &self.buf[..n];
        self.seconds += n as f64 / self.rate;
        self.shared
            .seconds
            .store(self.seconds.to_bits(), Ordering::Relaxed);

        self.spectrum.push(block);
        let mut new_frame = false;
        if let Some(frame) = self.spectrum.take() {
            self.spec_out = frame;
            self.spec_seq += 1;
            self.dirty = true;
            new_frame = true;
        }
        if self.tap_mask.contains(TapMask::IQ)
            || (new_frame && self.tap_mask.contains(TapMask::SPECTRUM))
        {
            let t = self.tuning();
            let mut taps = std::mem::take(&mut self.taps);
            let mut err = None;
            if self.tap_mask.contains(TapMask::IQ) {
                let ev = TapEvent::Iq {
                    samples: &self.buf[..n],
                    tuning: &t,
                };
                err = dispatch(&mut taps, &ev, &mut self.tap_commands).or(err);
            }
            if new_frame && self.tap_mask.contains(TapMask::SPECTRUM) {
                let ev = TapEvent::Spectrum {
                    db: &self.spec_out,
                    tuning: &t,
                };
                err = dispatch(&mut taps, &ev, &mut self.tap_commands).or(err);
            }
            self.taps = taps;
            self.after_dispatch(err);
        }
        let block = &self.buf[..n];

        let mut restart = false;
        if let Some(p) = self.pipeline.as_mut() {
            p.mixer.process(block, &mut p.mixed);
            p.resampler.process(&p.mixed, &mut p.resampled);
            p.out.clear();
            let (rx, iq, out) = (&mut p.rx, &p.resampled, &mut p.out);
            let ok = catch_unwind(AssertUnwindSafe(|| rx.process(iq, out)));
            match ok {
                Ok(()) => {
                    self.status =
                        catch_unwind(AssertUnwindSafe(|| p.rx.status())).unwrap_or_default();
                }
                Err(e) => {
                    self.error = Some(format!(
                        "receiver {} failed ({}); restarted it",
                        registry::name(self.mode),
                        panic_text(e.as_ref())
                    ));
                    p.out.clear();
                    restart = true;
                    self.dirty = true;
                }
            }
        }

        if let Some(p) = self.pipeline.as_mut() {
            let mut out = std::mem::take(&mut p.out);
            if !self.taps.is_empty() {
                let mut taps = std::mem::take(&mut self.taps);
                let mut err = None;
                if self.tap_mask.contains(TapMask::CHANNEL_IQ)
                    && let Some(p) = self.pipeline.as_ref()
                {
                    let t = self.tuning();
                    let ev = TapEvent::ChannelIq {
                        samples: &p.resampled,
                        tuning: &t,
                    };
                    err = dispatch(&mut taps, &ev, &mut self.tap_commands).or(err);
                }
                if self.tap_mask.contains(TapMask::STATUS) {
                    let ev = TapEvent::Status(&self.status);
                    err = dispatch(&mut taps, &ev, &mut self.tap_commands).or(err);
                }
                self.taps = taps;
                self.after_dispatch(err);
            }
            self.deliver(&mut out);
            if let Some(p) = self.pipeline.as_mut() {
                p.out = out;
            }
        }

        if restart {
            let err = self.error.take();
            match self.new_receiver() {
                Some(rx) => {
                    if let Some(p) = self.pipeline.as_mut() {
                        p.rx = rx;
                    }
                    self.error = err;
                }
                None => self.pipeline = None,
            }
        }

        if !realtime && !self.cfg.unpaced {
            let now = Instant::now();
            let (t0, s0) = *self
                .pace
                .get_or_insert((now, self.seconds - n as f64 / self.rate));
            let due = t0 + Duration::from_secs_f64((self.seconds - s0).max(0.0));
            if due > now {
                return self.wait_until(due);
            } else if now - due > PACE_SLACK {
                self.pace = Some((now, self.seconds));
            }
        }
        Flow::Go
    }

    /// The input ended: take what the receiver still holds back.
    fn flush_receiver(&mut self) {
        let Some(p) = self.pipeline.as_mut() else {
            return;
        };
        let rx = &mut p.rx;
        match catch_unwind(AssertUnwindSafe(|| (rx.flush(), rx.status()))) {
            Ok((mut out, status)) => {
                out.audio = None; // nothing plays after the end
                self.status = status;
                self.deliver(&mut out);
            }
            Err(e) => {
                self.error = Some(format!(
                    "receiver {} failed in flush ({})",
                    registry::name(self.mode),
                    panic_text(e.as_ref())
                ));
            }
        }
    }

    /// Wait until `t`, handling commands that arrive meanwhile.
    fn wait_until(&mut self, t: Instant) -> Flow {
        loop {
            let left = t.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Flow::Go;
            }
            match self.cmd_rx.recv_timeout(left) {
                Ok(c) => {
                    if let Flow::Quit = self.handle(c) {
                        return Flow::Quit;
                    }
                    if !self.running || self.source.is_none() {
                        return Flow::Go;
                    }
                }
                Err(RecvTimeoutError::Timeout) => return Flow::Go,
                Err(RecvTimeoutError::Disconnected) => return Flow::Quit,
            }
        }
    }

    fn publish(&mut self) {
        let center = match (self.source.as_ref(), self.center) {
            (Some(s), _) => s.center_frequency(),
            (None, Some(c)) => c,
            (None, None) => match &self.kind {
                SourceKind::File {
                    center: Some(c), ..
                } => *c,
                SourceKind::TestSignal(m) => {
                    registry::info(*m).map_or(0.0, |i| i.default_frequency)
                }
                _ => 0.0,
            },
        };
        let snap = Snapshot {
            running: self.running,
            source: self.source_name.clone(),
            center,
            sample_rate: self.rate,
            mode: Some(self.mode),
            offset: self.offset,
            spectrum: self.spec_out.clone(),
            spectrum_seq: self.spec_seq,
            status: self.status.clone(),
            error: self.error.clone().or_else(|| self.audio_error.clone()),
            dropped: self.shared.dropped.load(Ordering::Relaxed),
            finished: self.finished,
            params: self.params.clone(),
            images: self.images_out.clone(),
            tables: self.tables_out.clone(),
            station: self.station.clone(),
            tune_seq: self.tune_seq,
            taps: self.tap_names.clone(),
            controls: self.source.as_ref().map(|s| s.controls()),
            adc_peak_db: self
                .adc_peak
                .take()
                .map(|p| (20.0 * p.max(1e-6).log10()).clamp(-120.0, 20.0)),
            dc_removal: self.dc_remove,
        };
        self.shared.publish(snap);
        self.dirty = false;
        self.last_publish = Instant::now();
    }
}

/// Run a receiver or generator constructor. A panic (`todo!()` in a mode that
/// is not written yet) becomes an error text for `Snapshot::error`.
fn guarded<T>(mode: ModeId, f: impl FnOnce() -> T) -> std::result::Result<T, String> {
    catch_unwind(AssertUnwindSafe(f)).map_err(|e| {
        log::warn!(
            "{}: constructor panicked: {}",
            registry::name(mode),
            panic_text(e.as_ref())
        );
        format!("{}: mode not available yet", registry::name(mode))
    })
}

fn panic_text(e: &(dyn std::any::Any + Send)) -> String {
    e.downcast_ref::<&str>()
        .map(|s| s.to_string())
        .or_else(|| e.downcast_ref::<String>().cloned())
        .unwrap_or_else(|| "unknown".into())
}

/// Put `item` in `list`, replacing the item with the same key; when the list
/// is full, the oldest key goes.
fn keep_latest<T>(list: &mut Vec<Arc<T>>, item: Arc<T>, max: usize, key: impl Fn(&T) -> &String) {
    if let Some(slot) = list.iter_mut().find(|x| key(x) == key(&item)) {
        *slot = item;
        return;
    }
    if list.len() >= max.max(1) {
        list.remove(0);
    }
    list.push(item);
}

/// Queue an item; when the queue is full, drop the oldest one and count it.
fn push_drop_oldest<T>(tx: &ChanTx<T>, rx: &ChanRx<T>, dropped: &AtomicU64, d: T) {
    match tx.try_send(d) {
        Ok(()) | Err(TrySendError::Disconnected(_)) => {}
        Err(TrySendError::Full(d)) => {
            if rx.try_recv().is_ok() {
                dropped.fetch_add(1, Ordering::Relaxed);
            }
            if tx.try_send(d).is_err() {
                dropped.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

/// A power of two in 256..=16384.
fn fft_size(n: usize) -> usize {
    n.clamp(256, 16384).next_power_of_two().min(16384)
}

fn describe_kind(k: &SourceKind) -> String {
    match k {
        SourceKind::TestSignal(m) => format!("Test signal ({})", registry::name(*m)),
        SourceKind::File { path, .. } => format!("File {path}"),
        SourceKind::RtlTcp { host, port } => format!("rtl_tcp {host}:{port}"),
        SourceKind::RtlUsb { index } => format!("RTL-SDR USB #{index}"),
        SourceKind::Device { driver, args } if args.is_empty() => format!("Radio {driver}"),
        SourceKind::Device { driver, args } => format!("Radio {driver} ({args})"),
    }
}

/// Keeps only the last command of each kind that a slider can send many
/// times (gain, centre, offset, volume). The order of the other commands
/// does not change.
fn coalesce(batch: Vec<Command>) -> Vec<Command> {
    fn kind(c: &Command) -> Option<u8> {
        match c {
            Command::SetGain(_) => Some(0),
            Command::SetCenter(_) => Some(1),
            Command::SetOffset(_) => Some(2),
            Command::SetVolume(_) => Some(3),
            _ => None,
        }
    }
    let mut last = [None; 4];
    for (i, c) in batch.iter().enumerate() {
        if let Some(k) = kind(c) {
            last[k as usize] = Some(i);
        }
    }
    batch
        .into_iter()
        .enumerate()
        .filter(|(i, c)| kind(c).is_none_or(|k| last[k as usize] == Some(*i)))
        .map(|(_, c)| c)
        .collect()
}

/// The highest |I| or |Q| of a block (finite samples only).
fn peak_magnitude(block: &[Complex32]) -> f32 {
    block
        .iter()
        .flat_map(|s| [s.re.abs(), s.im.abs()])
        .filter(|v| v.is_finite())
        .fold(0.0, f32::max)
}

/// One-pole DC remover: the time constant is 2^15 samples (about 14 ms at
/// 2.4 Msps), so only a few hertz around 0 Hz are removed. A sample that is
/// not finite is not added to the mean.
fn remove_dc(block: &mut [Complex32], dc: &mut Complex32) {
    const K: f32 = 1.0 / 32768.0;
    for s in block {
        if s.re.is_finite() && s.im.is_finite() {
            *dc += (*s - *dc) * K;
        }
        *s -= *dc;
    }
}

#[cfg(test)]
mod dc_tests {
    use super::*;

    #[test]
    fn coalesce_keeps_the_last_of_each_slider_command() {
        let b = vec![
            Command::SetGain(Some(1.0)),
            Command::Start,
            Command::SetGain(Some(2.0)),
            Command::SetOffset(5.0),
            Command::SetGain(None),
        ];
        let out = coalesce(b);
        assert_eq!(out.len(), 3);
        assert!(matches!(out[0], Command::Start));
        assert!(matches!(out[1], Command::SetOffset(_)));
        assert!(matches!(out[2], Command::SetGain(None)));
    }

    #[test]
    fn peak_of_a_block() {
        let v = [
            Complex32::new(0.1, -0.5),
            Complex32::new(f32::NAN, 0.2),
            Complex32::new(0.3, 0.0),
        ];
        assert_eq!(peak_magnitude(&v), 0.5);
        assert_eq!(peak_magnitude(&[]), 0.0);
    }

    #[test]
    fn dc_spike_is_removed_and_tone_kept() {
        let mut dc = Complex32::default();
        let n = 400_000;
        let mut v: Vec<Complex32> = (0..n)
            .map(|i| {
                let ph = 2.0 * std::f32::consts::PI * 0.01 * i as f32;
                Complex32::new(0.4 + ph.cos(), 0.4 + ph.sin())
            })
            .collect();
        remove_dc(&mut v, &mut dc);
        let tail = &v[n - 100_000..];
        let mean = tail.iter().sum::<Complex32>() / tail.len() as f32;
        assert!(mean.norm() < 0.01, "mean {mean}");
        let p = tail.iter().map(|s| s.norm_sqr()).sum::<f32>() / tail.len() as f32;
        assert!((p - 1.0).abs() < 0.05, "power {p}");
        let mut nan = [Complex32::new(f32::NAN, 0.0)];
        remove_dc(&mut nan, &mut dc);
        assert!(dc.re.is_finite());
    }
}
