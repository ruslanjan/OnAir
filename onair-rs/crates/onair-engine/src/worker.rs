// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The engine thread (port of `core/src/engine/engine_loops.cpp`,
//! `engine_start.cpp`, `engine_tune.cpp` and `engine_watch.cpp`, simplified:
//! one thread, no locks shared with the UI).

use crate::audio::{AudioCtl, AudioOut};
use crate::deps::{self, AudioResampler, Mixer, Resampler, Spectrum};
use crate::{
    Command, EngineConfig, MAX_IMAGES, MAX_TABLE_ROWS, MAX_TABLES, MAX_TEXT_PIECE, Snapshot,
};
use crossbeam_channel::{
    Receiver as ChanRx, RecvTimeoutError, Sender as ChanTx, TryRecvError, TrySendError,
};
use onair_core::{
    Complex32, Decode, Error, Hz, ImageOut, ModeId, ModeInfo, Param, Receiver, Result, RxOutput,
    RxStatus, Source, SourceKind, TableOut, TextOut,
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
/// item itself when a queue is full).
pub(crate) struct Queues {
    pub dec_tx: ChanTx<Decode>,
    pub dec_rx: ChanRx<Decode>,
    pub text_tx: ChanTx<TextOut>,
    pub text_rx: ChanRx<TextOut>,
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
            cfg,
            f,
            cmd_rx,
            q,
            shared,
        }
    }

    pub fn run(mut self) {
        loop {
            // Commands between blocks.
            loop {
                match self.cmd_rx.try_recv() {
                    Ok(c) => {
                        if let Flow::Quit = self.handle(c) {
                            return self.quit();
                        }
                    }
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => return self.quit(),
                }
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
        self.publish();
        self.shared.idle.store(true, Ordering::Release);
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
            Command::SetVolume(v) => self.audio_ctl.set_volume(v),
            Command::SetMute(m) => self.audio_ctl.set_muted(m),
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
            SourceKind::RtlTcp { .. } | SourceKind::RtlUsb { .. }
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
        let mut refused = None;
        let applied = catch_unwind(AssertUnwindSafe(|| {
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
                self.finished = true;
                self.running = false;
                self.close_source();
                self.dirty = true;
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
        let block = &self.buf[..n];
        self.seconds += n as f64 / self.rate;
        self.shared
            .seconds
            .store(self.seconds.to_bits(), Ordering::Relaxed);

        self.spectrum.push(block);
        if let Some(frame) = self.spectrum.take() {
            self.spec_out = frame;
            self.spec_seq += 1;
            self.dirty = true;
        }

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
            for d in p.out.decodes.drain(..) {
                push_drop_oldest(&self.q.dec_tx, &self.q.dec_rx, &self.shared.dropped, d);
            }
            if let (Some(a), Some((dev, rs))) = (p.out.audio.as_ref(), self.audio.as_mut()) {
                self.audio_frames.clear();
                rs.process(a, &mut self.audio_frames);
                if !dev.push(&self.audio_frames) {
                    self.shared.dropped.fetch_add(1, Ordering::Relaxed);
                }
            }
        }

        if let Some(p) = self.pipeline.as_mut() {
            let mut out = std::mem::take(&mut p.out);
            self.collect_outputs(&mut out);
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
    }
}
