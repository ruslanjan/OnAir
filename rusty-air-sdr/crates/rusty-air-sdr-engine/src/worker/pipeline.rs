// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Default for Factories {
    fn default() -> Self {
        Factories {
            open_source: Box::new(deps::open_source),
            make_receiver: Box::new(deps::make_receiver),
            rate_follows_mode: deps::rate_follows_mode,
            open_audio: Box::new(AudioOut::open),
        }
    }
}

impl Shared {
    pub fn new(cfg: &EngineConfig, start_now: bool) -> Shared {
        let snap = Snapshot {
            mode: Some(cfg.mode),
            offset: cfg.offset,
            dc_removal: true,
            station_search: true,
            iq_correction: false,
            ..Snapshot::default()
        };
        Shared {
            snap: Mutex::new(Arc::new(snap)),
            dropped: AtomicU64::new(0),
            idle: AtomicBool::new(!start_now),
            seconds: AtomicU64::new(0f64.to_bits()),
            span: Default::default(),
        }
    }

    pub fn snapshot(&self) -> Arc<Snapshot> {
        self.snap.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }

    pub(super) fn publish(&self, s: Snapshot) {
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

impl Pipeline {
    pub(super) fn new(
        rx: Box<dyn Receiver>,
        info: &ModeInfo,
        in_rate: f64,
        offset: Hz,
    ) -> Pipeline {
        Pipeline {
            channel: Channelizer::new(in_rate, info.sample_rate, -offset),
            rx,
            resampled: Vec::new(),
            out: RxOutput::default(),
        }
    }
}

/// Give `ev` to the taps that want it. A tap that panics is removed; the
/// result is the commands the taps asked for and the error text.
pub(super) fn dispatch(
    taps: &mut Vec<TapEntry>,
    ev: &TapEvent<'_>,
    commands: &mut Vec<Command>,
) -> Option<String> {
    let bit = ev.mask();
    let mut err = None;
    // the shared copy of the samples, made by the first tap that keeps them
    let mut shared = None;
    taps.retain_mut(|t| {
        if !t.mask.contains(bit) {
            return true;
        }
        let mut ctx = TapCtx {
            shared: shared.take(),
            ..TapCtx::default()
        };
        let tap = &mut t.tap;
        match catch_unwind(AssertUnwindSafe(|| tap.event(ev, &mut ctx))) {
            Ok(()) => {
                shared = ctx.shared.take();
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

impl Worker {
    pub fn new(
        cfg: EngineConfig,
        start_now: bool,
        f: Factories,
        cmd_rx: ChanRx<Command>,
        q: Queues,
        shared: Arc<Shared>,
    ) -> Worker {
        let fft = fft_size(if cfg.fft_size == 0 {
            2048
        } else {
            cfg.fft_size
        });
        let error = registry::info(cfg.mode)
            .is_none()
            .then(|| format!("unknown mode \"{}\"", cfg.mode));
        Worker {
            kind: cfg.source.clone(),
            mode: cfg.mode,
            offset: cfg.offset,
            center: None,
            gain: None,
            stage_gains: Default::default(),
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
            spectrum_due: false,
            meter: Default::default(),
            detail: Default::default(),
            status: RxStatus::default(),
            status_stale: false,
            info_cache: std::cell::Cell::new((cfg.mode, registry::info(cfg.mode))),
            buf: Vec::new(),
            dc: Complex32::default(),
            dc_remove: true,
            iq_correct: false,
            iq: rusty_air_sdr_dsp::IqBalance::new(),
            bias_tee: None,
            amp: None,
            ppm: None,
            radio: RadioSettings::default(),
            rate_request: None,
            asked_rate: 0.0,
            adc_peak: None,
            pace: None,
            seconds: 0.0,
            audio_ctl: AudioCtl::new(),
            audio: None,
            audio_error: None,
            audio_tried: false,
            audio_frames: Vec::new(),
            cleanup_bank: CleanupBank::default(),
            second: None,
            second_state: Default::default(),
            faults: Default::default(),
            second_faults: Default::default(),
            listen: Vec::new(),
            decodes: 0,
            injected: 0,
            cleanup: None,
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
            search: finder::Search::new(),
            fft_auto: cfg.fft_size == 0,
            fft_asked: if cfg.fft_size == 0 {
                2048
            } else {
                cfg.fft_size
            },
            beside: dc::Beside::default(),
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
                self.spectrum_taps();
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
        self.refresh_tap_masks();
        // a tap can ask for the same slider command in each block: only the
        // last gain, centre, offset and volume are applied
        for c in coalesce(std::mem::take(&mut self.tap_commands)) {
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
            self.injected += 1;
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
    /// Ask each tap which events it wants now. A tap that is off gives a
    /// smaller mask, and the engine then does not call it (and does not
    /// make an event that no tap wants).
    fn refresh_tap_masks(&mut self) {
        let mut changed = false;
        for t in &mut self.taps {
            let tap = &t.tap;
            if let Ok(m) = catch_unwind(AssertUnwindSafe(|| tap.wants()))
                && m != t.mask
            {
                t.mask = m;
                changed = true;
            }
        }
        if changed {
            self.tap_mask = TapMask(self.taps.iter().fold(0, |m, t| m | t.mask.0));
        }
    }
    fn taps_changed(&mut self) {
        self.tap_mask = TapMask(self.taps.iter().fold(0, |m, t| m | t.mask.0));
        self.tap_names = Arc::new(self.taps.iter().map(|t| t.name.clone()).collect());
        self.dirty = true;
    }
    /// Give an event that does not borrow the worker to the taps.
    pub(super) fn emit_state(&mut self, ev: &TapEvent<'_>) {
        let mut taps = std::mem::take(&mut self.taps);
        let err = dispatch(&mut taps, ev, &mut self.tap_commands);
        self.taps = taps;
        self.after_dispatch(err);
    }
    pub(super) fn after_dispatch(&mut self, err: Option<String>) {
        if let Some(e) = err {
            self.error = Some(e);
            self.taps_changed();
        }
    }
    /// The description of the mode in use. The registry is searched only
    /// after a mode change (it is a linear search through all modes).
    pub(super) fn mode_info(&self) -> Option<&'static ModeInfo> {
        let (id, info) = self.info_cache.get();
        if id == self.mode {
            return info;
        }
        let info = registry::info(self.mode);
        self.info_cache.set((self.mode, info));
        info
    }
    /// Where the engine is tuned now.
    pub(super) fn tuning(&self) -> Tuning {
        Tuning {
            mode: self.mode,
            center: self.tuned_center(),
            offset: self.offset,
            source_rate: self.rate,
            channel_rate: self.mode_info().map_or(0.0, |i| i.sample_rate),
            dc_shift: self.beside.shift,
        }
    }
    /// A decode: to the taps, then to the queue of the handle.
    pub(super) fn deliver_decode(&mut self, d: Decode) {
        self.decodes += 1;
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
    pub(super) fn move_offset(&mut self, o: Hz) {
        if !o.is_finite() {
            return;
        }
        self.offset = o;
        if let Some(p) = self.pipeline.as_mut() {
            p.channel.set_shift(-o);
        }
        self.tune_receiver();
    }
    fn move_center(&mut self, c: Hz) {
        if !c.is_finite() {
            return;
        }
        self.center = Some(c);
        let conv = &self.radio.converter;
        if let Some(s) = self.source.as_mut() {
            match dc::tune(s.as_mut(), conv, self.beside.shift, c) {
                Ok(used) => self.center = Some(used),
                Err(e) => self.error = Some(format!("retune: {e}")),
            }
        }
        self.tune_receiver();
    }
}
