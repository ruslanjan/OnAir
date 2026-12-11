// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Worker {
    /// Keep the latest image and table of each key; queue the text.
    pub(super) fn collect_outputs(&mut self, out: &mut RxOutput) {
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
    pub(super) fn ensure_audio(&mut self) {
        let audio = self.mode_info().is_some_and(|i| i.audio);
        if !self.cfg.audio || self.audio_tried || !audio {
            return;
        }
        self.audio_tried = true;
        match (self.f.open_audio)(self.audio_ctl.clone()) {
            Ok(a) => {
                let rs = AudioResampler::new(a.rate());
                self.make_cleanup(a.rate());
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
    pub(super) fn step(&mut self) -> Flow {
        let Some(src) = self.source.as_mut() else {
            return Flow::Go;
        };
        let realtime = src.is_realtime();
        self.plan_dc();
        let Some(src) = self.source.as_mut() else {
            return Flow::Go;
        };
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
        // One pass: finite samples, the peak and the DC removal. The
        // blocks after it (spectrum, channelizer, taps) get finite samples.
        let dc = self.dc_remove.then_some(&mut self.dc);
        let peak = condition(&mut self.buf[..n], dc);
        self.adc_peak = Some(self.adc_peak.map_or(peak, |p| p.max(peak)));
        if self.radio.converter.inverts() {
            let mut b = std::mem::take(&mut self.buf);
            self.unmirror(&mut b[..n]);
            self.buf = b;
        }
        if self.iq_correct && !crate::iq_not_circular(self.mode) {
            self.iq.process(&mut self.buf[..n]);
        }
        self.beside.mix_back(&mut self.buf[..n]);
        self.find_station(n, realtime);
        let block = &self.buf[..n];
        self.seconds += n as f64 / self.rate;
        self.shared
            .seconds
            .store(self.seconds.to_bits(), Ordering::Relaxed);

        self.spectrum.push(block);
        self.detail.push(block);
        let mut new_frame = false;
        if let Some(frame) = self.spectrum.take() {
            self.spec_out = frame;
            dc::blank_wrapped(&mut self.spec_out, self.rate, self.beside.shift);
            self.spec_seq += 1;
            let (base, shift) = (self.spectrum.size(), self.beside.shift);
            self.detail.frame(base, self.rate, shift, self.spec_seq, SPECTRUM_AVERAGING);
            self.dirty = true;
            new_frame = true;
            self.meter_frame();
        }
        // the spectrum taps get the frame after it is published (`spectrum_taps`)
        self.spectrum_due |= new_frame && self.tap_mask.contains(TapMask::SPECTRUM);
        if self.tap_mask.contains(TapMask::IQ) {
            let t = self.tuning();
            let mut taps = std::mem::take(&mut self.taps);
            let ev = TapEvent::Iq {
                samples: &self.buf[..n],
                tuning: &t,
            };
            let err = dispatch(&mut taps, &ev, &mut self.tap_commands);
            self.taps = taps;
            self.after_dispatch(err);
        }
        let block = &self.buf[..n];

        let mut failed = None;
        if let Some(p) = self.pipeline.as_mut() {
            p.channel.process(block, &mut p.resampled);
            p.out.clear();
            // after a failure the receiver gets no signal for a while (faults.rs)
            if !self.faults.held(self.seconds) {
                let (rx, iq, out) = (&mut p.rx, &p.resampled, &mut p.out);
                match catch_unwind(AssertUnwindSafe(|| rx.process(iq, out))) {
                    // the status makes a text: it is read only before a use
                    Ok(()) => self.status_stale = true,
                    Err(e) => {
                        p.out.clear();
                        failed = Some(panic_text(e.as_ref()));
                    }
                }
            }
        }
        if let Some(why) = failed {
            self.receiver_failed(&why);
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
                    self.refresh_status();
                    let ev = TapEvent::Status(&self.status);
                    err = dispatch(&mut taps, &ev, &mut self.tap_commands).or(err);
                }
                self.taps = taps;
                self.after_dispatch(err);
            }
            if self.second_plays() || self.listen_plays() {
                out.audio = None;
            }
            self.deliver(&mut out);
            if let Some(p) = self.pipeline.as_mut() {
                p.out = out;
            }
        }
        if self.second_state.spec.is_some() {
            let buf = std::mem::take(&mut self.buf);
            self.second_step(&buf[..n]);
            self.buf = buf;
        }
        if !self.listen.is_empty() {
            let buf = std::mem::take(&mut self.buf);
            self.listen_step(&buf[..n]);
            self.buf = buf;
        }

        if self.audio_waits() {
            // sound of a file waits for the sound card
            if let Flow::Quit = self.drain_audio() {
                return Flow::Quit;
            }
            if !self.running || self.source.is_none() {
                return Flow::Go;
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
    /// Give the new spectrum frame to the taps. The loop calls this after
    /// `publish`: a tap that wakes a reader of the snapshot (the window)
    /// must not run before the snapshot holds the frame, or the reader
    /// draws the frame of before.
    pub(super) fn spectrum_taps(&mut self) {
        if !std::mem::take(&mut self.spectrum_due) || !self.running || self.source.is_none() {
            return;
        }
        let t = self.tuning();
        let mut taps = std::mem::take(&mut self.taps);
        let ev = TapEvent::Spectrum {
            db: &self.spec_out,
            tuning: &t,
        };
        let err = dispatch(&mut taps, &ev, &mut self.tap_commands);
        self.taps = taps;
        self.after_dispatch(err);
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
                self.status_stale = false;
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
                    // all commands that wait, with only the last of each
                    // slider command (as between blocks)
                    let mut batch = vec![c];
                    batch.extend(self.cmd_rx.try_iter());
                    for c in coalesce(batch) {
                        if let Flow::Quit = self.handle(c) {
                            return Flow::Quit;
                        }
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
    /// Read the status of the receiver if it ran after the last read.
    pub(super) fn refresh_status(&mut self) {
        if !std::mem::take(&mut self.status_stale) {
            return;
        }
        if let Some(p) = self.pipeline.as_ref() {
            let rx = &p.rx;
            self.status = catch_unwind(AssertUnwindSafe(|| rx.status())).unwrap_or_default();
        }
    }
    pub(super) fn publish(&mut self) {
        self.refresh_status();
        let center = match (self.source.as_ref(), self.center) {
            (Some(s), _) => self.radio.converter.if_to_rf(s.center_frequency()) + self.beside.shift,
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
        let mut snap = Snapshot {
            running: self.running,
            source: self.source_name.clone(),
            center,
            sample_rate: self.rate,
            mode: Some(self.mode),
            offset: self.offset,
            spectrum: self.spec_out.clone(),
            spectrum_seq: self.spec_seq,
            detail: self.detail.out(),
            status: self.status.clone(),
            receiver_status: self.status.clone(),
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
            station_search: self.search.on,
            spectrum_rbw_hz: self.spectrum.rbw_hz(),
            fft_auto: self.fft_auto,
            dc_mode: self.beside.mode,
            dc_shift: self.beside.shift,
            iq_correction: self.iq_correct,
            cleanup: self.cleanup_state(),
            second: self.second_state.clone(),
            listen: self.listen_states(),
            ..Snapshot::default()
        };
        self.radio_snapshot(&mut snap);
        self.decode_snapshot(&mut snap);
        self.shared.publish(snap);
        self.dirty = false;
        self.last_publish = Instant::now();
    }
}

/// Run a receiver or generator constructor. A panic (`todo!()` in a mode that
/// is not written yet) becomes an error text for `Snapshot::error`.
pub(super) fn guarded<T>(mode: ModeId, f: impl FnOnce() -> T) -> std::result::Result<T, String> {
    catch_unwind(AssertUnwindSafe(f)).map_err(|e| {
        log::warn!(
            "{}: constructor panicked: {}",
            registry::name(mode),
            panic_text(e.as_ref())
        );
        format!("{}: mode not available yet", registry::name(mode))
    })
}

pub(super) fn panic_text(e: &(dyn std::any::Any + Send)) -> String {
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
pub(super) fn push_drop_oldest<T>(tx: &ChanTx<T>, rx: &ChanRx<T>, dropped: &AtomicU64, d: T) {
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

/// A power of two in 256..=65536.
pub(super) fn fft_size(n: usize) -> usize {
    n.clamp(256, 65536).next_power_of_two().min(65536)
}

/// The largest automatic FFT size. Larger sizes cost too much on small
/// one-board computers; a size asked for can be up to 65536.
pub(crate) const AUTO_FFT_MAX: usize = 8192;

/// The automatic FFT size (C++ `SpectrumAnalyzer::autoSize`: bins of
/// about 125 Hz or finer, at least 8192), at most [`AUTO_FFT_MAX`]. Thus
/// 8192 at all rates now.
pub(crate) fn auto_fft_size(rate: f64) -> usize {
    let mut n = 8192usize.min(AUTO_FFT_MAX);
    while n < AUTO_FFT_MAX && rate / n as f64 > 125.0 {
        n *= 2;
    }
    n
}

pub(super) fn describe_kind(k: &SourceKind) -> String {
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
pub(super) fn coalesce(batch: Vec<Command>) -> Vec<Command> {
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
