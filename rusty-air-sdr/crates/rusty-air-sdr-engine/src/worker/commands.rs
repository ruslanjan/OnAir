// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Worker {
    pub(super) fn handle(&mut self, c: Command) -> Flow {
        self.dirty = true;
        match c {
            Command::Shutdown => return Flow::Quit,
            Command::SetSource(k) => {
                self.reset_counts();
                self.source_name = describe_kind(&k);
                self.kind = k;
                self.close_source();
                self.finished = false;
                self.error = None;
                self.backoff = BACKOFF_FIRST;
                self.search.arm();
            }
            Command::SetMode(m) => {
                self.mode = m;
                self.reset_counts();
                self.search.arm();
                self.sync_cleanup();
                self.error = None;
                self.pipeline = None;
                self.status = RxStatus::default();
                self.status_stale = false;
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
                let reopen = self.rate_needs_reopen();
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
                self.search.hand_tune();
                let conv = &self.radio.converter;
                if let Some(s) = self.source.as_mut() {
                    match dc::tune(s.as_mut(), conv, self.beside.shift, f) {
                        Ok(used) => {
                            self.center = Some(used);
                            // the average holds the old frequency: start again
                            self.spectrum.reset();
                            self.detail.reset();
                            if let Some(p) = self.pipeline.as_mut() {
                                p.rx.reset();
                            }
                            self.retuned_by_hand();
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
                self.search.hand_tune();
                if let Some(p) = self.pipeline.as_mut() {
                    p.channel.set_shift(-o);
                    p.rx.reset();
                }
                self.retuned_by_hand();
            }
            Command::SetParam { key, value } => self.set_param(key, value),
            Command::SetGain(g) => {
                self.gain = g;
                if let Some(s) = self.source.as_mut()
                    && let Err(e) = s.set_gain(g)
                {
                    self.error = Some(format!("gain: {e}"));
                }
                self.apply_gain_stages();
            }
            Command::SetGainStage { key, value } => self.set_gain_stage(key, value),
            Command::Start => {
                if !self.running {
                    self.reset_counts();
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
                // on keeps the way chosen (tune beside or remove)
                let m = match (on, self.beside.mode) {
                    (false, _) => DcMode::Off,
                    (true, DcMode::Off) => DcMode::TuneBeside,
                    (true, m) => m,
                };
                self.set_dc_mode(m);
            }
            Command::SetDcMode(m) => self.set_dc_mode(m),
            Command::SetStationSearch(on) => {
                self.search.on = on;
                if on {
                    self.search.arm();
                }
            }
            Command::SetIqCorrection(on) => {
                self.iq_correct = on;
                self.iq.reset();
            }
            Command::SetBiasTee(on) => {
                self.bias_tee = Some(on);
                if let Some(s) = self.source.as_mut()
                    && let Err(e) = s.set_bias_tee(on)
                {
                    self.error = Some(format!("antenna power: {e}"));
                }
            }
            Command::SetAmp(on) => {
                self.amp = Some(on);
                if let Some(s) = self.source.as_mut()
                    && let Err(e) = s.set_amp(on)
                {
                    self.error = Some(format!("RF amplifier: {e}"));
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
            Command::SetCleanup { profile, settings } => {
                self.cleanup_bank.set(profile, settings);
                self.sync_cleanup();
            }
            Command::SetCleanupChoice { mode, choice } => {
                self.cleanup_bank.choose(mode.0, choice);
                self.sync_cleanup();
            }
            Command::SetCleanupBank(b) => {
                self.cleanup_bank = b;
                self.sync_cleanup();
            }
            Command::SetRadioSettings(r) => self.set_radio(r),
            Command::SetSampleRate(r) => self.set_rate_request(r),
            Command::SetSecondMode(s) => self.set_second(s),
            Command::SetSecondParams(v) => self.set_second_params(v),
            Command::SetListen(v) => self.set_listen(v),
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
                self.fft_auto = n == 0;
                if n != 0 {
                    self.fft_asked = n;
                }
                self.size_spectrum();
            }
            Command::SetSpectrumView(v) => self.detail.set_view(v),
        }
        Flow::Go
    }
    pub(super) fn close_source(&mut self) {
        self.source = None;
        self.retry_at = None;
        self.pace = None;
    }
    pub(super) fn retryable(&self) -> bool {
        matches!(
            self.kind,
            SourceKind::RtlTcp { .. } | SourceKind::RtlUsb { .. } | SourceKind::Device { .. }
        )
    }
    pub(super) fn schedule_retry(&mut self) {
        self.retry_at = Some(Instant::now() + self.backoff);
        self.backoff = (self.backoff * 2).min(BACKOFF_MAX);
    }
    pub(super) fn open(&mut self) {
        self.dirty = true;
        let (open, mode) = (&self.f.open_source, self.mode);
        let req = self.open_request();
        let opened =
            guarded(mode, || open(&self.kind, &req)).unwrap_or_else(|e| Err(Error::Unsupported(e)));
        match opened {
            Ok(mut s) => {
                self.asked_rate = req.rate;
                if let Err(e) = s.apply_radio_settings(&self.radio) {
                    self.error = Some(format!("radio settings: {e}"));
                }
                let conv = &self.radio.converter;
                if let Some(c) = self.center {
                    // a new radio starts on the centre (plan_dc moves it)
                    match dc::tune(s.as_mut(), conv, 0.0, c) {
                        Ok(used) => self.center = Some(used),
                        Err(e) => self.error = Some(format!("tune: {e}")),
                    }
                }
                if self.gain.is_some()
                    && let Err(e) = s.set_gain(self.gain)
                {
                    self.error = Some(format!("gain: {e}"));
                }
                if let Some(e) = radio::apply_gain_stages(s.as_mut(), self.gain, &self.stage_gains)
                {
                    self.error = Some(e);
                }
                let controls = s.controls();
                if let Some(on) = self.bias_tee
                    && controls.bias_tee
                    && let Err(e) = s.set_bias_tee(on)
                {
                    self.error = Some(format!("antenna power: {e}"));
                }
                if let Some(on) = self.amp
                    && controls.amp
                    && let Err(e) = s.set_amp(on)
                {
                    self.error = Some(format!("RF amplifier: {e}"));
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
                // a new input: a receiver that was stopped after failures may run again
                self.faults.reset();
                self.second_faults.reset();
                if rate.is_finite() && rate > 0.0 {
                    if rate != self.rate || self.pipeline.is_none() {
                        self.rate = rate;
                        self.spectrum.set_rate(rate, self.cfg.spectrum_fps);
                        self.size_spectrum();
                        self.build_pipeline();
                    }
                    let block = (rate * 0.01).clamp(256.0, 131_072.0) as usize;
                    self.buf.resize(block, Complex32::default());
                    let center = self.radio.converter.if_to_rf(s.center_frequency());
                    self.beside.shift = 0.0;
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
    pub(super) fn new_receiver(&mut self) -> Option<Box<dyn Receiver>> {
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
        self.faults.reset();
        let Some(info) = self.mode_info() else {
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
    /// Make the spectrum again when its size must change (a size asked
    /// for, or Auto at a new rate).
    fn size_spectrum(&mut self) {
        let n = if self.fft_auto {
            step::auto_fft_size(self.rate)
        } else {
            fft_size(self.fft_asked)
        };
        if n != self.spectrum.size() {
            self.spectrum = Spectrum::new(n, self.rate.max(1.0), self.cfg.spectrum_fps);
            self.spectrum.set_averaging(SPECTRUM_AVERAGING);
            self.spec_out.clear();
        }
    }
    /// The centre frequency in use: the source's, or the one asked for.
    pub(super) fn tuned_center(&self) -> Hz {
        match (self.source.as_ref(), self.center) {
            (Some(s), _) => self.radio.converter.if_to_rf(s.center_frequency()) + self.beside.shift,
            (None, Some(c)) => c,
            (None, None) => 0.0,
        }
    }
    /// The user moved the frequency: another input for the receivers, so
    /// one that was stopped after failures may run again.
    fn retuned_by_hand(&mut self) {
        self.faults.reset();
        self.second_faults.reset();
        self.tune_receiver();
    }
    /// Tell the receiver the centre and the offset (after a retune).
    pub(super) fn tune_receiver(&mut self) {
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
    pub(super) fn deliver(&mut self, out: &mut RxOutput) {
        if let Some(r) = out.retune.take() {
            self.retune = Some(r);
        }
        for d in out.decodes.drain(..) {
            self.deliver_decode(d);
        }
        if let Some(a) = out.audio.as_ref() {
            self.play_audio(a);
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
}
