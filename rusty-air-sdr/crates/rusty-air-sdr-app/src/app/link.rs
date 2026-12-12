// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The app's side of the engine: start it, send it each setting once per
//! change, and read its latest state. The app never waits on the engine.

use super::{CENTER_PERIOD, DECODES_PER_FRAME, DEVICE_PERIOD, GRACE, RustyAirSdrApp, SPECTRUM_FPS, Sent, TEXT_PER_FRAME, central};
use crate::engine_slot::EngineSlot;
use rusty_air_sdr_core::SourceKind;
use rusty_air_sdr_engine::{Command, EngineConfig, Snapshot};
use std::sync::Arc;
use std::time::Instant;

impl RustyAirSdrApp {
    pub(super) fn spawn_engine(&mut self, start_now: bool) {
        self.engine.shutdown();
        let source = match self.s.source.to_kind() {
            Ok(k) => k,
            Err(e) => {
                self.source_error = Some(e);
                SourceKind::TestSignal(self.s.mode)
            }
        };
        let cfg = EngineConfig {
            source: source.clone(),
            mode: self.s.mode,
            offset: self.s.offset,
            fft_size: self.s.fft_size,
            spectrum_fps: SPECTRUM_FPS,
            audio: true,
            unpaced: false,
        };
        self.engine = EngineSlot::spawn(cfg, start_now);
        self.tune_seq = 0;
        self.sent = Sent {
            source: Some(source),
            mode: Some(self.s.mode),
            offset: Some(self.s.offset),
            fft: Some(self.s.fft_size),
            ..Sent::default()
        };
        self.waterfall.clear();
        self.spectrum.reset_peak();
        self.send_saved_params();
        self.attach_panels();
        let tap = Box::new(central::RepaintTap(self.egui_ctx.clone()));
        self.repaint_tap = self.engine.is_ok() && self.engine.add_tap(tap).is_some();
        self.poke();
    }

    /// Send the settings the user changed earlier for the current mode.
    pub(super) fn send_saved_params(&mut self) {
        let saved = self.s.params.get(self.s.mode.0).cloned().unwrap_or_default();
        for (key, value) in saved {
            self.send(Command::SetParam { key, value });
        }
    }

    /// The Settings window changed a saved setting of the mode: send it.
    /// A setting that went back to the default applies at the next mode start.
    fn sync_params(&mut self) {
        let now = self.s.params.get(self.s.mode.0).cloned().unwrap_or_default();
        let Some(old) = self.sent.params.replace(now.clone()) else { return };
        for (key, value) in now {
            if old.get(&key) != Some(&value) {
                self.send(Command::SetParam { key, value });
            }
        }
    }

    /// A setting changed in the Settings tab: remember it and send it.
    pub(super) fn set_param(&mut self, key: String, value: String) {
        self.s.params.entry(self.s.mode.0.to_owned()).or_default().insert(key.clone(), value.clone());
        self.send(Command::SetParam { key, value });
    }

    /// Poll the engine for a short while (after a command).
    pub(super) fn poke(&mut self) {
        self.poll_until = Some(Instant::now() + GRACE);
    }

    pub(super) fn send(&mut self, cmd: Command) -> bool {
        self.poke();
        let gain = match cmd {
            Command::SetGain(g) => Some(g),
            _ => None,
        };
        let ok = self.engine.send(cmd);
        if let Some(g) = gain {
            self.follow_gain(g, ok);
        }
        ok
    }

    /// The gain stages of the open radio that the engine must still get:
    /// a value the user set, or None for one that follows the Gain again.
    /// Nothing while the gain is automatic (the engine keeps what it has).
    pub(super) fn pending_stages(&self) -> Vec<(String, Option<f32>)> {
        if self.s.gain_auto {
            return Vec::new();
        }
        let (want, sent) = (&self.s.stage_gains, &self.sent.stages);
        let keys = self.snap.gain_stages.iter().map(|st| &st.key);
        keys.filter(|k| want.get(*k) != sent.get(*k)).map(|k| (k.clone(), want.get(k).copied())).collect()
    }

    /// A gain from a panel (a preset, a memory, the scheduler) becomes the
    /// gain of the Gain controls, so that they show what the radio has (B5).
    fn follow_gain(&mut self, g: Option<f32>, sent: bool) {
        if g != self.s.gain() {
            // not from the Gain controls: the stages of this radio follow the new gain
            for st in &self.snap.gain_stages {
                self.s.stage_gains.remove(&st.key);
            }
        }
        self.s.gain_auto = g.is_none();
        if let Some(v) = g.filter(|v| v.is_finite()) {
            self.s.gain_db = v;
        }
        if sent {
            self.sent.gain = Some(self.s.gain());
        }
    }

    /// Send the source form to the engine (or show what is wrong with it).
    pub(super) fn apply_source(&mut self) {
        match self.s.source.to_kind() {
            Ok(k) => {
                self.source_error = None;
                if matches!(k, SourceKind::File { .. }) && self.sent.source.as_ref().is_some_and(|old| *old != k) {
                    // another IQ file: the channel offset of the old one has no meaning in it
                    self.s.offset = 0.0;
                    self.followed_offset = None;
                }
                if self.engine.is_ok() && self.send(Command::SetSource(k.clone())) {
                    self.sent.source = Some(k);
                    self.waterfall.clear();
                    self.spectrum.reset_peak();
                }
            }
            Err(e) => self.source_error = Some(e),
        }
    }

    pub(super) fn start(&mut self) {
        if !self.engine.is_ok() {
            self.spawn_engine(true);
            return;
        }
        self.apply_source();
        if self.source_error.is_none() {
            self.sync();
            self.send(Command::Start);
        }
    }

    pub(super) fn stop(&mut self) {
        self.send(Command::Stop);
    }

    /// Send every setting that changed since it was last sent.
    pub(super) fn sync(&mut self) {
        if !self.engine.is_ok() {
            return;
        }
        let s = self.s.clone();
        macro_rules! push {
            ($field:ident, $value:expr, $cmd:expr) => {
                if self.sent.$field != Some($value) {
                    if self.send($cmd) {
                        self.sent.$field = Some($value);
                    }
                }
            };
        }
        if self.sent.mode != Some(s.mode) && self.send(Command::SetMode(s.mode)) {
            self.sent.mode = Some(s.mode);
            self.send_saved_params();
        }
        // a drag sends many centres: the radio gets at most one per CENTER_PERIOD
        if self.sent.center != Some(s.center) {
            if self.last_center_send.is_none_or(|t| t.elapsed() >= CENTER_PERIOD) {
                push!(center, s.center, Command::SetCenter(s.center));
                self.last_center_send = Some(Instant::now());
            } else {
                self.poke();
            }
        }
        push!(offset, s.offset, Command::SetOffset(s.offset));
        // gain and ppm go to the device: at most 5 per second while a slider moves
        let device_ready = self.last_device_send.is_none_or(|t| t.elapsed() >= DEVICE_PERIOD);
        let stages = self.pending_stages();
        let device_pending = self.sent.gain != Some(s.gain()) || self.sent.ppm != Some(s.ppm) || !stages.is_empty();
        if device_pending && device_ready {
            push!(gain, s.gain(), Command::SetGain(s.gain()));
            for (key, value) in stages {
                if self.send(Command::SetGainStage { key: key.clone(), value }) {
                    match value {
                        Some(v) => self.sent.stages.insert(key, v),
                        None => self.sent.stages.remove(&key),
                    };
                }
            }
            push!(ppm, s.ppm, Command::SetPpm(s.ppm));
            self.last_device_send = Some(Instant::now());
        } else if device_pending {
            self.poke();
        }
        let dc = s.prefs.dc_mode(s.dc_removal);
        push!(dc_mode, dc, Command::SetDcMode(dc));
        push!(station_search, !s.prefs.no_station_search, Command::SetStationSearch(!s.prefs.no_station_search));
        push!(iq_correction, s.iq_correction, Command::SetIqCorrection(s.iq_correction));
        if self.sent.bias_tee != Some(s.bias_tee) && (s.bias_tee || self.sent.bias_tee.is_some()) {
            // the bias-tee is sent once the user turned it on (off is the radio's own default)
            if self.send(Command::SetBiasTee(s.bias_tee)) {
                self.sent.bias_tee = Some(s.bias_tee);
            }
        }
        if self.sent.rf_amp != Some(s.rf_amp) && (s.rf_amp || self.sent.rf_amp.is_some()) {
            // the amplifier follows only the user's own switch
            if self.send(Command::SetAmp(s.rf_amp)) {
                self.sent.rf_amp = Some(s.rf_amp);
            }
        }
        push!(radio, s.radio.clone(), Command::SetRadioSettings(s.radio.clone()));
        push!(rate, s.sample_rate, Command::SetSampleRate(s.sample_rate));
        if self.sent.second != Some(s.second.spec()) && (s.second.on || self.sent.second.is_some()) {
            // the second mode is sent once the user ran it (off is the engine's own default)
            if self.send(Command::SetSecondMode(s.second.spec())) {
                self.sent.second = Some(s.second.spec());
            }
        }
        push!(volume, s.volume, Command::SetVolume(s.volume));
        // only one receiver plays its sound
        let mute = s.muted || self.silenced;
        push!(muted, mute, Command::SetMute(mute));
        if self.sent.cleanup.as_ref() != Some(&s.cleanup) && self.send(Command::SetCleanupBank(s.cleanup.clone())) {
            self.sent.cleanup = Some(s.cleanup.clone());
        }
        push!(station, s.station.clone(), Command::SetStation(s.station.clone()));
        let fft = s.prefs.fft_for_engine(s.fft_size);
        if self.sent.fft != Some(fft) && self.send(Command::SetFftSize(fft)) {
            self.sent.fft = Some(fft);
            self.waterfall.clear();
            self.spectrum.reset_peak();
        }
        if self.sent.view != Some(self.spectrum_view) && self.send(Command::SetSpectrumView(self.spectrum_view)) {
            self.sent.view = Some(self.spectrum_view);
        }
        self.sync_params();
    }

    /// Read the latest state of the engine.
    pub(super) fn poll(&mut self) {
        let had_engine = self.engine.is_ok();
        if let Some(snap) = self.engine.snapshot() {
            if snap.tune_seq != self.tune_seq {
                // the engine tuned by itself (a receiver or a tap): follow it
                self.tune_seq = snap.tune_seq;
                if snap.center.is_finite() && snap.center > 0.0 {
                    self.s.center = snap.center;
                    self.sent.center = Some(snap.center);
                }
                self.s.offset = snap.offset;
                self.sent.offset = Some(snap.offset);
            }
            self.snap = snap;
            self.keep_channel_in_band();
            let d = self.engine.take_decodes(DECODES_PER_FRAME);
            let t = self.engine.take_text(TEXT_PER_FRAME);
            self.frame_decodes.clear();
            self.frame_text.clear();
            if !self.panels.is_empty() {
                self.frame_decodes.extend_from_slice(&d);
                self.frame_text.extend_from_slice(&t);
            }
            // a stop, another mode or another frequency: the calls of before are over
            self.calls.scope(self.snap.running, self.snap.mode, self.snap.center + self.snap.offset);
            self.calls.push(&d);
            self.decode_count += d.len() as u64;
            self.decodes.log.set_cap(self.s.prefs.decode_rows());
            self.decodes.log.extend(d);
            self.text.push(t);
        } else if had_engine {
            // the engine failed just now: show it as stopped
            self.snap = Arc::new(Snapshot::default());
        }
    }

    /// The radio changed its rate (a mode with another `source_rate`: 2.4
    /// MS/s to the 240 kS/s of MPT1327 or TETRA DMO) and the channel is now
    /// outside the band: the radio goes to the channel, so the channel, the
    /// signal and the view stay where they were.
    fn keep_channel_in_band(&mut self) {
        let rate = self.snap.sample_rate;
        if !(rate > 0.0 && rate.is_finite()) || rate == self.extras.seen_rate {
            return;
        }
        let first = self.extras.seen_rate == 0.0;
        self.extras.seen_rate = rate;
        if first || !self.snap.running || !self.can_retune() {
            return;
        }
        if let Some((center, offset)) = recenter_for_rate(self.s.center, self.s.offset, rate) {
            (self.s.center, self.s.offset) = (center, offset);
            self.followed_offset = None;
        }
    }
}

/// The centre and offset that keep the channel `center + offset` inside a
/// band of `rate` (inside [`INSIDE_FRAC`] of it, as a click on the
/// spectrum), or None when it is inside already.
pub(super) fn recenter_for_rate(center: f64, offset: f64, rate: f64) -> Option<(f64, f64)> {
    use crate::widgets::spectrum::INSIDE_FRAC;
    (offset.abs() >= rate * INSIDE_FRAC && center + offset > 0.0).then_some((center + offset, 0.0))
}

#[cfg(test)]
mod rate_tests {
    use super::recenter_for_rate;

    #[test]
    fn a_narrower_band_keeps_the_channel() {
        // 2.4 MS/s at 427.75 MHz, channel at 428.85; MPT1327 asks 240 kS/s
        assert_eq!(recenter_for_rate(427.75e6, 1.1e6, 240e3), Some((428.85e6, 0.0)));
        // a channel that still fits stays where it is
        assert_eq!(recenter_for_rate(428.829e6, 21e3, 240e3), None);
        assert_eq!(recenter_for_rate(427.75e6, -100e3, 2.4e6), None);
        assert_eq!(recenter_for_rate(427.75e6, -110e3, 240e3), Some((427.64e6, 0.0)));
    }
}
