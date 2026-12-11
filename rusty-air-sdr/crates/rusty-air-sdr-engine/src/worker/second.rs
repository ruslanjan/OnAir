// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Second mode (port of the C++ `engine_secondary.cpp`): a second receiver
//! on the same capture, at its own antenna frequency. Its decodes go to the
//! same queue as those of the first mode. Its sound stays off unless asked
//! for; then it plays in place of the sound of the first mode.

use super::*;

/// What the user asked for (`Command::SetSecondMode`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SecondSpec {
    pub mode: ModeId,
    /// The antenna frequency of the channel.
    pub freq: Hz,
    /// Play its sound (in place of the sound of the first mode).
    pub audio: bool,
}

/// The second mode now (`Snapshot::second`).
#[derive(Debug, Clone, Default)]
pub struct SecondState {
    /// What the user asked for (None: off).
    pub spec: Option<SecondSpec>,
    /// True when its receiver runs on the capture now.
    pub active: bool,
    /// Why it does not run ("does not fit in the captured band", "starts
    /// with the radio", an error of its receiver).
    pub note: Option<String>,
    /// Its receiver's report.
    pub status: RxStatus,
    /// Its receiver's settings (`Command::SetSecondParams`).
    pub params: Vec<(String, String)>,
}

/// The receiver of the second mode and the values it was built for.
pub(super) struct Second {
    p: Pipeline,
    rate: f64,
    center: Hz,
}

/// Part of the band that a channel must be in (as `apply_retune`).
const FIT: f64 = 0.45;

impl Worker {
    /// `Command::SetSecondMode`.
    pub(super) fn set_second(&mut self, spec: Option<SecondSpec>) {
        self.second = None;
        self.second_faults.reset();
        self.second_state = SecondState {
            spec,
            ..SecondState::default()
        };
        if let Some(s) = spec
            && registry::info(s.mode).is_none()
        {
            self.second_state.note = Some(format!("unknown mode \"{}\"", s.mode));
            self.second_state.spec = None;
        }
        self.dirty = true;
    }

    /// `Command::SetSecondParams`: kept for a receiver built later, given to the one that runs now.
    pub(super) fn set_second_params(&mut self, v: Vec<(String, String)>) {
        if let Some(s) = self.second.as_mut() {
            apply_params(&mut s.p.rx, &v);
        }
        self.second_state.params = v;
        self.dirty = true;
    }

    /// True when the second mode plays its sound now (the first is muted).
    pub(super) fn second_plays(&self) -> bool {
        self.second.is_some() && self.second_state.spec.is_some_and(|s| s.audio)
    }

    /// Build, move or stop the second receiver to agree with the rate and
    /// the centre of the capture.
    fn second_sync(&mut self) {
        let Some(spec) = self.second_state.spec else {
            return;
        };
        let center = self.tuned_center();
        let shift = spec.freq - center;
        if self.rate <= 0.0 || shift.abs() > self.rate * FIT {
            if self.second.take().is_some() || self.second_state.note.is_none() {
                self.dirty = true;
            }
            self.second_state.active = false;
            self.second_state.note = Some(if self.rate > 0.0 {
                "does not fit in the captured band".into()
            } else {
                "starts with the radio".into()
            });
            return;
        }
        if let Some(s) = self.second.as_mut()
            && s.rate == self.rate
        {
            if s.center != center {
                s.center = center;
                s.p.channel.set_shift(-shift);
                let rx = &mut s.p.rx;
                let _ = catch_unwind(AssertUnwindSafe(|| rx.set_tuning(center, shift)));
            }
            return;
        }
        self.second = self.new_second(spec, center);
        self.second_state.active = self.second.is_some();
        self.dirty = true;
    }

    fn new_second(&mut self, spec: SecondSpec, center: Hz) -> Option<Second> {
        let info = registry::info(spec.mode)?;
        let make = &self.f.make_receiver;
        let mut rx = match guarded(spec.mode, || make(spec.mode)) {
            Ok(Some(rx)) => rx,
            Ok(None) => {
                self.second_state.note = Some(format!("unknown mode \"{}\"", spec.mode));
                return None;
            }
            Err(e) => {
                self.second_state.note = Some(e);
                return None;
            }
        };
        let shift = spec.freq - center;
        let station = &self.station;
        let ok = catch_unwind(AssertUnwindSafe(|| {
            rx.set_station(station);
            rx.set_tuning(center, shift);
            apply_params(&mut rx, &self.second_state.params);
        }));
        if ok.is_err() {
            self.second_state.note =
                Some(format!("{}: settings failed", registry::name(spec.mode)));
            return None;
        }
        self.second_state.note = None;
        Some(Second {
            p: Pipeline::new(rx, info, self.rate, shift),
            rate: self.rate,
            center,
        })
    }

    /// Give a block of the capture to the second receiver.
    pub(super) fn second_step(&mut self, block: &[Complex32]) {
        if self.second_faults.held(self.seconds) {
            return;
        }
        self.second_sync();
        let Some(s) = self.second.as_mut() else {
            return;
        };
        let p = &mut s.p;
        p.channel.process(block, &mut p.resampled);
        p.out.clear();
        let (rx, iq, out) = (&mut p.rx, &p.resampled, &mut p.out);
        let ok = catch_unwind(AssertUnwindSafe(|| {
            rx.process(iq, out);
            rx.status()
        }));
        let mut out = std::mem::take(&mut p.out);
        match ok {
            Ok(status) => self.second_state.status = status,
            Err(e) => {
                let mode = self.second_state.spec.map_or(ModeId(""), |s| s.mode);
                let v = self.second_faults.failed(self.seconds);
                let why = panic_text(e.as_ref());
                let text = faults::failure_text(registry::name(mode), &why, v);
                log::error!("second mode: {text}");
                self.second_state.note = Some(text);
                self.second_state.active = false;
                self.second = None; // built again at the next block
                self.dirty = true;
                return;
            }
        }
        out.retune = None; // the second mode never moves the radio
        for d in out.decodes.drain(..) {
            self.deliver_decode(d);
        }
        if self.second_plays()
            && let Some(a) = out.audio.take()
        {
            self.play_audio(&a);
        }
        if let Some(s) = self.second.as_mut() {
            out.clear();
            s.p.out = out;
        }
    }
}

/// Give settings to a receiver; one it refuses is logged and skipped.
fn apply_params(rx: &mut Box<dyn Receiver>, v: &[(String, String)]) {
    for (k, val) in v {
        if let Err(e) = rx.set_param(k, val) {
            log::warn!("second mode: setting {k}={val}: {e}");
        }
    }
}
