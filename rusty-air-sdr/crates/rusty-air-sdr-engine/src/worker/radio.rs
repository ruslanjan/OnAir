// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Radio settings in the engine (port of the C++ `converter.h`, "Decimate in
//! RustyAirSDR" of `engine_start.cpp` and the rate choice of the tuner panel):
//! the converter between antenna and radio frequencies, the mirrored
//! spectrum of a high-side LNB, the rate asked of the radio.

use super::*;

impl Worker {
    /// What the next open asks of the source.
    pub(super) fn open_request(&self) -> deps::OpenRequest {
        deps::OpenRequest {
            mode: self.mode,
            rate: self.wanted_rate(),
            radio: self.radio.clone(),
        }
    }

    /// The rate to ask of a radio now (the choice, the mode, the decimation).
    pub(super) fn wanted_rate(&self) -> f64 {
        deps::wanted_rate(
            &self.kind,
            self.mode,
            self.rate_request,
            self.radio.decimation(),
        )
    }

    /// True when the open radio must be opened again to get `wanted_rate`.
    pub(super) fn rate_needs_reopen(&self) -> bool {
        (self.f.rate_follows_mode)(&self.kind)
            && self
                .source
                .as_ref()
                .is_some_and(|_| (self.asked_rate - self.wanted_rate()).abs() > 0.5)
    }

    /// `Command::SetRadioSettings`.
    pub(super) fn set_radio(&mut self, r: RadioSettings) {
        let old = std::mem::replace(&mut self.radio, r);
        if let Some(s) = self.source.as_mut()
            && let Err(e) = s.apply_radio_settings(&self.radio)
        {
            self.error = Some(format!("radio settings: {e}"));
        }
        if old.converter != self.radio.converter {
            // the antenna frequency stays; the radio moves
            let rf = self
                .center
                .unwrap_or_else(|| old.converter.if_to_rf(self.radio_center()));
            self.center = Some(rf);
            if let Some(s) = self.source.as_mut() {
                let conv = &self.radio.converter;
                match dc::tune(s.as_mut(), conv, self.beside.shift, rf) {
                    Ok(used) => self.center = Some(used),
                    Err(e) => self.error = Some(format!("tune: {e}")),
                }
                self.spectrum.reset();
                self.detail.reset();
            }
            self.tune_seq += 1;
            self.tune_receiver();
        }
        if self.rate_needs_reopen() {
            self.close_source();
        }
    }

    /// `Command::SetSampleRate`.
    pub(super) fn set_rate_request(&mut self, r: Option<f64>) {
        self.rate_request = r.filter(|v| v.is_finite() && *v > 0.0);
        if self.rate_needs_reopen() {
            self.close_source();
        }
    }

    /// The radio's own frequency (no converter).
    pub(super) fn radio_center(&self) -> Hz {
        match (self.source.as_ref(), self.center) {
            (Some(s), _) => s.center_frequency(),
            (None, Some(c)) => self.radio.converter.rf_to_if(c),
            (None, None) => 0.0,
        }
    }

    /// Mirror the block when the converter mirrors the spectrum.
    pub(super) fn unmirror(&self, block: &mut [Complex32]) {
        if self.radio.converter.inverts() {
            for v in block {
                *v = Complex32::new(v.im, v.re);
            }
        }
    }

    /// A note when the radio does not run at the rate asked for.
    pub(super) fn rate_note(&self) -> Option<String> {
        let s = self.source.as_ref()?;
        if !(self.f.rate_follows_mode)(&self.kind) || self.asked_rate <= 0.0 {
            return None;
        }
        let got = s.sample_rate();
        ((got - self.asked_rate).abs() > 0.5).then(|| {
            let rates = s.sample_rates();
            let offer = if rates.is_empty() {
                String::new()
            } else {
                let list: Vec<String> = rates.iter().map(|r| format!("{:.3}", r / 1e6)).collect();
                format!(" (it offers {} Msps)", list.join(", "))
            };
            format!(
                "this radio runs at {:.3} Msps; {:.3} Msps were asked for{offer}",
                got / 1e6,
                self.asked_rate / 1e6
            )
        })
    }

    /// The radio fields of the snapshot.
    pub(super) fn radio_snapshot(&self, snap: &mut Snapshot) {
        snap.radio = self.radio.clone();
        snap.gain = self.gain;
        snap.radio_center = self.radio_center();
        snap.rate_request = self.rate_request;
        snap.auto_rate = deps::source_rate(self.mode);
        snap.asked_rate = if self.source.is_some() {
            self.asked_rate
        } else {
            self.wanted_rate()
        };
        if let Some(s) = self.source.as_ref() {
            snap.rates = s.sample_rates();
            snap.source_notes = s.notes();
        }
        snap.rate_note = self.rate_note();
    }
}
