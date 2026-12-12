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
        if let Some(n) = self.narrow_note(got) {
            return Some(n);
        }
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

    /// A note when the mode wants more band than the radio gives (a wideband
    /// mode on an RTL-SDR): the radio runs at the rate it can, and the mode
    /// sees only the middle of its band.
    fn narrow_note(&self, got: f64) -> Option<String> {
        let want = deps::source_rate(self.mode);
        let decim = f64::from(self.radio.decimation().max(1));
        (self.rate_request.is_none() && want > got / decim * 1.05).then(|| {
            format!(
                "{} wants {:.2} Msps; this radio gives {:.2} Msps, so only the middle {:.2} MHz \
                 of its band is received (a wider radio such as a HackRF or Airspy gets all of it)",
                registry::name(self.mode),
                want / 1e6,
                got / 1e6,
                got / decim / 1e6
            )
        })
    }

    /// The kept gain stages to the open radio (after an overall gain).
    pub(super) fn apply_gain_stages(&mut self) {
        if let Some(s) = self.source.as_mut()
            && let Some(e) = apply_gain_stages(s.as_mut(), self.gain, &self.stage_gains)
        {
            self.error = Some(e);
        }
    }

    /// `Command::SetGainStage`: keep one stage and give it to the radio, or
    /// forget it and let the overall gain set that stage again.
    pub(super) fn set_gain_stage(&mut self, key: String, value: Option<f32>) {
        let Some(v) = value else {
            if self.stage_gains.remove(&key).is_some()
                && self.gain.is_some()
                && let Some(s) = self.source.as_mut()
            {
                let r = s.set_gain(self.gain);
                let e = apply_gain_stages(s.as_mut(), self.gain, &self.stage_gains);
                if let Some(e) = r.err().map(|e| format!("gain: {e}")).or(e) {
                    self.error = Some(e);
                }
            }
            return;
        };
        // a radio that has no such stage keeps the value for the one that has
        if let Some(s) = self.source.as_mut()
            && s.gain_stages().iter().any(|g| g.key == key)
            && let Err(e) = s.set_gain_stage(&key, v)
        {
            self.error = Some(format!("gain: {e}"));
        }
        self.stage_gains.insert(key, v);
    }

    /// The radio fields of the snapshot.
    pub(super) fn radio_snapshot(&self, snap: &mut Snapshot) {
        snap.radio = self.radio.clone();
        snap.gain = self.gain;
        snap.gain_stages = self
            .source
            .as_ref()
            .map(|s| s.gain_stages())
            .unwrap_or_default();
        snap.radio_center = self.radio_center();
        snap.rate_request = self.rate_request;
        snap.auto_rate = deps::wanted_rate(&self.kind, self.mode, None, 1);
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

/// Gives the radio the kept stages that it has, when the gain is set by
/// hand (automatic gain rules all stages). Returns the first error.
pub(super) fn apply_gain_stages(
    s: &mut dyn Source,
    gain: Option<f32>,
    kept: &std::collections::BTreeMap<String, f32>,
) -> Option<String> {
    if gain.is_none() || kept.is_empty() {
        return None;
    }
    let mut error = None;
    for st in s.gain_stages() {
        if let Some(&v) = kept.get(&st.key)
            && let Err(e) = s.set_gain_stage(&st.key, v)
        {
            error.get_or_insert(format!("gain: {e}"));
        }
    }
    error
}
