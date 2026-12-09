// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The saved part of the Radio settings and the Tuner section of the left
//! panel: the radio settings, the sample rate chosen per mode and the
//! second mode. `OnAirApp::sync` sends them to the engine.

use onair_core::{Hz, ModeId, RadioSettings};
use onair_engine::SecondSpec;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Part of the captured band that a second channel must be in (as the
/// engine checks it).
pub const SECOND_FIT: f64 = 0.45;

#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct RadioSaved {
    pub radio: RadioSettings,
    /// Mode id -> the sample rate chosen for it (absent: Auto).
    pub rates: BTreeMap<String, f64>,
    pub second: SecondSaved,
}

/// The second mode of the Tuner section.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct SecondSaved {
    /// It runs ("Run"); "Off" keeps the mode and the frequency.
    pub on: bool,
    /// Mode id (empty: none chosen).
    pub mode: String,
    /// The antenna frequency, MHz.
    pub mhz: f64,
    /// Play its sound in place of the sound of the first mode.
    pub audio: bool,
}

impl SecondSaved {
    /// The chosen mode, when the registry has it.
    pub fn mode_id(&self) -> Option<ModeId> {
        onair_modes::registry::lookup(&self.mode).map(|d| d.info.id)
    }

    /// What the engine gets (None: off).
    pub fn spec(&self) -> Option<SecondSpec> {
        let mode = self.mode_id()?;
        (self.on && self.mhz.is_finite() && self.mhz > 0.0).then_some(SecondSpec { mode, freq: self.mhz * 1e6, audio: self.audio })
    }
}

impl RadioSaved {
    /// The rate chosen for a mode (None: Auto).
    pub fn rate_for(&self, mode: ModeId) -> Option<f64> {
        self.rates.get(mode.0).copied().filter(|r| r.is_finite() && *r >= 1.0)
    }

    pub fn set_rate(&mut self, mode: ModeId, rate: Option<f64>) {
        match rate {
            Some(r) if r.is_finite() && r >= 1.0 => {
                self.rates.insert(mode.0.to_owned(), r);
            }
            _ => {
                self.rates.remove(mode.0);
            }
        }
    }

    /// Repair values of a hand-edited settings file.
    pub fn sanitized(mut self) -> Self {
        let r = &mut self.radio;
        r.decimation = r.decimation();
        r.dbm_offset_db = r.dbm_offset();
        if !r.converter.lo_hz.is_finite() || r.converter.lo_hz < 0.0 {
            r.converter.lo_hz = 0.0;
        }
        if !r.converter.ppm.is_finite() {
            r.converter.ppm = 0.0;
        }
        r.converter.ppm = r.converter.ppm.clamp(-1000.0, 1000.0);
        self.rates.retain(|_, v| v.is_finite() && *v >= 1.0 && *v <= 1e9);
        if !self.second.mhz.is_finite() || self.second.mhz < 0.0 {
            self.second.mhz = 0.0;
        }
        if self.second.mode_id().is_none() {
            self.second.on = false;
        }
        self
    }

    /// The radio settings that differ from the defaults (for the title
    /// "Radio settings (2 changed)").
    pub fn changed(&self, ppm: f64) -> usize {
        let (r, d) = (&self.radio, RadioSettings::default());
        [
            ppm != 0.0,
            r.direct_sampling != d.direct_sampling,
            r.rtl_agc != d.rtl_agc,
            r.offset_tuning != d.offset_tuning,
            r.treat_as_v4 != d.treat_as_v4,
            r.treat_as_dxpatrol != d.treat_as_dxpatrol,
            r.converter.active(),
            r.decimation() != 1,
            r.dbm_offset() != 0.0,
        ]
        .iter()
        .filter(|c| **c)
        .count()
    }
}

/// "2 Msps", "2.4 Msps", "250 ksps" (as the C++ app writes a rate).
pub fn msps_text(rate: f64) -> String {
    let trim = |v: f64| {
        let t = format!("{v:.3}");
        t.trim_end_matches('0').trim_end_matches('.').to_owned()
    };
    if !rate.is_finite() || rate <= 0.0 {
        "--".to_owned()
    } else if rate >= 1e6 {
        format!("{} Msps", trim(rate / 1e6))
    } else {
        format!("{} ksps", trim(rate / 1e3))
    }
}

/// Why a second channel at `freq` does not fit in the captured band (None:
/// it fits).
pub fn second_fit(center: Hz, rate: f64, freq: Hz) -> Result<String, String> {
    let d = freq - center;
    if rate <= 0.0 {
        return Err("The capture rate is not known yet.".to_owned());
    }
    if d.abs() <= SECOND_FIT * rate {
        Ok(format!("Fits: {:.3} MHz from the centre of the {} capture", d / 1e6, msps_text(rate)))
    } else {
        Err(format!("Does not fit: {:.3} MHz from the centre; the {} capture reaches {:.3} MHz", d / 1e6, msps_text(rate), SECOND_FIT * rate / 1e6))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rates_second_and_texts() {
        assert_eq!(msps_text(2e6), "2 Msps");
        assert_eq!(msps_text(2.4e6), "2.4 Msps");
        assert_eq!(msps_text(250e3), "250 ksps");
        assert_eq!(msps_text(0.0), "--");
        let mut s = RadioSaved::default();
        assert_eq!(s.changed(0.0), 0);
        s.set_rate(ModeId("fm"), Some(1.2e6));
        assert_eq!(s.rate_for(ModeId("fm")), Some(1.2e6));
        assert_eq!(s.rate_for(ModeId("dmr")), None);
        s.set_rate(ModeId("fm"), None);
        assert!(s.rates.is_empty());
        s.second = SecondSaved { on: true, mode: "dmr".into(), mhz: 446.1, audio: false };
        assert_eq!(s.second.spec().map(|x| (x.mode, x.freq)), Some((ModeId("dmr"), 446.1e6)));
        s.second.mode = "no-such-mode".into();
        assert!(s.second.spec().is_none());
        assert!(!s.clone().sanitized().second.on);
        s.radio.decimation = 3;
        s.radio.dbm_offset_db = f32::NAN;
        s.radio.rtl_agc = true;
        let f = s.sanitized();
        assert_eq!((f.radio.decimation, f.radio.dbm_offset_db), (1, 0.0));
        assert_eq!(f.changed(1.5), 2);
        assert!(second_fit(100e6, 2e6, 100.5e6).is_ok());
        assert!(second_fit(100e6, 2e6, 101.5e6).is_err());
    }
}
