// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Radio settings that the UI shows under "Radio settings" (port of the C++
//! radio setting keys of `source_rtlsdr.cpp`, `converter.h` and
//! `radio_ui.cpp`): direct sampling, the RTL2832U AGC, offset tuning, the
//! model overrides, the frequency converter in front of the radio,
//! decimation in OnAir and the dBm offset.
//!
//! The engine keeps one [`RadioSettings`] (`Command::SetRadioSettings`): the
//! converter, the decimation and the dBm offset are applied by the engine;
//! the others go to the source ([`crate::Source::apply_radio_settings`]).
//! A source ignores what it does not have.

use crate::Hz;
use serde::{Deserialize, Serialize};

/// Direct sampling of an RTL-SDR (HF below 24 MHz without the tuner).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum DirectSampling {
    /// The Q input below 24 MHz (28 MHz on a DXpatrol), except on an
    /// RTL-SDR Blog V4 or an R828D (they upconvert HF themselves).
    #[default]
    Auto,
    /// Never (the tuner only).
    Off,
    /// The I input below 24 MHz (dongles modified for HF).
    I,
    /// The Q input below 24 MHz.
    Q,
}

impl DirectSampling {
    pub const ALL: [DirectSampling; 4] = [
        DirectSampling::Auto,
        DirectSampling::Off,
        DirectSampling::I,
        DirectSampling::Q,
    ];
    pub fn label(self) -> &'static str {
        match self {
            DirectSampling::Auto => "Auto",
            DirectSampling::Off => "Off",
            DirectSampling::I => "I input",
            DirectSampling::Q => "Q input",
        }
    }
}

/// How the converter changes the frequency.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum ConverterMode {
    /// Up-converter: radio = RF + LO.
    #[default]
    Add,
    /// Down-converter with the LO below the signal (LNB): radio = RF - LO.
    Sub,
    /// Down-converter with the LO above the signal: radio = LO - RF (the
    /// spectrum is mirrored).
    HighLo,
}

/// A converter model of the list.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ConverterPreset {
    pub id: &'static str,
    pub name: &'static str,
    pub lo_mhz: f64,
    pub mode: ConverterMode,
    /// The LO correction (ppm) can be set.
    pub has_ppm: bool,
    /// The LO and the mode are typed by the user.
    pub custom: bool,
}

const fn preset(
    id: &'static str,
    name: &'static str,
    lo_mhz: f64,
    mode: ConverterMode,
    has_ppm: bool,
    custom: bool,
) -> ConverterPreset {
    ConverterPreset {
        id,
        name,
        lo_mhz,
        mode,
        has_ppm,
        custom,
    }
}

/// The converter list of the C++ app (`converterPresets`).
pub const CONVERTER_PRESETS: [ConverterPreset; 9] = [
    preset("none", "None", 0.0, ConverterMode::Add, false, false),
    preset(
        "hamitup",
        "Ham It Up / Ham It Up Plus (125 MHz up)",
        125.0,
        ConverterMode::Add,
        true,
        false,
    ),
    preset(
        "hamitdown",
        "Ham It Down (1500 MHz down)",
        1500.0,
        ConverterMode::Sub,
        true,
        false,
    ),
    preset(
        "spyverter",
        "SpyVerter (120 MHz up)",
        120.0,
        ConverterMode::Add,
        false,
        false,
    ),
    preset(
        "qo100",
        "QO-100 LNB (9750 MHz)",
        9750.0,
        ConverterMode::Sub,
        false,
        false,
    ),
    preset(
        "bullseye",
        "Bullseye TCXO LNB (9750 MHz, ppm)",
        9750.0,
        ConverterMode::Sub,
        true,
        false,
    ),
    preset(
        "ku-low",
        "Ku universal LNB, low band (9750 MHz)",
        9750.0,
        ConverterMode::Sub,
        true,
        false,
    ),
    preset(
        "ku-high",
        "Ku universal LNB, high band (10600 MHz)",
        10600.0,
        ConverterMode::Sub,
        true,
        false,
    ),
    preset("custom", "Custom", 0.0, ConverterMode::Add, true, true),
];

/// The frequency converter (up-converter or LNB) in front of the radio.
/// The UI and the engine work with the frequency at the antenna (RF); the
/// radio is tuned to the converter's output (IF).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Converter {
    /// An id of [`CONVERTER_PRESETS`] ("none": no converter).
    pub preset: String,
    /// LO in Hz (used for "custom"; the other presets have their own).
    pub lo_hz: f64,
    /// Used for "custom".
    pub mode: ConverterMode,
    /// LO error: LO used = LO x (1 + ppm / 1e6).
    pub ppm: f64,
    /// Mirror the spectrum (swap I and Q) on top of what the mode does.
    pub invert: bool,
}

impl Default for Converter {
    fn default() -> Self {
        Converter {
            preset: "none".into(),
            lo_hz: 125e6,
            mode: ConverterMode::Add,
            ppm: 0.0,
            invert: false,
        }
    }
}

impl Converter {
    /// A converter of the list (custom: 125 MHz up, as the C++ UI starts it).
    pub fn from_preset(id: &str) -> Converter {
        let mut c = Converter {
            preset: id.to_owned(),
            ..Converter::default()
        };
        if let Some(p) = c.find_preset().filter(|p| !p.custom) {
            c.lo_hz = p.lo_mhz * 1e6;
            c.mode = p.mode;
        }
        c
    }

    pub fn find_preset(&self) -> Option<&'static ConverterPreset> {
        CONVERTER_PRESETS.iter().find(|p| p.id == self.preset)
    }

    /// The LO and the mode in use (from the preset, or typed for "custom").
    fn lo_mode(&self) -> Option<(f64, ConverterMode, f64)> {
        let p = self.find_preset()?;
        if p.id == "none" {
            return None;
        }
        let (lo, mode) = if p.custom {
            (self.lo_hz, self.mode)
        } else {
            (p.lo_mhz * 1e6, p.mode)
        };
        let ppm = if p.has_ppm && self.ppm.is_finite() {
            self.ppm
        } else {
            0.0
        };
        (lo.is_finite() && lo > 0.0).then_some((lo, mode, ppm))
    }

    /// A converter is in use.
    pub fn active(&self) -> bool {
        self.lo_mode().is_some()
    }

    /// The LO with its correction, Hz (0 when none is in use).
    pub fn eff_lo_hz(&self) -> f64 {
        self.lo_mode()
            .map_or(0.0, |(lo, _, ppm)| lo * (1.0 + ppm * 1e-6))
    }

    /// The spectrum comes out mirrored (the engine swaps I and Q).
    pub fn inverts(&self) -> bool {
        match self.lo_mode() {
            Some((_, m, _)) => (m == ConverterMode::HighLo) != self.invert,
            None => false,
        }
    }

    /// The frequency the radio is tuned to for an antenna frequency.
    pub fn rf_to_if(&self, rf: Hz) -> Hz {
        match self.lo_mode() {
            None => rf,
            Some((_, m, _)) => {
                let lo = self.eff_lo_hz();
                match m {
                    ConverterMode::Add => rf + lo,
                    ConverterMode::Sub => rf - lo,
                    ConverterMode::HighLo => lo - rf,
                }
            }
        }
    }

    /// The antenna frequency of a radio frequency.
    pub fn if_to_rf(&self, f: Hz) -> Hz {
        match self.lo_mode() {
            None => f,
            Some((_, m, _)) => {
                let lo = self.eff_lo_hz();
                match m {
                    ConverterMode::Add => f - lo,
                    ConverterMode::Sub => f + lo,
                    ConverterMode::HighLo => lo - f,
                }
            }
        }
    }

    /// The radio frequency would be a real one (above zero).
    pub fn reachable(&self, rf: Hz) -> bool {
        self.rf_to_if(rf) > 0.0
    }
}

/// The radio settings of one radio (saved per radio by the UI, and in
/// presets).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct RadioSettings {
    /// RTL-SDR: HF by direct sampling.
    pub direct_sampling: DirectSampling,
    /// RTL-SDR: the RTL2832U's own digital AGC (mostly for HF with direct
    /// sampling; off by default).
    pub rtl_agc: bool,
    /// RTL-SDR with an E4000 or FC00xx tuner: offset tuning (no DC spike).
    pub offset_tuning: bool,
    /// RTL-SDR: a Blog V4 / V4L that shows another name (no direct
    /// sampling; HF through its upconverter). From the next open.
    pub treat_as_v4: bool,
    /// RTL-SDR: a DXpatrol under a generic name (HF input on the Q branch
    /// below 28 MHz). From the next open.
    pub treat_as_dxpatrol: bool,
    /// Up-converter or LNB in front of the radio (applied by the engine).
    pub converter: Converter,
    /// "Decimate in OnAir": the radio runs this many times faster than the
    /// mode asks (1 = off; 2, 4, 8 or 16) and the engine brings it down.
    pub decimation: u32,
    /// Added to a level in dBFS to give dBm for this radio (the spectrum in
    /// dBm). Only the picture changes.
    pub dbm_offset_db: f32,
}

impl Default for RadioSettings {
    fn default() -> Self {
        RadioSettings {
            direct_sampling: DirectSampling::Auto,
            rtl_agc: false,
            offset_tuning: false,
            treat_as_v4: false,
            treat_as_dxpatrol: false,
            converter: Converter::default(),
            decimation: 1,
            dbm_offset_db: 0.0,
        }
    }
}

impl RadioSettings {
    /// The decimation in use (1, 2, 4, 8 or 16; others give 1).
    pub fn decimation(&self) -> u32 {
        match self.decimation {
            2 | 4 | 8 | 16 => self.decimation,
            _ => 1,
        }
    }

    /// The dBm offset, limited to +-200 dB (NaN gives 0).
    pub fn dbm_offset(&self) -> f32 {
        if self.dbm_offset_db.is_finite() {
            self.dbm_offset_db.clamp(-200.0, 200.0)
        } else {
            0.0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn converter_both_ways() {
        let up = Converter::from_preset("hamitup");
        assert!(up.active() && !up.inverts());
        assert_eq!(up.rf_to_if(7.1e6), 132.1e6);
        assert_eq!(up.if_to_rf(132.1e6), 7.1e6);
        let lnb = Converter::from_preset("qo100");
        assert_eq!(lnb.rf_to_if(10_489.5e6), 739.5e6);
        let mut hi = Converter::from_preset("custom");
        hi.lo_hz = 1000e6;
        hi.mode = ConverterMode::HighLo;
        assert!(hi.inverts());
        assert_eq!(hi.rf_to_if(900e6), 100e6);
        assert_eq!(hi.if_to_rf(100e6), 900e6);
        assert!(!hi.reachable(1100e6));
        hi.invert = true;
        assert!(!hi.inverts());
        let none = Converter::default();
        assert!(!none.active());
        assert_eq!(none.rf_to_if(5.0), 5.0);
        let mut ppm = Converter::from_preset("bullseye");
        ppm.ppm = 10.0;
        assert!((ppm.eff_lo_hz() - 9750e6 * (1.0 + 1e-5)).abs() < 1.0);
        let mut no_ppm = Converter::from_preset("qo100");
        no_ppm.ppm = 10.0;
        assert_eq!(no_ppm.eff_lo_hz(), 9750e6);
    }

    #[test]
    fn decimation_and_offset_limits() {
        let mut r = RadioSettings::default();
        assert_eq!(r.decimation(), 1);
        r.decimation = 8;
        assert_eq!(r.decimation(), 8);
        r.decimation = 3;
        assert_eq!(r.decimation(), 1);
        r.dbm_offset_db = f32::NAN;
        assert_eq!(r.dbm_offset(), 0.0);
        r.dbm_offset_db = 500.0;
        assert_eq!(r.dbm_offset(), 200.0);
    }
}
