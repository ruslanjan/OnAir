// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Presets: named sets of the settings that matter for one mode (frequency,
//! bandwidth, sample rate, gain, squelch, audio, spectrum, mode options).
//! Port of core/src/presets/preset.cpp: the `.onairpreset` file and the
//! `presets.json` store are the C++ formats.
//!
//! Fields that this version does not know are kept and written back
//! unchanged. Keys that look like a secret (key, token, password ...) are
//! never read or written. The location (`loc.*`) is left out of an export
//! unless the user asks for it.

use serde_json::{Map, Value};
use std::collections::BTreeMap;
use std::path::Path;

pub const SCHEMA_VERSION: i64 = 1;
pub const MAX_RECENT: usize = 8;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Num,
    Flag,
    Text,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Group {
    Tuning,
    Gain,
    Radio,
    Audio,
    Spectrum,
    Option,
    Location,
}

/// One known setting key. "opt.<name>" keys are mode options.
#[derive(Debug, Clone, Copy)]
pub struct SettingSpec {
    pub key: &'static str,
    pub kind: Kind,
    pub lo: f64,
    pub hi: f64,
    pub group: Group,
    /// Left out of exports unless "include location" is ticked.
    pub sensitive: bool,
}

macro_rules! spec {
    ($k:expr, $kind:ident, $lo:expr, $hi:expr, $g:ident, $s:expr) => {
        SettingSpec {
            key: $k,
            kind: Kind::$kind,
            lo: $lo,
            hi: $hi,
            group: Group::$g,
            sensitive: $s,
        }
    };
}

mod radio;
mod store;
mod values;

pub use radio::{put_radio, radio_from};

pub use store::builtin_presets;
pub use values::{
    apply_preset, export_text, find_spec, from_json, import_text, looks_secret, merge_unknown,
    suggested_file_name, to_json, validate,
};

pub const SETTING_SPECS: [SettingSpec; 42] = [
    spec!("freqMhz", Num, 0.001, 1_000_000.0, Tuning, false),
    spec!("bandwidthMhz", Num, 0.0001, 100.0, Tuning, false),
    spec!("sampleRate", Num, 10e3, 1e9, Radio, false),
    spec!("gainDb", Num, -20.0, 120.0, Gain, false),
    spec!("autoGain", Flag, 0.0, 1.0, Gain, false),
    spec!("lnaDb", Num, 0.0, 40.0, Gain, false),
    spec!("vgaDb", Num, 0.0, 62.0, Gain, false),
    spec!("ampOn", Flag, 0.0, 1.0, Gain, false),
    spec!("biasTee", Flag, 0.0, 1.0, Radio, false),
    spec!("antenna", Text, 0.0, 0.0, Radio, false),
    spec!("radio", Text, 0.0, 0.0, Radio, false),
    // the radio settings (rusty_air_sdr_core::RadioSettings, see radio.rs)
    spec!("ppm", Num, -1000.0, 1000.0, Radio, false),
    spec!("radio.ds", Text, 0.0, 0.0, Radio, false),
    spec!("radio.rtlAgc", Flag, 0.0, 1.0, Radio, false),
    spec!("radio.offsetTuning", Flag, 0.0, 1.0, Radio, false),
    spec!("radio.v4", Flag, 0.0, 1.0, Radio, false),
    spec!("radio.dxp", Flag, 0.0, 1.0, Radio, false),
    spec!("radio.conv", Text, 0.0, 0.0, Radio, false),
    spec!("radio.conv.loMhz", Num, 0.0, 1_000_000.0, Radio, false),
    spec!("radio.conv.mode", Text, 0.0, 0.0, Radio, false),
    spec!("radio.conv.ppm", Num, -1000.0, 1000.0, Radio, false),
    spec!("radio.conv.inv", Flag, 0.0, 1.0, Radio, false),
    spec!("radio.decim", Num, 1.0, 16.0, Radio, false),
    spec!("radio.dbmOffset", Num, -200.0, 200.0, Radio, false),
    spec!("squelchDb", Num, -140.0, 20.0, Audio, false),
    spec!("audio.volume", Num, 0.0, 2.0, Audio, false),
    spec!("audio.muted", Flag, 0.0, 1.0, Audio, false),
    spec!("audio.hpHz", Num, 0.0, 20000.0, Audio, false),
    spec!("audio.lpHz", Num, 0.0, 24000.0, Audio, false),
    spec!("audio.sqOpenDb", Num, -140.0, 20.0, Audio, false),
    spec!("audio.sqHystDb", Num, 0.0, 40.0, Audio, false),
    spec!("audio.sqHangMs", Num, 0.0, 10000.0, Audio, false),
    spec!("audio.shiftHz", Num, -1000.0, 1000.0, Audio, false),
    spec!("audio.ctcssHz", Num, 0.0, 300.0, Audio, false),
    spec!("audio.latencyMs", Num, 0.0, 5000.0, Audio, false),
    spec!("spec.refDb", Num, -200.0, 100.0, Spectrum, false),
    spec!("spec.rangeDb", Num, 5.0, 250.0, Spectrum, false),
    spec!("spec.avg", Num, 0.0, 1000.0, Spectrum, false),
    spec!("spec.zoom", Num, 0.0, 1.0, Spectrum, false),
    spec!("spec.fftSize", Num, 64.0, 1_048_576.0, Spectrum, false),
    spec!("loc.lat", Num, -90.0, 90.0, Location, true),
    spec!("loc.lon", Num, -180.0, 180.0, Location, true),
];

const OPT_SPEC: SettingSpec = spec!("opt.", Num, -1e12, 1e12, Option, false);

/// A setting value.
#[derive(Debug, Clone, PartialEq)]
pub enum PValue {
    Num(f64),
    Flag(bool),
    Text(String),
}

/// One preset.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Preset {
    pub version: i64,
    /// Stable in the store; built-ins are "builtin:<name>".
    pub id: String,
    pub name: String,
    /// The mode id it is for.
    pub mode: String,
    pub builtin: bool,
    pub values: BTreeMap<String, PValue>,
    /// Top-level fields this version does not know.
    pub extra: Map<String, Value>,
    /// Setting keys this version does not know.
    pub extra_values: Map<String, Value>,
}

/// What the radio in use can do.
#[derive(Debug, Clone)]
pub struct RadioCaps {
    pub min_mhz: f64,
    pub max_mhz: f64,
    pub min_rate: f64,
    pub max_rate: f64,
    pub min_gain_db: f64,
    pub max_gain_db: f64,
    pub has_auto_gain: bool,
    pub has_bias_tee: bool,
    /// Empty: not selectable.
    pub antennas: Vec<String>,
}

/// What to set, and what was left out and why.
#[derive(Debug, Clone, Default)]
pub struct ApplyResult {
    pub apply: BTreeMap<String, PValue>,
    pub notes: Vec<String>,
    /// Out of range or the wrong type.
    pub rejected: usize,
    /// The radio cannot, or a key this version does not know.
    pub skipped: usize,
}

/// The user's presets, favourites, recents and the default of each mode.
#[derive(Debug, Clone, Default)]
pub struct Store {
    pub user: Vec<Preset>,
    /// Ids, newest first.
    pub recent: Vec<String>,
    /// Mode -> the preset applied when the mode is entered.
    pub default_for: BTreeMap<String, String>,
    pub favourite: Vec<String>,
    pub extra: Map<String, Value>,
}

#[cfg(test)]
mod tests;
