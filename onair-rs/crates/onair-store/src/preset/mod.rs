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

pub const SETTING_SPECS: [SettingSpec; 29] = [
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

/// The spec of a key (also "opt.*").
pub fn find_spec(key: &str) -> Option<&'static SettingSpec> {
    SETTING_SPECS.iter().find(|s| s.key == key).or_else(|| {
        (key.len() > 4 && key.starts_with("opt.") && key.len() <= 64).then_some(&OPT_SPEC)
    })
}

/// A key that could hold a secret: never stored in a preset.
pub fn looks_secret(key: &str) -> bool {
    let k = key.to_lowercase();
    [
        "key",
        "token",
        "password",
        "passwd",
        "secret",
        "apikey",
        "auth",
        "credential",
        "cookie",
        "bearer",
    ]
    .iter()
    .any(|w| k.contains(w))
}

/// A setting value.
#[derive(Debug, Clone, PartialEq)]
pub enum PValue {
    Num(f64),
    Flag(bool),
    Text(String),
}

impl PValue {
    pub fn kind(&self) -> Kind {
        match self {
            PValue::Num(_) => Kind::Num,
            PValue::Flag(_) => Kind::Flag,
            PValue::Text(_) => Kind::Text,
        }
    }
    fn to_json(&self) -> Value {
        match self {
            PValue::Num(n) => serde_json::Number::from_f64(*n)
                .map(Value::Number)
                .unwrap_or(Value::Null),
            PValue::Flag(b) => Value::Bool(*b),
            PValue::Text(t) => Value::String(t.clone()),
        }
    }
    fn from_json(v: &Value) -> Option<PValue> {
        match v {
            Value::Number(n) => n.as_f64().map(PValue::Num),
            Value::Bool(b) => Some(PValue::Flag(*b)),
            Value::String(s) => Some(PValue::Text(s.clone())),
            _ => None,
        }
    }
    /// The value as text (the panel shows it).
    pub fn text(&self) -> String {
        match self {
            PValue::Num(n) => crate::util::num_text(*n, 6),
            PValue::Flag(b) => b.to_string(),
            PValue::Text(t) => t.clone(),
        }
    }
}

/// Ok, or the reason the value is refused.
pub fn validate(key: &str, v: &PValue) -> Result<(), String> {
    let s = find_spec(key).ok_or_else(|| format!("unknown setting '{key}'"))?;
    if looks_secret(key) {
        return Err(format!("'{key}' is not stored in presets"));
    }
    if key.starts_with("opt.") {
        return match v {
            PValue::Num(n) if !n.is_finite() => Err(format!("{key} is not a finite number")),
            PValue::Num(n) if *n < s.lo || *n > s.hi => Err(format!("{key} is out of range")),
            PValue::Text(t) if t.len() > 256 => Err(format!("{key} is too long")),
            _ => Ok(()),
        };
    }
    if v.kind() != s.kind {
        return Err(format!("{key} has the wrong type"));
    }
    match v {
        PValue::Num(n) if !n.is_finite() => Err(format!("{key} is not a finite number")),
        PValue::Num(n) if *n < s.lo || *n > s.hi => Err(format!("{key} is out of range ({n})")),
        PValue::Text(t) if t.len() > 128 => Err(format!("{key} is too long")),
        _ => Ok(()),
    }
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

impl Default for RadioCaps {
    fn default() -> Self {
        RadioCaps {
            min_mhz: 0.0,
            max_mhz: 1e9,
            min_rate: 0.0,
            max_rate: 1e9,
            min_gain_db: 0.0,
            max_gain_db: 100.0,
            has_auto_gain: true,
            has_bias_tee: true,
            antennas: Vec::new(),
        }
    }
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

/// The values of a preset that the radio can take.
pub fn apply_preset(p: &Preset, c: &RadioCaps) -> ApplyResult {
    let mut r = ApplyResult::default();
    for (k, v) in &p.values {
        if let Err(why) = validate(k, v) {
            r.notes.push(why);
            if find_spec(k).is_some() && !looks_secret(k) {
                r.rejected += 1;
            } else {
                r.skipped += 1;
            }
            continue;
        }
        let num = if let PValue::Num(n) = v { *n } else { 0.0 };
        let flag = matches!(v, PValue::Flag(true));
        let skip = match k.as_str() {
            "radio" => continue,
            "freqMhz" if num < c.min_mhz || num > c.max_mhz => {
                Some("frequency is outside this radio's range".to_string())
            }
            "sampleRate" if num < c.min_rate || num > c.max_rate => {
                Some("sample rate is not available on this radio".into())
            }
            "gainDb" if num < c.min_gain_db || num > c.max_gain_db => {
                Some("gain is outside this radio's range".into())
            }
            "autoGain" if flag && !c.has_auto_gain => {
                Some("this radio has no automatic gain".into())
            }
            "biasTee" if flag && !c.has_bias_tee => {
                Some("this radio cannot power the antenna".into())
            }
            "antenna" => match v {
                PValue::Text(t) if !c.antennas.contains(t) => {
                    Some(format!("antenna '{t}' is not on this radio"))
                }
                _ => None,
            },
            _ => None,
        };
        match skip {
            Some(n) => {
                r.notes.push(n);
                r.skipped += 1;
            }
            None => {
                r.apply.insert(k.clone(), v.clone());
            }
        }
    }
    r
}

/// The preset as JSON (`include_location`: also the `loc.*` values).
pub fn to_json(p: &Preset, include_location: bool) -> Value {
    let mut j = Map::new();
    for (k, v) in &p.extra {
        if !looks_secret(k) {
            j.insert(k.clone(), v.clone());
        }
    }
    j.insert("format".into(), "onair-preset".into());
    j.insert("version".into(), p.version.max(SCHEMA_VERSION).into());
    j.insert("name".into(), p.name.clone().into());
    j.insert("mode".into(), p.mode.clone().into());
    let mut vals = Map::new();
    for (k, v) in &p.values {
        if looks_secret(k) || (find_spec(k).is_some_and(|s| s.sensitive) && !include_location) {
            continue;
        }
        vals.insert(k.clone(), v.to_json());
    }
    for (k, v) in &p.extra_values {
        if !looks_secret(k) && !(k.starts_with("loc.") && !include_location) {
            vals.insert(k.clone(), v.clone());
        }
    }
    j.insert("values".into(), Value::Object(vals));
    Value::Object(j)
}

/// Read a preset. Lenient: unknown fields are kept; bad known values are
/// dropped with a note in the second item. Err only when it is not a preset.
pub fn from_json(j: &Value) -> Result<(Preset, String), String> {
    let o = j.as_object().ok_or("not a preset")?;
    if o.get("format").and_then(Value::as_str) != Some("onair-preset") {
        return Err("not an OnAir preset file".into());
    }
    let mut notes = String::new();
    let mut p = Preset {
        version: o.get("version").and_then(Value::as_f64).unwrap_or(1.0) as i64,
        name: o.get("name").and_then(Value::as_str).unwrap_or("").into(),
        mode: o.get("mode").and_then(Value::as_str).unwrap_or("").into(),
        ..Default::default()
    };
    if p.version < 1 {
        return Err("bad version".into());
    }
    if p.name.is_empty() || p.name.len() > 80 {
        return Err("the preset has no usable name".into());
    }
    if p.mode.is_empty() || p.mode.len() > 40 {
        return Err("the preset has no mode".into());
    }
    for (k, v) in o {
        if !matches!(
            k.as_str(),
            "format" | "version" | "name" | "mode" | "values" | "id"
        ) && !looks_secret(k)
        {
            p.extra.insert(k.clone(), v.clone());
        }
    }
    if let Some(Value::Object(vals)) = o.get("values") {
        for (k, jv) in vals {
            if looks_secret(k) {
                notes.push_str(&format!("dropped '{k}'; "));
                continue;
            }
            if find_spec(k).is_none() {
                // a newer version's key: kept, not applied
                p.extra_values.insert(k.clone(), jv.clone());
                continue;
            }
            let Some(v) = PValue::from_json(jv) else {
                notes.push_str(&format!("dropped '{k}' (bad type); "));
                continue;
            };
            if let Err(why) = validate(k, &v) {
                notes.push_str(&format!("dropped: {why}; "));
                continue;
            }
            p.values.insert(k.clone(), v);
        }
    }
    Ok((p, notes))
}

/// The `.onairpreset` file text.
pub fn export_text(p: &Preset, include_location: bool) -> String {
    serde_json::to_string_pretty(&to_json(p, include_location)).unwrap_or_default() + "\n"
}

/// Read a `.onairpreset` file text.
pub fn import_text(text: &str) -> Result<(Preset, String), String> {
    let j: Value =
        serde_json::from_str(text.trim_start_matches('\u{feff}')).map_err(|e| e.to_string())?;
    from_json(&j)
}

/// Keep what the stored copy had that this version does not understand.
pub fn merge_unknown(edited: &mut Preset, stored: &Preset) {
    for (k, v) in &stored.extra {
        edited.extra.entry(k.clone()).or_insert_with(|| v.clone());
    }
    for (k, v) in &stored.extra_values {
        edited
            .extra_values
            .entry(k.clone())
            .or_insert_with(|| v.clone());
    }
    edited.version = edited.version.max(stored.version);
}

/// "<name>.onairpreset" with path characters removed.
pub fn suggested_file_name(p: &Preset) -> String {
    let n: String = p
        .name
        .chars()
        .map(|c| {
            if c.is_alphanumeric() || matches!(c, '-' | '_' | ' ') {
                c
            } else {
                '_'
            }
        })
        .collect();
    format!(
        "{}.onairpreset",
        if n.is_empty() { "preset".into() } else { n }
    )
}

/// The built-in presets (the C++ list, with the Rust mode ids).
pub fn builtin_presets() -> &'static [Preset] {
    use std::sync::OnceLock;
    static V: OnceLock<Vec<Preset>> = OnceLock::new();
    V.get_or_init(|| {
        let n = PValue::Num;
        let f = PValue::Flag;
        let mk = |id: &str, name: &str, mode: &str, vals: Vec<(&str, PValue)>| Preset {
            version: SCHEMA_VERSION,
            id: format!("builtin:{id}"),
            name: name.into(),
            mode: mode.into(),
            builtin: true,
            values: vals.into_iter().map(|(k, v)| (k.to_string(), v)).collect(),
            ..Default::default()
        };
        vec![
            mk(
                "fm-broadcast",
                "FM broadcast",
                "fm",
                vec![
                    ("freqMhz", n(100.0)),
                    ("bandwidthMhz", n(0.2)),
                    ("sampleRate", n(2.4e6)),
                    ("autoGain", f(true)),
                    ("audio.lpHz", n(15000.0)),
                ],
            ),
            mk(
                "airband-am",
                "Airband AM",
                "airband",
                vec![
                    ("freqMhz", n(121.5)),
                    ("bandwidthMhz", n(0.025)),
                    ("sampleRate", n(2.4e6)),
                    ("gainDb", n(35.0)),
                    ("squelchDb", n(-60.0)),
                    ("audio.hpHz", n(300.0)),
                    ("audio.lpHz", n(3500.0)),
                ],
            ),
            mk(
                "marine-fm",
                "Marine VHF channel 16",
                "marine_vhf",
                vec![
                    ("freqMhz", n(156.8)),
                    ("bandwidthMhz", n(0.025)),
                    ("sampleRate", n(2.4e6)),
                    ("gainDb", n(35.0)),
                    ("squelchDb", n(-60.0)),
                ],
            ),
            mk(
                "adsb-1090",
                "ADS-B 1090 MHz",
                "adsb",
                vec![
                    ("freqMhz", n(1090.0)),
                    ("sampleRate", n(2e6)),
                    ("gainDb", n(40.0)),
                ],
            ),
            mk(
                "ham-20m-usb",
                "Ham 20 m SSB (USB)",
                "usb",
                vec![
                    ("freqMhz", n(14.2)),
                    ("bandwidthMhz", n(0.0027)),
                    ("sampleRate", n(2e6)),
                    ("gainDb", n(30.0)),
                    ("audio.hpHz", n(300.0)),
                    ("audio.lpHz", n(2700.0)),
                ],
            ),
            mk(
                "ham-40m-lsb",
                "Ham 40 m SSB (LSB)",
                "lsb",
                vec![
                    ("freqMhz", n(7.1)),
                    ("bandwidthMhz", n(0.0027)),
                    ("sampleRate", n(2e6)),
                    ("gainDb", n(30.0)),
                    ("audio.hpHz", n(300.0)),
                    ("audio.lpHz", n(2700.0)),
                ],
            ),
            mk(
                "noaa-apt",
                "NOAA APT weather satellite",
                "noaa_apt",
                vec![
                    ("freqMhz", n(137.62)),
                    ("bandwidthMhz", n(0.04)),
                    ("sampleRate", n(2.4e6)),
                    ("gainDb", n(40.0)),
                ],
            ),
            mk(
                "dab-5c",
                "DAB 5C",
                "dab",
                vec![
                    ("freqMhz", n(178.352)),
                    ("bandwidthMhz", n(1.536)),
                    ("sampleRate", n(2.048e6)),
                    ("autoGain", f(true)),
                ],
            ),
            mk(
                "dvbt-8mhz",
                "DVB-T 8 MHz UHF",
                "dvb",
                vec![
                    ("freqMhz", n(626.0)),
                    ("bandwidthMhz", n(8.0)),
                    ("sampleRate", n(9.142857e6)),
                    ("gainDb", n(30.0)),
                ],
            ),
        ]
    })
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

impl Store {
    pub fn find(&self, id: &str) -> Option<&Preset> {
        self.user
            .iter()
            .find(|p| p.id == id)
            .or_else(|| builtin_presets().iter().find(|p| p.id == id))
    }

    pub fn is_favourite(&self, id: &str) -> bool {
        self.favourite.iter().any(|f| f == id)
    }

    /// Favourites first, then the user's, then by name.
    pub fn for_mode(&self, mode: &str) -> Vec<&Preset> {
        let mut r: Vec<&Preset> = self
            .user
            .iter()
            .chain(builtin_presets().iter())
            .filter(|p| p.mode == mode)
            .collect();
        r.sort_by(|a, b| {
            self.is_favourite(&b.id)
                .cmp(&self.is_favourite(&a.id))
                .then(a.builtin.cmp(&b.builtin))
                .then(a.name.cmp(&b.name))
        });
        r
    }

    pub fn favourites(&self) -> Vec<&Preset> {
        self.favourite
            .iter()
            .filter_map(|id| self.find(id))
            .collect()
    }

    /// Add with a unique id and a unique name in the mode; returns the id.
    pub fn add(&mut self, mut p: Preset) -> String {
        p.builtin = false;
        p.version = p.version.max(SCHEMA_VERSION);
        if p.name.is_empty() {
            p.name = "Preset".into();
        }
        let base = p.name.clone();
        let mut k = 2;
        while self.for_mode(&p.mode).iter().any(|q| q.name == p.name) {
            p.name = format!("{base} {k}");
            k += 1;
        }
        let mut n = 1;
        while self.find(&format!("user:{n}")).is_some() {
            n += 1;
        }
        p.id = format!("user:{n}");
        let id = p.id.clone();
        self.user.push(p);
        id
    }

    /// Refuses an empty or taken name, and the built-ins.
    pub fn rename(&mut self, id: &str, name: &str) -> bool {
        if name.is_empty() || name.len() > 80 {
            return false;
        }
        let Some(mode) = self
            .user
            .iter()
            .find(|p| p.id == id)
            .map(|p| p.mode.clone())
        else {
            return false;
        };
        if self
            .for_mode(&mode)
            .iter()
            .any(|q| q.id != id && q.name == name)
        {
            return false;
        }
        if let Some(p) = self.user.iter_mut().find(|p| p.id == id) {
            p.name = name.into();
        }
        true
    }

    /// Refuses the built-ins; clears what pointed at it.
    pub fn remove(&mut self, id: &str) -> bool {
        let Some(i) = self.user.iter().position(|p| p.id == id) else {
            return false;
        };
        self.user.remove(i);
        self.recent.retain(|r| r != id);
        self.favourite.retain(|r| r != id);
        self.default_for.retain(|_, v| v != id);
        true
    }

    pub fn set_favourite(&mut self, id: &str, fav: bool) -> bool {
        if self.find(id).is_none() {
            return false;
        }
        self.favourite.retain(|r| r != id);
        if fav {
            self.favourite.push(id.into());
        }
        true
    }

    /// "" clears.
    pub fn set_default(&mut self, mode: &str, id: &str) -> bool {
        if id.is_empty() {
            self.default_for.remove(mode);
            return true;
        }
        match self.find(id) {
            Some(p) if p.mode == mode => {
                self.default_for.insert(mode.into(), id.into());
                true
            }
            _ => false,
        }
    }

    pub fn touch(&mut self, id: &str) {
        if self.find(id).is_none() {
            return;
        }
        self.recent.retain(|r| r != id);
        self.recent.insert(0, id.into());
        self.recent.truncate(MAX_RECENT);
    }

    pub fn to_json(&self) -> Value {
        let mut j = Map::new();
        for (k, v) in &self.extra {
            if !looks_secret(k) {
                j.insert(k.clone(), v.clone());
            }
        }
        j.insert("format".into(), "onair-presets".into());
        j.insert("version".into(), SCHEMA_VERSION.into());
        let arr: Vec<Value> = self
            .user
            .iter()
            .map(|p| {
                // the user's own file keeps the location they chose to save
                let mut e = to_json(p, true);
                if let Value::Object(o) = &mut e {
                    o.insert("id".into(), p.id.clone().into());
                }
                e
            })
            .collect();
        j.insert("presets".into(), Value::Array(arr));
        j.insert("recent".into(), self.recent.clone().into());
        j.insert("favourites".into(), self.favourite.clone().into());
        let def: Map<String, Value> = self
            .default_for
            .iter()
            .map(|(k, v)| (k.clone(), Value::String(v.clone())))
            .collect();
        j.insert("defaults".into(), Value::Object(def));
        Value::Object(j)
    }

    /// Read a store; the second item lists the presets that were skipped.
    pub fn from_json(j: &Value) -> Result<(Store, String), String> {
        let o = j.as_object().ok_or("not a presets file")?;
        if o.get("format").and_then(Value::as_str) != Some("onair-presets") {
            return Err("not a presets file".into());
        }
        let mut s = Store::default();
        let mut notes = String::new();
        for (k, v) in o {
            if !matches!(
                k.as_str(),
                "format" | "version" | "presets" | "recent" | "favourites" | "defaults"
            ) && !looks_secret(k)
            {
                s.extra.insert(k.clone(), v.clone());
            }
        }
        for e in o
            .get("presets")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
        {
            match from_json(e) {
                Ok((mut p, _)) => {
                    p.id = e.get("id").and_then(Value::as_str).unwrap_or("").into();
                    if p.id.is_empty() || s.find(&p.id).is_some() {
                        let mut n = 1000 + s.user.len();
                        while s.find(&format!("user:{n}")).is_some() {
                            n += 1;
                        }
                        p.id = format!("user:{n}");
                    }
                    s.user.push(p);
                }
                Err(e2) => notes.push_str(&format!("skipped a preset: {e2}; ")),
            }
        }
        let ids = |key: &str, s: &Store| -> Vec<String> {
            o.get(key)
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter_map(Value::as_str)
                .filter(|id| s.find(id).is_some())
                .map(String::from)
                .collect()
        };
        s.recent = ids("recent", &s);
        s.recent.truncate(MAX_RECENT);
        s.favourite = ids("favourites", &s);
        if let Some(Value::Object(d)) = o.get("defaults") {
            for (m, v) in d {
                if let Some(id) = v.as_str()
                    && s.find(id).is_some_and(|p| &p.mode == m)
                {
                    s.default_for.insert(m.clone(), id.into());
                }
            }
        }
        Ok((s, notes))
    }

    pub fn to_text(&self) -> String {
        serde_json::to_string_pretty(&self.to_json()).unwrap_or_default() + "\n"
    }

    /// Save atomically (`<data>/presets.json`).
    pub fn save(&self, path: &Path) -> std::io::Result<()> {
        crate::util::write_atomic(path, self.to_text().as_bytes())
    }

    /// A missing file is an empty store.
    pub fn load(path: &Path) -> Result<(Store, String), String> {
        match std::fs::read(path) {
            Err(_) => Ok((Store::default(), String::new())),
            Ok(b) => {
                let v: Value = serde_json::from_slice(&b).map_err(|e| e.to_string())?;
                Store::from_json(&v)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validation() {
        assert!(validate("freqMhz", &PValue::Num(100.0)).is_ok());
        assert!(validate("freqMhz", &PValue::Num(0.0)).is_err());
        assert!(validate("freqMhz", &PValue::Flag(true)).is_err());
        assert!(validate("freqMhz", &PValue::Num(f64::NAN)).is_err());
        assert!(validate("opt.width", &PValue::Text("x".into())).is_ok());
        assert!(validate("opt.apiKey", &PValue::Text("x".into())).is_err());
        assert!(validate("nonsense", &PValue::Num(1.0)).is_err());
        for p in builtin_presets() {
            for (k, v) in &p.values {
                assert!(validate(k, v).is_ok(), "{} {k}", p.id);
            }
        }
    }

    #[test]
    fn file_round_trip_keeps_unknown_and_hides_location() {
        let text = r#"{"format":"onair-preset","version":3,"name":"Mine","mode":"fm",
            "future":{"a":1},"apiToken":"s3cret",
            "values":{"freqMhz":99.5,"gainDb":500,"autoGain":true,"loc.lat":54.6,
                      "newSetting":"x","password":"p","opt.deemph":75,"antenna":5}}"#;
        let (p, notes) = import_text(text).unwrap();
        assert_eq!(p.version, 3);
        assert_eq!(p.values.len(), 4, "{:?}", p.values);
        assert!(
            notes.contains("gainDb") && notes.contains("password") && notes.contains("antenna")
        );
        assert!(p.extra.contains_key("future") && !p.extra.contains_key("apiToken"));
        assert!(p.extra_values.contains_key("newSetting"));
        let out = export_text(&p, false);
        assert!(out.contains("newSetting") && out.contains("future"));
        assert!(!out.contains("loc.lat") && !out.contains("s3cret"));
        assert!(export_text(&p, true).contains("loc.lat"));
        let (back, _) = import_text(&export_text(&p, true)).unwrap();
        assert_eq!(back, p);
        assert!(import_text("{\"format\":\"x\"}").is_err());
        assert!(
            import_text("{\"format\":\"onair-preset\",\"name\":\"\",\"mode\":\"fm\"}").is_err()
        );
        assert!(import_text("[").is_err());
        assert_eq!(suggested_file_name(&p), "Mine.onairpreset");
    }

    #[test]
    fn apply_against_radio() {
        let p = builtin_presets()
            .iter()
            .find(|p| p.id == "builtin:adsb-1090")
            .unwrap();
        let caps = RadioCaps {
            max_mhz: 1000.0,
            ..Default::default()
        };
        let r = apply_preset(p, &caps);
        assert!(!r.apply.contains_key("freqMhz"));
        assert_eq!(r.skipped, 1);
        assert!(r.apply.contains_key("gainDb"));
        let mut q = p.clone();
        q.values
            .insert("antenna".into(), PValue::Text("RX2".into()));
        q.values.insert("gainDb".into(), PValue::Num(999.0));
        let r = apply_preset(&q, &RadioCaps::default());
        assert_eq!((r.rejected, r.skipped), (1, 1));
    }

    #[test]
    fn store_model_and_file() {
        let mut s = Store::default();
        let p = Preset {
            name: "FM broadcast".into(),
            mode: "fm".into(),
            values: [("freqMhz".to_string(), PValue::Num(99.0))].into(),
            ..Default::default()
        };
        let id = s.add(p.clone());
        assert_eq!(id, "user:1");
        assert_eq!(s.user[0].name, "FM broadcast 2"); // the built-in has the name
        let id2 = s.add(p);
        assert_eq!(s.find(&id2).unwrap().name, "FM broadcast 3");
        assert!(!s.rename(&id2, "FM broadcast 2"));
        assert!(s.rename(&id2, "Local"));
        assert!(s.set_favourite(&id2, true));
        assert_eq!(s.for_mode("fm")[0].id, id2);
        assert!(s.set_default("fm", "builtin:fm-broadcast"));
        assert!(!s.set_default("adsb", "builtin:fm-broadcast"));
        s.touch(&id);
        s.touch(&id2);
        assert_eq!(s.recent, [id2.clone(), id.clone()]);
        let d = crate::util::TempDir::new("preset");
        let path = d.path().join("presets.json");
        s.save(&path).unwrap();
        let (t, notes) = Store::load(&path).unwrap();
        assert!(notes.is_empty());
        assert_eq!(t.user, s.user);
        assert_eq!(t.recent, s.recent);
        assert_eq!(t.default_for, s.default_for);
        assert!(s.remove(&id2));
        assert!(!s.remove("builtin:fm-broadcast"));
        assert!(s.favourite.is_empty() && s.recent == [id]);
        assert!(
            Store::load(&d.path().join("none.json"))
                .unwrap()
                .0
                .user
                .is_empty()
        );
    }
}
