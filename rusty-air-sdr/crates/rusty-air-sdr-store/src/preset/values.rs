// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

impl PValue {
    pub fn kind(&self) -> Kind {
        match self {
            PValue::Num(_) => Kind::Num,
            PValue::Flag(_) => Kind::Flag,
            PValue::Text(_) => Kind::Text,
        }
    }
    pub(super) fn to_json(&self) -> Value {
        match self {
            PValue::Num(n) => serde_json::Number::from_f64(*n)
                .map(Value::Number)
                .unwrap_or(Value::Null),
            PValue::Flag(b) => Value::Bool(*b),
            PValue::Text(t) => Value::String(t.clone()),
        }
    }
    pub(super) fn from_json(v: &Value) -> Option<PValue> {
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
    j.insert("format".into(), "rusty-air-sdr-preset".into());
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
    // "onair-preset": the C++ OnAir SDR and this app before the rename
    if !matches!(o.get("format").and_then(Value::as_str), Some("rusty-air-sdr-preset" | "onair-preset")) {
        return Err("not a RustyAirSDR preset file".into());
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
