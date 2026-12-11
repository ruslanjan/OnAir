// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
        j.insert("format".into(), "rusty-air-sdr-presets".into());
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
        // "onair-presets": the C++ OnAir SDR and this app before the rename
        if !matches!(o.get("format").and_then(Value::as_str), Some("rusty-air-sdr-presets" | "onair-presets")) {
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
