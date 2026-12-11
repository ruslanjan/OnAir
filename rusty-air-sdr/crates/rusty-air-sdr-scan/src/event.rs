// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The normalised event that the automations, the watchlists and the
//! triggers look at (C++ `automation/event.h`): a type, the time, the mode,
//! the frequency and named fields. [`Event::from_decode`] makes one from an
//! engine decode.

use crate::util::unix_of;
use rusty_air_sdr_core::Decode;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Longer text is cut when it goes into an event.
pub const MAX_FIELD_TEXT: usize = 2000;

/// A field value.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Value {
    #[default]
    Null,
    Num(f64),
    Str(String),
    Bool(bool),
}

impl Value {
    pub fn is_null(&self) -> bool {
        matches!(self, Value::Null)
    }
    pub fn truthy(&self) -> bool {
        match self {
            Value::Bool(b) => *b,
            Value::Num(n) => *n != 0.0,
            Value::Str(s) => !s.is_empty(),
            Value::Null => false,
        }
    }
    /// For templates and text functions: whole numbers without decimals.
    pub fn text(&self) -> String {
        match self {
            Value::Num(n) => {
                if !n.is_finite() {
                    "nan".into()
                } else if n.abs() < 1e15 && *n == n.floor() {
                    format!("{n:.0}")
                } else {
                    let s = format!("{n:.6e}");
                    // %.6g: short form for ordinary magnitudes
                    if (1e-4..1e15).contains(&n.abs()) {
                        let t = format!("{n:.6}");
                        t.trim_end_matches('0').trim_end_matches('.').to_owned()
                    } else {
                        s
                    }
                }
            }
            Value::Str(s) => s.clone(),
            Value::Bool(b) => if *b { "true" } else { "false" }.into(),
            Value::Null => String::new(),
        }
    }
    /// A number from a number or a numeric text.
    pub fn num(&self) -> Option<f64> {
        match self {
            Value::Num(n) => Some(*n),
            Value::Str(s) => num_from_text(s),
            _ => None,
        }
    }
}

pub fn num_from_text(s: &str) -> Option<f64> {
    let t = s.trim();
    if t.is_empty() || t != s {
        return None;
    }
    t.parse::<f64>().ok().filter(|v| v.is_finite())
}

/// One event.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct Event {
    /// "adsb.decode", "signal.new", ...
    #[serde(rename = "type")]
    pub kind: String,
    /// Unix seconds.
    pub time: f64,
    pub mode: String,
    /// The receiver frequency, Hz (0: not known).
    pub freq_hz: f64,
    pub fields: BTreeMap<String, Value>,
}

impl Event {
    pub fn new(kind: &str) -> Event {
        Event {
            kind: kind.to_owned(),
            ..Event::default()
        }
    }
    pub fn at(mut self, time: f64, mode: &str, freq_hz: f64) -> Event {
        self.time = time;
        self.mode = mode.to_owned();
        self.freq_hz = freq_hz;
        self
    }
    pub fn num(mut self, k: &str, v: f64) -> Event {
        self.fields.insert(k.to_owned(), Value::Num(v));
        self
    }
    pub fn str(mut self, k: &str, v: &str) -> Event {
        self.fields.insert(
            k.to_owned(),
            Value::Str(crate::util::cut(v, MAX_FIELD_TEXT).to_owned()),
        );
        self
    }
    pub fn flag(mut self, k: &str, v: bool) -> Event {
        self.fields.insert(k.to_owned(), Value::Bool(v));
        self
    }

    /// An event from a decode: type `<mode>.decode`, the decode's fields
    /// (numbers where the text is a number), `summary`, and `lat` / `lon`
    /// from the position. Field names are made lower case with `_` for
    /// spaces, so a condition can name them.
    pub fn from_decode(d: &Decode, freq_hz: f64) -> Event {
        let mode = d.mode.as_str();
        let mut e = Event::new(&format!("{mode}.decode")).at(unix_of(d.time), mode, freq_hz);
        e = e.str("summary", &d.summary);
        for (k, v) in d.fields.iter().take(200) {
            let key = field_key(k);
            if key.is_empty() {
                continue;
            }
            let val = match num_from_text(v) {
                // ids such as "0042" or hex stay text
                Some(n) if !(v.len() > 1 && v.starts_with('0') && !v.starts_with("0.")) => {
                    Value::Num(n)
                }
                _ => Value::Str(crate::util::cut(v, MAX_FIELD_TEXT).to_owned()),
            };
            e.fields.insert(key, val);
        }
        if let Some((lat, lon)) = d.position {
            e = e.num("lat", lat).num("lon", lon);
        }
        e
    }

    /// A field by name; also `type`, `mode`, `freq`, `freq_mhz`, `time`.
    pub fn get(&self, k: &str) -> Value {
        match k {
            "type" => Value::Str(self.kind.clone()),
            "mode" => Value::Str(self.mode.clone()),
            "freq" if self.freq_hz != 0.0 => Value::Num(self.freq_hz),
            "freq_mhz" if self.freq_hz != 0.0 => Value::Num(self.freq_hz / 1e6),
            "freq" | "freq_mhz" => Value::Null,
            "time" => Value::Num(self.time),
            _ => self.fields.get(k).cloned().unwrap_or_default(),
        }
    }

    /// The family of the type: "adsb" of "adsb.decode".
    pub fn family(&self) -> &str {
        self.kind.split('.').next().unwrap_or("")
    }

    /// A few words: the summary, else the type.
    pub fn summary(&self) -> String {
        match self.fields.get("summary") {
            Some(Value::Str(s)) if !s.is_empty() => crate::util::cut(s, 120).to_owned(),
            _ => self.kind.clone(),
        }
    }
}

/// "Flight Level" -> "flight_level".
pub fn field_key(k: &str) -> String {
    let s: String = k
        .trim()
        .chars()
        .map(|c| {
            if c.is_alphanumeric() || c == '_' || c == '.' {
                c.to_ascii_lowercase()
            } else {
                '_'
            }
        })
        .collect();
    crate::util::cut(&s, 64).to_owned()
}

/// True when the trigger ("adsb.decode", "adsb.*", "*") covers the type.
pub fn trigger_matches(trigger: &str, kind: &str) -> bool {
    let t = trigger.trim();
    if t.is_empty() || t == "*" {
        return true;
    }
    if let Some(fam) = t.strip_suffix(".*") {
        return kind.split('.').next() == Some(fam);
    }
    t.eq_ignore_ascii_case(kind)
}

#[cfg(test)]
mod tests {
    use super::*;
    use rusty_air_sdr_core::ModeId;

    #[test]
    fn from_decode() {
        let d = Decode::new(ModeId("adsb"), "DLH4AB FL350")
            .field("Hex", "3c6444")
            .field("Altitude ft", "35000")
            .field("Squawk", "0420")
            .at(54.6, 25.3);
        let e = Event::from_decode(&d, 1090e6);
        assert_eq!(e.kind, "adsb.decode");
        assert_eq!(e.get("altitude_ft"), Value::Num(35000.0));
        assert_eq!(e.get("squawk"), Value::Str("0420".into()));
        assert_eq!(e.get("hex"), Value::Str("3c6444".into()));
        assert_eq!(e.get("lat"), Value::Num(54.6));
        assert_eq!(e.get("freq_mhz"), Value::Num(1090.0));
        assert_eq!(e.get("nothing"), Value::Null);
        assert_eq!(e.family(), "adsb");
        assert_eq!(e.summary(), "DLH4AB FL350");
    }

    #[test]
    fn values_and_triggers() {
        assert_eq!(Value::Num(3.0).text(), "3");
        assert_eq!(Value::Num(3.25).text(), "3.25");
        assert_eq!(Value::Bool(true).text(), "true");
        assert!(!Value::Str(String::new()).truthy());
        assert!(trigger_matches("adsb.*", "adsb.decode"));
        assert!(!trigger_matches("adsb.*", "ais.decode"));
        assert!(trigger_matches("*", "x"));
        assert!(trigger_matches("AIS.decode", "ais.decode"));
        assert_eq!(num_from_text(" 1"), None);
    }
}
