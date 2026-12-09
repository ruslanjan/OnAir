// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn json_rows(json: &str) -> Vec<serde_json::Map<String, serde_json::Value>> {
    match serde_json::from_str::<serde_json::Value>(json) {
        Ok(serde_json::Value::Array(a)) => a
            .into_iter()
            .filter_map(|v| match v {
                serde_json::Value::Object(o) => Some(o),
                _ => None,
            })
            .collect(),
        _ => Vec::new(),
    }
}

fn jget(o: &serde_json::Map<String, serde_json::Value>, k: &str) -> String {
    match o.get(k) {
        Some(serde_json::Value::String(s)) => s.clone(),
        Some(serde_json::Value::Number(n)) => n.to_string(),
        Some(serde_json::Value::Bool(b)) => b.to_string(),
        _ => String::new(),
    }
}

fn phone(m: String) -> String {
    if m == "USB" || m == "LSB" {
        "SSB".into()
    } else {
        m
    }
}

/// POTA activator spots (a JSON array).
pub fn parse_pota_spots(json: &str) -> Vec<ExtSpot> {
    let mut v = Vec::new();
    for o in json_rows(json) {
        let call = jget(&o, "activator").trim().to_ascii_uppercase();
        let Some(khz) = number(jget(&o, "frequency").trim()).filter(|k| *k > 0.0) else {
            continue;
        };
        if !call_like(&call) {
            continue;
        }
        let mut ref_name = jget(&o, "name");
        if ref_name.is_empty() {
            ref_name = jget(&o, "parkName");
        }
        let mut grid = jget(&o, "grid6");
        if !grid_like(&grid) {
            grid = jget(&o, "grid4");
        }
        if !grid_like(&grid) {
            grid.clear();
        }
        v.push(ExtSpot {
            src: SpotSrc::Pota,
            call,
            freq_hz: khz * 1e3,
            mode: phone(jget(&o, "mode").trim().to_ascii_uppercase()),
            reference: jget(&o, "reference").trim().to_ascii_uppercase(),
            ref_name,
            spotter: jget(&o, "spotter").trim().to_ascii_uppercase(),
            comment: jget(&o, "comments"),
            utc: iso_utc(&jget(&o, "spotTime")),
            grid,
            ..ExtSpot::default()
        });
    }
    v
}

/// SOTA spots (a JSON array).
pub fn parse_sota_spots(json: &str) -> Vec<ExtSpot> {
    let mut v = Vec::new();
    for o in json_rows(json) {
        let call = jget(&o, "activatorCallsign").trim().to_ascii_uppercase();
        let Some(mhz) = number(jget(&o, "frequency").trim()).filter(|k| *k > 0.0) else {
            continue;
        };
        if !call_like(&call) {
            continue;
        }
        let a = jget(&o, "associationCode").trim().to_owned();
        let c = jget(&o, "summitCode").trim().to_owned();
        let reference = if a.is_empty() { c } else { format!("{a}/{c}") }.to_ascii_uppercase();
        v.push(ExtSpot {
            src: SpotSrc::Sota,
            call,
            freq_hz: mhz * 1e6,
            mode: phone(jget(&o, "mode").trim().to_ascii_uppercase()),
            reference,
            ref_name: jget(&o, "summitDetails"),
            spotter: jget(&o, "callsign").trim().to_ascii_uppercase(),
            comment: jget(&o, "comments"),
            utc: iso_utc(&jget(&o, "timeStamp")),
            ..ExtSpot::default()
        });
    }
    v
}

/// The attributes of each `<name ...>` element (a small XML reader for flat reports).
pub(crate) fn xml_elements(xml: &str, name: &str) -> Vec<Vec<(String, String)>> {
    let mut out = Vec::new();
    let mut rest = xml;
    let open = format!("<{name}");
    while let Some(p) = rest.find(&open) {
        let after = &rest[p + open.len()..];
        if !after.starts_with(|c: char| c.is_whitespace() || c == '/' || c == '>') {
            rest = after;
            continue;
        }
        let end = after.find('>').unwrap_or(after.len());
        let body = &after[..end];
        let mut attrs = Vec::new();
        let mut b = body;
        while let Some(eq) = b.find('=') {
            let key = b[..eq].trim().trim_start_matches('/').trim().to_owned();
            let v = b[eq + 1..].trim_start();
            let Some(q) = v.chars().next().filter(|c| *c == '"' || *c == '\'') else {
                break;
            };
            let Some(close) = v[1..].find(q) else { break };
            let val = v[1..1 + close]
                .replace("&quot;", "\"")
                .replace("&apos;", "'")
                .replace("&lt;", "<")
                .replace("&gt;", ">")
                .replace("&amp;", "&");
            attrs.push((key.rsplit(':').next().unwrap_or("").to_owned(), val));
            b = &v[1 + close + 1..];
        }
        out.push(attrs);
        rest = &after[end.min(after.len())..];
    }
    out
}

/// PSK Reporter reception reports (XML), newest first.
pub fn parse_psk_reporter_xml(xml: &str) -> Vec<ExtSpot> {
    let mut v = Vec::new();
    for attrs in xml_elements(xml, "receptionReport") {
        let a = |k: &str| {
            attrs
                .iter()
                .find(|(n, _)| n == k)
                .map(|(_, v)| v.clone())
                .unwrap_or_default()
        };
        let call = a("senderCallsign").to_ascii_uppercase();
        let spotter = a("receiverCallsign").to_ascii_uppercase();
        let Some(f) = number(&a("frequency")).filter(|f| *f > 0.0) else {
            continue;
        };
        if call.is_empty() || spotter.is_empty() {
            continue;
        }
        v.push(ExtSpot {
            src: SpotSrc::PskReporter,
            call,
            spotter,
            freq_hz: f,
            utc: number(&a("flowStartSeconds")).unwrap_or(0.0),
            snr: number(&a("sNR")).map_or(-99, |s| s.round() as i32),
            mode: a("mode").to_ascii_uppercase(),
            grid: a("senderLocator"),
            spotter_grid: a("receiverLocator"),
            ..ExtSpot::default()
        });
    }
    v.sort_by(|a, b| b.utc.total_cmp(&a.utc));
    v
}

/// The transmit frequency that a text asks for: "UP", "UP 2", "UP2", "UP
/// 5-10", "DOWN 1", "QSX 14.205" (MHz), "QSX 205" (kHz on the same MHz),
/// "QSX 14205". None when the text asks for no split.
pub fn parse_split(text: &str, dx_hz: f64) -> Option<f64> {
    let up = text.to_ascii_uppercase();
    let w: Vec<&str> = up.split_whitespace().collect();
    let amount = |t: &str| -> Option<f64> {
        match t.find('-') {
            Some(d) if d > 0 => Some((number(&t[..d])? + number(&t[d + 1..])?) / 2.0),
            _ => number(t),
        }
    };
    for i in 0..w.len() {
        let t = w[i];
        if t == "QSX" && i + 1 < w.len() {
            let n = w[i + 1];
            let head = n.split('-').next().unwrap_or("");
            let Some(f) = number(head).filter(|f| *f > 0.0) else {
                continue;
            };
            return Some(if n.contains('.') && f < 1000.0 {
                f * 1e6
            } else if f >= 1000.0 {
                f * 1e3
            } else {
                (dx_hz / 1e6).floor() * 1e6 + f * 1e3
            });
        }
        let mut sign = 0.0;
        let mut rest = "";
        for k in ["UP", "DOWN", "DWN", "DN"] {
            if let Some(r) = t.strip_prefix(k) {
                if !r.is_empty() && !r.as_bytes()[0].is_ascii_digit() {
                    continue;
                }
                rest = r;
                sign = if k == "UP" { 1.0 } else { -1.0 };
                break;
            }
        }
        if sign == 0.0 {
            continue;
        }
        let (mut k, mut dotted) = (1.0, false);
        if !rest.is_empty() {
            let Some(kk) = amount(rest) else { continue };
            k = kk;
            dotted = rest.contains('.');
        } else if let Some(kk) = w.get(i + 1).and_then(|n| amount(n)) {
            k = kk;
            dotted = w[i + 1].contains('.');
        }
        if dotted && k > 1.0 && (k * 1e6 - dx_hz).abs() < 2e5 {
            return Some(k * 1e6);
        }
        if k <= 0.0 || k > 50.0 {
            continue;
        }
        return Some(dx_hz + sign * k * 1e3);
    }
    None
}

impl Default for SpotBook {
    fn default() -> Self {
        SpotBook {
            max_age_sec: 1800.0,
            merge_sec: 600.0,
            v: Vec::new(),
        }
    }
}

impl SpotBook {
    pub fn add(&mut self, s: ExtSpot) {
        if s.call.is_empty() || s.freq_hz.is_nan() || s.freq_hz <= 0.0 {
            return;
        }
        let b = s.band();
        if let Some(i) = self.v.iter().position(|r| {
            r.s.src == s.src
                && r.s.call == s.call
                && r.s.band() == b
                && (r.s.utc - s.utc).abs() <= self.merge_sec
        }) {
            if s.utc >= self.v[i].s.utc {
                let mut r = self.v.remove(i);
                if s.spotter != r.s.spotter {
                    r.spotters += 1;
                }
                r.s = s;
                let at = self
                    .v
                    .iter()
                    .position(|x| x.s.utc <= r.s.utc)
                    .unwrap_or(self.v.len());
                self.v.insert(at, r);
            }
            return;
        }
        let at = self
            .v
            .iter()
            .position(|x| x.s.utc <= s.utc)
            .unwrap_or(self.v.len());
        self.v.insert(at, SpotRow { s, spotters: 1 });
        self.v.truncate(MAX_SPOTS);
    }

    pub fn add_all(&mut self, v: impl IntoIterator<Item = ExtSpot>) {
        for s in v {
            self.add(s);
        }
    }

    pub fn expire(&mut self, now: f64) {
        let max = self.max_age_sec;
        self.v.retain(|r| now - r.s.utc <= max);
    }

    pub fn clear(&mut self) {
        self.v.clear();
    }

    pub fn rows(&self) -> &[SpotRow] {
        &self.v
    }

    /// band "" any, mode "" any; `mask`: [`SpotSrc::bit`] of the shown sources.
    pub fn filter(&self, band: &str, mode: &str, mask: u32) -> Vec<&SpotRow> {
        let m = mode.to_ascii_uppercase();
        self.v
            .iter()
            .filter(|r| mask & r.s.src.bit() != 0)
            .filter(|r| band.is_empty() || r.s.band() == band)
            .filter(|r| m.is_empty() || r.s.mode.to_ascii_uppercase() == m)
            .collect()
    }
}

/// "HH:MM" of a UTC time (for tables).
pub fn hhmm(utc: f64) -> String {
    let (.., h, m, _) = civil(utc);
    format!("{h:02}:{m:02}")
}
