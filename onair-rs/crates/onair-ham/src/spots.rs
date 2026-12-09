// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Spots from outside the station: DX cluster and Reverse Beacon Network
//! lines, POTA and SOTA JSON, PSK Reporter XML, the split that a DX station
//! asks for, the mode guess, and the spot book that merges all sources.
//! This module does not touch the network (see [`crate::cluster`] for the
//! telnet client). Port of `core/src/ham/ham_spots.cpp`.

use crate::adif::civil;
use crate::band::band_name_for;

/// Where a spot came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum SpotSrc {
    Own = 0,
    #[default]
    Cluster = 1,
    Rbn = 2,
    Pota = 3,
    Sota = 4,
    PskReporter = 5,
}

impl SpotSrc {
    pub const ALL: [SpotSrc; 6] = [
        SpotSrc::Own,
        SpotSrc::Cluster,
        SpotSrc::Rbn,
        SpotSrc::Pota,
        SpotSrc::Sota,
        SpotSrc::PskReporter,
    ];
    pub fn name(self) -> &'static str {
        match self {
            SpotSrc::Own => "own",
            SpotSrc::Cluster => "cluster",
            SpotSrc::Rbn => "RBN",
            SpotSrc::Pota => "POTA",
            SpotSrc::Sota => "SOTA",
            SpotSrc::PskReporter => "PSK Reporter",
        }
    }
    pub fn bit(self) -> u32 {
        1 << self as u32
    }
}

/// One spot.
#[derive(Debug, Clone, PartialEq)]
pub struct ExtSpot {
    pub src: SpotSrc,
    /// The station spotted.
    pub call: String,
    /// Who spotted it.
    pub spotter: String,
    pub freq_hz: f64,
    /// "CW", "FT8", "SSB"... ("" when not known).
    pub mode: String,
    pub comment: String,
    /// Unix seconds.
    pub utc: f64,
    /// dB; -99 when not known.
    pub snr: i32,
    pub wpm: i32,
    /// POTA park / SOTA summit and its name.
    pub reference: String,
    pub ref_name: String,
    pub grid: String,
    pub spotter_grid: String,
}

impl Default for ExtSpot {
    fn default() -> Self {
        ExtSpot {
            src: SpotSrc::Cluster,
            call: String::new(),
            spotter: String::new(),
            freq_hz: 0.0,
            mode: String::new(),
            comment: String::new(),
            utc: 0.0,
            snr: -99,
            wpm: 0,
            reference: String::new(),
            ref_name: String::new(),
            grid: String::new(),
            spotter_grid: String::new(),
        }
    }
}

impl ExtSpot {
    pub fn band(&self) -> &'static str {
        band_name_for(self.freq_hz)
    }
}

pub(crate) fn call_like(c: &str) -> bool {
    if c.len() < 3 || c.len() > 16 {
        return false;
    }
    let (mut dig, mut let_) = (false, false);
    for ch in c.bytes() {
        if ch.is_ascii_digit() {
            dig = true;
        } else if ch.is_ascii_uppercase() {
            let_ = true;
        } else if ch != b'/' {
            return false;
        }
    }
    dig && let_
}

fn number(s: &str) -> Option<f64> {
    s.parse::<f64>().ok().filter(|v| v.is_finite())
}

fn grid_like(g: &str) -> bool {
    let u = g.to_ascii_uppercase();
    let b = u.as_bytes();
    if b.len() != 4 && b.len() != 6 {
        return false;
    }
    let ok4 = (b'A'..=b'R').contains(&b[0])
        && (b'A'..=b'R').contains(&b[1])
        && b[2].is_ascii_digit()
        && b[3].is_ascii_digit();
    ok4 && (b.len() == 4 || ((b'A'..=b'X').contains(&b[4]) && (b'A'..=b'X').contains(&b[5])))
}

/// "2026-11-12T10:15:30", "...Z", "2026-11-12 10:15:30.123" -> Unix seconds; 0 when it does not read.
pub fn iso_utc(t: &str) -> f64 {
    let b = t.as_bytes();
    if b.len() < 16 || !t.is_char_boundary(16) {
        return 0.0;
    }
    let n = |a: usize, l: usize| -> Option<i64> {
        let s = t.get(a..a + l)?;
        if s.bytes().all(|c| c.is_ascii_digit()) {
            s.parse().ok()
        } else {
            None
        }
    };
    let (Some(y), Some(mo), Some(d), Some(h), Some(mi)) =
        (n(0, 4), n(5, 2), n(8, 2), n(11, 2), n(14, 2))
    else {
        return 0.0;
    };
    if b[4] != b'-' || b[7] != b'-' || (b[10] != b'T' && b[10] != b' ') || b[13] != b':' {
        return 0.0;
    }
    let mut sec = 0.0;
    if b.len() >= 19 && b[16] == b':' {
        sec = crate::util::atof(&t[17..]);
    }
    if y < 1970
        || !(1..=12).contains(&mo)
        || !(1..=31).contains(&d)
        || h > 23
        || mi > 59
        || !(0.0..61.0).contains(&sec)
    {
        return 0.0;
    }
    let date = format!("{y:04}{mo:02}{d:02}");
    crate::adif::adif_utc(&date, "") + (h * 3600 + mi * 60) as f64 + sec.floor()
}

/// Use of a band-plan segment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SegUse {
    Cw,
    Narrow,
    All,
    Beacon,
    Satellite,
    Fm,
}

/// The IARU band plans, simplified (Region 1; Region 2 for the Americas).
fn segments(region: u8) -> &'static [(f64, f64, SegUse)] {
    use SegUse::*;
    const R1: &[(f64, f64, SegUse)] = &[
        (1.81e6, 1.838e6, Cw),
        (1.838e6, 1.84e6, Narrow),
        (1.84e6, 2.0e6, All),
        (3.5e6, 3.57e6, Cw),
        (3.57e6, 3.6e6, Narrow),
        (3.6e6, 3.8e6, All),
        (5.3515e6, 5.354e6, Cw),
        (5.354e6, 5.366e6, All),
        (5.366e6, 5.3665e6, Narrow),
        (7.0e6, 7.04e6, Cw),
        (7.04e6, 7.05e6, Narrow),
        (7.05e6, 7.2e6, All),
        (10.1e6, 10.13e6, Cw),
        (10.13e6, 10.15e6, Narrow),
        (14.0e6, 14.07e6, Cw),
        (14.07e6, 14.099e6, Narrow),
        (14.099e6, 14.101e6, Beacon),
        (14.101e6, 14.35e6, All),
        (18.068e6, 18.095e6, Cw),
        (18.095e6, 18.109e6, Narrow),
        (18.109e6, 18.111e6, Beacon),
        (18.111e6, 18.168e6, All),
        (21.0e6, 21.07e6, Cw),
        (21.07e6, 21.149e6, Narrow),
        (21.149e6, 21.151e6, Beacon),
        (21.151e6, 21.45e6, All),
        (24.89e6, 24.915e6, Cw),
        (24.915e6, 24.929e6, Narrow),
        (24.929e6, 24.931e6, Beacon),
        (24.931e6, 24.99e6, All),
        (28.0e6, 28.07e6, Cw),
        (28.07e6, 28.19e6, Narrow),
        (28.19e6, 28.225e6, Beacon),
        (28.225e6, 29.3e6, All),
        (29.3e6, 29.51e6, Satellite),
        (29.51e6, 29.7e6, Fm),
        (50.0e6, 50.1e6, Cw),
        (50.1e6, 50.4e6, All),
        (50.4e6, 50.5e6, Beacon),
        (50.5e6, 52.0e6, All),
        (70.0e6, 70.5e6, All),
        (144.0e6, 144.025e6, Satellite),
        (144.025e6, 144.15e6, Narrow),
        (144.15e6, 144.4e6, All),
        (144.4e6, 144.491e6, Beacon),
        (144.491e6, 144.99e6, All),
        (144.99e6, 145.8e6, Fm),
        (145.8e6, 146.0e6, Satellite),
        (430.0e6, 432.0e6, All),
        (432.0e6, 432.025e6, Narrow),
        (432.4e6, 432.49e6, Beacon),
        (432.025e6, 432.6e6, All),
        (432.6e6, 435.0e6, Fm),
        (435.0e6, 438.0e6, Satellite),
        (438.0e6, 440.0e6, Fm),
    ];
    const R2: &[(f64, f64, SegUse)] = &[
        (1.8e6, 1.84e6, Narrow),
        (1.84e6, 2.0e6, All),
        (3.5e6, 3.58e6, Cw),
        (3.58e6, 3.6e6, Narrow),
        (3.6e6, 4.0e6, All),
        (5.3515e6, 5.3665e6, All),
        (7.0e6, 7.04e6, Cw),
        (7.04e6, 7.05e6, Narrow),
        (7.05e6, 7.3e6, All),
        (10.1e6, 10.13e6, Cw),
        (10.13e6, 10.15e6, Narrow),
        (14.0e6, 14.07e6, Cw),
        (14.07e6, 14.099e6, Narrow),
        (14.099e6, 14.101e6, Beacon),
        (14.101e6, 14.35e6, All),
        (18.068e6, 18.095e6, Cw),
        (18.095e6, 18.109e6, Narrow),
        (18.109e6, 18.111e6, Beacon),
        (18.111e6, 18.168e6, All),
        (21.0e6, 21.07e6, Cw),
        (21.07e6, 21.149e6, Narrow),
        (21.149e6, 21.151e6, Beacon),
        (21.151e6, 21.45e6, All),
        (24.89e6, 24.915e6, Cw),
        (24.915e6, 24.929e6, Narrow),
        (24.929e6, 24.931e6, Beacon),
        (24.931e6, 24.99e6, All),
        (28.0e6, 28.07e6, Cw),
        (28.07e6, 28.19e6, Narrow),
        (28.19e6, 28.225e6, Beacon),
        (28.225e6, 29.3e6, All),
        (29.3e6, 29.51e6, Satellite),
        (29.51e6, 29.7e6, Fm),
        (50.0e6, 50.1e6, Cw),
        (50.1e6, 54.0e6, All),
        (144.0e6, 144.1e6, Narrow),
        (144.1e6, 144.275e6, All),
        (144.275e6, 144.3e6, Beacon),
        (144.3e6, 145.8e6, All),
        (145.8e6, 146.0e6, Satellite),
        (146.0e6, 148.0e6, Fm),
        (420.0e6, 432.0e6, All),
        (432.0e6, 432.07e6, Narrow),
        (432.3e6, 432.4e6, Beacon),
        (432.07e6, 435.0e6, All),
        (435.0e6, 438.0e6, Satellite),
        (438.0e6, 450.0e6, Fm),
    ];
    if region == 2 { R2 } else { R1 }
}

/// The band-plan use at a frequency (region 2: the Americas; else region 1).
pub fn segment_at(region: u8, hz: f64) -> Option<SegUse> {
    segments(region)
        .iter()
        .find(|s| hz >= s.0 && hz < s.1)
        .map(|s| s.2)
}

/// The usual FT8 and FT4 dials (MHz) of each band.
pub const FT_DIALS: &[(&str, f64, f64)] = &[
    ("160m", 1.840, 1.840),
    ("80m", 3.573, 3.575),
    ("60m", 5.357, 0.0),
    ("40m", 7.074, 7.0475),
    ("30m", 10.136, 10.140),
    ("20m", 14.074, 14.080),
    ("17m", 18.100, 18.104),
    ("15m", 21.074, 21.140),
    ("12m", 24.915, 24.919),
    ("10m", 28.074, 28.180),
    ("6m", 50.313, 50.318),
    ("2m", 144.174, 144.170),
];

/// The mode that a spot comment names, else a guess from the dials and the band plan; "" for none.
pub fn spot_mode_guess(comment: &str, hz: f64, region: u8) -> String {
    const NAMES: &[&str] = &[
        "FT8", "FT4", "FT2", "JS8", "WSPR", "Q65", "MSK144", "JT65", "JT9", "FST4", "CW", "RTTY",
        "PSK31", "PSK63", "PSK125", "OLIVIA", "SSTV", "FM", "AM", "MFSK", "THOR", "HELL", "DSTAR",
        "DMR", "C4FM", "M17", "FREEDV",
    ];
    for w0 in comment.to_ascii_uppercase().split_whitespace() {
        let w: String = w0.chars().filter(|c| c.is_ascii_alphanumeric()).collect();
        match w.as_str() {
            "USB" | "LSB" | "SSB" => return "SSB".into(),
            "PSK" => return "PSK31".into(),
            "DV" => return "DSTAR".into(),
            _ => {}
        }
        if let Some(n) = NAMES.iter().find(|n| **n == w) {
            return (*n).into();
        }
    }
    for (_, ft8, ft4) in FT_DIALS {
        for (dial, name) in [(ft8, "FT8"), (ft4, "FT4")] {
            let d = dial * 1e6;
            if d > 0.0 && hz >= d && hz <= d + 3000.0 {
                return name.into();
            }
        }
    }
    match segment_at(region, hz) {
        Some(SegUse::Cw) => "CW".into(),
        Some(SegUse::Fm) => "FM".into(),
        Some(SegUse::All) if hz < 30e6 => "SSB".into(),
        _ => String::new(),
    }
}

/// Read a DX cluster or RBN line:
/// `DX de W3LPL:     14025.0  JA1ABC       CW 599 up 2      1234Z FN20`.
/// The time HHMMZ goes on the UTC day of `now_utc` (more than 10 minutes in
/// the future: yesterday). None when the line is not a spot.
pub fn parse_cluster_line(line: &str, now_utc: f64) -> Option<ExtSpot> {
    let line = line.trim();
    if line.len() < 20 || !line.get(..6)?.eq_ignore_ascii_case("DX de ") {
        return None;
    }
    let colon = line[6..].find(':')? + 6;
    let mut s = ExtSpot {
        spotter: line[6..colon].trim().to_ascii_uppercase(),
        ..ExtSpot::default()
    };
    if s.spotter.is_empty() {
        return None;
    }
    let w: Vec<&str> = line[colon + 1..].split_whitespace().collect();
    if w.len() < 2 {
        return None;
    }
    let khz = number(w[0]).filter(|k| (100.0..=1e7).contains(k))?;
    s.freq_hz = khz * 1e3;
    s.call = w[1].to_ascii_uppercase();
    if !call_like(&s.call) {
        return None;
    }
    let ti = (2..w.len()).rev().find(|&i| {
        let t = w[i].as_bytes();
        t.len() == 5 && (t[4] == b'Z' || t[4] == b'z') && t[..4].iter().all(u8::is_ascii_digit)
    });
    s.comment = w[2..ti.unwrap_or(w.len())].join(" ");
    if let Some(ti) = ti {
        if ti + 1 < w.len() && grid_like(w[ti + 1]) {
            s.spotter_grid = w[ti + 1].to_ascii_uppercase();
        }
        let hh: f64 = w[ti][..2].parse().ok()?;
        let mm: f64 = w[ti][2..4].parse().ok()?;
        if hh > 23.0 || mm > 59.0 {
            return None;
        }
        let mut t = (now_utc / 86_400.0).floor() * 86_400.0 + hh * 3600.0 + mm * 60.0;
        if t > now_utc + 600.0 {
            t -= 86_400.0;
        }
        s.utc = t;
    } else {
        s.utc = now_utc;
    }
    if s.spotter.len() > 2 && s.spotter.ends_with("-#") {
        s.src = SpotSrc::Rbn;
        let cw: Vec<String> = s
            .comment
            .to_ascii_uppercase()
            .split_whitespace()
            .map(String::from)
            .collect();
        if let Some(m) = cw.first() {
            s.mode = if m == "PSK" {
                "PSK31".into()
            } else {
                m.clone()
            };
        }
        for i in 1..cw.len() {
            if let Some(v) = number(&cw[i - 1]) {
                if cw[i] == "DB" {
                    s.snr = v.round() as i32;
                }
                if cw[i] == "WPM" {
                    s.wpm = v.round() as i32;
                }
            }
        }
        s.spotter.truncate(s.spotter.len() - 2);
    } else {
        s.src = SpotSrc::Cluster;
        s.mode = spot_mode_guess(&s.comment, s.freq_hz, 0);
    }
    Some(s)
}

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

/// One row of the spot book.
#[derive(Debug, Clone, PartialEq)]
pub struct SpotRow {
    pub s: ExtSpot,
    pub spotters: u32,
}

/// Most rows kept.
pub const MAX_SPOTS: usize = 5000;

/// Every source together, newest first.
#[derive(Debug, Clone)]
pub struct SpotBook {
    pub max_age_sec: f64,
    /// A spot of the same call, band and source within this time replaces the older one.
    pub merge_sec: f64,
    v: Vec<SpotRow>,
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

#[cfg(test)]
mod tests {
    use super::*;

    const DAY: f64 = 1_794_441_600.0;

    #[test]
    fn cluster_lines() {
        let s = parse_cluster_line(
            "DX de W3LPL:     14025.0  JA1ABC       CW 599 up 2                 1234Z FN20\r\n",
            DAY + 12.0 * 3600.0 + 40.0 * 60.0,
        )
        .unwrap();
        assert!(s.src == SpotSrc::Cluster && s.spotter == "W3LPL" && s.call == "JA1ABC");
        assert!((s.freq_hz - 14_025_000.0).abs() < 1e-3);
        assert!(s.mode == "CW" && s.comment == "CW 599 up 2" && s.spotter_grid == "FN20");
        assert_eq!(s.utc, DAY + 12.0 * 3600.0 + 34.0 * 60.0);
        assert_eq!(s.band(), "20m");
        assert!((parse_split(&s.comment, s.freq_hz).unwrap() - 14_027_000.0).abs() < 1e-3);
        let s = parse_cluster_line(
            "DX de DK8NE-#:   14025.0  JA1ABC       CW    12 dB  25 WPM  CQ      1234Z",
            DAY + 13.0 * 3600.0,
        )
        .unwrap();
        assert!(
            s.src == SpotSrc::Rbn
                && s.spotter == "DK8NE"
                && s.snr == 12
                && s.wpm == 25
                && s.mode == "CW"
        );
        let s =
            parse_cluster_line("DX de OH2BH:  7074.5 K1ABC  -12 dB 2355Z", DAY + 300.0).unwrap();
        assert!(s.utc == DAY - 300.0 && s.mode == "FT8");
        assert_eq!(
            parse_cluster_line("DX de G3XYZ: 14200.0 VK2ABC 59 tnx 1000Z", DAY + 39600.0)
                .unwrap()
                .mode,
            "SSB"
        );
        assert_eq!(
            parse_cluster_line(
                "DX de G3XYZ: 14080.0 VK2ABC rtty contest 1000Z",
                DAY + 39600.0
            )
            .unwrap()
            .mode,
            "RTTY"
        );
        for l in [
            "Hello W3LPL, welcome to the cluster",
            "DX de X: abc JA1ABC 1200Z",
            "DX de X: 14025.0 ABC 1200Z",
            "DX de X: 14025.0 JA1ABC CW 2460Z",
            "DX de \u{0101}\u{0101}\u{0101}\u{0101}: 14025.0 JA1ABC CW 2460Z",
        ] {
            assert!(parse_cluster_line(l, DAY).is_none(), "{l}");
        }
        assert_eq!(spot_mode_guess("", 3.530e6, 1), "CW");
        assert_eq!(spot_mode_guess("usb", 3.530e6, 1), "SSB");
        assert_eq!(spot_mode_guess("PSK", 14.070e6, 1), "PSK31");
        assert_eq!(spot_mode_guess("", 145.5e6, 1), "FM");
        assert_eq!(spot_mode_guess("", 14.072e6, 1), "");
    }

    #[test]
    fn times() {
        assert_eq!(iso_utc("2026-11-12T10:15:30"), 1_794_478_530.0);
        assert_eq!(iso_utc("2026-11-12T10:15:30Z"), 1_794_478_530.0);
        assert_eq!(iso_utc("2026-11-12 10:15:30.123"), 1_794_478_530.0);
        assert_eq!(iso_utc("2026-11-12T10:15"), 1_794_478_500.0);
        assert_eq!(iso_utc("2000-01-01T00:00:00"), 946_684_800.0);
        assert_eq!(iso_utc("bad"), 0.0);
        assert_eq!(iso_utc("2026-13-12T10:15:30"), 0.0);
    }

    #[test]
    fn pota_sota_psk() {
        let j = r#"[{"spotId":1,"activator":"K1ABC","frequency":"14062","mode":"CW","reference":"US-0001","parkName":null,
            "spotTime":"2026-11-12T10:15:30","spotter":"W2XYZ","comments":"QRT soon \"tnx\" é","name":"Acadia National Park","grid4":"FN54",
            "grid6":"FN54ab","nested":{"a":[1,2,{"b":"c"}]},"invalid":false},
            {"activator":"","frequency":"7"},
            {"activator":"N0CALL","frequency":"7074.5","mode":"FT8","reference":"US-1234","name":"Park","spotTime":"2026-11-12T10:16:00","grid4":"EN34"}]"#;
        let v = parse_pota_spots(j);
        assert_eq!(v.len(), 2);
        assert!(
            v[0].call == "K1ABC"
                && v[0].reference == "US-0001"
                && v[0].ref_name == "Acadia National Park"
        );
        assert!(
            (v[0].freq_hz - 14_062_000.0).abs() < 1e-3
                && v[0].utc == 1_794_478_530.0
                && v[0].grid == "FN54ab"
        );
        assert_eq!(v[0].comment, "QRT soon \"tnx\" \u{e9}");
        assert!(v[1].call == "N0CALL" && v[1].grid == "EN34");
        assert!(parse_pota_spots("").is_empty() && parse_pota_spots("{\"x\":1}").is_empty());
        assert!(parse_pota_spots("[{\"activator\":\"K1ABC\",").is_empty());

        let j = r#"[{"id":1,"userID":2,"timeStamp":"2026-11-12T09:00:00.123","comments":"cw","callsign":"G4XYZ","associationCode":"W7W",
            "summitCode":"LC-001","activatorCallsign":"n7abc/p","activatorName":"Al","frequency":"14.062","mode":"cw",
            "summitDetails":"Some Peak, 1234m, 8 Points","highlightColor":null}]"#;
        let v = parse_sota_spots(j);
        assert_eq!(v.len(), 1);
        assert!(v[0].call == "N7ABC/P" && v[0].mode == "CW" && v[0].reference == "W7W/LC-001");
        assert!(
            v[0].spotter == "G4XYZ"
                && v[0].utc == DAY + 9.0 * 3600.0
                && v[0].ref_name.starts_with("Some Peak")
        );

        let x = r#"<?xml version="1.0" encoding="UTF-8"?><receptionReports currentSeconds="1794441700">
            <activeReceiver callsign="X1X" locator="AA00"/>
            <receptionReport receiverCallsign="DL1XYZ" receiverLocator="JO62qm" senderCallsign="LY1ABC" senderLocator="KO24" frequency="14075879"
              flowStartSeconds="1794440000" mode="FT8" sNR="-12" />
            <receptionReport receiverCallsign="K1ABC" senderCallsign="LY1ABC" frequency="14075900" flowStartSeconds="1794440100" mode="FT8" sNR="-20"/>
            <receptionReport receiverCallsign="" senderCallsign="LY1ABC" frequency="14075900"/>
            </receptionReports>"#;
        let v = parse_psk_reporter_xml(x);
        assert_eq!(v.len(), 2);
        assert!(v[0].spotter == "K1ABC" && v[0].snr == -20 && v[0].utc == 1_794_440_100.0);
        assert!(v[1].spotter == "DL1XYZ" && v[1].spotter_grid == "JO62qm" && v[1].grid == "KO24");
        assert!(parse_psk_reporter_xml("not xml").is_empty());
        let _ = parse_psk_reporter_xml("<receptionReport a=\"");
    }

    #[test]
    fn splits() {
        let near = |t: &str, dx: f64, want: f64| {
            let got = parse_split(t, dx);
            assert!(got.is_some_and(|g| (g - want).abs() < 1e-3), "{t}: {got:?}");
        };
        near("listening UP 5-10", 14.195e6, 14.2025e6);
        near("QSX 14.205", 14.195e6, 14.205e6);
        near("qsx 205", 14.195e6, 14.205e6);
        near("QSX 14205", 14.195e6, 14.205e6);
        near("dwn 3", 7.010e6, 7.007e6);
        near("UP", 7.010e6, 7.011e6);
        near("pse UP2", 7.010e6, 7.012e6);
        near("UP 14.025", 14.020e6, 14.025e6);
        for t in ["UP0L de UN7XX", "CQ DX", "UPDATE", ""] {
            assert!(parse_split(t, 7.010e6).is_none(), "{t}");
        }
        assert!(parse_split("UP 99", 14.020e6).is_none());
    }

    #[test]
    fn spot_book() {
        let mut b = SpotBook::default();
        let mut s = ExtSpot {
            src: SpotSrc::Cluster,
            call: "JA1ABC".into(),
            freq_hz: 14_025_000.0,
            mode: "CW".into(),
            utc: DAY + 100.0,
            spotter: "A1AA".into(),
            ..ExtSpot::default()
        };
        b.add(s.clone());
        s.utc = DAY + 200.0;
        s.spotter = "B1BB".into();
        s.freq_hz = 14_025_100.0;
        b.add(s.clone());
        assert!(
            b.rows().len() == 1 && b.rows()[0].spotters == 2 && b.rows()[0].s.utc == DAY + 200.0
        );
        s.utc = DAY + 150.0;
        s.spotter = "C1CC".into();
        b.add(s.clone());
        assert!(b.rows().len() == 1 && b.rows()[0].s.utc == DAY + 200.0);
        let mut r = s.clone();
        r.src = SpotSrc::Rbn;
        r.utc = DAY + 250.0;
        b.add(r);
        let mut f = s.clone();
        f.freq_hz = 7_025_000.0;
        f.utc = DAY + 300.0;
        b.add(f);
        let mut p = s.clone();
        p.src = SpotSrc::Pota;
        p.call = "K1ABC".into();
        p.mode = "SSB".into();
        p.freq_hz = 14_250_000.0;
        p.utc = DAY + 50.0;
        b.add(p);
        assert!(
            b.rows().len() == 4
                && b.rows()[0].s.freq_hz == 7_025_000.0
                && b.rows()[3].s.call == "K1ABC"
        );
        assert_eq!(b.filter("20m", "", 0xFF).len(), 3);
        assert_eq!(b.filter("", "CW", SpotSrc::Rbn.bit()).len(), 1);
        assert_eq!(b.filter("", "ssb", 0xFF).len(), 1);
        assert!(b.filter("", "", 0).is_empty());
        let mut bad = s.clone();
        bad.call.clear();
        b.add(bad);
        assert_eq!(b.rows().len(), 4);
        b.expire(DAY + 50.0 + 1801.0);
        assert_eq!(b.rows().len(), 3);
        b.expire(DAY + 300.0 + 1801.0);
        assert!(b.rows().is_empty());
    }
}
