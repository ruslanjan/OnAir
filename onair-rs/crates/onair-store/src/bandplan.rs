// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Band plans: the channel rasters and allocations of a country (TV, FM,
//! DAB, AM, airband, PMR, marine, ham, ISM). Port of
//! core/src/bandplan/bandplan.cpp; the built-in plans are the C++
//! `data/bandplans/builtin.json`, compiled in. Users add their own plans
//! from CSV or JSON files (the C++ formats, docs/band-plans.md). All
//! frequencies are in Hz.

use crate::util::{self, csv_cell};
use serde_json::Value;
use std::path::{Path, PathBuf};
use std::sync::OnceLock;

const TOL_HZ: f64 = 5.0;
const MAX_BANDS: usize = 500;
const MAX_CHANNELS: f64 = 200_000.0;
const MAX_EXPLICIT: usize = 5000;
const MAX_FILE: usize = 4 << 20;

/// The services a band may have.
pub const SERVICES: [&str; 10] = [
    "tv", "fm", "dab", "am", "air", "pmr", "marine", "ham", "ism", "other",
];

#[derive(Debug, Clone, PartialEq, Default)]
pub struct NamedChannel {
    pub label: String,
    pub centre_hz: f64,
}

/// One channel of a band.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Channel {
    /// None: the channel has no number.
    pub number: Option<i32>,
    pub label: String,
    pub centre_hz: f64,
}

/// One band. Channels are a regular raster (`step_hz` > 0), an explicit
/// list, or neither (a plain range: a ham or ISM allocation).
#[derive(Debug, Clone, PartialEq)]
pub struct Band {
    pub name: String,
    pub service: String,
    pub start_hz: f64,
    pub end_hz: f64,
    pub step_hz: f64,
    /// Channel width (0: a point on the raster).
    pub bandwidth_hz: f64,
    /// Number of the first channel; -1: not numbered.
    pub first_channel: i32,
    /// Centre of the first channel; 0: from `start_hz`.
    pub first_centre_hz: f64,
    /// Suggested modes ("DVB-T2", "FM", "Airband" ...).
    pub modes: Vec<String>,
    pub channels: Vec<NamedChannel>,
    pub note: String,
    pub source: String,
}

impl Default for Band {
    fn default() -> Self {
        Band {
            name: String::new(),
            service: "other".into(),
            start_hz: 0.0,
            end_hz: 0.0,
            step_hz: 0.0,
            bandwidth_hz: 0.0,
            first_channel: -1,
            first_centre_hz: 0.0,
            modes: Vec::new(),
            channels: Vec::new(),
            note: String::new(),
            source: String::new(),
        }
    }
}

impl Band {
    fn centre0(&self) -> f64 {
        if self.first_centre_hz > 0.0 {
            self.first_centre_hz
        } else if self.bandwidth_hz > 0.0 {
            self.start_hz + self.bandwidth_hz / 2.0
        } else {
            self.start_hz
        }
    }

    /// The number of channels (0 for a plain range).
    pub fn count(&self) -> usize {
        if !self.channels.is_empty() {
            return self.channels.len();
        }
        if self.step_hz <= 0.0 {
            return 0;
        }
        let c0 = self.centre0();
        let hi = self.end_hz + TOL_HZ - self.bandwidth_hz / 2.0;
        if c0 > hi {
            return 0;
        }
        let n = ((hi - c0) / self.step_hz + 1e-9).floor() + 1.0;
        n.min(MAX_CHANNELS) as usize
    }

    /// The channels (at most `cap`).
    pub fn list(&self, cap: usize) -> Vec<Channel> {
        (0..self.count().min(cap))
            .map(|k| {
                if !self.channels.is_empty() {
                    Channel {
                        number: None,
                        label: self.channels[k].label.clone(),
                        centre_hz: self.channels[k].centre_hz,
                    }
                } else {
                    let number = (self.first_channel >= 0).then(|| self.first_channel + k as i32);
                    Channel {
                        number,
                        label: number.map(|n| n.to_string()).unwrap_or_default(),
                        centre_hz: self.centre0() + k as f64 * self.step_hz,
                    }
                }
            })
            .collect()
    }

    /// The centre of a numbered raster channel.
    pub fn channel_centre(&self, number: i32) -> Option<f64> {
        if !self.channels.is_empty() || self.step_hz <= 0.0 || self.first_channel < 0 {
            return None;
        }
        let k = number as i64 - self.first_channel as i64;
        (k >= 0 && (k as usize) < self.count()).then(|| self.centre0() + k as f64 * self.step_hz)
    }

    /// The channel nearest to `hz` within `tol_hz` (None: half the step, or
    /// half the width, at least 1 kHz for a list).
    pub fn channel_at(&self, hz: f64, tol_hz: Option<f64>) -> Option<Channel> {
        let n = self.count();
        if n == 0 || !hz.is_finite() {
            return None;
        }
        if !self.channels.is_empty() {
            let tol = tol_hz.unwrap_or((self.bandwidth_hz / 2.0).max(1000.0));
            let best = self.channels.iter().min_by(|a, b| {
                (a.centre_hz - hz)
                    .abs()
                    .total_cmp(&(b.centre_hz - hz).abs())
            })?;
            return ((best.centre_hz - hz).abs() <= tol).then(|| Channel {
                number: None,
                label: best.label.clone(),
                centre_hz: best.centre_hz,
            });
        }
        let tol = tol_hz.unwrap_or(self.step_hz / 2.0 + 1e-6);
        let kf = ((hz - self.centre0()) / self.step_hz).round();
        if kf < 0.0 || kf >= n as f64 {
            return None;
        }
        let c = self.centre0() + kf * self.step_hz;
        if (c - hz).abs() > tol {
            return None;
        }
        let number = (self.first_channel >= 0).then(|| self.first_channel + kf as i32);
        Some(Channel {
            number,
            label: number.map(|n| n.to_string()).unwrap_or_default(),
            centre_hz: c,
        })
    }

    pub fn contains(&self, hz: f64) -> bool {
        hz >= self.start_hz && hz <= self.end_hz
    }
}

/// A band plan.
#[derive(Debug, Clone, PartialEq)]
pub struct Plan {
    pub id: String,
    pub name: String,
    pub region: String,
    pub source: String,
    pub note: String,
    /// 1, 2, 3, or 0 when not known.
    pub itu_region: i32,
    /// ISO 3166 codes.
    pub countries: Vec<String>,
    /// False: some numbers or limits are not checked (see the note).
    pub verified: bool,
    pub builtin: bool,
    pub bands: Vec<Band>,
}

impl Default for Plan {
    fn default() -> Self {
        Plan {
            id: String::new(),
            name: String::new(),
            region: String::new(),
            source: String::new(),
            note: String::new(),
            itu_region: 0,
            countries: Vec::new(),
            verified: true,
            builtin: false,
            bands: Vec::new(),
        }
    }
}

impl Plan {
    /// The bands of a service that list `mode` (empty: any).
    pub fn bands_for(&self, service: &str, mode: &str) -> Vec<&Band> {
        self.bands
            .iter()
            .filter(|b| {
                b.service == service && (mode.is_empty() || b.modes.iter().any(|m| m == mode))
            })
            .collect()
    }

    /// The bands that hold a frequency.
    pub fn bands_at(&self, hz: f64) -> Vec<&Band> {
        self.bands.iter().filter(|b| b.contains(hz)).collect()
    }
}

fn mhz(hz: f64) -> String {
    format!("{} MHz", util::num_text(hz / 1e6, 6))
}

/// Check every field and fill in the defaults. The message names the band
/// and the field.
pub fn validate(p: &mut Plan) -> Result<(), String> {
    p.name = p.name.trim().to_string();
    if p.name.is_empty() {
        return Err("the plan has no name".into());
    }
    if p.name.len() > 120 {
        return Err("the plan name is longer than 120 characters".into());
    }
    if p.bands.is_empty() {
        return Err("the plan has no bands".into());
    }
    if p.bands.len() > MAX_BANDS {
        return Err("the plan has more than 500 bands".into());
    }
    if !(0..=3).contains(&p.itu_region) {
        return Err("itu_region must be 1, 2 or 3 (or left out)".into());
    }
    for c in &mut p.countries {
        *c = c.trim().to_uppercase();
        if !(2..=3).contains(&c.len()) || !c.bytes().all(|b| b.is_ascii_uppercase()) {
            return Err(format!(
                "country \"{c}\" is not a 2 or 3 letter code (DE, GB, ...)"
            ));
        }
    }
    for (i, b) in p.bands.iter_mut().enumerate() {
        let idx = i + 1;
        let ctx = format!("band {idx} (\"{}\")", b.name);
        b.name = b.name.trim().to_string();
        if b.name.is_empty() {
            return Err(format!("band {idx} has no name"));
        }
        if b.name.len() > 120 {
            return Err(format!("{ctx}: the name is longer than 120 characters"));
        }
        b.service = b.service.trim().to_lowercase();
        if b.service.is_empty() {
            b.service = "other".into();
        }
        if !SERVICES.contains(&b.service.as_str()) {
            return Err(format!(
                "{ctx}: unknown service \"{}\" (use {})",
                b.service,
                SERVICES.join(", ")
            ));
        }
        if !b.start_hz.is_finite() || !b.end_hz.is_finite() || b.start_hz <= 0.0 {
            return Err(format!("{ctx}: start_hz must be a positive number of Hz"));
        }
        if b.end_hz <= b.start_hz {
            return Err(format!(
                "{ctx}: end_hz ({}) must be above start_hz ({})",
                mhz(b.end_hz),
                mhz(b.start_hz)
            ));
        }
        if b.end_hz > 3e11 {
            return Err(format!(
                "{ctx}: end_hz is above 300 GHz; the values are in Hz"
            ));
        }
        if !b.step_hz.is_finite() || b.step_hz < 0.0 {
            return Err(format!("{ctx}: step_hz must not be negative"));
        }
        if !b.bandwidth_hz.is_finite()
            || b.bandwidth_hz < 0.0
            || b.bandwidth_hz > b.end_hz - b.start_hz + TOL_HZ
        {
            return Err(format!(
                "{ctx}: bandwidth_hz must be between 0 and the width of the band"
            ));
        }
        if b.first_channel < -1 || b.first_channel > 1_000_000 {
            return Err(format!(
                "{ctx}: first_channel must be between 0 and 1000000"
            ));
        }
        if !b.channels.is_empty() {
            if b.step_hz > 0.0 || b.first_channel >= 0 || b.first_centre_hz > 0.0 {
                return Err(format!(
                    "{ctx}: give either a list of channels or step_hz with first_channel / first_centre_hz, not both"
                ));
            }
            if b.channels.len() > MAX_EXPLICIT {
                return Err(format!("{ctx}: more than 5000 channels"));
            }
            let (lo, hi) = (
                b.start_hz - b.bandwidth_hz / 2.0 - TOL_HZ,
                b.end_hz + b.bandwidth_hz / 2.0 + TOL_HZ,
            );
            for c in &mut b.channels {
                if !c.centre_hz.is_finite() || c.centre_hz < lo || c.centre_hz > hi {
                    return Err(format!(
                        "{ctx}: channel \"{}\" at {} lies outside the band",
                        c.label,
                        mhz(c.centre_hz)
                    ));
                }
                if c.label.is_empty() {
                    c.label = mhz(c.centre_hz);
                }
                if c.label.len() > 40 {
                    return Err(format!(
                        "{ctx}: a channel label is longer than 40 characters"
                    ));
                }
            }
        } else if b.step_hz > 0.0 {
            if !b.first_centre_hz.is_finite() || b.first_centre_hz < 0.0 {
                return Err(format!(
                    "{ctx}: first_centre_hz must be a positive number of Hz"
                ));
            }
            let c0 = b.centre0();
            if c0 < b.start_hz + b.bandwidth_hz / 2.0 - TOL_HZ
                || c0 > b.end_hz - b.bandwidth_hz / 2.0 + TOL_HZ
            {
                return Err(format!(
                    "{ctx}: the first channel centre ({}) lies outside the band {} to {}",
                    mhz(c0),
                    mhz(b.start_hz),
                    mhz(b.end_hz)
                ));
            }
            let n =
                ((b.end_hz + TOL_HZ - b.bandwidth_hz / 2.0 - c0) / b.step_hz + 1e-9).floor() + 1.0;
            if n > MAX_CHANNELS {
                return Err(format!(
                    "{ctx}: the raster would have {n} channels (the limit is 200000); check step_hz (in Hz)"
                ));
            }
        } else if b.first_channel >= 0 || b.first_centre_hz > 0.0 {
            return Err(format!(
                "{ctx}: first_channel and first_centre_hz need step_hz"
            ));
        }
        if b.modes.len() > 32 {
            return Err(format!("{ctx}: more than 32 modes"));
        }
        for m in &mut b.modes {
            *m = m.trim().to_string();
            if m.len() > 60 {
                return Err(format!("{ctx}: a mode name is longer than 60 characters"));
            }
        }
        b.modes.retain(|m| !m.is_empty());
    }
    Ok(())
}

// ---------------------------------------------------------------- JSON

fn num_field(o: &Value, key: &str, dst: &mut f64, ctx: &str) -> Result<(), String> {
    match o.get(key) {
        None | Some(Value::Null) => Ok(()),
        Some(Value::Number(n)) if n.as_f64().is_some_and(f64::is_finite) => {
            *dst = n.as_f64().unwrap_or(0.0);
            Ok(())
        }
        _ => Err(format!("{ctx}: \"{key}\" must be a number")),
    }
}

fn str_field(o: &Value, key: &str, dst: &mut String, ctx: &str) -> Result<(), String> {
    match o.get(key) {
        None | Some(Value::Null) => Ok(()),
        Some(Value::String(s)) => {
            *dst = s.clone();
            Ok(())
        }
        _ => Err(format!("{ctx}: \"{key}\" must be text")),
    }
}

fn str_list(o: &Value, key: &str, dst: &mut Vec<String>, ctx: &str) -> Result<(), String> {
    match o.get(key) {
        None | Some(Value::Null) => Ok(()),
        Some(Value::String(s)) => {
            dst.push(s.clone());
            Ok(())
        }
        Some(Value::Array(a)) => {
            for e in a {
                match e {
                    Value::String(s) => dst.push(s.clone()),
                    _ => return Err(format!("{ctx}: \"{key}\" must be a list of texts")),
                }
            }
            Ok(())
        }
        _ => Err(format!("{ctx}: \"{key}\" must be a list of texts")),
    }
}

fn band_from_json(o: &Value, ctx: &str) -> Result<Band, String> {
    if !o.is_object() {
        return Err(format!("{ctx} must be an object"));
    }
    let mut b = Band::default();
    let mut first = -1.0;
    str_field(o, "name", &mut b.name, ctx)?;
    str_field(o, "service", &mut b.service, ctx)?;
    num_field(o, "start_hz", &mut b.start_hz, ctx)?;
    num_field(o, "end_hz", &mut b.end_hz, ctx)?;
    num_field(o, "step_hz", &mut b.step_hz, ctx)?;
    num_field(o, "bandwidth_hz", &mut b.bandwidth_hz, ctx)?;
    num_field(o, "first_channel", &mut first, ctx)?;
    num_field(o, "first_centre_hz", &mut b.first_centre_hz, ctx)?;
    str_list(o, "modes", &mut b.modes, ctx)?;
    str_field(o, "note", &mut b.note, ctx)?;
    str_field(o, "source", &mut b.source, ctx)?;
    if first.abs() > 1e9 || first != first.floor() {
        return Err(format!("{ctx}: \"first_channel\" must be a whole number"));
    }
    b.first_channel = first as i32;
    match o.get("channels") {
        None | Some(Value::Null) => {}
        Some(Value::Array(a)) => {
            for c in a {
                if !c.is_object() {
                    return Err(format!(
                        "{ctx}: each channel must be an object with \"label\" and \"centre_hz\""
                    ));
                }
                let mut n = NamedChannel::default();
                let cc = format!("{ctx} channel");
                str_field(c, "label", &mut n.label, &cc)?;
                if c.get("centre_hz").is_none() {
                    return Err(format!("{ctx}: a channel has no \"centre_hz\""));
                }
                num_field(c, "centre_hz", &mut n.centre_hz, &cc)?;
                b.channels.push(n);
                if b.channels.len() > MAX_EXPLICIT {
                    return Err(format!("{ctx}: more than 5000 explicit channels"));
                }
            }
        }
        _ => return Err(format!("{ctx}: \"channels\" must be a list")),
    }
    Ok(b)
}

fn header_from_json(o: &Value, p: &mut Plan) -> Result<(), String> {
    let mut itu = 0.0;
    str_field(o, "name", &mut p.name, "plan")?;
    str_field(o, "region", &mut p.region, "plan")?;
    str_field(o, "source", &mut p.source, "plan")?;
    str_field(o, "note", &mut p.note, "plan")?;
    num_field(o, "itu_region", &mut itu, "plan")?;
    str_list(o, "countries", &mut p.countries, "plan")?;
    p.itu_region = itu as i32;
    if let Some(Value::String(c)) = o.get("confidence") {
        p.verified = c != "check";
    }
    if let Some(Value::Bool(v)) = o.get("verified") {
        p.verified = *v;
    }
    Ok(())
}

/// One plan from JSON text; malformed input gives the reason.
pub fn parse_json(text: &str) -> Result<Plan, String> {
    if text.len() > MAX_FILE {
        return Err("the file is larger than 4 MB".into());
    }
    let root: Value = serde_json::from_str(text.trim_start_matches('\u{feff}'))
        .map_err(|e| format!("not valid JSON: {e}"))?;
    if !root.is_object() {
        return Err("a band plan is a JSON object with \"name\" and \"bands\"".into());
    }
    let mut p = Plan::default();
    header_from_json(&root, &mut p)?;
    let Some(bands) = root.get("bands").and_then(Value::as_array) else {
        return Err("the plan has no \"bands\" list".into());
    };
    if bands.len() > MAX_BANDS {
        return Err("the plan has more than 500 bands".into());
    }
    for (i, bv) in bands.iter().enumerate() {
        p.bands
            .push(band_from_json(bv, &format!("band {}", i + 1))?);
    }
    validate(&mut p)?;
    Ok(p)
}

fn num(v: f64) -> String {
    // the shortest text that reads back as the same number
    let s = format!("{v}");
    if s.parse::<f64>().ok() == Some(v) {
        s
    } else {
        format!("{v:e}")
    }
}

/// A plan as JSON (the C++ file format "onair-bandplan-1").
pub fn to_json(p: &Plan) -> String {
    let q = |s: &str| serde_json::to_string(s).unwrap_or_default();
    let list = |v: &[String]| v.iter().map(|s| q(s)).collect::<Vec<_>>().join(", ");
    let mut o = format!(
        "{{\n  \"format\": \"onair-bandplan-1\",\n  \"name\": {},\n  \"region\": {},\n  \"itu_region\": {},\n  \"countries\": [{}],\n  \"source\": {},\n  \"note\": {},\n  \"verified\": {},\n  \"bands\": [\n",
        q(&p.name),
        q(&p.region),
        p.itu_region,
        list(&p.countries),
        q(&p.source),
        q(&p.note),
        p.verified
    );
    for (i, b) in p.bands.iter().enumerate() {
        o.push_str(&format!(
            "    {{\"name\": {}, \"service\": {}, \"start_hz\": {}, \"end_hz\": {}",
            q(&b.name),
            q(&b.service),
            num(b.start_hz),
            num(b.end_hz)
        ));
        if b.step_hz > 0.0 {
            o.push_str(&format!(", \"step_hz\": {}", num(b.step_hz)));
        }
        if b.bandwidth_hz > 0.0 {
            o.push_str(&format!(", \"bandwidth_hz\": {}", num(b.bandwidth_hz)));
        }
        if b.first_channel >= 0 {
            o.push_str(&format!(", \"first_channel\": {}", b.first_channel));
        }
        if b.first_centre_hz > 0.0 {
            o.push_str(&format!(
                ", \"first_centre_hz\": {}",
                num(b.first_centre_hz)
            ));
        }
        if !b.modes.is_empty() {
            o.push_str(&format!(", \"modes\": [{}]", list(&b.modes)));
        }
        if !b.channels.is_empty() {
            let ch: Vec<String> = b
                .channels
                .iter()
                .map(|c| {
                    format!(
                        "{{\"label\": {}, \"centre_hz\": {}}}",
                        q(&c.label),
                        num(c.centre_hz)
                    )
                })
                .collect();
            o.push_str(&format!(", \"channels\": [{}]", ch.join(", ")));
        }
        if !b.note.is_empty() {
            o.push_str(&format!(", \"note\": {}", q(&b.note)));
        }
        if !b.source.is_empty() {
            o.push_str(&format!(", \"source\": {}", q(&b.source)));
        }
        o.push_str(if i + 1 < p.bands.len() { "},\n" } else { "}\n" });
    }
    o.push_str("  ]\n}\n");
    o
}

// ---------------------------------------------------------------- CSV

struct CsvRow {
    cells: Vec<String>,
    line: usize,
}

type Meta = Vec<(String, String)>;

fn csv_rows_meta(t: &str) -> Result<(Vec<CsvRow>, Meta), String> {
    let t = t.strip_prefix('\u{feff}').unwrap_or(t);
    let b: Vec<char> = t.chars().collect();
    let (mut rows, mut meta) = (Vec::new(), Vec::new());
    let (mut i, mut line) = (0usize, 1usize);
    while i < b.len() {
        if b[i] == '\r' || b[i] == '\n' {
            if b[i] == '\n' {
                line += 1;
            }
            i += 1;
            continue;
        }
        if b[i] == '#' {
            let e = (i..b.len()).find(|&k| b[k] == '\n').unwrap_or(b.len());
            let l: String = b[i + 1..e].iter().collect();
            if let Some((k, v)) = l.trim().split_once(':') {
                meta.push((k.trim().to_lowercase(), v.trim().to_string()));
            }
            i = e;
            continue;
        }
        let mut r = CsvRow {
            cells: Vec::new(),
            line,
        };
        let mut cell = String::new();
        let mut quoted = false;
        while i < b.len() {
            let c = b[i];
            if quoted {
                if c == '"' {
                    if i + 1 < b.len() && b[i + 1] == '"' {
                        cell.push('"');
                        i += 2;
                    } else {
                        quoted = false;
                        i += 1;
                    }
                } else {
                    if c == '\n' {
                        line += 1;
                    }
                    cell.push(c);
                    i += 1;
                }
            } else if c == '"' && cell.is_empty() {
                quoted = true;
                i += 1;
            } else if c == ',' {
                r.cells.push(std::mem::take(&mut cell));
                i += 1;
            } else if c == '\n' || c == '\r' {
                break;
            } else {
                cell.push(c);
                i += 1;
            }
        }
        if quoted {
            return Err(format!("line {}: a quoted cell is not closed", r.line));
        }
        r.cells.push(cell);
        rows.push(r);
        if rows.len() > MAX_BANDS + 1 {
            return Err("more than 500 bands".into());
        }
    }
    Ok((rows, meta))
}

fn read_num(s: &str) -> Option<f64> {
    let t = s.trim();
    t.parse::<f64>().ok().filter(|v| v.is_finite())
}

fn split_list(s: &str, sep: char) -> Vec<String> {
    s.split(sep)
        .map(|x| x.trim().to_string())
        .filter(|x| !x.is_empty())
        .collect()
}

/// One plan from CSV text: `# name: ...` lines for the plan, a header row,
/// one band per row (start / end / step / bandwidth in Hz, kHz or MHz by the
/// column name).
pub fn parse_csv(text: &str) -> Result<Plan, String> {
    if text.len() > MAX_FILE {
        return Err("the file is larger than 4 MB".into());
    }
    let (rows, meta) = csv_rows_meta(text)?;
    let mut p = Plan::default();
    for (k, v) in &meta {
        match k.as_str() {
            "name" => p.name = v.clone(),
            "region" => p.region = v.clone(),
            "source" => p.source = v.clone(),
            "note" => p.note = v.clone(),
            "country" | "countries" => p.countries = split_list(&v.replace([';', ' '], ","), ','),
            "itu_region" => {
                p.itu_region = read_num(v).ok_or("# itu_region must be 1, 2 or 3")? as i32;
            }
            "verified" => {
                let l = v.to_lowercase();
                p.verified = l != "no" && l != "false";
            }
            _ => {}
        }
    }
    let Some(hdr) = rows.first() else {
        return Err("the file has no header row".into());
    };
    const ALIAS: [(&str, &str, f64); 38] = [
        ("band", "name", 1.0),
        ("name", "name", 1.0),
        ("service", "service", 1.0),
        ("type", "service", 1.0),
        ("start_hz", "start", 1.0),
        ("start_khz", "start", 1e3),
        ("start_mhz", "start", 1e6),
        ("start", "start", 1.0),
        ("end_hz", "end", 1.0),
        ("end_khz", "end", 1e3),
        ("end_mhz", "end", 1e6),
        ("end", "end", 1.0),
        ("stop_hz", "end", 1.0),
        ("stop_mhz", "end", 1e6),
        ("step_hz", "step", 1.0),
        ("step_khz", "step", 1e3),
        ("step_mhz", "step", 1e6),
        ("step", "step", 1.0),
        ("raster_hz", "step", 1.0),
        ("raster_khz", "step", 1e3),
        ("bandwidth_hz", "bw", 1.0),
        ("bandwidth_khz", "bw", 1e3),
        ("bandwidth_mhz", "bw", 1e6),
        ("bw_hz", "bw", 1.0),
        ("bw_khz", "bw", 1e3),
        ("bw_mhz", "bw", 1e6),
        ("first_channel", "first", 1.0),
        ("first_centre_hz", "centre", 1.0),
        ("first_centre_khz", "centre", 1e3),
        ("first_centre_mhz", "centre", 1e6),
        ("first_center_hz", "centre", 1.0),
        ("first_center_mhz", "centre", 1e6),
        ("modes", "modes", 1.0),
        ("note", "note", 1.0),
        ("source", "bsource", 1.0),
        ("channels", "channels", 1.0),
        ("notes", "note", 1.0),
        ("mode", "modes", 1.0),
    ];
    let mut col: std::collections::HashMap<&str, (usize, f64)> = Default::default();
    for (i, h) in hdr.cells.iter().enumerate() {
        let h = h.trim().to_lowercase();
        if let Some(a) = ALIAS.iter().find(|a| a.0 == h) {
            col.insert(a.1, (i, a.2));
        }
    }
    for (need, show) in [("name", "band"), ("start", "start_hz"), ("end", "end_hz")] {
        if !col.contains_key(need) {
            return Err(format!(
                "line {}: the header row has no \"{show}\" column (found: {})",
                hdr.line,
                hdr.cells.join(", ")
            ));
        }
    }
    for row in rows.iter().skip(1) {
        let ctx = format!("line {}", row.line);
        let cell = |k: &str| -> String {
            col.get(k)
                .and_then(|(i, _)| row.cells.get(*i))
                .map(|s| s.trim().to_string())
                .unwrap_or_default()
        };
        let num_cell = |k: &str, dst: &mut f64| -> Result<(), String> {
            let s = cell(k);
            if s.is_empty() {
                return Ok(());
            }
            let v = read_num(&s)
                .ok_or_else(|| format!("{ctx}: \"{s}\" is not a number (column {k})"))?;
            *dst = v * col[k].1;
            Ok(())
        };
        if row.cells.len() == 1 && row.cells[0].trim().is_empty() {
            continue;
        }
        let mut b = Band {
            name: cell("name"),
            ..Default::default()
        };
        if !cell("service").is_empty() {
            b.service = cell("service");
        }
        num_cell("start", &mut b.start_hz)?;
        num_cell("end", &mut b.end_hz)?;
        num_cell("step", &mut b.step_hz)?;
        num_cell("bw", &mut b.bandwidth_hz)?;
        num_cell("centre", &mut b.first_centre_hz)?;
        let first = cell("first");
        if !first.is_empty() {
            match read_num(&first) {
                Some(f) if f == f.floor() && f.abs() <= 1e9 => b.first_channel = f as i32,
                _ => return Err(format!("{ctx}: first_channel must be a whole number")),
            }
        }
        b.modes = split_list(&cell("modes"), ';');
        b.note = cell("note");
        b.source = cell("bsource");
        for c in split_list(&cell("channels"), ';') {
            let Some((label, hz)) = c.split_once('=').and_then(|(l, h)| Some((l, read_num(h)?)))
            else {
                return Err(format!(
                    "{ctx}: channels must read label=centre_hz;label=centre_hz (got \"{c}\")"
                ));
            };
            b.channels.push(NamedChannel {
                label: label.trim().into(),
                centre_hz: hz,
            });
            if b.channels.len() > MAX_EXPLICIT {
                return Err(format!("{ctx}: more than 5000 channels"));
            }
        }
        if b.name.is_empty() && b.start_hz == 0.0 && b.end_hz == 0.0 {
            continue;
        }
        if b.name.is_empty() {
            return Err(format!("{ctx}: the band has no name"));
        }
        if cell("start").is_empty() || cell("end").is_empty() {
            return Err(format!(
                "{ctx}: band \"{}\" needs start_hz and end_hz",
                b.name
            ));
        }
        p.bands.push(b);
    }
    validate(&mut p)?;
    Ok(p)
}

/// A plan as CSV.
pub fn to_csv(p: &Plan) -> String {
    let mut o = format!(
        "# name: {}\n# region: {}\n# itu_region: {}\n# countries: {}\n",
        p.name,
        p.region,
        p.itu_region,
        p.countries.join(",")
    );
    if !p.source.is_empty() {
        o.push_str(&format!("# source: {}\n", p.source));
    }
    if !p.note.is_empty() {
        o.push_str(&format!("# note: {}\n", p.note));
    }
    if !p.verified {
        o.push_str("# verified: no\n");
    }
    let mut o = o.replace('\r', " ");
    o.push_str("band,service,start_hz,end_hz,step_hz,bandwidth_hz,first_channel,first_centre_hz,modes,channels,note,source\n");
    let opt = |v: f64| if v > 0.0 { num(v) } else { String::new() };
    for b in &p.bands {
        let ch: Vec<String> = b
            .channels
            .iter()
            .map(|c| format!("{}={}", c.label, num(c.centre_hz)))
            .collect();
        o.push_str(&format!(
            "{},{},{},{},{},{},{},{},{},{},{},{}\n",
            csv_cell(&b.name),
            b.service,
            num(b.start_hz),
            num(b.end_hz),
            opt(b.step_hz),
            opt(b.bandwidth_hz),
            if b.first_channel >= 0 {
                b.first_channel.to_string()
            } else {
                String::new()
            },
            opt(b.first_centre_hz),
            csv_cell(&b.modes.join(";")),
            csv_cell(&ch.join(";")),
            csv_cell(&b.note),
            csv_cell(&b.source)
        ));
    }
    o
}

/// "My plan (DE)" -> "my-plan-de".
pub fn slug(name: &str) -> String {
    let mut o = String::new();
    let mut dash = false;
    for c in name.chars() {
        if c.is_ascii_alphanumeric() {
            if dash && !o.is_empty() {
                o.push('-');
            }
            o.push(c.to_ascii_lowercase());
            dash = false;
        } else {
            dash = true;
        }
        if o.len() >= 40 {
            break;
        }
    }
    if o.is_empty() { "plan".into() } else { o }
}

// ---------------------------------------------------------------- built-in plans

/// The built-in data (the C++ `data/bandplans/builtin.json`).
pub const BUILTIN_TEXT: &str = include_str!("../data/bandplans.json");

fn expand(root: &Value) -> Vec<Plan> {
    let mut out = Vec::new();
    let tm = root.get("templates");
    let Some(pl) = root.get("plans").and_then(Value::as_array) else {
        return out;
    };
    for pv in pl {
        let mut p = Plan::default();
        if !pv.is_object() || header_from_json(pv, &mut p).is_err() {
            continue;
        }
        if let Some(Value::String(id)) = pv.get("id") {
            p.id = id.clone();
        }
        p.builtin = true;
        let add = |p: &mut Plan, bands: &Value, src: &str| {
            for bv in bands.as_array().into_iter().flatten() {
                if let Ok(mut b) = band_from_json(bv, "band") {
                    if b.source.is_empty() {
                        b.source = src.into();
                    }
                    p.bands.push(b);
                }
            }
        };
        if let (Some(Value::Array(uses)), Some(tm)) = (pv.get("use"), tm) {
            for u in uses.iter().filter_map(Value::as_str) {
                if let Some(t) = tm.get(u) {
                    let src = t.get("source").and_then(Value::as_str).unwrap_or("");
                    if let Some(bs) = t.get("bands") {
                        add(&mut p, bs, src);
                    }
                }
            }
        }
        if let Some(bs) = pv.get("bands") {
            let src = p.source.clone();
            add(&mut p, bs, &src);
        }
        match validate(&mut p) {
            Ok(()) => out.push(p),
            Err(e) => log::warn!("built-in band plan {}: {e}", p.id),
        }
    }
    out
}

/// The built-in plans (parsed once).
pub fn builtin_plans() -> &'static [Plan] {
    static V: OnceLock<Vec<Plan>> = OnceLock::new();
    V.get_or_init(|| {
        serde_json::from_str::<Value>(BUILTIN_TEXT)
            .map(|v| expand(&v))
            .unwrap_or_default()
    })
}

/// The built-in plans plus the user's (one JSON file `<id>.json` per plan
/// in the user folder, written atomically).
#[derive(Debug, Clone)]
pub struct Registry {
    plans: Vec<Plan>,
    dir: Option<PathBuf>,
    /// Files that could not be read.
    pub log: Vec<String>,
}

impl Default for Registry {
    fn default() -> Self {
        Registry {
            plans: builtin_plans().to_vec(),
            dir: None,
            log: Vec::new(),
        }
    }
}

impl Registry {
    /// The built-in plans and those in `dir` (damaged files are listed in
    /// `log`).
    pub fn with_user_dir(dir: &Path) -> Registry {
        let mut r = Registry {
            dir: Some(dir.to_owned()),
            ..Default::default()
        };
        let mut files: Vec<PathBuf> = std::fs::read_dir(dir)
            .into_iter()
            .flatten()
            .flatten()
            .map(|e| e.path())
            .filter(|p| p.extension().is_some_and(|e| e == "json"))
            .collect();
        files.sort();
        for f in files {
            let fname = f
                .file_name()
                .map(|n| n.to_string_lossy().into_owned())
                .unwrap_or_default();
            let text = match std::fs::read(&f) {
                Ok(b) if b.len() <= MAX_FILE => String::from_utf8_lossy(&b).into_owned(),
                _ => {
                    r.log.push(format!("{fname}: cannot read"));
                    continue;
                }
            };
            match parse_json(&text) {
                Ok(mut p) => {
                    p.id = f
                        .file_stem()
                        .map(|s| s.to_string_lossy().into_owned())
                        .unwrap_or_default();
                    if !p.id.starts_with("user-") || r.find(&p.id).is_some() {
                        r.log.push(format!("{fname}: not a user plan file name"));
                        continue;
                    }
                    r.plans.push(p);
                }
                Err(e) => r.log.push(format!("{fname}: {e}")),
            }
        }
        r
    }

    pub fn plans(&self) -> &[Plan] {
        &self.plans
    }

    pub fn find(&self, id: &str) -> Option<&Plan> {
        self.plans.iter().find(|p| p.id == id)
    }

    /// Import a CSV or JSON text (by its content). The plan gets the id
    /// `user-<slug of its name>`; a user plan with the same name is
    /// replaced. Returns (id, replaced).
    pub fn import_text(&mut self, text: &str) -> Result<(String, bool), String> {
        let t = text.trim_start_matches('\u{feff}').trim_start();
        let mut p = if t.starts_with('{') {
            parse_json(text)?
        } else {
            parse_csv(text)?
        };
        let base = format!("user-{}", slug(&p.name));
        let mut id = base.clone();
        let mut n = 1;
        let mut replaced = false;
        while let Some(e) = self.find(&id) {
            if !e.builtin && e.name == p.name {
                replaced = true;
                break;
            }
            n += 1;
            id = format!("{base}-{n}");
            if n > 999 {
                return Err("too many plans with the same name".into());
            }
        }
        p.id = id.clone();
        p.builtin = false;
        let Some(dir) = &self.dir else {
            return Err("there is no folder for user plans".into());
        };
        util::write_atomic(&dir.join(format!("{id}.json")), to_json(&p).as_bytes())
            .map_err(|e| format!("cannot write the plan: {e}"))?;
        match self.plans.iter_mut().find(|q| q.id == id) {
            Some(q) => *q = p,
            None => self.plans.push(p),
        }
        Ok((id, replaced))
    }

    /// Delete a user plan.
    pub fn remove(&mut self, id: &str) -> Result<(), String> {
        let i = self
            .plans
            .iter()
            .position(|p| p.id == id)
            .ok_or("no such band plan")?;
        if self.plans[i].builtin {
            return Err("the built-in plans cannot be deleted".into());
        }
        if let Some(dir) = &self.dir {
            let f = dir.join(format!("{id}.json"));
            if f.exists() {
                std::fs::remove_file(f).map_err(|e| format!("cannot delete the file: {e}"))?;
            }
        }
        self.plans.remove(i);
        Ok(())
    }

    /// The plan for a UI language ("de", "pt-PT") and a locale
    /// ("en_GB.UTF-8"): its id, or None.
    pub fn default_for(&self, lang: &str, locale: &str) -> Option<String> {
        const BY_LANG: [(&str, &str); 11] = [
            ("de", "de"),
            ("fr", "fr"),
            ("it", "it"),
            ("es", "es"),
            ("nl", "nl"),
            ("pl", "pl"),
            ("lt", "lt"),
            ("ja", "jp"),
            ("zh", "cn"),
            ("pt", "br"),
            ("hu", "eu"),
        ];
        let full = lang
            .split(['.', '@'])
            .next()
            .unwrap_or("")
            .to_lowercase()
            .replace('_', "-");
        if full == "pt-pt" && self.find("eu").is_some() {
            return Some("eu".into());
        }
        let l = full.split('-').next().unwrap_or("");
        if let Some((_, id)) = BY_LANG
            .iter()
            .find(|(k, id)| *k == l && self.find(id).is_some())
        {
            return Some((*id).into());
        }
        let cc: String = locale
            .split_once('_')
            .map(|(_, r)| r.chars().take(2).collect::<String>().to_uppercase())
            .unwrap_or_default();
        if cc.len() == 2 {
            return self
                .plans
                .iter()
                .find(|p| p.builtin && p.countries.contains(&cc))
                .map(|p| p.id.clone());
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builtin_plans_are_valid() {
        let v = serde_json::from_str::<Value>(BUILTIN_TEXT).unwrap();
        let n = v["plans"].as_array().unwrap().len();
        let plans = builtin_plans();
        assert_eq!(plans.len(), n, "every built-in plan passes the validation");
        let de = plans.iter().find(|p| p.id == "de").unwrap();
        let uhf = de.bands.iter().find(|b| b.name == "UHF TV").unwrap();
        assert_eq!(uhf.channel_centre(21), Some(474e6));
        assert_eq!(uhf.channel_at(482.1e6, None).unwrap().number, Some(22));
        assert_eq!(uhf.count(), 28);
        assert!(uhf.channel_at(800e6, None).is_none());
        assert!(!de.bands_for("tv", "DVB-T2").is_empty());
        for p in plans {
            // every plan survives a JSON and a CSV round trip
            let mut a = parse_json(&to_json(p)).unwrap();
            a.id = p.id.clone();
            a.builtin = true;
            assert_eq!(&a, p, "json {}", p.id);
            let mut c = parse_csv(&to_csv(p)).unwrap();
            c.id = p.id.clone();
            c.builtin = true;
            assert_eq!(&c, p, "csv {}", p.id);
        }
    }

    #[test]
    fn validation_messages() {
        let bad = |json: &str| parse_json(json).unwrap_err();
        assert!(bad("{}").contains("no \"bands\""));
        assert!(bad("[]").contains("JSON object"));
        assert!(bad("{\"name\":\"x\",\"bands\":[]}").contains("no bands"));
        let e = bad(r#"{"name":"x","bands":[{"name":"b","start_hz":100,"end_hz":50}]}"#);
        assert!(e.contains("band 1") && e.contains("end_hz"), "{e}");
        let e =
            bad(r#"{"name":"x","bands":[{"name":"b","service":"warp","start_hz":1,"end_hz":5}]}"#);
        assert!(e.contains("unknown service"), "{e}");
        let e =
            bad(r#"{"name":"x","bands":[{"name":"b","start_hz":1e6,"end_hz":2e6,"step_hz":1}]}"#);
        assert!(e.contains("200000"), "{e}");
        let e = bad(
            r#"{"name":"x","countries":["Germany"],"bands":[{"name":"b","start_hz":1,"end_hz":5}]}"#,
        );
        assert!(e.contains("country"), "{e}");
        let e = bad(
            r#"{"name":"x","bands":[{"name":"b","start_hz":1e6,"end_hz":2e6,"channels":[{"label":"a","centre_hz":5e6}]}]}"#,
        );
        assert!(e.contains("outside the band"), "{e}");
        let e = bad(r#"{"name":"x","bands":[{"name":"b","start_hz":"1","end_hz":5}]}"#);
        assert!(e.contains("must be a number"), "{e}");
        assert!(bad("{nonsense").contains("not valid JSON"));
    }

    #[test]
    fn csv_units_and_channels() {
        let text = "# name: Test plan\n# countries: de; at\n# itu_region: 1\n\
                    band,service,start_mhz,end_mhz,step_khz,bw_khz,first_channel,modes,channels\n\
                    PMR,pmr,446.0,446.2,12.5,12.5,1,PMR446;NFM,\n\
                    Marine,marine,156,162.1,,25,,,\"16=156800000;70=156525000\"\n";
        let p = parse_csv(text).unwrap();
        assert_eq!(p.countries, ["DE", "AT"]);
        assert_eq!(p.bands[0].channel_centre(1), Some(446.00625e6));
        assert_eq!(p.bands[0].count(), 16);
        assert_eq!(p.bands[0].modes, ["PMR446", "NFM"]);
        let ch = p.bands[1].channel_at(156.801e6, None).unwrap();
        assert_eq!(ch.label, "16");
        assert!(parse_csv("band,x\n").unwrap_err().contains("start_hz"));
        assert!(
            parse_csv("band,start_hz,end_hz\nb,abc,5\n")
                .unwrap_err()
                .contains("not a number")
        );
        assert!(
            parse_csv("band,start_hz,end_hz\n\"b,1,2\n")
                .unwrap_err()
                .contains("not closed")
        );
    }

    #[test]
    fn registry() {
        let d = crate::util::TempDir::new("bp");
        let mut r = Registry::with_user_dir(d.path());
        let n0 = r.plans().len();
        let text = r#"{"name":"My Plan (DE)","bands":[{"name":"b","start_hz":1e6,"end_hz":2e6}]}"#;
        let (id, replaced) = r.import_text(text).unwrap();
        assert_eq!((id.as_str(), replaced), ("user-my-plan-de", false));
        let (_, replaced) = r.import_text(text).unwrap();
        assert!(replaced);
        std::fs::write(d.path().join("user-broken.json"), "{").unwrap();
        let mut r2 = Registry::with_user_dir(d.path());
        assert_eq!(r2.plans().len(), n0 + 1);
        assert_eq!(r2.log.len(), 1);
        assert!(r2.remove("de").is_err());
        r2.remove("user-my-plan-de").unwrap();
        assert_eq!(Registry::with_user_dir(d.path()).plans().len(), n0);
        assert_eq!(r.default_for("de", ""), Some("de".into()));
        assert!(r.default_for("en", "en_GB.UTF-8").is_some());
        assert_eq!(r.default_for("en", "C"), None);
        assert_eq!(slug("My plan (DE)"), "my-plan-de");
        assert_eq!(slug("!!"), "plan");
    }
}
