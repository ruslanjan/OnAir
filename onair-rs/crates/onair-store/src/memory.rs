// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Memories: the frequencies a user keeps, with the mode and the receiver
//! settings they were stored with. Port of the C++ `MemoryBank`
//! (core/src/channels/memory_bank.cpp, memory_io.cpp); the files are the
//! same, so a C++ `memories.json` or CSV opens here.
//!
//! JSON (`memories.json`, version 1):
//! `{"format":"onair-memories","version":1,"memories":[{...}]}`. Every field
//! but `freqHz` is optional; unknown fields and entries without a usable
//! frequency are skipped. A file cut short loads as far as it can.
//!
//! CSV: a header row naming the columns ([`CSV_COLUMNS`]), comma or
//! semicolon delimited, RFC 4180 quoting; `options` is `key=value;key=value`
//! with `%3B`, `%3D`, `%25` for those characters. A file without a header is
//! read as `frequency,name` lines.

use crate::util::{self, csv_cell, csv_rows, delim_of};
use serde_json::Value;
use std::collections::BTreeMap;
use std::path::Path;

/// File version written.
pub const FILE_VERSION: u32 = 1;
/// The most memories a bank holds.
pub const MEMORY_CAP: usize = 10_000;

/// One memory.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Memory {
    /// Stable inside one bank; not written to files.
    pub id: u64,
    pub name: String,
    pub freq_hz: u64,
    /// The mode id ("ais", "fm" ...).
    pub mode: String,
    pub sub_id: String,
    /// The C++ mode family number (-1: none); kept for the round trip.
    pub family: i32,
    pub std_mode: i32,
    /// 0: automatic.
    pub sample_rate_hz: f64,
    pub bandwidth_hz: f64,
    pub radio: String,
    pub has_gain: bool,
    pub lna: i32,
    pub vga: i32,
    pub amp: bool,
    pub gain_db: f64,
    /// Mode options as key = value.
    pub options: BTreeMap<String, String>,
    pub group: String,
    /// Words separated by commas.
    pub tags: String,
    pub notes: String,
    /// 0xRRGGBB, 0: none.
    pub colour: u32,
    /// Unix seconds; 0: never.
    pub last_used: i64,
    pub created: i64,
    pub favourite: bool,
    /// Part of the memory scan.
    pub scan: bool,
    pub dwell_sec: f64,
}

impl Memory {
    pub fn new(name: &str, freq_hz: u64, mode: &str) -> Memory {
        Memory {
            name: name.into(),
            freq_hz,
            mode: mode.into(),
            family: -1,
            ..Default::default()
        }
    }
}

/// The order of a view.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MemorySort {
    #[default]
    Manual,
    Name,
    Frequency,
    LastUsed,
    Group,
    Mode,
}

/// A filter of the bank. Empty fields match everything.
#[derive(Debug, Clone, Default)]
pub struct MemoryQuery {
    /// Name, notes, tags, group, mode, or a frequency in MHz ("162.4").
    pub text: String,
    pub lo_hz: u64,
    /// 0: no upper limit.
    pub hi_hz: u64,
    /// One tag (whole word, case-insensitive).
    pub tag: String,
    pub mode: String,
    pub group: String,
    pub favourites_only: bool,
}

/// What [`MemoryBank::add`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MemoryAdd {
    Added,
    Duplicate,
    Full,
}

/// An entry with the same frequency and mode: add anyway, replace its
/// settings, or leave the bank alone.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DupPolicy {
    #[default]
    Keep,
    Update,
    Skip,
}

/// What a load or an import read.
#[derive(Debug, Clone, Default)]
pub struct LoadReport {
    pub loaded: usize,
    pub skipped: usize,
    pub log: Vec<String>,
    /// Set when nothing at all could be read.
    pub error: Option<String>,
}

impl LoadReport {
    pub fn ok(&self) -> bool {
        self.error.is_none()
    }
}

/// The memories, in the user's order.
#[derive(Debug, Clone)]
pub struct MemoryBank {
    v: Vec<Memory>,
    next_id: u64,
}

impl Default for MemoryBank {
    fn default() -> Self {
        MemoryBank {
            v: Vec::new(),
            next_id: 1,
        }
    }
}

fn lower(s: &str) -> String {
    s.to_lowercase()
}

/// True when the comma separated `list` holds `word` (case-insensitive).
pub fn has_word(list: &str, word: &str) -> bool {
    let w = lower(word.trim());
    list.split(',').any(|t| {
        let t = t.trim();
        !t.is_empty() && lower(t) == w
    })
}

/// "162.400": MHz with at least 3 decimals, up to 6 when needed.
pub fn freq_mhz_text(hz: u64) -> String {
    let mut s = format!("{}.{:06}", hz / 1_000_000, hz % 1_000_000);
    let dot = s.find('.').unwrap_or(0);
    while s.len() - dot - 1 > 3 && s.ends_with('0') {
        s.pop();
    }
    s
}

/// Read a frequency: "162.4", "162,4", "162.4 MHz", "146520 kHz",
/// "7074000". A bare number below 30000 is MHz, from 30000 up it is Hz.
pub fn parse_freq(text: &str) -> Option<u64> {
    let s: String = text.replace(',', ".");
    let s = s.trim_start_matches([' ', '\t', '"']);
    let end = s
        .char_indices()
        .find(|(i, c)| {
            !(c.is_ascii_digit() || *c == '.' || ((*c == '-' || *c == '+') && *i == 0))
                && !((*c == 'e' || *c == 'E') && *i > 0)
        })
        .map(|(i, _)| i)
        .unwrap_or(s.len());
    let v: f64 = s[..end].parse().ok()?;
    if v.is_nan() || v <= 0.0 || v > 1e13 {
        return None;
    }
    let unit: String = s[end..]
        .chars()
        .filter(|c| !c.is_whitespace() && *c != '"')
        .collect::<String>()
        .to_lowercase();
    let hz = match unit.as_str() {
        "ghz" => v * 1e9,
        "mhz" | "m" => v * 1e6,
        "khz" | "k" => v * 1e3,
        "hz" => v,
        "" => {
            if v < 30_000.0 {
                v * 1e6
            } else {
                v
            }
        }
        _ => return None,
    };
    (1.0..1e13).contains(&hz).then_some((hz + 0.5) as u64)
}

impl MemoryBank {
    pub fn all(&self) -> &[Memory] {
        &self.v
    }
    pub fn len(&self) -> usize {
        self.v.len()
    }
    pub fn is_empty(&self) -> bool {
        self.v.is_empty()
    }
    pub fn index_of(&self, id: u64) -> Option<usize> {
        self.v.iter().position(|m| m.id == id)
    }
    pub fn find(&self, id: u64) -> Option<&Memory> {
        self.v.iter().find(|m| m.id == id)
    }
    pub fn find_duplicate(&self, freq_hz: u64, mode: &str, except: u64) -> Option<&Memory> {
        self.v
            .iter()
            .find(|m| m.id != except && m.freq_hz == freq_hz && m.mode == mode)
    }

    /// Add a copy with a new id; `created` is filled in (`now`: unix
    /// seconds, 0 = the clock). Returns what happened and the id.
    pub fn add(&mut self, mut m: Memory, dup: DupPolicy, now: i64) -> (MemoryAdd, u64) {
        if dup != DupPolicy::Keep
            && let Some(d) = self.find_duplicate(m.freq_hz, &m.mode, 0)
        {
            let id = d.id;
            if dup == DupPolicy::Update {
                self.update(id, m);
            }
            return (MemoryAdd::Duplicate, id);
        }
        if self.v.len() >= MEMORY_CAP {
            return (MemoryAdd::Full, 0);
        }
        m.id = self.next_id;
        self.next_id += 1;
        if m.created == 0 {
            m.created = if now != 0 { now } else { util::now_ms() / 1000 };
        }
        self.v.push(m);
        (MemoryAdd::Added, self.next_id - 1)
    }

    /// Replace everything but the id and `created`. False when unknown.
    pub fn update(&mut self, id: u64, mut m: Memory) -> bool {
        let Some(i) = self.index_of(id) else {
            return false;
        };
        m.id = id;
        m.created = self.v[i].created;
        self.v[i] = m;
        true
    }

    /// Remove; gives the memory and its place (for undo).
    pub fn remove(&mut self, id: u64) -> Option<(Memory, usize)> {
        let i = self.index_of(id)?;
        Some((self.v.remove(i), i))
    }

    /// The undo of [`MemoryBank::remove`]: same id, same place.
    pub fn restore(&mut self, m: Memory, pos: usize) {
        if self.v.len() >= MEMORY_CAP || self.index_of(m.id).is_some() {
            return;
        }
        self.next_id = self.next_id.max(m.id + 1);
        let pos = pos.min(self.v.len());
        self.v.insert(pos, m);
    }

    /// Manual order.
    pub fn move_to(&mut self, from: usize, to: usize) -> bool {
        if from >= self.v.len() || to >= self.v.len() {
            return false;
        }
        let m = self.v.remove(from);
        self.v.insert(to, m);
        true
    }

    /// Mark as used now (unix seconds; 0 = the clock).
    pub fn touch(&mut self, id: u64, now: i64) {
        if let Some(i) = self.index_of(id) {
            self.v[i].last_used = if now != 0 { now } else { util::now_ms() / 1000 };
        }
    }

    pub fn clear(&mut self) {
        self.v.clear();
    }

    /// Indexes into [`MemoryBank::all`], filtered and ordered.
    pub fn view(
        &self,
        q: &MemoryQuery,
        sort: MemorySort,
        desc: bool,
        fav_first: bool,
    ) -> Vec<usize> {
        let text = lower(&q.text);
        let mode = lower(&q.mode);
        let group = lower(&q.group);
        let mut typed = text.replace(',', ".");
        let freq_text = !typed.is_empty() && typed.chars().all(|c| c.is_ascii_digit() || c == '.');
        if freq_text && !typed.contains('.') {
            typed.push('.');
        }
        let mut out: Vec<usize> = (0..self.v.len())
            .filter(|&i| {
                let m = &self.v[i];
                if (q.favourites_only && !m.favourite)
                    || (q.lo_hz != 0 && m.freq_hz < q.lo_hz)
                    || (q.hi_hz != 0 && m.freq_hz > q.hi_hz)
                    || (!q.tag.is_empty() && !has_word(&m.tags, &q.tag))
                    || (!mode.is_empty() && lower(&m.mode) != mode)
                    || (!group.is_empty() && lower(&m.group) != group)
                {
                    return false;
                }
                if text.is_empty() {
                    return true;
                }
                let hit = [&m.name, &m.notes, &m.tags, &m.group, &m.mode]
                    .iter()
                    .any(|f| lower(f).contains(&text));
                hit || (freq_text && freq_mhz_text(m.freq_hz).starts_with(&typed))
            })
            .collect();
        if sort != MemorySort::Manual {
            let key = |m: &Memory| match sort {
                MemorySort::Name => lower(&m.name),
                MemorySort::Group => lower(&m.group),
                _ => lower(&m.mode),
            };
            out.sort_by(|&a, &b| {
                let (x, y) = (&self.v[a], &self.v[b]);
                match sort {
                    MemorySort::Frequency => {
                        if desc {
                            y.freq_hz.cmp(&x.freq_hz)
                        } else {
                            x.freq_hz.cmp(&y.freq_hz)
                        }
                    }
                    // newest first unless reversed
                    MemorySort::LastUsed => {
                        if desc {
                            x.last_used.cmp(&y.last_used)
                        } else {
                            y.last_used.cmp(&x.last_used)
                        }
                    }
                    _ => {
                        let (kx, ky) = (key(x), key(y));
                        if kx != ky {
                            if desc { ky.cmp(&kx) } else { kx.cmp(&ky) }
                        } else {
                            x.freq_hz.cmp(&y.freq_hz)
                        }
                    }
                }
            });
        }
        if fav_first {
            let (mut f, n): (Vec<usize>, Vec<usize>) =
                out.into_iter().partition(|&i| self.v[i].favourite);
            f.extend(n);
            out = f;
        }
        out
    }

    pub fn search(&self, q: &MemoryQuery) -> Vec<usize> {
        self.view(q, MemorySort::Manual, false, false)
    }

    /// Distinct non-empty groups, in the order of first use.
    pub fn groups(&self) -> Vec<String> {
        let mut g: Vec<String> = Vec::new();
        for m in &self.v {
            if !m.group.is_empty() && !g.contains(&m.group) {
                g.push(m.group.clone());
            }
        }
        g
    }

    /// The `n` most recently used, newest first.
    pub fn recent(&self, n: usize) -> Vec<usize> {
        let mut r: Vec<usize> = (0..self.v.len())
            .filter(|&i| self.v[i].last_used > 0)
            .collect();
        r.sort_by(|&a, &b| self.v[b].last_used.cmp(&self.v[a].last_used));
        r.truncate(n);
        r
    }

    /// Make an order permanent.
    pub fn sort_in_place(&mut self, sort: MemorySort, desc: bool) {
        let o = self.view(&MemoryQuery::default(), sort, desc, false);
        let old = std::mem::take(&mut self.v);
        let mut slots: Vec<Option<Memory>> = old.into_iter().map(Some).collect();
        self.v = o.into_iter().filter_map(|i| slots[i].take()).collect();
    }

    // ---------------------------------------------------------------- files

    /// The bank as `memories.json`.
    pub fn to_json(&self) -> String {
        let mut o =
            format!("{{\"format\":\"onair-memories\",\"version\":{FILE_VERSION},\"memories\":[");
        for (i, m) in self.v.iter().enumerate() {
            o.push_str(if i > 0 { ",\n" } else { "\n" });
            o.push_str(&entry_json(m));
        }
        o.push_str("\n]}\n");
        o
    }

    /// The bank as CSV ([`CSV_COLUMNS`], CRLF).
    pub fn to_csv(&self) -> String {
        let mut o = CSV_COLUMNS.join(",");
        o.push_str("\r\n");
        for m in &self.v {
            let opt: Vec<String> = m
                .options
                .iter()
                .map(|(k, v)| format!("{}={}", opt_enc(k), opt_enc(v)))
                .collect();
            let g = m.has_gain;
            let cells = [
                m.name.clone(),
                freq_mhz_text(m.freq_hz),
                m.mode.clone(),
                m.sub_id.clone(),
                if m.family >= 0 {
                    m.family.to_string()
                } else {
                    String::new()
                },
                if m.std_mode != 0 {
                    m.std_mode.to_string()
                } else {
                    String::new()
                },
                nz(m.sample_rate_hz),
                nz(m.bandwidth_hz),
                m.radio.clone(),
                if g { m.lna.to_string() } else { String::new() },
                if g { m.vga.to_string() } else { String::new() },
                if g {
                    (if m.amp { "1" } else { "0" }).into()
                } else {
                    String::new()
                },
                if g { nz(m.gain_db) } else { String::new() },
                m.group.clone(),
                m.tags.clone(),
                m.notes.clone(),
                if m.colour != 0 {
                    format!("#{:06X}", m.colour)
                } else {
                    String::new()
                },
                if m.last_used != 0 {
                    m.last_used.to_string()
                } else {
                    String::new()
                },
                if m.created != 0 {
                    m.created.to_string()
                } else {
                    String::new()
                },
                if m.favourite {
                    "1".into()
                } else {
                    String::new()
                },
                if m.scan { "1".into() } else { String::new() },
                nz(m.dwell_sec),
                opt.join(";"),
            ];
            let line: Vec<String> = cells.iter().map(|c| csv_cell(c)).collect();
            o.push_str(&line.join(","));
            o.push_str("\r\n");
        }
        o
    }

    /// Replace the bank with a JSON file's content. A damaged file loads as
    /// far as it can.
    pub fn from_json(&mut self, text: &str) -> LoadReport {
        let mut rep = LoadReport::default();
        self.v.clear();
        let (root, whole) = match serde_json::from_str::<Value>(text) {
            Ok(v) => (v, true),
            Err(e) => {
                rep.log.push(format!(
                    "memories file damaged ({e}): reading what is before the damage"
                ));
                (salvage_json(text), false)
            }
        };
        if let Some(ver) = root.get("version").and_then(as_f64)
            && ver > FILE_VERSION as f64
        {
            rep.log.push(format!(
                "memories file is from a newer version ({ver}): unknown fields are ignored"
            ));
        }
        let arr = if root.is_array() {
            root.as_array()
        } else {
            root.get("memories").and_then(Value::as_array)
        };
        let Some(arr) = arr else {
            rep.error = Some("no memories in the file".into());
            return rep;
        };
        for (i, e) in arr.iter().enumerate() {
            match entry_from(e) {
                Ok(mut m) => {
                    if self.v.len() >= MEMORY_CAP {
                        rep.skipped += 1;
                        rep.log.push(format!(
                            "over the cap of {MEMORY_CAP} memories: the rest is not loaded"
                        ));
                        break;
                    }
                    m.id = self.next_id;
                    self.next_id += 1;
                    self.v.push(m);
                    rep.loaded += 1;
                }
                Err(why) => {
                    rep.skipped += 1;
                    rep.log.push(format!("skipped entry {}: {why}", i + 1));
                }
            }
        }
        if !whole && rep.loaded == 0 {
            rep.error = Some("the file is damaged and no memory could be read".into());
        }
        rep
    }

    /// Add the memories of a text: our JSON, an SDR++ export, our CSV, or
    /// `frequency,name` lines (the other formats: [`crate::listfmt`]).
    pub fn import_text(&mut self, text: &str, dup: DupPolicy, default_group: &str) -> LoadReport {
        let mut rep = LoadReport::default();
        let t = text.trim_start_matches(['\u{feff}', ' ', '\t', '\r', '\n']);
        if t.is_empty() {
            rep.error = Some("the file is empty".into());
            return rep;
        }
        let mut input = Vec::new();
        if t.starts_with('{') || t.starts_with('[') {
            let root: Value = match serde_json::from_str(t) {
                Ok(v) => v,
                Err(e) => {
                    rep.error = Some(format!("not valid JSON: {e}"));
                    return rep;
                }
            };
            if root.get("lists").is_some() {
                input = crate::listfmt::parse_sdrpp(&root, &mut rep);
            } else {
                let arr = if root.is_array() {
                    root.as_array()
                } else {
                    root.get("memories").and_then(Value::as_array)
                };
                let Some(arr) = arr else {
                    rep.error = Some("no memories in the file".into());
                    return rep;
                };
                for (i, e) in arr.iter().enumerate() {
                    match entry_from(e) {
                        Ok(m) => input.push(m),
                        Err(why) => {
                            rep.skipped += 1;
                            rep.log.push(format!("skipped entry {}: {why}", i + 1));
                        }
                    }
                }
            }
            for m in &mut input {
                if m.group.is_empty() {
                    m.group = default_group.into();
                }
            }
        } else {
            input = from_csv(t, &mut rep, default_group);
        }
        if input.is_empty() {
            rep.error = Some("no frequencies found".into());
            return rep;
        }
        for mut m in input {
            m.id = 0;
            match self.add(m, dup, 0).0 {
                MemoryAdd::Full => {
                    rep.skipped += 1;
                    rep.log.push(format!(
                        "the bank is full ({MEMORY_CAP}): the rest is not imported"
                    ));
                    break;
                }
                MemoryAdd::Duplicate => {
                    if dup == DupPolicy::Update {
                        rep.loaded += 1;
                    } else {
                        rep.skipped += 1;
                    }
                }
                MemoryAdd::Added => rep.loaded += 1,
            }
        }
        rep
    }

    /// Save as JSON (atomic).
    pub fn save(&self, path: &Path) -> std::io::Result<()> {
        util::write_atomic(path, self.to_json().as_bytes())
    }

    /// Load `memories.json`; a missing file is an empty bank. A file that
    /// cannot be read at all is copied to `<name>.corrupt` first, so the
    /// next save does not lose it.
    pub fn load(&mut self, path: &Path) -> LoadReport {
        self.v.clear();
        let Ok(bytes) = std::fs::read(path) else {
            return LoadReport::default();
        };
        let text = String::from_utf8_lossy(&bytes);
        if text.trim().is_empty() {
            return LoadReport::default();
        }
        let mut rep = self.from_json(&text);
        if !rep.ok() {
            let mut c = path.as_os_str().to_owned();
            c.push(".corrupt");
            let _ = std::fs::copy(path, &c);
            rep.log.push(format!(
                "the unreadable file was kept as {}",
                Path::new(&c).display()
            ));
        }
        rep
    }
}

/// The OnAir CSV columns, in order.
pub const CSV_COLUMNS: [&str; 23] = [
    "name",
    "frequency_mhz",
    "mode",
    "sub_id",
    "family",
    "std",
    "sample_rate_hz",
    "bandwidth_hz",
    "radio",
    "lna",
    "vga",
    "amp",
    "gain_db",
    "group",
    "tags",
    "notes",
    "colour",
    "last_used",
    "created",
    "favourite",
    "scan",
    "dwell_s",
    "options",
];

/// "%.10g" of the C++.
fn num(v: f64) -> String {
    if v == v.trunc() && v.abs() < 1e15 {
        format!("{}", v as i64)
    } else {
        let s = format!("{v:.10}");
        let s = s.trim_end_matches('0').trim_end_matches('.');
        s.to_string()
    }
}

fn nz(v: f64) -> String {
    if v != 0.0 { num(v) } else { String::new() }
}

fn q(s: &str) -> String {
    serde_json::to_string(s).unwrap_or_else(|_| "\"\"".into())
}

fn entry_json(m: &Memory) -> String {
    let mut o = format!("{{\"freqHz\":{}", m.freq_hz);
    let mut s = |k: &str, v: &str| {
        if !v.is_empty() {
            o.push_str(&format!(",\"{k}\":{}", q(v)));
        }
    };
    s("name", &m.name);
    s("mode", &m.mode);
    s("subId", &m.sub_id);
    if m.family >= 0 {
        o.push_str(&format!(",\"family\":{}", m.family));
    }
    let n = |o: &mut String, k: &str, v: f64| {
        if v != 0.0 && v.is_finite() {
            o.push_str(&format!(",\"{k}\":{}", num(v)));
        }
    };
    n(&mut o, "stdMode", m.std_mode as f64);
    n(&mut o, "sampleRateHz", m.sample_rate_hz);
    n(&mut o, "bandwidthHz", m.bandwidth_hz);
    if !m.radio.is_empty() {
        o.push_str(&format!(",\"radio\":{}", q(&m.radio)));
    }
    if m.has_gain {
        o.push_str(&format!(
            ",\"gain\":{{\"lna\":{},\"vga\":{},\"amp\":{},\"db\":{}}}",
            m.lna,
            m.vga,
            m.amp,
            num(m.gain_db)
        ));
    }
    if !m.options.is_empty() {
        let kv: Vec<String> = m
            .options
            .iter()
            .map(|(k, v)| format!("{}:{}", q(k), q(v)))
            .collect();
        o.push_str(&format!(",\"options\":{{{}}}", kv.join(",")));
    }
    for (k, v) in [("group", &m.group), ("tags", &m.tags), ("notes", &m.notes)] {
        if !v.is_empty() {
            o.push_str(&format!(",\"{k}\":{}", q(v)));
        }
    }
    n(&mut o, "colour", m.colour as f64);
    n(&mut o, "lastUsed", m.last_used as f64);
    n(&mut o, "created", m.created as f64);
    if m.favourite {
        o.push_str(",\"favourite\":true");
    }
    if m.scan {
        o.push_str(",\"scan\":true");
    }
    n(&mut o, "dwellSec", m.dwell_sec);
    o.push('}');
    o
}

fn as_f64(v: &Value) -> Option<f64> {
    match v {
        Value::Number(n) => n.as_f64().filter(|x| x.is_finite()),
        Value::String(s) => s.trim().parse::<f64>().ok().filter(|x| x.is_finite()),
        _ => None,
    }
}

fn num_of(e: &Value, k: &str) -> f64 {
    e.get(k).and_then(as_f64).unwrap_or(0.0)
}

fn text_of(e: &Value, k: &str) -> String {
    match e.get(k) {
        Some(Value::String(s)) => s.clone(),
        Some(Value::Number(n)) => n.to_string(),
        Some(Value::Bool(b)) => b.to_string(),
        _ => String::new(),
    }
}

fn bool_of(e: &Value, k: &str) -> bool {
    match e.get(k) {
        Some(Value::Bool(b)) => *b,
        Some(Value::Number(n)) => n.as_f64().unwrap_or(0.0) != 0.0,
        Some(Value::String(s)) => s == "1" || s.eq_ignore_ascii_case("true"),
        _ => false,
    }
}

/// One JSON entry; Err when it has no usable frequency.
pub(crate) fn entry_from(e: &Value) -> Result<Memory, &'static str> {
    if !e.is_object() {
        return Err("not an object");
    }
    let hz = e.get("freqHz").and_then(as_f64).unwrap_or(-1.0);
    if !(1.0..1e13).contains(&hz) {
        return Err("no usable freqHz");
    }
    let mut m = Memory {
        freq_hz: (hz + 0.5) as u64,
        name: text_of(e, "name"),
        mode: text_of(e, "mode"),
        sub_id: text_of(e, "subId"),
        family: e.get("family").and_then(as_f64).unwrap_or(-1.0) as i32,
        std_mode: num_of(e, "stdMode") as i32,
        sample_rate_hz: num_of(e, "sampleRateHz").max(0.0),
        bandwidth_hz: num_of(e, "bandwidthHz").max(0.0),
        radio: text_of(e, "radio"),
        group: text_of(e, "group"),
        tags: text_of(e, "tags"),
        notes: text_of(e, "notes"),
        colour: num_of(e, "colour").clamp(0.0, 16_777_215.0) as u32,
        last_used: num_of(e, "lastUsed") as i64,
        created: num_of(e, "created") as i64,
        favourite: bool_of(e, "favourite"),
        scan: bool_of(e, "scan"),
        dwell_sec: num_of(e, "dwellSec").max(0.0),
        ..Default::default()
    };
    if let Some(g) = e.get("gain").filter(|g| g.is_object()) {
        m.has_gain = true;
        m.lna = num_of(g, "lna") as i32;
        m.vga = num_of(g, "vga") as i32;
        m.amp = bool_of(g, "amp");
        m.gain_db = num_of(g, "db");
    }
    if let Some(Value::Object(o)) = e.get("options") {
        for (k, v) in o {
            let v = match v {
                Value::String(s) => s.clone(),
                Value::Null => String::new(),
                other => other.to_string(),
            };
            m.options.insert(k.clone(), v);
        }
    }
    Ok(m)
}

/// The entries of a JSON text that is cut or damaged: every complete
/// object of the "memories" array before the damage (an object cut in the
/// middle is left out).
fn salvage_json(text: &str) -> Value {
    let start = text
        .find("\"memories\"")
        .and_then(|i| text[i..].find('[').map(|j| i + j + 1))
        .or_else(|| {
            text.trim_start()
                .starts_with('[')
                .then(|| text.find('[').unwrap_or(0) + 1)
        });
    let Some(mut i) = start else {
        return Value::Null;
    };
    let b = text.as_bytes();
    let mut out = Vec::new();
    loop {
        while i < b.len() && (b[i].is_ascii_whitespace() || b[i] == b',') {
            i += 1;
        }
        if i >= b.len() || b[i] != b'{' {
            break;
        }
        // find the end of this object (strings and nesting respected)
        let (mut depth, mut in_str, mut esc, mut j) = (0i32, false, false, i);
        let mut end = None;
        while j < b.len() {
            let c = b[j];
            if in_str {
                if esc {
                    esc = false;
                } else if c == b'\\' {
                    esc = true;
                } else if c == b'"' {
                    in_str = false;
                }
            } else if c == b'"' {
                in_str = true;
            } else if c == b'{' {
                depth += 1;
            } else if c == b'}' {
                depth -= 1;
                if depth == 0 {
                    end = Some(j + 1);
                    break;
                }
            }
            j += 1;
        }
        let Some(e) = end else { break };
        match serde_json::from_str::<Value>(&text[i..e]) {
            Ok(v) => out.push(v),
            Err(_) => break,
        }
        i = e;
    }
    serde_json::json!({ "memories": out })
}

fn opt_enc(s: &str) -> String {
    let mut o = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '%' => o.push_str("%25"),
            ';' => o.push_str("%3B"),
            '=' => o.push_str("%3D"),
            c => o.push(c),
        }
    }
    o
}

fn opt_dec(s: &str) -> String {
    let b = s.as_bytes();
    let mut o = Vec::with_capacity(b.len());
    let mut i = 0;
    while i < b.len() {
        if b[i] == b'%'
            && i + 2 < b.len()
            && b[i + 1].is_ascii_hexdigit()
            && b[i + 2].is_ascii_hexdigit()
            && let Ok(v) = u8::from_str_radix(&s[i + 1..i + 3], 16)
        {
            o.push(v);
            i += 3;
            continue;
        }
        o.push(b[i]);
        i += 1;
    }
    String::from_utf8_lossy(&o).into_owned()
}

/// A column key: lower case without spaces, '_', '-', '(' and ')'.
pub(crate) fn col_key(s: &str) -> String {
    s.trim()
        .chars()
        .filter(|c| !matches!(c, ' ' | '_' | '-' | '(' | ')'))
        .flat_map(char::to_lowercase)
        .collect()
}

/// Our CSV (with a header) or `frequency,name` lines.
pub(crate) fn from_csv(text: &str, rep: &mut LoadReport, def_group: &str) -> Vec<Memory> {
    let rows = csv_rows(text, delim_of(text));
    let mut out = Vec::new();
    if rows.is_empty() {
        return out;
    }
    let mut col: BTreeMap<String, usize> = BTreeMap::new();
    for (i, c) in rows[0].iter().enumerate() {
        col.entry(col_key(c)).or_insert(i);
    }
    let any_freq = rows[0].iter().any(|c| {
        parse_freq(c).is_some() && c.trim().chars().next().is_some_and(|c| c.is_ascii_digit())
    });
    let header = !any_freq
        && [
            "frequencymhz",
            "frequency",
            "freq",
            "frequencyhz",
            "freqhz",
            "mhz",
        ]
        .iter()
        .any(|k| col.contains_key(*k));
    let at = |r: &[String], names: &[&str]| -> Option<String> {
        names
            .iter()
            .find_map(|n| col.get(*n).and_then(|&i| r.get(i)).cloned())
    };
    for (ri, r) in rows.iter().enumerate().skip(usize::from(header)) {
        let mut m = Memory {
            family: -1,
            ..Default::default()
        };
        let mut ok = false;
        if !header {
            if let Some(hz) = r.first().and_then(|c| parse_freq(c)) {
                m.freq_hz = hz;
                m.name = r.get(1).map(|s| s.trim().to_string()).unwrap_or_default();
                ok = true;
            } else if let Some(hz) = r.get(1).and_then(|c| parse_freq(c)) {
                m.freq_hz = hz;
                m.name = r[0].trim().to_string();
                ok = true;
            }
        } else {
            if let Some(f) = at(r, &["frequencymhz", "frequency", "freq", "mhz"]) {
                let mhz_col = col.contains_key("frequencymhz") || col.contains_key("mhz");
                if mhz_col && !f.is_empty() && f.chars().all(|c| "0123456789.,- ".contains(c)) {
                    if let Ok(d) = f.trim().replace(',', ".").parse::<f64>()
                        && d > 0.0
                        && d < 1e7
                    {
                        m.freq_hz = (d * 1e6 + 0.5) as u64;
                        ok = true;
                    }
                } else if let Some(hz) = parse_freq(&f) {
                    m.freq_hz = hz;
                    ok = true;
                }
            } else if let Some(f) = at(r, &["frequencyhz", "freqhz", "hz"])
                && let Ok(d) = f.trim().parse::<f64>()
                && (1.0..1e13).contains(&d)
            {
                m.freq_hz = (d + 0.5) as u64;
                ok = true;
            }
            if ok {
                let s = |n: &[&str]| at(r, n).unwrap_or_default();
                let d = |n: &[&str]| {
                    at(r, n)
                        .and_then(|v| v.trim().parse::<f64>().ok())
                        .filter(|v| v.is_finite())
                        .unwrap_or(0.0)
                };
                let b = |n: &[&str]| {
                    let v = s(n).trim().to_lowercase();
                    matches!(v.as_str(), "1" | "true" | "yes" | "x" | "*")
                };
                m.name = s(&["name", "label", "description", "title"]);
                m.mode = s(&["mode", "modeid"]);
                m.sub_id = s(&["subid", "submode"]);
                let fam = s(&["family"]);
                m.family = fam.trim().parse().unwrap_or(-1);
                m.std_mode = d(&["std", "stdmode"]) as i32;
                m.sample_rate_hz = d(&["samplerate", "sampleratehz"]).max(0.0);
                m.bandwidth_hz = d(&["bandwidthhz", "bandwidth", "bw"]).max(0.0);
                m.radio = s(&["radio", "device"]);
                let (lna, vga, gdb, amp) = (
                    s(&["lna"]),
                    s(&["vga"]),
                    s(&["gaindb", "gain"]),
                    s(&["amp"]),
                );
                if !lna.is_empty() || !vga.is_empty() || !gdb.is_empty() || !amp.is_empty() {
                    m.has_gain = true;
                    m.lna = lna.trim().parse().unwrap_or(0);
                    m.vga = vga.trim().parse().unwrap_or(0);
                    m.amp = b(&["amp"]);
                    m.gain_db = gdb.trim().parse().unwrap_or(0.0);
                }
                m.group = s(&["group"]);
                m.tags = s(&["tags", "tag"]);
                m.notes = s(&["notes", "comment", "comments"]);
                let co = s(&["colour", "color"]);
                let co = co.trim();
                if !co.is_empty() {
                    m.colour = u32::from_str_radix(co.trim_start_matches('#'), 16).unwrap_or(0)
                        & 0xFF_FFFF;
                }
                m.last_used = d(&["lastused"]) as i64;
                m.created = d(&["created"]) as i64;
                m.favourite = b(&["favourite", "favorite", "fav"]);
                m.scan = b(&["scan"]);
                m.dwell_sec = d(&["dwells", "dwell", "dwellsec"]).max(0.0);
                for kv in s(&["options"]).split(';') {
                    if let Some((k, v)) = kv.split_once('=')
                        && !k.is_empty()
                    {
                        m.options.insert(opt_dec(k), opt_dec(v));
                    }
                }
            }
        }
        if !ok {
            rep.skipped += 1;
            rep.log
                .push(format!("skipped CSV line {}: no frequency", ri + 1));
            continue;
        }
        if m.group.is_empty() {
            m.group = def_group.into();
        }
        out.push(m);
    }
    out
}

// ------------------------------------------------------------------ recall

/// What a recall changes. The app (or a test) implements it; the order of
/// the calls is the contract: the mode first (the options and gains belong
/// to it), then the options, the gains, the sample rate, and the frequency
/// last.
pub trait MemoryHost {
    /// The mode is in this program.
    fn has_mode(&self, mode: &str) -> bool;
    /// Err: refused, with the reason.
    fn set_mode(&mut self, m: &Memory) -> Result<(), String>;
    fn set_option(&mut self, key: &str, value: &str);
    fn set_gains(&mut self, m: &Memory);
    fn set_sample_rate(&mut self, hz: f64);
    fn set_frequency(&mut self, hz: u64);
}

/// What a recall did.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct RecallResult {
    pub ok: bool,
    pub mode_changed: bool,
    pub note: String,
}

/// Recall a memory (see [`MemoryHost`] for the order). `with_mode` false:
/// the frequency only.
pub fn recall(h: &mut dyn MemoryHost, m: &Memory, with_mode: bool) -> RecallResult {
    let mut r = RecallResult::default();
    if with_mode && !m.mode.is_empty() {
        if !h.has_mode(&m.mode) {
            r.note = format!("this mode is not in this build of OnAir: {}", m.mode);
            return r;
        }
        if let Err(note) = h.set_mode(m) {
            r.note = note;
            return r;
        }
        r.mode_changed = true;
        for (k, v) in &m.options {
            h.set_option(k, v);
        }
        if m.has_gain {
            h.set_gains(m);
        }
        if m.sample_rate_hz > 0.0 {
            h.set_sample_rate(m.sample_rate_hz);
        }
    }
    h.set_frequency(m.freq_hz);
    r.ok = true;
    r
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn freq_text_and_parse() {
        assert_eq!(freq_mhz_text(162_400_000), "162.400");
        assert_eq!(freq_mhz_text(162_412_500), "162.4125");
        assert_eq!(freq_mhz_text(7_074_001), "7.074001");
        assert_eq!(parse_freq("162.4"), Some(162_400_000));
        assert_eq!(parse_freq("162,4"), Some(162_400_000));
        assert_eq!(parse_freq("162.4 MHz"), Some(162_400_000));
        assert_eq!(parse_freq("146520 kHz"), Some(146_520_000));
        assert_eq!(parse_freq("7074000"), Some(7_074_000));
        assert_eq!(parse_freq("1.2GHz"), Some(1_200_000_000));
        assert_eq!(parse_freq("abc"), None);
        assert_eq!(parse_freq("12 parsecs"), None);
        assert_eq!(parse_freq("-5"), None);
        assert_eq!(parse_freq(""), None);
    }

    fn sample() -> MemoryBank {
        let mut b = MemoryBank::default();
        let mut m = Memory::new("NOAA 1", 162_400_000, "fm");
        m.tags = "weather, noaa".into();
        m.group = "Weather".into();
        b.add(m, DupPolicy::Keep, 100);
        let mut m = Memory::new("AIS A", 161_975_000, "ais");
        m.favourite = true;
        m.group = "Marine".into();
        m.has_gain = true;
        m.lna = 24;
        m.vga = 20;
        m.amp = true;
        m.gain_db = 33.5;
        m.options.insert("width".into(), "a=b;c%".into());
        m.colour = 0x12ab34;
        m.notes = "quote \" and, comma\nline".into();
        b.add(m, DupPolicy::Keep, 100);
        b.add(
            Memory::new("FT8 20m", 14_074_000, "ft8"),
            DupPolicy::Keep,
            100,
        );
        b
    }

    #[test]
    fn bank_model() {
        let mut b = sample();
        assert_eq!(b.len(), 3);
        // duplicates
        let (w, id) = b.add(Memory::new("x", 162_400_000, "fm"), DupPolicy::Skip, 0);
        assert_eq!((w, id), (MemoryAdd::Duplicate, 1));
        let mut up = b.find(1).unwrap().clone();
        up.name = "NOAA renamed".into();
        up.notes = "n".into();
        up.created = 5;
        b.add(up, DupPolicy::Update, 0);
        assert_eq!(b.find(1).unwrap().name, "NOAA renamed");
        assert_eq!(b.find(1).unwrap().created, 100);
        // search
        let q = |t: &str| MemoryQuery {
            text: t.into(),
            ..Default::default()
        };
        assert_eq!(b.search(&q("162")), vec![0]);
        assert_eq!(b.search(&q("161.9")), vec![1]);
        assert_eq!(b.search(&q("weather")), vec![0]);
        let tq = MemoryQuery {
            tag: "NOAA".into(),
            ..Default::default()
        };
        assert_eq!(b.search(&tq), vec![0]);
        assert_eq!(
            b.view(&MemoryQuery::default(), MemorySort::Frequency, false, false),
            vec![2, 1, 0]
        );
        assert_eq!(
            b.view(&MemoryQuery::default(), MemorySort::Name, false, true),
            vec![1, 2, 0]
        );
        // remove and undo
        let (m, pos) = b.remove(2).unwrap();
        assert_eq!(b.len(), 2);
        b.restore(m, pos);
        assert_eq!(b.all()[1].id, 2);
        assert!(b.move_to(0, 2));
        assert_eq!(b.all()[2].id, 1);
        b.touch(3, 500);
        b.touch(1, 600);
        assert_eq!(b.recent(5), vec![2, 1]);
        assert_eq!(b.groups(), vec!["Marine".to_string(), "Weather".into()]);
        b.sort_in_place(MemorySort::Frequency, false);
        assert_eq!(b.all()[0].freq_hz, 14_074_000);
    }

    fn same(a: &Memory, b: &Memory) -> bool {
        let mut a = a.clone();
        a.id = b.id;
        a == *b
    }

    #[test]
    fn json_and_csv_round_trip() {
        let b = sample();
        let mut c = MemoryBank::default();
        let rep = c.from_json(&b.to_json());
        assert!(rep.ok() && rep.loaded == 3, "{rep:?}");
        for (x, y) in b.all().iter().zip(c.all()) {
            assert!(same(x, y), "{x:?}\n{y:?}");
        }
        let mut d = MemoryBank::default();
        let rep = d.import_text(&b.to_csv(), DupPolicy::Keep, "");
        assert_eq!(rep.loaded, 3, "{rep:?}");
        for (x, y) in b.all().iter().zip(d.all()) {
            assert!(same(x, y), "{x:?}\n{y:?}");
        }
    }

    /// Files as the C++ program writes them (memory_io.cpp).
    #[test]
    fn reads_the_cpp_files() {
        let json = r#"{"format":"onair-memories","version":1,"memories":[
{"freqHz":162400000,"name":"NOAA","mode":"fm","family":3,"sampleRateHz":2400000,"gain":{"lna":16,"vga":20,"amp":false,"db":0},"options":{"deemph":"75"},"group":"WX","tags":"a,b","colour":16711680,"lastUsed":1700000000,"created":1690000000,"favourite":true,"scan":true,"dwellSec":2.5},
{"name":"no frequency"},
{"freqHz":"446006250","mode":"nfm","futureField":[1,2]}
]}"#;
        let mut b = MemoryBank::default();
        let rep = b.from_json(json);
        assert_eq!((rep.loaded, rep.skipped), (2, 1));
        let m = &b.all()[0];
        assert_eq!(m.family, 3);
        assert!(m.has_gain && m.lna == 16 && !m.amp);
        assert_eq!(m.options["deemph"], "75");
        assert_eq!(m.colour, 0xFF0000);
        assert!(m.favourite && m.scan);
        assert_eq!(m.dwell_sec, 2.5);
        assert_eq!(b.all()[1].freq_hz, 446_006_250);

        let csv = "name;frequency_mhz;mode;lna;vga;amp;gain_db;group;colour;favourite;options\r\n\
                   \"Tower; main\";118,100;am;8;10;1;;Air;#00FF00;x;\"squelch=-60;mode%3Dx=y%25\"\r\n\
                   bad;;am\r\n";
        let mut b = MemoryBank::default();
        let rep = b.import_text(csv, DupPolicy::Keep, "Default");
        assert_eq!((rep.loaded, rep.skipped), (1, 1), "{rep:?}");
        let m = &b.all()[0];
        assert_eq!(m.name, "Tower; main");
        assert_eq!(m.freq_hz, 118_100_000);
        assert!(m.has_gain && m.amp && m.lna == 8);
        assert_eq!(m.colour, 0x00FF00);
        assert!(m.favourite);
        assert_eq!(m.options["squelch"], "-60");
        assert_eq!(m.options["mode=x"], "y%");

        // plain lines, no header: MHz, kHz, Hz and name first
        let mut b = MemoryBank::default();
        let rep = b.import_text(
            "145.500,Calling\n7074 kHz,FT8\nPMR 1,446.00625\n",
            DupPolicy::Keep,
            "",
        );
        assert_eq!(rep.loaded, 3);
        assert_eq!(b.all()[1].freq_hz, 7_074_000);
        assert_eq!(b.all()[2].name, "PMR 1");
        assert_eq!(b.all()[2].freq_hz, 446_006_250);
    }

    #[test]
    fn damaged_json_loads_what_it_can() {
        let b = sample();
        let text = b.to_json();
        let cut = &text[..text.len() - 20];
        let mut c = MemoryBank::default();
        let rep = c.from_json(cut);
        assert!(rep.ok());
        assert_eq!(c.len(), 2); // the 3rd is cut
        let mut c = MemoryBank::default();
        assert!(!c.from_json("{\"memories\":[{\"freq").ok());
        assert!(!c.from_json("nonsense").ok());
        assert!(!c.import_text("", DupPolicy::Keep, "").ok());
    }

    #[test]
    fn save_load_corrupt() {
        let d = crate::util::TempDir::new("mem");
        let p = d.path().join("memories.json");
        let b = sample();
        b.save(&p).unwrap();
        let mut c = MemoryBank::default();
        assert_eq!(c.load(&p).loaded, 3);
        std::fs::write(&p, "{{{{").unwrap();
        let rep = c.load(&p);
        assert!(!rep.ok());
        assert!(d.path().join("memories.json.corrupt").exists());
        assert_eq!(c.load(&d.path().join("missing.json")).loaded, 0);
    }

    #[derive(Default)]
    struct Host(Vec<String>);
    impl MemoryHost for Host {
        fn has_mode(&self, m: &str) -> bool {
            m != "nope"
        }
        fn set_mode(&mut self, m: &Memory) -> Result<(), String> {
            self.0.push(format!("mode {}", m.mode));
            Ok(())
        }
        fn set_option(&mut self, k: &str, v: &str) {
            self.0.push(format!("opt {k}={v}"));
        }
        fn set_gains(&mut self, m: &Memory) {
            self.0.push(format!("gain {}", m.lna));
        }
        fn set_sample_rate(&mut self, hz: f64) {
            self.0.push(format!("rate {hz}"));
        }
        fn set_frequency(&mut self, hz: u64) {
            self.0.push(format!("freq {hz}"));
        }
    }

    #[test]
    fn recall_order() {
        let mut m = Memory::new("x", 100_000_000, "fm");
        m.options.insert("a".into(), "1".into());
        m.has_gain = true;
        m.lna = 8;
        m.sample_rate_hz = 2e6;
        let mut h = Host::default();
        let r = recall(&mut h, &m, true);
        assert!(r.ok && r.mode_changed);
        assert_eq!(
            h.0,
            [
                "mode fm",
                "opt a=1",
                "gain 8",
                "rate 2000000",
                "freq 100000000"
            ]
        );
        let mut h = Host::default();
        recall(&mut h, &m, false);
        assert_eq!(h.0, ["freq 100000000"]);
        m.mode = "nope".into();
        let mut h = Host::default();
        let r = recall(&mut h, &m, true);
        assert!(!r.ok && h.0.is_empty());
    }
}
