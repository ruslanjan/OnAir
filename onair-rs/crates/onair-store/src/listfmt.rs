// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Frequency list formats of other programs, the import preview with merge
//! rules, "My lists" (the groups of the bank) and the built-in lists. Port of
//! core/src/channels/memory_formats.cpp.
//!
//! Formats:
//! * OnAir JSON and OnAir CSV ([`crate::memory`]).
//! * SDR++ Frequency Manager JSON:
//!   `{"lists":{name:{"bookmarks":{name:{frequency,bandwidth,mode}}}}}`
//!   (mode 0 NFM, 1 WFM, 2 AM, 3 DSB, 4 USB, 5 CW, 6 LSB, 7 RAW).
//! * SDR# `frequencies.xml`: `<MemoryEntry>` with IsFavourite, Name,
//!   Frequency (Hz), DetectorType, Shift, FilterBandwidth, GroupName, Notes.
//! * A plain frequency CSV: `Group,Name,Frequency (Hz),Mode,Bandwidth (Hz),
//!   Comment` (columns found by name, in any order).
//! * CHIRP CSV (`Location,Name,Frequency,Duplex,Offset,Tone,...`).
//!
//! What a format cannot hold is kept in the memory's options (`duplex`,
//! `offsetHz`, `tone`, `rToneHz`, `cToneHz`, `dtcs`, `tstepKHz`, `demod`,
//! `location`), so a round trip through CHIRP or SDR# keeps a repeater tone.

use crate::memory::{
    DupPolicy, LoadReport, MEMORY_CAP, Memory, MemoryAdd, MemoryBank, MemoryQuery, col_key,
    freq_mhz_text, parse_freq,
};
use crate::util::{csv_cell, csv_rows, delim_of, num_text};
use serde_json::Value;
use std::collections::BTreeMap;

/// A list format.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ListFormat {
    #[default]
    Unknown,
    OnAirJson,
    OnAirCsv,
    SdrppJson,
    SdrSharpXml,
    SdrCsv,
    ChirpCsv,
}

impl ListFormat {
    pub const ALL: [ListFormat; 6] = [
        ListFormat::OnAirJson,
        ListFormat::OnAirCsv,
        ListFormat::SdrppJson,
        ListFormat::SdrSharpXml,
        ListFormat::SdrCsv,
        ListFormat::ChirpCsv,
    ];

    pub fn name(self) -> &'static str {
        match self {
            ListFormat::OnAirJson => "OnAir JSON",
            ListFormat::OnAirCsv => "OnAir CSV",
            ListFormat::SdrppJson => "SDR++ Frequency Manager JSON",
            ListFormat::SdrSharpXml => "SDR# frequency list (XML)",
            ListFormat::SdrCsv => "Frequency list CSV (SDRangel / SDR#)",
            ListFormat::ChirpCsv => "CHIRP CSV",
            ListFormat::Unknown => "Unknown",
        }
    }

    pub fn ext(self) -> &'static str {
        match self {
            ListFormat::OnAirJson | ListFormat::SdrppJson => "json",
            ListFormat::SdrSharpXml => "xml",
            _ => "csv",
        }
    }
}

struct Demod {
    key: &'static str,
    sdrpp: i64,
    sharp: &'static str,
    chirp: &'static str,
}

const DEMODS: [Demod; 9] = [
    Demod {
        key: "nfm",
        sdrpp: 0,
        sharp: "NFM",
        chirp: "NFM",
    },
    Demod {
        key: "wfm",
        sdrpp: 1,
        sharp: "WFM",
        chirp: "WFM",
    },
    Demod {
        key: "am",
        sdrpp: 2,
        sharp: "AM",
        chirp: "AM",
    },
    Demod {
        key: "dsb",
        sdrpp: 3,
        sharp: "DSB",
        chirp: "DSB",
    },
    Demod {
        key: "usb",
        sdrpp: 4,
        sharp: "USB",
        chirp: "USB",
    },
    Demod {
        key: "cw",
        sdrpp: 5,
        sharp: "CW",
        chirp: "CW",
    },
    Demod {
        key: "lsb",
        sdrpp: 6,
        sharp: "LSB",
        chirp: "LSB",
    },
    Demod {
        key: "raw",
        sdrpp: 7,
        sharp: "RAW",
        chirp: "RAW",
    },
    Demod {
        key: "fm",
        sdrpp: 0,
        sharp: "NFM",
        chirp: "FM",
    },
];

fn demod_by_key(k: &str) -> Option<&'static Demod> {
    DEMODS.iter().find(|d| d.key == k)
}

fn demod_from_sharp(s: &str) -> String {
    let l = s.trim().to_lowercase();
    DEMODS
        .iter()
        .find(|d| d.sharp.to_lowercase() == l)
        .map(|d| d.key.to_string())
        .unwrap_or(l)
}

fn demod_from_chirp(s: &str) -> String {
    let l = s.trim().to_lowercase();
    DEMODS
        .iter()
        .find(|d| d.chirp.to_lowercase() == l)
        .map(|d| d.key.to_string())
        .unwrap_or(l)
}

fn demod_of(m: &Memory) -> String {
    if let Some(d) = m.options.get("demod").filter(|d| !d.is_empty()) {
        return d.clone();
    }
    match m.mode.as_str() {
        "fm" => if m.bandwidth_hz >= 100_000.0 {
            "wfm"
        } else {
            "nfm"
        }
        .into(),
        "am" => "am".into(),
        _ => String::new(),
    }
}

/// The neutral demodulator key goes to the options; the FM kinds also set
/// mode "fm".
fn set_demod(m: &mut Memory, key: &str) {
    m.options.insert("demod".into(), key.into());
    if matches!(key, "nfm" | "wfm" | "fm") {
        m.mode = "fm".into();
    }
}

fn hz_from_mhz(s: &str) -> Option<u64> {
    let d: f64 = s.trim().replace(',', ".").parse().ok()?;
    (d > 0.0 && d < 1e7).then(|| (d * 1e6).round() as u64)
}

fn blank() -> Memory {
    Memory {
        family: -1,
        ..Default::default()
    }
}

// ---------------------------------------------------------------- SDR++

pub(crate) fn parse_sdrpp(root: &Value, rep: &mut LoadReport) -> Vec<Memory> {
    let mut out = Vec::new();
    let Some(lists) = root.get("lists").and_then(Value::as_object) else {
        return out;
    };
    for (lname, l) in lists {
        let Some(bm) = l.get("bookmarks").and_then(Value::as_object) else {
            continue;
        };
        for (bname, b) in bm {
            let hz = b.get("frequency").and_then(Value::as_f64).unwrap_or(-1.0);
            if !(1.0..1e13).contains(&hz) {
                rep.skipped += 1;
                rep.log
                    .push(format!("skipped SDR++ bookmark \"{bname}\": no frequency"));
                continue;
            }
            let mut m = blank();
            m.name = bname.clone();
            m.freq_hz = (hz + 0.5) as u64;
            m.group = lname.clone();
            if let Some(bw) = b
                .get("bandwidth")
                .and_then(Value::as_f64)
                .filter(|b| *b > 0.0)
            {
                m.bandwidth_hz = bw;
            }
            if let Some(md) = b.get("mode").and_then(Value::as_f64)
                && let Some(d) = DEMODS.iter().find(|d| d.sdrpp == md as i64)
            {
                set_demod(&mut m, d.key);
            }
            out.push(m);
        }
    }
    out
}

fn write_sdrpp(v: &[Memory]) -> String {
    let mut names: Vec<String> = Vec::new();
    let mut by: BTreeMap<String, Vec<&Memory>> = BTreeMap::new();
    for m in v {
        let g = if m.group.is_empty() {
            "OnAir".to_string()
        } else {
            m.group.clone()
        };
        if !by.contains_key(&g) {
            names.push(g.clone());
        }
        by.entry(g).or_default().push(m);
    }
    let q = |s: &str| serde_json::to_string(s).unwrap_or_default();
    let mut o = String::from("{\n  \"lists\": {");
    for (li, name) in names.iter().enumerate() {
        o.push_str(if li > 0 { ",\n    " } else { "\n    " });
        o.push_str(&format!(
            "{}: {{\n      \"showOnWaterfall\": true,\n      \"bookmarks\": {{",
            q(name)
        ));
        let mut used: BTreeMap<String, u32> = BTreeMap::new();
        for (i, m) in by[name].iter().enumerate() {
            let mut nm = if m.name.is_empty() {
                format!("{} MHz", freq_mhz_text(m.freq_hz))
            } else {
                m.name.clone()
            };
            let n = used.entry(nm.clone()).or_default();
            *n += 1;
            if *n > 1 {
                // bookmark names are object keys: unique inside a list
                nm = format!("{nm} ({n})");
            }
            let d = demod_by_key(&demod_of(m)).map(|d| d.sdrpp).unwrap_or(0);
            o.push_str(if i > 0 { ",\n        " } else { "\n        " });
            o.push_str(&format!(
                "{}: {{\"frequency\": {}, \"bandwidth\": {}, \"mode\": {d}}}",
                q(&nm),
                m.freq_hz,
                num_text(
                    if m.bandwidth_hz > 0.0 {
                        m.bandwidth_hz
                    } else {
                        12_500.0
                    },
                    0
                )
            ));
        }
        o.push_str("\n      }\n    }");
    }
    o.push_str(&format!(
        "\n  }},\n  \"selectedList\": {}\n}}\n",
        q(names.first().map(String::as_str).unwrap_or("General"))
    ));
    o
}

// ---------------------------------------------------------------- SDR#

fn xml_unescape(s: &str) -> String {
    let mut o = String::with_capacity(s.len());
    let mut rest = s;
    while let Some(i) = rest.find('&') {
        o.push_str(&rest[..i]);
        rest = &rest[i..];
        let Some(end) = rest.find(';').filter(|e| *e <= 10) else {
            o.push('&');
            rest = &rest[1..];
            continue;
        };
        let ent = &rest[1..end];
        let c = match ent {
            "amp" => Some('&'),
            "lt" => Some('<'),
            "gt" => Some('>'),
            "quot" => Some('"'),
            "apos" => Some('\''),
            _ => ent
                .strip_prefix("#x")
                .and_then(|h| u32::from_str_radix(h, 16).ok())
                .or_else(|| ent.strip_prefix('#').and_then(|d| d.parse().ok()))
                .and_then(char::from_u32),
        };
        match c {
            Some(c) => {
                o.push(c);
                rest = &rest[end + 1..];
            }
            None => {
                o.push('&');
                rest = &rest[1..];
            }
        }
    }
    o.push_str(rest);
    o
}

/// The escaping of XML text and attribute values; control characters other
/// than tab, CR and LF are dropped.
pub fn xml_escape(s: &str) -> String {
    let mut o = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '&' => o.push_str("&amp;"),
            '<' => o.push_str("&lt;"),
            '>' => o.push_str("&gt;"),
            '"' => o.push_str("&quot;"),
            '\'' => o.push_str("&apos;"),
            c if (c as u32) < 0x20 && !matches!(c, '\t' | '\n' | '\r') => {}
            c => o.push(c),
        }
    }
    o
}

/// The text of each child element of one element body: `<Name>x</Name>`.
fn xml_children(body: &str) -> BTreeMap<String, String> {
    let mut m = BTreeMap::new();
    let mut rest = body;
    while let Some(i) = rest.find('<') {
        rest = &rest[i + 1..];
        let Some(end) = rest.find('>') else { break };
        let tag = &rest[..end];
        if tag.starts_with('/') || tag.starts_with('?') || tag.starts_with('!') {
            rest = &rest[end + 1..];
            continue;
        }
        let self_closing = tag.ends_with('/');
        let name = tag
            .trim_end_matches('/')
            .split_whitespace()
            .next()
            .unwrap_or("")
            .to_string();
        rest = &rest[end + 1..];
        if self_closing {
            m.insert(name, String::new());
            continue;
        }
        let close = format!("</{name}>");
        if let Some(c) = rest.find(&close) {
            m.insert(name, xml_unescape(rest[..c].trim()));
            rest = &rest[c + close.len()..];
        }
    }
    m
}

fn parse_sharp(text: &str, rep: &mut LoadReport, def_group: &str) -> Vec<Memory> {
    let mut out = Vec::new();
    if !text
        .trim_start_matches('\u{feff}')
        .trim_start()
        .starts_with('<')
    {
        rep.error = Some("not valid XML".into());
        return out;
    }
    let mut rest = text;
    let mut n = 0;
    while let Some(i) = rest.find("<MemoryEntry") {
        let after = &rest[i + "<MemoryEntry".len()..];
        let Some(gt) = after.find('>') else { break };
        let Some(end) = after.find("</MemoryEntry>") else {
            break;
        };
        let body = if gt < end { &after[gt + 1..end] } else { "" };
        rest = &after[end + "</MemoryEntry>".len()..];
        n += 1;
        let c = xml_children(body);
        let get = |k: &str| c.get(k).cloned().unwrap_or_default();
        let Some(hz) = get("Frequency")
            .trim()
            .parse::<f64>()
            .ok()
            .filter(|h| *h >= 1.0 && *h < 1e13)
        else {
            rep.skipped += 1;
            rep.log
                .push(format!("skipped SDR# entry {n}: no frequency"));
            continue;
        };
        let mut m = blank();
        m.freq_hz = (hz + 0.5) as u64;
        m.name = get("Name");
        m.group = get("GroupName");
        m.notes = get("Notes");
        if m.group.is_empty() {
            m.group = def_group.into();
        }
        let fav = get("IsFavourite").to_lowercase();
        m.favourite = fav == "true" || fav == "1";
        if let Ok(bw) = get("FilterBandwidth").trim().parse::<f64>()
            && bw > 0.0
        {
            m.bandwidth_hz = bw;
        }
        let dm = demod_from_sharp(&get("DetectorType"));
        if !dm.is_empty() {
            set_demod(&mut m, &dm);
        }
        if let Ok(shift) = get("Shift").trim().parse::<f64>()
            && shift != 0.0
        {
            m.options.insert("offsetHz".into(), num_text(shift, 0));
        }
        out.push(m);
    }
    out
}

fn write_sharp(v: &[Memory]) -> String {
    let mut o = String::from(
        "<?xml version=\"1.0\"?>\n<ArrayOfMemoryEntry xmlns:xsi=\"http://www.w3.org/2001/XMLSchema-instance\" xmlns:xsd=\"http://www.w3.org/2001/XMLSchema\">\n",
    );
    for m in v {
        let d = demod_by_key(&demod_of(m)).map(|d| d.sharp).unwrap_or("NFM");
        let shift = m
            .options
            .get("offsetHz")
            .and_then(|s| s.parse::<f64>().ok())
            .map(|v| num_text(v, 0))
            .unwrap_or_else(|| "0".into());
        o.push_str(&format!(
            "  <MemoryEntry>\n    <IsFavourite>{}</IsFavourite>\n    <Name>{}</Name>\n    <Frequency>{}</Frequency>\n    <DetectorType>{d}</DetectorType>\n    <Shift>{shift}</Shift>\n    <FilterBandwidth>{}</FilterBandwidth>\n    <GroupName>{}</GroupName>\n    <Notes>{}</Notes>\n  </MemoryEntry>\n",
            m.favourite,
            xml_escape(&m.name),
            m.freq_hz,
            num_text(if m.bandwidth_hz > 0.0 { m.bandwidth_hz } else { 12_500.0 }, 0),
            xml_escape(&m.group),
            xml_escape(&m.notes)
        ));
    }
    o.push_str("</ArrayOfMemoryEntry>\n");
    o
}

// ---------------------------------------------------------------- plain CSV

const SDR_CSV_HEADER: &str = "Group,Name,Frequency (Hz),Mode,Bandwidth (Hz),Comment";

fn write_sdr_csv(v: &[Memory]) -> String {
    let mut o = format!("{SDR_CSV_HEADER}\r\n");
    for m in v {
        let dm = demod_of(m);
        let c = [
            m.group.clone(),
            m.name.clone(),
            m.freq_hz.to_string(),
            if dm.is_empty() { m.mode.clone() } else { dm },
            if m.bandwidth_hz > 0.0 {
                num_text(m.bandwidth_hz, 0)
            } else {
                String::new()
            },
            m.notes.clone(),
        ];
        let line: Vec<String> = c.iter().map(|x| csv_cell(x)).collect();
        o.push_str(&line.join(","));
        o.push_str("\r\n");
    }
    o
}

fn header_map(row: &[String]) -> BTreeMap<String, usize> {
    let mut col = BTreeMap::new();
    for (i, c) in row.iter().enumerate() {
        col.entry(col_key(c)).or_insert(i);
    }
    col
}

fn parse_sdr_csv(text: &str, rep: &mut LoadReport, def_group: &str) -> Vec<Memory> {
    let rows = csv_rows(text, delim_of(text));
    let mut out = Vec::new();
    let Some(head) = rows.first() else {
        return out;
    };
    let col = header_map(head);
    let at = |r: &[String], names: &[&str]| -> Option<String> {
        names
            .iter()
            .find_map(|n| col.get(*n).and_then(|&i| r.get(i)))
            .map(|s| s.trim().to_string())
    };
    for (ri, r) in rows.iter().enumerate().skip(1) {
        let mut m = blank();
        let hz = if let Some(f) = at(r, &["frequencyhz", "freqhz", "hz"]) {
            f.parse::<f64>()
                .ok()
                .filter(|d| *d >= 1.0 && *d < 1e13)
                .map(|d| (d + 0.5) as u64)
        } else if let Some(f) = at(r, &["frequencymhz", "freqmhz", "mhz"]) {
            hz_from_mhz(&f)
        } else {
            at(r, &["frequency", "freq"]).and_then(|f| parse_freq(&f))
        };
        let Some(hz) = hz else {
            rep.skipped += 1;
            rep.log
                .push(format!("skipped CSV line {}: no frequency", ri + 1));
            continue;
        };
        m.freq_hz = hz;
        let s = |n: &[&str]| at(r, n).unwrap_or_default();
        m.name = s(&["name", "label", "title"]);
        m.group = s(&["group", "groupname", "list", "category"]);
        if m.group.is_empty() {
            m.group = def_group.into();
        }
        m.notes = s(&["comment", "comments", "notes", "description"]);
        let md = s(&["mode", "modulation", "demod", "detector"]);
        if !md.is_empty() {
            set_demod(&mut m, &demod_from_sharp(&md));
        }
        let bw = s(&["bandwidthhz", "bandwidth", "filterbandwidth", "bw"]).replace(',', ".");
        if let Ok(b) = bw.parse::<f64>()
            && b > 0.0
            && b.is_finite()
        {
            // a bare 12.5 is kHz
            m.bandwidth_hz = if b < 1000.0 { b * 1000.0 } else { b };
        }
        out.push(m);
    }
    out
}

// ---------------------------------------------------------------- CHIRP

const CHIRP_HEADER: &str = "Location,Name,Frequency,Duplex,Offset,Tone,rToneFreq,cToneFreq,DtcsCode,DtcsPolarity,RxDtcsCode,CrossMode,Mode,TStep,Skip,Power,Comment,URCALL,RPT1CALL,RPT2CALL,DVCODE";

fn parse_chirp(text: &str, rep: &mut LoadReport, def_group: &str) -> Vec<Memory> {
    let rows = csv_rows(text, ',');
    let mut out = Vec::new();
    let Some(head) = rows.first() else {
        return out;
    };
    let col = header_map(head);
    let cell = |r: &[String], k: &str| -> String {
        col.get(k)
            .and_then(|&i| r.get(i))
            .map(|s| s.trim().to_string())
            .unwrap_or_default()
    };
    for (ri, r) in rows.iter().enumerate().skip(1) {
        let Some(hz) = hz_from_mhz(&cell(r, "frequency")) else {
            rep.skipped += 1;
            rep.log
                .push(format!("skipped CHIRP line {}: no frequency", ri + 1));
            continue;
        };
        let mut m = blank();
        m.freq_hz = hz;
        m.name = cell(r, "name");
        m.notes = cell(r, "comment");
        m.group = def_group.into();
        m.mode = "fm".into();
        let dm = demod_from_chirp(&cell(r, "mode"));
        if !dm.is_empty() {
            set_demod(&mut m, &dm);
        }
        let mut opt = |k: &str, v: String| {
            if !v.is_empty() {
                m.options.insert(k.into(), v);
            }
        };
        opt("duplex", cell(r, "duplex"));
        if let Some(off) = hz_from_mhz(&cell(r, "offset")).filter(|o| *o > 0) {
            opt("offsetHz", off.to_string());
        }
        opt("tone", cell(r, "tone"));
        opt("rToneHz", cell(r, "rtonefreq"));
        opt("cToneHz", cell(r, "ctonefreq"));
        opt("dtcs", cell(r, "dtcscode"));
        opt("tstepKHz", cell(r, "tstep"));
        opt("location", cell(r, "location"));
        // "S": the radio's scan skips it
        m.scan = cell(r, "skip").is_empty();
        out.push(m);
    }
    out
}

fn write_chirp(v: &[Memory]) -> String {
    let mut o = format!("{CHIRP_HEADER}\r\n");
    for (loc, m) in v.iter().enumerate() {
        let opt = |k: &str, def: &str| m.options.get(k).cloned().unwrap_or_else(|| def.into());
        let off_hz: u64 = opt("offsetHz", "0").parse().unwrap_or(0);
        let d = demod_by_key(&demod_of(m)).map(|d| d.chirp).unwrap_or("FM");
        let name: String = m.name.chars().take(16).collect();
        let c = [
            loc.to_string(),
            name,
            freq_mhz_text(m.freq_hz),
            opt("duplex", ""),
            format!("{:.6}", off_hz as f64 / 1e6),
            opt("tone", ""),
            opt("rToneHz", "88.5"),
            opt("cToneHz", "88.5"),
            opt("dtcs", "023"),
            "NN".into(),
            "023".into(),
            "Tone->Tone".into(),
            d.into(),
            opt("tstepKHz", "5.00"),
            if m.scan { String::new() } else { "S".into() },
            "5.0W".into(),
            m.notes.clone(),
            String::new(),
            String::new(),
            String::new(),
            String::new(),
        ];
        let line: Vec<String> = c.iter().map(|x| csv_cell(x)).collect();
        o.push_str(&line.join(","));
        o.push_str("\r\n");
    }
    o
}

// ---------------------------------------------------------------- detect, parse, write

/// The format of a text, from its first characters and its header row.
pub fn detect(text: &str) -> ListFormat {
    let t = text.trim_start_matches(['\u{feff}', ' ', '\t', '\r', '\n']);
    match t.chars().next() {
        None => return ListFormat::Unknown,
        Some('[') => return ListFormat::OnAirJson,
        Some('{') => {
            return match serde_json::from_str::<Value>(t) {
                Ok(v) if v.get("lists").is_some() => ListFormat::SdrppJson,
                _ if t.contains("\"lists\"") && !t.contains("\"memories\"") => {
                    ListFormat::SdrppJson
                }
                _ => ListFormat::OnAirJson,
            };
        }
        Some('<') => {
            return if t.contains("MemoryEntry") {
                ListFormat::SdrSharpXml
            } else {
                ListFormat::Unknown
            };
        }
        _ => {}
    }
    let first = t.lines().next().unwrap_or("");
    let head = csv_rows(first, delim_of(t));
    let col = head.first().map(|h| header_map(h)).unwrap_or_default();
    let has = |k: &str| col.contains_key(k);
    if has("location") && has("duplex") && has("frequency") {
        ListFormat::ChirpCsv
    } else if has("frequencymhz")
        && (has("subid") || has("family") || has("favourite") || has("options"))
    {
        ListFormat::OnAirCsv
    } else if has("frequencyhz")
        || has("freqhz")
        || ((has("frequency") || has("freq")) && (has("name") || has("group")))
    {
        ListFormat::SdrCsv
    } else {
        // "frequency,name" lines and the OnAir columns share one reader
        ListFormat::OnAirCsv
    }
}

/// The memories of a text, without a bank. `rep` lists what was skipped.
pub fn parse_list(
    text: &str,
    fmt: ListFormat,
    rep: &mut LoadReport,
    def_group: &str,
) -> Vec<Memory> {
    *rep = LoadReport::default();
    let fmt = if fmt == ListFormat::Unknown {
        detect(text)
    } else {
        fmt
    };
    let mut out = match fmt {
        ListFormat::SdrppJson => {
            match serde_json::from_str::<Value>(text.trim_start_matches('\u{feff}')) {
                Ok(v) => {
                    let mut o = parse_sdrpp(&v, rep);
                    for m in &mut o {
                        if m.group.is_empty() {
                            m.group = def_group.into();
                        }
                    }
                    o
                }
                Err(e) => {
                    rep.error = Some(format!("not valid JSON: {e}"));
                    return Vec::new();
                }
            }
        }
        ListFormat::SdrSharpXml => parse_sharp(text, rep, def_group),
        ListFormat::SdrCsv => parse_sdr_csv(text, rep, def_group),
        ListFormat::ChirpCsv => parse_chirp(text, rep, def_group),
        ListFormat::OnAirJson => {
            let mut b = MemoryBank::default();
            *rep = b.from_json(text);
            b.all().to_vec()
        }
        _ => {
            let mut b = MemoryBank::default();
            *rep = b.import_text(text, DupPolicy::Keep, def_group);
            b.all().to_vec()
        }
    };
    for m in &mut out {
        m.id = 0;
        if m.group.is_empty() {
            m.group = def_group.into();
        }
    }
    rep.loaded = out.len();
    if out.is_empty() && rep.error.is_none() {
        rep.error = Some("no frequencies found".into());
    }
    out
}

/// The memories as a file of a format.
pub fn write_list(v: &[Memory], fmt: ListFormat) -> String {
    match fmt {
        ListFormat::SdrppJson => write_sdrpp(v),
        ListFormat::SdrSharpXml => write_sharp(v),
        ListFormat::SdrCsv => write_sdr_csv(v),
        ListFormat::ChirpCsv => write_chirp(v),
        _ => {
            let mut b = MemoryBank::default();
            for m in v {
                b.add(m.clone(), DupPolicy::Keep, m.created.max(1));
            }
            if fmt == ListFormat::OnAirCsv {
                b.to_csv()
            } else {
                b.to_json()
            }
        }
    }
}

// ---------------------------------------------------------------- import preview

/// What to do with a row that the bank has already (same frequency and mode).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MergeRule {
    /// Add every row.
    #[default]
    KeepBoth,
    /// Leave such rows out.
    KeepExisting,
    /// The file's settings replace the bank's (id, order, created and the
    /// favourite flag stay).
    Replace,
    /// The bank keeps what it has; its empty fields come from the file; tags
    /// are joined.
    FillEmpty,
}

#[derive(Debug, Clone)]
pub struct ImportRow {
    pub m: Memory,
    pub duplicate: bool,
    pub existing_id: u64,
    /// The user may untick a row.
    pub take: bool,
}

#[derive(Debug, Clone, Default)]
pub struct ImportPreview {
    pub format: ListFormat,
    pub rows: Vec<ImportRow>,
    pub fresh: usize,
    pub duplicates: usize,
    pub rep: LoadReport,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ImportResult {
    pub added: usize,
    pub merged: usize,
    pub left: usize,
}

/// Read a file for the preview: each row knows if the bank (or an earlier
/// row of the file) has it already.
pub fn preview_import(
    bank: &MemoryBank,
    text: &str,
    fmt: ListFormat,
    def_group: &str,
) -> ImportPreview {
    let mut p = ImportPreview {
        format: if fmt == ListFormat::Unknown {
            detect(text)
        } else {
            fmt
        },
        ..Default::default()
    };
    let v = parse_list(text, p.format, &mut p.rep, def_group);
    for m in v {
        let (duplicate, existing_id) = match bank.find_duplicate(m.freq_hz, &m.mode, 0) {
            Some(d) => (true, d.id),
            None => (false, 0),
        };
        p.rows.push(ImportRow {
            m,
            duplicate,
            existing_id,
            take: true,
        });
    }
    for i in 0..p.rows.len() {
        if !p.rows[i].duplicate {
            let (fq, md) = (p.rows[i].m.freq_hz, p.rows[i].m.mode.clone());
            if p.rows[..i]
                .iter()
                .any(|r| !r.duplicate && r.m.freq_hz == fq && r.m.mode == md)
            {
                p.rows[i].duplicate = true;
            }
        }
        if p.rows[i].duplicate {
            p.duplicates += 1;
        } else {
            p.fresh += 1;
        }
    }
    p
}

/// Apply the ticked rows of a preview.
pub fn apply_import(bank: &mut MemoryBank, p: &ImportPreview, rule: MergeRule) -> ImportResult {
    let mut res = ImportResult::default();
    for r in &p.rows {
        if !r.take {
            res.left += 1;
            continue;
        }
        let mut m = r.m.clone();
        m.id = 0;
        let ex = if r.duplicate {
            bank.find_duplicate(m.freq_hz, &m.mode, 0).cloned()
        } else {
            None
        };
        let Some(ex) = ex.filter(|_| rule != MergeRule::KeepBoth) else {
            if bank.add(m, DupPolicy::Keep, 0).0 == MemoryAdd::Full {
                res.left += 1;
                break;
            }
            res.added += 1;
            continue;
        };
        match rule {
            MergeRule::KeepExisting => res.left += 1,
            MergeRule::Replace => {
                let mut n = m.clone();
                n.favourite = ex.favourite || m.favourite;
                if n.group.is_empty() {
                    n.group = ex.group.clone();
                }
                bank.update(ex.id, n);
                res.merged += 1;
            }
            _ => {
                let mut n = ex.clone();
                if n.name.is_empty() {
                    n.name = m.name.clone();
                }
                if n.notes.is_empty() {
                    n.notes = m.notes.clone();
                }
                if n.group.is_empty() {
                    n.group = m.group.clone();
                }
                if n.bandwidth_hz <= 0.0 {
                    n.bandwidth_hz = m.bandwidth_hz;
                }
                if n.colour == 0 {
                    n.colour = m.colour;
                }
                if !n.has_gain && m.has_gain {
                    n.has_gain = true;
                    n.lna = m.lna;
                    n.vga = m.vga;
                    n.amp = m.amp;
                    n.gain_db = m.gain_db;
                }
                for (k, v) in &m.options {
                    n.options.entry(k.clone()).or_insert_with(|| v.clone());
                }
                for t in m.tags.split(',').map(str::trim).filter(|t| !t.is_empty()) {
                    if !crate::memory::has_word(&n.tags, t) {
                        if !n.tags.is_empty() {
                            n.tags.push_str(", ");
                        }
                        n.tags.push_str(t);
                    }
                }
                n.favourite = ex.favourite || m.favourite;
                bank.update(ex.id, n);
                res.merged += 1;
            }
        }
    }
    let _ = MEMORY_CAP;
    res
}

// ---------------------------------------------------------------- My lists

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ListInfo {
    pub name: String,
    pub enabled: bool,
}

/// The lists (= the groups of the bank): enabled or not, and their order.
#[derive(Debug, Clone, Default)]
pub struct ListSet {
    v: Vec<ListInfo>,
    pub keep_empty: bool,
}

impl ListSet {
    pub fn lists(&self) -> &[ListInfo] {
        &self.v
    }

    /// A list for each group of the bank (new ones last, enabled); lists
    /// with no memory left go unless `keep_empty`.
    pub fn sync(&mut self, bank: &MemoryBank) {
        let g = bank.groups();
        for n in &g {
            if !self.v.iter().any(|l| &l.name == n) {
                self.v.push(ListInfo {
                    name: n.clone(),
                    enabled: true,
                });
            }
        }
        if !self.keep_empty {
            self.v.retain(|l| g.contains(&l.name));
        }
    }

    /// Unknown names and the empty group count as enabled.
    pub fn enabled(&self, name: &str) -> bool {
        name.is_empty()
            || self
                .v
                .iter()
                .find(|l| l.name == name)
                .is_none_or(|l| l.enabled)
    }

    pub fn set_enabled(&mut self, name: &str, on: bool) -> bool {
        match self.v.iter_mut().find(|l| l.name == name) {
            Some(l) => {
                l.enabled = on;
                true
            }
            None => false,
        }
    }

    pub fn move_to(&mut self, from: usize, to: usize) -> bool {
        if from >= self.v.len() || to >= self.v.len() {
            return false;
        }
        let x = self.v.remove(from);
        self.v.insert(to, x);
        true
    }

    /// Rename a list and the group of each memory in it.
    pub fn rename(&mut self, bank: &mut MemoryBank, from: &str, to: &str) -> bool {
        if from.is_empty() || to.is_empty() || from == to || self.v.iter().any(|l| l.name == to) {
            return false;
        }
        let ids: Vec<u64> = bank
            .all()
            .iter()
            .filter(|m| m.group == from)
            .map(|m| m.id)
            .collect();
        for id in ids {
            if let Some(m) = bank.find(id).cloned() {
                let mut c = m;
                c.group = to.into();
                bank.update(id, c);
            }
        }
        if let Some(l) = self.v.iter_mut().find(|l| l.name == from) {
            l.name = to.into();
        }
        true
    }

    /// Memories of enabled lists that match, lists in the set's order.
    pub fn visible(&self, bank: &MemoryBank, q: &MemoryQuery) -> Vec<usize> {
        let rank = |g: &str| -> usize {
            if g.is_empty() {
                return self.v.len() + 2;
            }
            self.v
                .iter()
                .position(|l| l.name == g)
                .unwrap_or(self.v.len() + 1)
        };
        let mut out: Vec<usize> = bank
            .search(q)
            .into_iter()
            .filter(|&i| self.enabled(&bank.all()[i].group))
            .collect();
        out.sort_by_key(|&i| rank(&bank.all()[i].group));
        out
    }

    /// The favourites of the enabled lists (at most `n`).
    pub fn quick_tune(&self, bank: &MemoryBank, n: usize) -> Vec<usize> {
        let q = MemoryQuery {
            favourites_only: true,
            ..Default::default()
        };
        let mut v = self.visible(bank, &q);
        v.truncate(n);
        v
    }

    pub fn to_json(&self) -> String {
        serde_json::json!({"format": "onair-lists", "version": 1, "lists": self.v}).to_string()
    }

    pub fn from_json(&mut self, text: &str) -> bool {
        let Ok(v) = serde_json::from_str::<Value>(text) else {
            return false;
        };
        let Some(a) = v.get("lists").and_then(Value::as_array) else {
            return false;
        };
        self.v = a
            .iter()
            .filter_map(|e| {
                let name = e.get("name")?.as_str()?.to_string();
                (!name.is_empty()).then(|| ListInfo {
                    name,
                    enabled: e.get("enabled").and_then(Value::as_bool).unwrap_or(true),
                })
            })
            .collect();
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rep() -> LoadReport {
        LoadReport::default()
    }

    #[test]
    fn sdrpp() {
        let text = r#"{"bookmarkDisplayMode":1,"lists":{"Air":{"showOnWaterfall":true,"bookmarks":{
            "Tower":{"bandwidth":8333.0,"frequency":118100000.0,"mode":2},
            "Bad":{"frequency":"x"}}},
            "Broadcast":{"bookmarks":{"Radio 1":{"bandwidth":200000.0,"frequency":99500000.0,"mode":1}}}},
            "selectedList":"Air"}"#;
        assert_eq!(detect(text), ListFormat::SdrppJson);
        let mut r = rep();
        let v = parse_list(text, ListFormat::Unknown, &mut r, "");
        assert_eq!((v.len(), r.skipped), (2, 1));
        let tower = v.iter().find(|m| m.name == "Tower").unwrap();
        assert_eq!(tower.freq_hz, 118_100_000);
        assert_eq!(tower.options["demod"], "am");
        assert_eq!(tower.group, "Air");
        let r1 = v.iter().find(|m| m.name == "Radio 1").unwrap();
        assert_eq!(r1.mode, "fm");
        assert_eq!(r1.options["demod"], "wfm");
        // round trip
        let out = write_list(&v, ListFormat::SdrppJson);
        let mut r = rep();
        let back = parse_list(&out, ListFormat::Unknown, &mut r, "");
        assert_eq!(back.len(), 2);
        // same names in one list get a number
        let twice = vec![v[0].clone(), v[0].clone()];
        let out = write_list(&twice, ListFormat::SdrppJson);
        assert!(out.contains("(2)"));
    }

    #[test]
    fn sdrsharp() {
        let text = r#"<?xml version="1.0"?>
<ArrayOfMemoryEntry xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance">
  <MemoryEntry>
    <IsFavourite>true</IsFavourite>
    <Name>Repeater &amp; co</Name>
    <Frequency>145600000</Frequency>
    <DetectorType>NFM</DetectorType>
    <Shift>-600000</Shift>
    <FilterBandwidth>12500</FilterBandwidth>
    <GroupName>Ham</GroupName>
    <Notes />
  </MemoryEntry>
  <MemoryEntry><Name>no freq</Name></MemoryEntry>
</ArrayOfMemoryEntry>"#;
        assert_eq!(detect(text), ListFormat::SdrSharpXml);
        let mut r = rep();
        let v = parse_list(text, ListFormat::Unknown, &mut r, "");
        assert_eq!((v.len(), r.skipped), (1, 1));
        let m = &v[0];
        assert_eq!(m.name, "Repeater & co");
        assert!(m.favourite);
        assert_eq!(m.options["offsetHz"], "-600000");
        assert_eq!(m.mode, "fm");
        let out = write_list(&v, ListFormat::SdrSharpXml);
        let back = parse_list(&out, ListFormat::Unknown, &mut rep(), "");
        assert_eq!(back[0].name, m.name);
        assert_eq!(back[0].options, m.options);
        assert_eq!(back[0].group, "Ham");
    }

    #[test]
    fn chirp() {
        let text = "Location,Name,Frequency,Duplex,Offset,Tone,rToneFreq,cToneFreq,DtcsCode,DtcsPolarity,Mode,TStep,Skip,Comment\r\n\
                    0,RPT1,145.600000,-,0.600000,Tone,88.5,88.5,023,NN,FM,12.50,,Local\r\n\
                    1,Simplex,145.500000,,0.000000,,88.5,88.5,023,NN,NFM,12.50,S,\r\n\
                    2,bad,,,,,,,,,,,,\r\n";
        assert_eq!(detect(text), ListFormat::ChirpCsv);
        let mut r = rep();
        let v = parse_list(text, ListFormat::Unknown, &mut r, "Radio");
        assert_eq!((v.len(), r.skipped), (2, 1));
        assert_eq!(v[0].options["duplex"], "-");
        assert_eq!(v[0].options["offsetHz"], "600000");
        assert_eq!(v[0].options["tone"], "Tone");
        assert!(v[0].scan && !v[1].scan);
        assert_eq!(v[0].group, "Radio");
        let out = write_list(&v, ListFormat::ChirpCsv);
        let back = parse_list(&out, ListFormat::Unknown, &mut rep(), "Radio");
        assert_eq!(back[0].options["duplex"], "-");
        assert_eq!(back[0].options["offsetHz"], "600000");
        assert_eq!(back[0].freq_hz, 145_600_000);
        assert!(!back[1].scan);
    }

    #[test]
    fn plain_csv() {
        let text = "Group;Name;Frequency (Hz);Mode;Bandwidth (Hz);Comment\n\
                    Air;Tower;118100000;AM;8,33;main\n\
                    ;x;;;;\n";
        assert_eq!(detect(text), ListFormat::SdrCsv);
        let mut r = rep();
        let v = parse_list(text, ListFormat::Unknown, &mut r, "");
        assert_eq!((v.len(), r.skipped), (1, 1));
        assert_eq!(v[0].bandwidth_hz, 8330.0);
        assert_eq!(v[0].mode, "");
        assert_eq!(v[0].options["demod"], "am");
        let out = write_list(&v, ListFormat::SdrCsv);
        assert!(out.starts_with(SDR_CSV_HEADER));
        assert_eq!(
            parse_list(&out, ListFormat::Unknown, &mut rep(), "").len(),
            1
        );
    }

    #[test]
    fn onair_formats_detected() {
        let mut b = MemoryBank::default();
        b.add(Memory::new("a", 1_000_000, "am"), DupPolicy::Keep, 1);
        assert_eq!(detect(&b.to_json()), ListFormat::OnAirJson);
        assert_eq!(detect(&b.to_csv()), ListFormat::OnAirCsv);
        assert_eq!(detect("145.5,Calling"), ListFormat::OnAirCsv);
        assert_eq!(detect(""), ListFormat::Unknown);
        assert_eq!(detect("<html>"), ListFormat::Unknown);
        for f in ListFormat::ALL {
            let out = write_list(b.all(), f);
            let v = parse_list(&out, ListFormat::Unknown, &mut rep(), "");
            assert_eq!(v.len(), 1, "{f:?}");
            assert_eq!(v[0].freq_hz, 1_000_000, "{f:?}");
        }
    }

    #[test]
    fn preview_and_merge() {
        let mut bank = MemoryBank::default();
        let mut m = Memory::new("Old", 145_500_000, "fm");
        m.favourite = true;
        m.tags = "ham".into();
        bank.add(m, DupPolicy::Keep, 1);
        let text = "name,frequency_mhz,mode,tags,notes,favourite\n\
                    New,145.5,fm,\"ham, calling\",note,\n\
                    Other,433.5,fm,,,\n\
                    Again,433.5,fm,,,\n";
        let p = preview_import(&bank, text, ListFormat::Unknown, "");
        assert_eq!((p.fresh, p.duplicates), (1, 2));
        let mut b1 = bank.clone();
        let r = apply_import(&mut b1, &p, MergeRule::KeepExisting);
        assert_eq!(
            r,
            ImportResult {
                added: 1,
                merged: 0,
                left: 2
            }
        );
        let mut b2 = bank.clone();
        let r = apply_import(&mut b2, &p, MergeRule::Replace);
        assert_eq!((r.added, r.merged), (1, 2));
        assert_eq!(b2.all()[0].name, "New");
        assert!(b2.all()[0].favourite);
        let mut b3 = bank.clone();
        apply_import(&mut b3, &p, MergeRule::FillEmpty);
        assert_eq!(b3.all()[0].name, "Old");
        assert_eq!(b3.all()[0].notes, "note");
        assert_eq!(b3.all()[0].tags, "ham, calling");
        let mut b4 = bank.clone();
        let mut p2 = p.clone();
        p2.rows[1].take = false;
        let r = apply_import(&mut b4, &p2, MergeRule::KeepBoth);
        assert_eq!((r.added, r.left), (2, 1));
    }

    #[test]
    fn my_lists() {
        let mut bank = MemoryBank::default();
        for (n, g, fav) in [
            ("a", "X", true),
            ("b", "Y", true),
            ("c", "", false),
            ("d", "X", false),
        ] {
            let mut m = Memory::new(n, 1_000_000 + n.len() as u64, "am");
            m.group = g.into();
            m.favourite = fav;
            bank.add(m, DupPolicy::Keep, 1);
        }
        let mut ls = ListSet::default();
        ls.sync(&bank);
        assert_eq!(ls.lists().len(), 2);
        assert!(ls.move_to(1, 0));
        let all = MemoryQuery::default();
        let names = |v: Vec<usize>| -> Vec<String> {
            v.iter().map(|&i| bank.all()[i].name.clone()).collect()
        };
        assert_eq!(names(ls.visible(&bank, &all)), ["b", "a", "d", "c"]);
        ls.set_enabled("Y", false);
        assert_eq!(names(ls.quick_tune(&bank, 5)), ["a"]);
        let json = ls.to_json();
        let mut ls2 = ListSet::default();
        assert!(ls2.from_json(&json));
        assert_eq!(ls2.lists(), ls.lists());
        assert!(ls.rename(&mut bank, "X", "Z"));
        assert_eq!(bank.all()[3].group, "Z");
        assert!(!ls.rename(&mut bank, "Z", "Y"));
    }
}
