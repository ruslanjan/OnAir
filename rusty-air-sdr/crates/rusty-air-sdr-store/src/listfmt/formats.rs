// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl ListFormat {
    pub const ALL: [ListFormat; 6] = [
        ListFormat::RustyAirSdrJson,
        ListFormat::RustyAirSdrCsv,
        ListFormat::SdrppJson,
        ListFormat::SdrSharpXml,
        ListFormat::SdrCsv,
        ListFormat::ChirpCsv,
    ];

    pub fn name(self) -> &'static str {
        match self {
            ListFormat::RustyAirSdrJson => "RustyAirSDR JSON",
            ListFormat::RustyAirSdrCsv => "RustyAirSDR CSV",
            ListFormat::SdrppJson => "SDR++ Frequency Manager JSON",
            ListFormat::SdrSharpXml => "SDR# frequency list (XML)",
            ListFormat::SdrCsv => "Frequency list CSV (SDRangel / SDR#)",
            ListFormat::ChirpCsv => "CHIRP CSV",
            ListFormat::Unknown => "Unknown",
        }
    }

    pub fn ext(self) -> &'static str {
        match self {
            ListFormat::RustyAirSdrJson | ListFormat::SdrppJson => "json",
            ListFormat::SdrSharpXml => "xml",
            _ => "csv",
        }
    }
}

pub(super) fn demod_by_key(k: &str) -> Option<&'static Demod> {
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

pub(super) fn demod_from_chirp(s: &str) -> String {
    let l = s.trim().to_lowercase();
    DEMODS
        .iter()
        .find(|d| d.chirp.to_lowercase() == l)
        .map(|d| d.key.to_string())
        .unwrap_or(l)
}

pub(super) fn demod_of(m: &Memory) -> String {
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
pub(super) fn set_demod(m: &mut Memory, key: &str) {
    m.options.insert("demod".into(), key.into());
    if matches!(key, "nfm" | "wfm" | "fm") {
        m.mode = "fm".into();
    }
}

pub(super) fn hz_from_mhz(s: &str) -> Option<u64> {
    let d: f64 = s.trim().replace(',', ".").parse().ok()?;
    (d > 0.0 && d < 1e7).then(|| (d * 1e6).round() as u64)
}

pub(super) fn blank() -> Memory {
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

pub(super) fn write_sdrpp(v: &[Memory]) -> String {
    let mut names: Vec<String> = Vec::new();
    let mut by: BTreeMap<String, Vec<&Memory>> = BTreeMap::new();
    for m in v {
        let g = if m.group.is_empty() {
            "RustyAirSDR".to_string()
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

pub(super) fn parse_sharp(text: &str, rep: &mut LoadReport, def_group: &str) -> Vec<Memory> {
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

pub(super) fn write_sharp(v: &[Memory]) -> String {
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

pub(super) fn write_sdr_csv(v: &[Memory]) -> String {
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

pub(super) fn header_map(row: &[String]) -> BTreeMap<String, usize> {
    let mut col = BTreeMap::new();
    for (i, c) in row.iter().enumerate() {
        col.entry(col_key(c)).or_insert(i);
    }
    col
}

pub(super) fn parse_sdr_csv(text: &str, rep: &mut LoadReport, def_group: &str) -> Vec<Memory> {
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
