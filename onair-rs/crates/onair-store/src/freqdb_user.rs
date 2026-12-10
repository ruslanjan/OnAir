// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The user's part of the frequency database: own entries, import and
//! export. Port of the user functions of core/src/channels/freq_db.cpp
//! (freqImportText, freqImportSchedule, freqExportCsv, freqExportJson).
//!
//! The files are memory-bank files (JSON or CSV), so the Memory window
//! reads them too. A broadcast schedule (EiBi, and HFCC / Aoki style
//! lists) gives one entry for each line.

use crate::freqdb::{FreqEntry, ParseReport, to_memory};
use crate::memory::{DupPolicy, Memory, MemoryBank};
use std::collections::HashSet;

/// The mode of an entry that has no mode.
pub const GENERAL: &str = "general";

/// Identifies an entry: frequency and mode.
pub fn key(e: &FreqEntry) -> String {
    format!("{}|{}", e.hz, e.mode)
}

/// The entry that a memory stands for (the group is the region, the tags
/// are the category).
pub fn from_memory(m: &Memory) -> FreqEntry {
    FreqEntry {
        hz: m.freq_hz,
        mode: m.mode.clone(),
        name: m.name.clone(),
        region: m.group.clone(),
        category: m.tags.clone(),
        notes: m.notes.clone(),
        source: String::new(),
        bw_hz: m.bandwidth_hz,
    }
}

fn bank_of(v: &[FreqEntry]) -> MemoryBank {
    let mut b = MemoryBank::default();
    for e in v {
        b.add(to_memory(e), DupPolicy::Keep, 0);
    }
    b
}

/// The entries as a memory-bank JSON file.
pub fn export_json(v: &[FreqEntry]) -> String {
    bank_of(v).to_json()
}

/// The entries as a memory-bank CSV file.
pub fn export_csv(v: &[FreqEntry]) -> String {
    bank_of(v).to_csv()
}

/// Read a JSON or CSV file of Export (or of the Memory window), a plain
/// list of "frequency,name" lines (MHz), or a broadcast schedule. Entries
/// on a frequency and mode that `into` has already are skipped.
pub fn import_text(text: &str, into: &mut Vec<FreqEntry>) -> ParseReport {
    if looks_like_schedule(text) {
        return import_schedule(text, into);
    }
    let mut rep = ParseReport::default();
    let mut b = MemoryBank::default();
    let r = b.import_text(text, DupPolicy::Skip, "");
    rep.log = r.log;
    rep.skipped = r.skipped;
    if let Some(e) = r.error {
        rep.log.push(e);
        return rep;
    }
    let mut have: HashSet<String> = into.iter().map(key).collect();
    for m in b.all() {
        let mut e = from_memory(m);
        if e.mode.is_empty() {
            e.mode = GENERAL.into();
        }
        if e.hz == 0 || !have.insert(key(&e)) {
            rep.skipped += 1;
            continue;
        }
        into.push(e);
        rep.loaded += 1;
    }
    rep
}

// ------------------------------------------------------------ schedules

fn split_delim(line: &str, d: char) -> Vec<String> {
    let (mut f, mut cur, mut quoted) = (Vec::new(), String::new(), false);
    for c in line.chars() {
        if c == '"' {
            quoted = !quoted;
        } else if c == d && !quoted {
            f.push(std::mem::take(&mut cur));
        } else {
            cur.push(c);
        }
    }
    f.push(cur);
    f.iter().map(|x| x.trim().to_string()).collect()
}

/// The delimiter that the line has most often (`;` when none).
fn delim_of(line: &str) -> char {
    let mut best = (';', 0);
    for d in [';', '\t', '|', ','] {
        let n = line.matches(d).count();
        if n > best.1 {
            best = (d, n);
        }
    }
    best.0
}

fn data_lines(text: &str) -> impl Iterator<Item = &str> {
    text.lines()
        .map(|l| l.trim_end_matches('\r'))
        .filter(|l| !l.trim().is_empty() && !l.starts_with('#'))
}

/// The number at the start of the text (as C `atof`), or 0.
fn leading_number(s: &str) -> f64 {
    let t = s.trim_start();
    let end = t
        .char_indices()
        .find(|&(i, c)| !(c.is_ascii_digit() || c == '.' || (i == 0 && (c == '-' || c == '+'))))
        .map_or(t.len(), |(i, _)| i);
    t[..end].parse().unwrap_or(0.0)
}

/// "hhmm-hhmm" at the start of the text.
fn is_time_range(s: &str) -> bool {
    let Some((a, b)) = s.split_once('-') else {
        return false;
    };
    let digits = |x: &str| x.trim().chars().next().is_some_and(|c| c.is_ascii_digit());
    digits(a) && digits(b)
}

/// True for a broadcast schedule file (EiBi with or without its header
/// line, HFCC and Aoki style lists).
pub fn looks_like_schedule(text: &str) -> bool {
    let Some(l) = data_lines(text).next() else {
        return false;
    };
    if l.starts_with('[') || l.starts_with('{') {
        return false;
    }
    let lo = l.to_lowercase();
    let d = delim_of(l);
    if d == ',' {
        return false;
    }
    if lo.contains("khz") && (lo.contains("station") || lo.contains("time")) {
        return true;
    }
    // EiBi without its header: kHz;hhmm-hhmm;days;ITU;station;language;target;...
    let f = split_delim(l, d);
    f.len() >= 7 && leading_number(&f[0]) > 0.0 && is_time_range(&f[1])
}

/// What a column holds, from its header text.
fn role_of(header: &str) -> &'static str {
    let mut x = header.to_lowercase();
    // the EiBi header has the column width: "kHz:75;Time(UTC):93;..."
    if let Some((name, width)) = x.rsplit_once(':')
        && !width.is_empty()
        && width.bytes().all(|b| b.is_ascii_digit())
    {
        x = name.to_string();
    }
    let has = |k: &str| x.contains(k);
    if has("khz") || x == "freq" || x == "frequency" {
        "freq"
    } else if has("time") || x == "utc" {
        "time"
    } else if has("day") {
        "days"
    } else if x == "itu" || has("country") || has("ctry") {
        "itu"
    } else if has("station") || has("broadcaster") || x == "name" {
        "station"
    } else if has("lng") || has("lang") {
        "lang"
    } else if has("target") || has("area") {
        "target"
    } else if has("remark") || has("note") {
        "notes"
    } else if x == "p" || has("power") || has("kw") {
        "power"
    } else if has("az") {
        "azimuth"
    } else {
        ""
    }
}

/// The column order of an EiBi file without a header line.
const EIBI: [&str; 11] = [
    "freq", "time", "days", "itu", "station", "lang", "target", "notes", "power", "start", "stop",
];

/// Read a broadcast schedule: one entry for each line, every column kept
/// in the notes. A line that `into` has already (same frequency, name and
/// notes) is skipped.
pub fn import_schedule(text: &str, into: &mut Vec<FreqEntry>) -> ParseReport {
    let mut rep = ParseReport::default();
    let sig = |e: &FreqEntry| format!("{}|{}|{}", key(e), e.name, e.notes);
    let mut have: HashSet<String> = into.iter().map(sig).collect();
    let (mut d, mut head, mut roles): (char, Vec<String>, Vec<&str>) =
        (';', Vec::new(), Vec::new());
    for (n, line) in data_lines(text).enumerate() {
        if n == 0 {
            d = delim_of(line);
            let f = split_delim(line, d);
            if leading_number(&f[0]) <= 0.0 && line.to_lowercase().contains("khz") {
                roles = f.iter().map(|h| role_of(h)).collect();
                head = f;
                continue;
            }
            roles = EIBI.to_vec();
        }
        let f = split_delim(line, d);
        let (mut khz, mut other) = (0.0, String::new());
        let mut v: [&str; 9] = [""; 9]; // time days itu station lang target notes power azimuth
        for (i, (x, r)) in f.iter().zip(&roles).enumerate() {
            if x.is_empty() {
                continue;
            }
            let slot = [
                "time", "days", "itu", "station", "lang", "target", "notes", "power", "azimuth",
            ]
            .iter()
            .position(|k| k == r);
            if *r == "freq" {
                khz = leading_number(x);
            } else if let Some(s) = slot {
                v[s] = x;
            } else if !r.is_empty() || !head.is_empty() {
                let label = head
                    .get(i)
                    .filter(|h| !h.is_empty())
                    .map_or(*r, String::as_str);
                if !other.is_empty() {
                    other.push_str("; ");
                }
                if !label.is_empty() {
                    other.push_str(label);
                    other.push(' ');
                }
                other.push_str(x);
            }
        }
        if khz <= 0.0 || khz > 30_000_000.0 {
            rep.skipped += 1;
            continue;
        }
        let mut notes = String::new();
        let mut add = |label: &str, x: String| {
            if !x.is_empty() {
                if !notes.is_empty() {
                    notes.push_str("; ");
                }
                notes.push_str(label);
                notes.push_str(&x);
            }
        };
        let with_unit = |x: &str, unit: &str| {
            if x.is_empty() {
                String::new()
            } else {
                format!("{x} {unit}")
            }
        };
        add("", with_unit(v[0], "UTC"));
        add("days ", v[1].into());
        add("lang ", v[4].into());
        add("target ", v[5].into());
        add("power ", with_unit(v[7], "kW"));
        add("azimuth ", v[8].into());
        add("", v[6].into());
        add("", other);
        let e = FreqEntry {
            hz: (khz * 1000.0).round() as u64,
            mode: GENERAL.into(),
            name: if v[3].is_empty() {
                "(unnamed broadcast)".into()
            } else {
                v[3].into()
            },
            region: v[2].into(),
            category: "broadcast".into(),
            notes,
            source: "imported broadcast schedule".into(),
            bw_hz: 10_000.0,
        };
        if !have.insert(sig(&e)) {
            rep.skipped += 1;
            continue;
        }
        into.push(e);
        rep.loaded += 1;
    }
    if rep.loaded == 0 && rep.skipped == 0 {
        rep.log.push("no schedule lines found".into());
    }
    rep
}

#[cfg(test)]
mod tests {
    use super::*;

    fn entry(hz: u64, mode: &str, name: &str) -> FreqEntry {
        FreqEntry {
            hz,
            mode: mode.into(),
            name: name.into(),
            region: "EU".into(),
            category: "pmr".into(),
            ..Default::default()
        }
    }

    #[test]
    fn export_and_import_round_trip() {
        let v = vec![
            entry(446_006_250, "nfm", "PMR 1"),
            entry(162_400_000, "nfm", "Weather"),
        ];
        for text in [export_json(&v), export_csv(&v)] {
            let mut back = Vec::new();
            let rep = import_text(&text, &mut back);
            assert_eq!((rep.loaded, rep.skipped), (2, 0), "{text}");
            assert_eq!(back[0].hz, 446_006_250);
            assert_eq!(
                (back[0].region.as_str(), back[0].category.as_str()),
                ("EU", "pmr")
            );
            // a second import adds nothing
            let rep = import_text(&text, &mut back);
            assert_eq!((rep.loaded, rep.skipped, back.len()), (0, 2, 2));
        }
    }

    #[test]
    fn plain_lines_get_the_general_mode() {
        let mut v = Vec::new();
        let rep = import_text("145.5,Calling\n433.5,ISM\n", &mut v);
        assert_eq!(rep.loaded, 2, "{:?}", rep.log);
        assert_eq!(
            (v[0].hz, v[0].mode.as_str(), v[0].name.as_str()),
            (145_500_000, GENERAL, "Calling")
        );
        let mut none = Vec::new();
        assert_eq!(import_text("", &mut none).loaded, 0);
    }

    #[test]
    fn eibi_schedule_without_header() {
        let text = "6070;0000-2400;;D;Channel 292;D;Eu;Rohrbach;10\n\
                    9420;0500-0800;Mo-Fr;GRC;Voice of Greece;GR;Eu;;100\n\
                    0;bad;;;;;;\n";
        assert!(looks_like_schedule(text));
        let mut v = Vec::new();
        let rep = import_schedule(text, &mut v);
        assert_eq!((rep.loaded, rep.skipped), (2, 1));
        assert_eq!(
            (v[0].hz, v[0].name.as_str(), v[0].region.as_str()),
            (6_070_000, "Channel 292", "D")
        );
        assert_eq!(
            v[0].notes,
            "0000-2400 UTC; lang D; target Eu; power 10 kW; Rohrbach"
        );
        assert_eq!(
            v[1].notes,
            "0500-0800 UTC; days Mo-Fr; lang GR; target Eu; power 100 kW"
        );
        assert_eq!(import_text(text, &mut v).loaded, 0); // the same lines again
    }

    #[test]
    fn schedule_with_header() {
        let text = "kHz:75;Time(UTC):93;Days:59;ITU:49;Station:201;Lng:49;Target:62;Remarks:135;P:35;Start:60;Stop:60\n\
                    15770;1400-1500;Sa;USA;WRMI;E;NAm;;100;0101;3112\n";
        assert!(looks_like_schedule(text));
        let mut v = Vec::new();
        assert_eq!(import_text(text, &mut v).loaded, 1);
        assert_eq!(v[0].name, "WRMI");
        assert!(
            v[0].notes.ends_with("Start:60 0101; Stop:60 3112"),
            "{}",
            v[0].notes
        );
        assert!(!looks_like_schedule("145.5,Calling\n"));
        assert!(!looks_like_schedule("[{\"name\":\"x\"}]"));
    }
}
