// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The built-in frequency database (well-known frequencies of the modes:
//! calling channels, beacons, satellite downlinks ...) and the built-in
//! lists made from it. Port of core/src/channels/freq_db.cpp; the data is
//! the C++ `data/frequencies/*.tsv`, compiled in.
//!
//! Data file lines: `freq_mhz|name|bandwidth_khz|notes[|mode|region|category]`;
//! `@mode`, `@region`, `@category` and `@source` lines set the defaults for
//! the lines below them; `#` starts a comment.

use crate::memory::{Memory, freq_mhz_text};
use std::sync::OnceLock;

/// One known frequency.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct FreqEntry {
    pub hz: u64,
    /// The mode id a memory uses.
    pub mode: String,
    pub name: String,
    /// GLOBAL, EU, US, R1 ...
    pub region: String,
    pub category: String,
    pub notes: String,
    pub source: String,
    pub bw_hz: f64,
}

/// What a parse read.
#[derive(Debug, Clone, Default)]
pub struct ParseReport {
    pub loaded: usize,
    pub skipped: usize,
    pub log: Vec<String>,
}

const DATA: [&str; 10] = [
    include_str!("../data/frequencies/amateur.tsv"),
    include_str!("../data/frequencies/aviation.tsv"),
    include_str!("../data/frequencies/broadcast.tsv"),
    include_str!("../data/frequencies/cmmb.tsv"),
    include_str!("../data/frequencies/data.tsv"),
    include_str!("../data/frequencies/hf.tsv"),
    include_str!("../data/frequencies/marine.tsv"),
    include_str!("../data/frequencies/pmr.tsv"),
    include_str!("../data/frequencies/qo100.tsv"),
    include_str!("../data/frequencies/satellite.tsv"),
];

/// Parse a data file; bad lines are skipped with one log line each.
pub fn parse_tsv(text: &str, rep: &mut ParseReport) -> Vec<FreqEntry> {
    let mut out = Vec::new();
    let (mut mode, mut region, mut category, mut source) = (
        String::new(),
        "GLOBAL".to_string(),
        String::new(),
        String::new(),
    );
    for (n, raw) in text.lines().enumerate() {
        let line = raw.trim();
        let mut bad = |why: String| {
            rep.skipped += 1;
            rep.log.push(format!("line {}: {why}", n + 1));
        };
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        if let Some(d) = line.strip_prefix('@') {
            let (k, v) = d.split_once(' ').unwrap_or((d, ""));
            let v = v.trim().to_string();
            match k {
                "mode" => mode = v,
                "region" => region = v,
                "category" => category = v,
                "source" => source = v,
                _ => bad(format!("unknown directive @{k}")),
            }
            continue;
        }
        let f: Vec<&str> = line.split('|').map(str::trim).collect();
        if !(2..=7).contains(&f.len()) {
            bad("expected 2 to 7 fields".into());
            continue;
        }
        let Some(hz) = f[0]
            .parse::<f64>()
            .ok()
            .filter(|v| *v > 0.0 && *v <= 1e6)
            .map(|v| (v * 1e6).round() as u64)
        else {
            bad(format!("bad frequency '{}'", f[0]));
            continue;
        };
        if f[1].is_empty() {
            bad("no name".into());
            continue;
        }
        let mut e = FreqEntry {
            hz,
            name: f[1].into(),
            ..Default::default()
        };
        if let Some(b) = f.get(2).filter(|b| !b.is_empty()) {
            match b.parse::<f64>() {
                Ok(k) if k >= 0.0 && k.is_finite() => e.bw_hz = k * 1000.0,
                _ => {
                    bad("bad bandwidth".into());
                    continue;
                }
            }
        }
        let pick = |i: usize, def: &str| {
            f.get(i)
                .filter(|s| !s.is_empty())
                .map(|s| s.to_string())
                .unwrap_or_else(|| def.to_string())
        };
        e.notes = pick(3, "");
        e.mode = pick(4, &mode);
        e.region = pick(5, &region);
        e.category = pick(6, &category);
        e.source = source.clone();
        if e.mode.is_empty() {
            bad("no mode".into());
            continue;
        }
        out.push(e);
        rep.loaded += 1;
    }
    out
}

/// The built-in table, ordered by mode then frequency.
pub fn builtin() -> &'static [FreqEntry] {
    static V: OnceLock<Vec<FreqEntry>> = OnceLock::new();
    V.get_or_init(|| {
        let mut all = Vec::new();
        for (i, t) in DATA.iter().enumerate() {
            let mut rep = ParseReport::default();
            all.extend(parse_tsv(t, &mut rep));
            for l in rep.log {
                log::warn!("frequencies: file {i} {l}");
            }
        }
        all.sort_by(|a: &FreqEntry, b| a.mode.cmp(&b.mode).then(a.hz.cmp(&b.hz)));
        all
    })
}

/// A search of the table. Empty fields match everything.
#[derive(Debug, Clone, Default)]
pub struct FreqQuery {
    /// Words that must all match (name, notes, mode, region, category), or a
    /// frequency in MHz ("162.4", "14").
    pub text: String,
    pub mode: String,
    /// A region also lets the GLOBAL entries through.
    pub region: String,
    pub category: String,
}

pub fn matches(e: &FreqEntry, q: &FreqQuery) -> bool {
    if (!q.mode.is_empty() && e.mode != q.mode)
        || (!q.region.is_empty() && e.region != q.region && e.region != "GLOBAL")
        || (!q.category.is_empty() && e.category != q.category)
    {
        return false;
    }
    let hay = format!(
        "{} {} {} {} {}",
        e.name, e.notes, e.mode, e.region, e.category
    )
    .to_lowercase();
    let mhz = freq_mhz_text(e.hz);
    q.text.to_lowercase().split_whitespace().all(|w| {
        let w = w.replace(',', ".");
        let numeric = w.chars().all(|c| c.is_ascii_digit() || c == '.');
        hay.contains(&w) || (numeric && mhz.starts_with(&w))
    })
}

/// Indexes of the matches, by frequency then name.
pub fn search(v: &[FreqEntry], q: &FreqQuery) -> Vec<usize> {
    let mut r: Vec<usize> = (0..v.len()).filter(|&i| matches(&v[i], q)).collect();
    r.sort_by(|&a, &b| v[a].hz.cmp(&v[b].hz).then(v[a].name.cmp(&v[b].name)));
    r
}

/// Sorted distinct values: field 0 mode, 1 region, 2 category.
pub fn distinct(v: &[FreqEntry], field: u8) -> Vec<String> {
    let mut s: Vec<String> = v
        .iter()
        .map(|e| match field {
            0 => e.mode.clone(),
            1 => e.region.clone(),
            _ => e.category.clone(),
        })
        .filter(|x| !x.is_empty())
        .collect();
    s.sort();
    s.dedup();
    s
}

/// What "Add to memory" stores: region becomes the group, category the tags.
pub fn to_memory(e: &FreqEntry) -> Memory {
    Memory {
        name: e.name.clone(),
        freq_hz: e.hz,
        mode: e.mode.clone(),
        bandwidth_hz: e.bw_hz,
        group: e.region.clone(),
        tags: e.category.clone(),
        notes: e.notes.clone(),
        family: -1,
        ..Default::default()
    }
}

/// A built-in list: one or more categories of the data.
#[derive(Debug, Clone)]
pub struct BuiltinList {
    pub name: &'static str,
    pub description: &'static str,
    pub categories: &'static [&'static str],
}

pub const BUILTIN_LISTS: [BuiltinList; 8] = [
    BuiltinList {
        name: "Broadcast radio",
        description: "FM and AM broadcast bands and well-known services",
        categories: &["broadcast"],
    },
    BuiltinList {
        name: "Airband",
        description: "Civil aviation: emergency, ATIS, air-to-air, ACARS, ADS-B",
        categories: &["aviation"],
    },
    BuiltinList {
        name: "Marine",
        description: "VHF marine channels, AIS, DSC, NAVTEX",
        categories: &["marine"],
    },
    BuiltinList {
        name: "Weather",
        description: "Weather radio, weather fax, weather satellites",
        categories: &["weather"],
    },
    BuiltinList {
        name: "Rail",
        description: "Railway radio services",
        categories: &["railway"],
    },
    BuiltinList {
        name: "Emergency services",
        description: "Public band plans of public-safety services only",
        categories: &["public-safety"],
    },
    BuiltinList {
        name: "Ham band plans",
        description: "Amateur radio calling frequencies, beacons and digital modes",
        categories: &["amateur"],
    },
    BuiltinList {
        name: "ISM and licence-free",
        description: "ISM bands, PMR446, CB, Wi-Fi",
        categories: &["ism", "pmr", "cb", "wifi"],
    },
];

/// The regions of the data, GLOBAL first.
pub fn regions() -> Vec<String> {
    let mut v = distinct(builtin(), 1);
    v.retain(|r| r != "GLOBAL");
    v.insert(0, "GLOBAL".into());
    v
}

/// The memories of a built-in list for a region ("" = all); the group is
/// the list's name.
pub fn builtin_list(name: &str, region: &str) -> Vec<Memory> {
    let mut out = Vec::new();
    let all = builtin();
    for l in BUILTIN_LISTS.iter().filter(|l| l.name == name) {
        for cat in l.categories {
            let q = FreqQuery {
                category: (*cat).into(),
                region: region.into(),
                ..Default::default()
            };
            for i in search(all, &q) {
                let mut m = to_memory(&all[i]);
                m.group = l.name.into();
                out.push(m);
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn data_parses_cleanly() {
        for (i, t) in DATA.iter().enumerate() {
            let mut rep = ParseReport::default();
            let v = parse_tsv(t, &mut rep);
            assert_eq!(rep.skipped, 0, "file {i}: {:?}", rep.log);
            assert!(!v.is_empty());
        }
        let all = builtin();
        assert!(all.len() > 300, "{}", all.len());
        let adsb = search(
            all,
            &FreqQuery {
                mode: "adsb".into(),
                ..Default::default()
            },
        );
        assert_eq!(all[adsb[0]].hz, 1_090_000_000);
        assert_eq!(all[adsb[0]].bw_hz, 2_000_000.0);
        assert!(regions()[0] == "GLOBAL" && regions().len() > 2);
        assert!(!builtin_list("Marine", "").is_empty());
        assert!(!builtin_list("Airband", "EU").is_empty());
        assert!(builtin_list("none", "").is_empty());
        let hit = search(
            all,
            &FreqQuery {
                text: "1090".into(),
                ..Default::default()
            },
        );
        assert!(hit.iter().any(|&i| all[i].mode == "adsb"));
    }

    #[test]
    fn parser_rules() {
        let text = "@mode fm\n@region EU\n@category broadcast\n\
                    99.5|Radio|200|notes\n\
                    x|bad\n\
                    1|\n\
                    5|Override|1.5||am|US|utility\n\
                    @nope x\n\
                    7|a|b|c|d|e|f|g\n";
        let mut rep = ParseReport::default();
        let v = parse_tsv(text, &mut rep);
        assert_eq!(v.len(), 2);
        assert_eq!(rep.skipped, 4);
        assert_eq!(v[0].region, "EU");
        assert_eq!(v[0].bw_hz, 200_000.0);
        assert_eq!(
            (
                v[1].mode.as_str(),
                v[1].region.as_str(),
                v[1].category.as_str()
            ),
            ("am", "US", "utility")
        );
        let m = to_memory(&v[0]);
        assert_eq!((m.group.as_str(), m.tags.as_str()), ("EU", "broadcast"));
    }
}
