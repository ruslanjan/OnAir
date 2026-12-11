// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Where a NAVTEX message is talking about: positions written in the text ("56-30N 003-15E", "5630.5N 00315.2E",
//! "N56 30 E003 15", "56.5N 3.25E") and named sea areas ("NORTH SEA", "GULF OF FINLAND" ...). Port of
//! core/src/marine/marine_navtex_geo.cpp. The area boxes are coarse: they say which sea, not where exactly.

use regex::Regex;
use std::sync::LazyLock;

/// A position read from the text.
#[derive(Debug, Clone, PartialEq)]
pub struct GeoRef {
    pub lat: f64,
    pub lon: f64,
    /// The part of the message it was read from.
    pub text: String,
}

/// A named sea area and its coarse box.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AreaRef {
    pub name: &'static str,
    pub lat_min: f64,
    pub lat_max: f64,
    pub lon_min: f64,
    pub lon_max: f64,
}

// "°" and the minute marks become plain separators; other non-ASCII characters become spaces (one byte each, so
// the positions in the text stay those of the plain text)
fn plain(s: &str) -> String {
    let mut o = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '\u{b0}' => o.push('-'),
            '\'' | '\u{2019}' | '\u{2032}' => o.push(' '),
            c if c.is_ascii() => o.push(c.to_ascii_uppercase()),
            _ => o.push(' '),
        }
    }
    o
}

fn num(s: &str) -> f64 {
    s.replace(',', ".").parse().unwrap_or(f64::NAN)
}

fn build(d: &str, m: &str, hemi: char, max: f64) -> Option<f64> {
    if d.is_empty() {
        return None;
    }
    let d = num(d);
    let m = if m.is_empty() { 0.0 } else { num(m) };
    if !(d.is_finite() && m.is_finite()) || m >= 60.0 || d > max || d + m / 60.0 > max {
        return None;
    }
    let v = d + m / 60.0;
    Some(if hemi == 'S' || hemi == 'W' { -v } else { v })
}

static DEC: LazyLock<Regex> = LazyLock::new(|| {
    Regex::new(r"(?:^|[^\d.])(\d{1,2}[.,]\d+)\s?-?\s?([NS])[\s,/]*(\d{1,3}[.,]\d+)\s?-?\s?([EW])")
        .unwrap()
});
static SUF: LazyLock<Regex> = LazyLock::new(|| {
    Regex::new(r"(?:^|[^\d.])(\d{1,2})(?:\s?-\s?|\s)?(\d{2}(?:[.,]\d+)?)?\s?([NS])[\s,/]*(?:LONG?[A-Z]*\.?[\s:]*)?(\d{1,3})(?:\s?-\s?|\s)?(\d{2}(?:[.,]\d+)?)?\s?([EW])").unwrap()
});
static PRE: LazyLock<Regex> = LazyLock::new(|| {
    Regex::new(r"(?:^|[^A-Z])([NS])\s?(\d{1,2})(?:\s?-\s?|\s)?(\d{2}(?:[.,]\d+)?)?[\s,/]+([EW])\s?(\d{1,3})(?:\s?-\s?|\s)?(\d{2}(?:[.,]\d+)?)?").unwrap()
});

struct Hit {
    pos: usize,
    len: usize,
    lat: f64,
    lon: f64,
}

/// Every latitude / longitude pair in the text, in the order written.
pub fn positions(text: &str) -> Vec<GeoRef> {
    let t = plain(text);
    let tb = t.as_bytes();
    let g = |c: &regex::Captures, i: usize| c.get(i).map_or("", |m| m.as_str()).to_owned();
    let h = |c: &regex::Captures, i: usize| g(c, i).chars().next().unwrap_or(' ');
    let mut hits = Vec::new();
    for c in DEC.captures_iter(&t) {
        let m = c.get(0).unwrap();
        if let (Some(la), Some(lo)) = (
            build(&g(&c, 1), "", h(&c, 2), 90.0),
            build(&g(&c, 3), "", h(&c, 4), 180.0),
        ) {
            hits.push(Hit {
                pos: m.start(),
                len: m.len(),
                lat: la,
                lon: lo,
            });
        }
    }
    for c in SUF.captures_iter(&t) {
        let m = c.get(0).unwrap();
        // the hemisphere letter is not the start of a word (no look-ahead in this regex engine)
        if tb.get(m.end()).is_some_and(|b| b.is_ascii_uppercase()) {
            continue;
        }
        if let (Some(la), Some(lo)) = (
            build(&g(&c, 1), &g(&c, 2), h(&c, 3), 90.0),
            build(&g(&c, 4), &g(&c, 5), h(&c, 6), 180.0),
        ) {
            hits.push(Hit {
                pos: m.start(),
                len: m.len(),
                lat: la,
                lon: lo,
            });
        }
    }
    for c in PRE.captures_iter(&t) {
        let m = c.get(0).unwrap();
        if tb.get(m.end()).is_some_and(|b| b.is_ascii_digit()) {
            continue;
        }
        if let (Some(la), Some(lo)) = (
            build(&g(&c, 2), &g(&c, 3), h(&c, 1), 90.0),
            build(&g(&c, 5), &g(&c, 6), h(&c, 4), 180.0),
        ) {
            hits.push(Hit {
                pos: m.start(),
                len: m.len(),
                lat: la,
                lon: lo,
            });
        }
    }
    hits.sort_by_key(|h| h.pos);
    let mut out: Vec<GeoRef> = Vec::new();
    let mut end = 0;
    for h in hits {
        if !out.is_empty() && h.pos < end {
            continue; // a second pattern read the same words
        }
        let s: String = t[h.pos..h.pos + h.len].to_owned();
        let s = s
            .trim_start_matches(|c: char| !c.is_ascii_alphanumeric())
            .trim()
            .to_owned();
        out.push(GeoRef {
            lat: h.lat,
            lon: h.lon,
            text: s,
        });
        end = h.pos + h.len;
    }
    out
}

const AREAS: &[(&str, &str, f64, f64, f64, f64)] = &[
    ("Gulf of Finland", "GULF OF FINLAND", 59.0, 60.8, 22.5, 30.3),
    (
        "Gulf of Bothnia",
        "GULF OF BOTHNIA|BOTHNIAN BAY|BOTHNIAN SEA|BAY OF BOTHNIA",
        60.0,
        66.0,
        17.0,
        26.0,
    ),
    ("Gulf of Riga", "GULF OF RIGA", 57.0, 58.5, 21.5, 24.5),
    ("Baltic Sea", "BALTIC", 53.5, 66.0, 9.5, 30.5),
    ("Skagerrak", "SKAGERRAK", 57.0, 59.5, 7.0, 11.5),
    ("Kattegat", "KATTEGAT", 55.5, 58.0, 10.5, 13.0),
    (
        "Oresund",
        "ORESUND|OeRESUND|OERESUND",
        55.3,
        56.2,
        12.5,
        13.0,
    ),
    (
        "Dover Strait",
        "DOVER STRAIT|STRAIT OF DOVER|PAS DE CALAIS",
        50.5,
        51.5,
        0.8,
        2.0,
    ),
    (
        "English Channel",
        "ENGLISH CHANNEL|THE CHANNEL|WESTERN CHANNEL|EASTERN CHANNEL",
        48.5,
        51.2,
        -6.0,
        2.0,
    ),
    (
        "North Sea",
        "NORTH SEA|NORDSEE|NOORDZEE",
        51.0,
        61.0,
        -4.0,
        9.0,
    ),
    (
        "Irish Sea",
        "IRISH SEA|NORTH CHANNEL",
        52.0,
        55.5,
        -6.5,
        -3.0,
    ),
    ("Celtic Sea", "CELTIC SEA", 49.0, 52.5, -10.0, -5.0),
    ("Hebrides", "HEBRIDES|MINCH", 55.0, 59.0, -8.5, -5.0),
    (
        "Bay of Biscay",
        "BAY OF BISCAY|BISCAY|GOLFE DE GASCOGNE",
        43.0,
        48.5,
        -10.0,
        -1.0,
    ),
    (
        "Strait of Gibraltar",
        "STRAIT OF GIBRALTAR|GIBRALTAR STRAIT|GIBRALTAR",
        35.5,
        36.5,
        -6.5,
        -5.0,
    ),
    ("Strait of Bonifacio", "BONIFACIO", 41.0, 41.6, 8.6, 9.8),
    ("Adriatic Sea", "ADRIATIC", 39.5, 46.0, 12.0, 20.0),
    ("Ionian Sea", "IONIAN", 35.0, 40.5, 15.0, 22.0),
    ("Aegean Sea", "AEGEAN", 35.0, 41.0, 22.5, 28.0),
    ("Sea of Marmara", "MARMARA", 40.3, 41.1, 26.5, 30.0),
    ("Sea of Azov", "SEA OF AZOV|AZOV", 45.3, 47.3, 34.8, 39.5),
    ("Black Sea", "BLACK SEA", 41.0, 47.0, 27.5, 41.8),
    ("Mediterranean", "MEDITERRANEAN", 30.0, 46.0, -6.0, 36.0),
    ("Red Sea", "RED SEA", 12.5, 30.0, 32.0, 44.0),
    ("Gulf of Aden", "GULF OF ADEN", 11.0, 15.0, 43.0, 52.0),
    ("Strait of Hormuz", "HORMUZ", 25.5, 27.0, 55.5, 57.0),
    ("Gulf of Oman", "GULF OF OMAN", 22.5, 26.5, 56.0, 61.0),
    (
        "Persian Gulf",
        "PERSIAN GULF|ARABIAN GULF",
        24.0,
        30.5,
        48.0,
        56.5,
    ),
    ("Arabian Sea", "ARABIAN SEA", 8.0, 25.0, 50.0, 75.0),
    ("Bay of Bengal", "BAY OF BENGAL", 5.0, 23.0, 80.0, 100.0),
    ("Strait of Malacca", "MALACCA", 1.0, 6.0, 95.0, 104.5),
    (
        "Singapore Strait",
        "SINGAPORE STRAIT",
        1.0,
        1.6,
        103.4,
        104.3,
    ),
    ("South China Sea", "SOUTH CHINA SEA", 0.0, 23.0, 99.0, 121.0),
    ("East China Sea", "EAST CHINA SEA", 23.0, 33.0, 117.0, 130.0),
    ("Yellow Sea", "YELLOW SEA", 32.0, 41.0, 119.0, 127.0),
    (
        "Sea of Japan",
        "SEA OF JAPAN|EAST SEA",
        33.0,
        52.0,
        127.0,
        142.0,
    ),
    ("Gulf of Mexico", "GULF OF MEXICO", 18.0, 30.5, -98.0, -80.5),
    ("Caribbean Sea", "CARIBBEAN", 9.0, 22.0, -88.0, -60.0),
    ("Norwegian Sea", "NORWEGIAN SEA", 62.0, 72.0, -5.0, 15.0),
    ("Barents Sea", "BARENTS", 66.0, 80.0, 15.0, 60.0),
    ("White Sea", "WHITE SEA", 63.5, 68.0, 32.0, 44.0),
    ("North Atlantic", "NORTH ATLANTIC", 0.0, 65.0, -60.0, -5.0),
    ("Gulf of Guinea", "GULF OF GUINEA", -2.0, 6.0, -10.0, 10.0),
    (
        "Mozambique Channel",
        "MOZAMBIQUE CHANNEL",
        -26.0,
        -10.0,
        32.0,
        46.0,
    ),
    ("Tasman Sea", "TASMAN SEA", -45.0, -30.0, 150.0, 175.0),
    ("Bass Strait", "BASS STRAIT", -40.5, -38.0, 144.0, 149.0),
];

fn word_at(t: &[u8], pos: usize, len: usize) -> bool {
    let l = pos == 0 || !t[pos - 1].is_ascii_alphabetic();
    let r = pos + len >= t.len() || !t[pos + len].is_ascii_alphabetic();
    l && r
}

/// The named sea areas the text mentions, each once.
pub fn areas(text: &str) -> Vec<AreaRef> {
    let t = text.to_ascii_uppercase();
    let tb = t.as_bytes();
    let mut out = Vec::new();
    for &(name, aliases, la0, la1, lo0, lo1) in AREAS {
        let hit = aliases.split('|').any(|a| {
            let a = a.to_ascii_uppercase();
            t.match_indices(&a).any(|(p, _)| word_at(tb, p, a.len()))
        });
        if hit {
            out.push(AreaRef {
                name,
                lat_min: la0,
                lat_max: la1,
                lon_min: lo0,
                lon_max: lo1,
            });
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_positions() {
        let p = positions(
            "DERELICT ADRIFT IN 50-52.3N 001-24.8E. ALSO 5630.5N 00315.2E AND N56 30 E003 15, 56.5N 3.25E",
        );
        assert_eq!(p.len(), 4, "{p:?}");
        assert!(
            (p[0].lat - (50.0 + 52.3 / 60.0)).abs() < 1e-9
                && (p[0].lon - (1.0 + 24.8 / 60.0)).abs() < 1e-9
        );
        assert!((p[1].lat - 56.508333).abs() < 1e-5);
        assert!((p[2].lat - 56.5).abs() < 1e-9 && (p[2].lon - 3.25).abs() < 1e-9);
        assert!((p[3].lon - 3.25).abs() < 1e-9);
        assert!(positions("NOTHING HERE 12345 ").is_empty());
        assert!(positions("95-00N 001-00E").is_empty());
    }

    #[test]
    fn reads_areas() {
        let a = areas("BRITISH ISLES. ENGLISH CHANNEL. DOVER STRAIT AND THE BALTICS");
        let n: Vec<&str> = a.iter().map(|a| a.name).collect();
        assert_eq!(n, ["Dover Strait", "English Channel"]);
    }
}
