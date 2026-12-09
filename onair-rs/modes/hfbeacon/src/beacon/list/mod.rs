// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! HF beacons: the beacon list (editable JSON, shipped default), the NCDXF/IARU International Beacon Project schedule
//! and the planning of radio centre frequencies for a narrow capture. Port of core/src/hfbeacon/hfbeacon_list.cpp.
//! Sources of the default list, named per beacon:
//!  - NCDXF/IARU IBP: ncdxf.org/beacon (3 minute cycle, 10 s slots, callsign + four 1 s dashes at 100 W, 10 W, 1 W, 0.1 W);
//!  - Long Dashes: sigidwiki.com/wiki/Long_Dashes (8 frequencies, 2.9 s dashes, 27 s cycle in descending frequency);
//!  - Russian single-letter beacons: priyom.org/military-stations/russia/single-letter-beacons (markers D P S C A F K M).

use crate::common::from_maidenhead;
use serde_json::{Map, Value, json};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Kind {
    #[default]
    Carrier,
    Ncdxf,
    Letter,
    Dashes,
}

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Kind::Ncdxf => "NCDXF/IARU",
            Kind::Letter => "single letter",
            Kind::Dashes => "long dashes",
            Kind::Carrier => "carrier",
        }
    }
    fn key(self) -> &'static str {
        match self {
            Kind::Ncdxf => "ncdxf",
            Kind::Letter => "letter",
            Kind::Dashes => "dashes",
            Kind::Carrier => "carrier",
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Beacon {
    pub name: String,
    pub khz: f64,
    pub kind: Kind,
    /// Letter: the Morse marker (D P S C A F K M).
    pub letter: char,
    /// Ncdxf: 0..17, the beacon's place in the sequence.
    pub ncdxf_idx: i32,
    /// Ncdxf: 0..4 for 14.100, 18.110, 21.150, 24.930, 28.200 MHz.
    pub ncdxf_band: i32,
    /// Dashes: place in the 27 s cycle (0 = 29996 kHz first dash; the second dash on 29996 is place 1).
    pub dash_idx: i32,
    pub lat: f64,
    pub lon: f64,
    pub mode: String,
    pub schedule: String,
    pub source: String,
    /// Frequency, place or identity not firmly given by the source.
    pub uncertain: bool,
    /// Frequency tolerance searched around khz (0: the kind's default).
    pub search_hz: f64,
}

pub const NCDXF_BEACONS: i32 = 18;
pub const NCDXF_BANDS: i32 = 5;
pub const NCDXF_SLOT_SEC: f64 = 10.0;
pub const NCDXF_CYCLE_SEC: f64 = 180.0;

pub const NCDXF_CALL: [&str; 18] = [
    "4U1UN", "VE8AT", "W6WX", "KH6RS", "ZL6B", "VK6RBP", "JA2IGY", "RR9O", "VR2B", "4S7B", "ZS6DN",
    "5Z4B", "4X6TU", "OH2B", "CS3B", "LU4AA", "OA4B", "YV5B",
];
pub const NCDXF_BAND_KHZ: [f64; 5] = [14100.0, 18110.0, 21150.0, 24930.0, 28200.0];
const NCDXF_GRID: [&str; 18] = [
    "FN30as", "CP38", "CM87", "BL10", "RE78", "OF87", "PM84", "NO14", "OL72", "MJ96", "KG44",
    "KI88", "KM72", "KP20", "IM12", "GF05", "FH17", "FJ69",
];
const NCDXF_PLACE: [&str; 18] = [
    "United Nations",
    "Inuvik, Canada",
    "California, USA",
    "Hawaii, USA",
    "New Zealand",
    "Western Australia",
    "Japan",
    "Novosibirsk, Russia",
    "Hong Kong",
    "Sri Lanka",
    "South Africa",
    "Kenya",
    "Israel",
    "Finland",
    "Madeira",
    "Argentina",
    "Peru",
    "Venezuela",
];

/// The slot (0..17) of the 3 minute cycle that contains UTC second `t`.
pub fn ncdxf_slot_at(t: f64) -> i32 {
    let m = t.rem_euclid(NCDXF_CYCLE_SEC);
    ((m / NCDXF_SLOT_SEC) as i32).clamp(0, NCDXF_BEACONS - 1)
}

/// Which beacon sends on `band` during the slot containing UTC second `t`: beacon k is on band b in slot (k + b) mod 18.
pub fn ncdxf_beacon_at(band: i32, t: f64) -> i32 {
    (ncdxf_slot_at(t) - band).rem_euclid(NCDXF_BEACONS)
}

/// The next start (UTC seconds) of beacon `idx` on `band`, at or after `t`.
pub fn ncdxf_next_start(idx: i32, band: i32, t: f64) -> f64 {
    let slot = (idx + band).rem_euclid(NCDXF_BEACONS);
    let cyc = (t / NCDXF_CYCLE_SEC).floor() * NCDXF_CYCLE_SEC;
    let mut s = cyc + slot as f64 * NCDXF_SLOT_SEC;
    if s < t {
        s += NCDXF_CYCLE_SEC;
    }
    s
}

/// The tolerance used: search_hz, else 150 Hz (carrier, NCDXF), 50 Hz (letters), 1000 Hz (dashes).
pub fn search_of(b: &Beacon) -> f64 {
    if b.search_hz > 0.0 {
        return b.search_hz;
    }
    match b.kind {
        Kind::Letter => 50.0,
        Kind::Dashes => 1000.0,
        _ => 150.0,
    }
}

pub const BAND_NAMES: [&str; 7] = [
    "10 m",
    "12 m",
    "15 m",
    "17 m",
    "20 m",
    "other below 10 MHz",
    "other above 10 MHz",
];

pub fn band_index_of(khz: f64) -> usize {
    if (28000.0..=29700.0).contains(&khz) {
        0
    } else if (24890.0..=24990.0).contains(&khz) {
        1
    } else if (21000.0..=21450.0).contains(&khz) {
        2
    } else if (18068.0..=18168.0).contains(&khz) {
        3
    } else if (14000.0..=14350.0).contains(&khz) {
        4
    } else if khz < 10000.0 {
        5
    } else {
        6
    }
}

/// The Morse of a marker letter ("-.." for D), "" for a letter that is no marker.
pub fn morse_of(c: char) -> &'static str {
    match c {
        'D' | 'P' | 'S' | 'C' | 'A' | 'F' | 'K' | 'M' => crate::common::morse(c),
        _ => "",
    }
}

pub fn default_beacons() -> Vec<Beacon> {
    let mut v = Vec::new();
    let ibp = "NCDXF/IARU International Beacon Project, ncdxf.org/beacon (schedule); grid square from the IBP table, position = square centre";
    for k in 0..NCDXF_BEACONS as usize {
        for (b, khz) in NCDXF_BAND_KHZ.iter().enumerate() {
            let (lat, lon) = from_maidenhead(NCDXF_GRID[k]).unwrap_or((0.0, 0.0));
            v.push(Beacon {
                name: format!("{} {}", NCDXF_CALL[k], NCDXF_PLACE[k]),
                khz: *khz,
                kind: Kind::Ncdxf,
                ncdxf_idx: k as i32,
                ncdxf_band: b as i32,
                dash_idx: -1,
                lat,
                lon,
                mode: "CW + 4 dashes (100 W, 10 W, 1 W, 0.1 W)".into(),
                schedule: format!(
                    "10 s slot {} of 18 in each 3 minute cycle (UTC), 00:00 start",
                    (k + b) % NCDXF_BEACONS as usize
                ),
                source: ibp.into(),
                ..Beacon::default()
            });
        }
    }
    // Long Dashes (sigidwiki): descending order, 3.0 s per frequency, 29996 kHz twice in a row; origin central Australia, speculated
    const LD: [f64; 8] = [
        29996.0, 27928.0, 21899.0, 16174.0, 12494.0, 11999.0, 8999.0, 6496.0,
    ];
    for (i, khz) in LD.iter().enumerate() {
        v.push(Beacon {
            name: format!("Long Dashes {khz:.0} kHz"),
            khz: *khz,
            kind: Kind::Dashes,
            dash_idx: if i == 0 { 0 } else { i as i32 + 1 },
            ncdxf_idx: -1,
            ncdxf_band: -1,
            lat: -25.0,
            lon: 134.0,
            uncertain: true,
            mode: "USB OOK, 2.9 s dash with a 0.2 s multitone start".into(),
            schedule: "27 s cycle, descending from 29996 kHz; on air only some hours a day".into(),
            source: "sigidwiki.com/wiki/Long_Dashes; location speculated (central Australia, KiwiSDR TDoA), frequency 'around' the value, dial or carrier not stated".into(),
            ..Beacon::default()
        });
    }
    // Russian naval single-letter beacons (priyom): eight markers 100 Hz apart, D P S C A F K M ascending from the lowest of each cluster
    const MK: [char; 8] = ['D', 'P', 'S', 'C', 'A', 'F', 'K', 'M'];
    const CITY: [&str; 8] = [
        "Sevastopol",
        "Kaliningrad",
        "Severomorsk",
        "Moscow",
        "Astrakhan",
        "Vladivostok",
        "Petropavlovsk-Kamchatsky",
        "Magadan",
    ];
    const CLAT: [f64; 8] = [44.62, 54.71, 69.07, 55.75, 46.35, 43.12, 53.04, 59.56];
    const CLON: [f64; 8] = [33.52, 20.51, 33.42, 37.62, 48.04, 131.89, 158.65, 150.81];
    const CL: [f64; 9] = [
        3594.7, 4557.7, 5153.7, 7508.7, 8494.7, 10871.7, 13527.7, 16331.7, 20047.7,
    ];
    for (c, base) in CL.iter().enumerate() {
        for i in 0..8 {
            // the page lists 7508.7 - 7509.1 for the 7.5 MHz cluster (five) and 7039.2 - 7039.4 apart: taken as the markers F, K and M, literally
            let odd = c == 3 && i >= 5;
            let khz = if odd {
                7039.2 + 0.1 * (i - 5) as f64
            } else {
                base + 0.1 * i as f64
            };
            let mut source = "priyom.org/military-stations/russia/single-letter-beacons; position = the base city the page names".to_string();
            if odd {
                source += "; the page lists 7039.2 - 7039.4 after the five 7508.7 - 7509.1 values (possibly 7509.2 - 7509.4)";
            }
            v.push(Beacon {
                name: format!("{} {} {:.1}", MK[i], CITY[i], khz),
                khz,
                kind: Kind::Letter,
                letter: MK[i],
                ncdxf_idx: -1,
                ncdxf_band: -1,
                dash_idx: -1,
                lat: CLAT[i],
                lon: CLON[i],
                mode: format!("single letter '{}' in Morse", MK[i]),
                schedule: "not all channels are active at a given time".into(),
                source,
                uncertain: odd,
                ..Beacon::default()
            });
        }
    }
    v
}

/// The list as JSON (`{"version": 1, "beacons": [...]}`).
pub fn to_json(b: &[Beacon]) -> String {
    let arr: Vec<Value> = b
        .iter()
        .map(|x| {
            let mut o = Map::new();
            o.insert("name".into(), json!(x.name));
            o.insert("khz".into(), json!((x.khz * 1000.0).round() / 1000.0));
            o.insert("pattern".into(), json!(x.kind.key()));
            match x.kind {
                Kind::Letter => {
                    o.insert("letter".into(), json!(x.letter.to_string()));
                }
                Kind::Ncdxf => {
                    o.insert("ncdxf_index".into(), json!(x.ncdxf_idx));
                    o.insert("ncdxf_band".into(), json!(x.ncdxf_band));
                }
                Kind::Dashes => {
                    o.insert("dash_index".into(), json!(x.dash_idx));
                }
                Kind::Carrier => {}
            }
            o.insert("lat".into(), json!(x.lat));
            o.insert("lon".into(), json!(x.lon));
            o.insert("mode".into(), json!(x.mode));
            o.insert("schedule".into(), json!(x.schedule));
            o.insert("source".into(), json!(x.source));
            o.insert("uncertain".into(), json!(x.uncertain));
            if x.search_hz > 0.0 {
                o.insert("search_hz".into(), json!(x.search_hz));
            }
            Value::Object(o)
        })
        .collect();
    serde_json::to_string_pretty(&json!({"version": 1, "beacons": arr})).unwrap_or_default()
}

/// Parses a beacon list; an error says why the text is not one. Numbers may be given as JSON numbers or strings.
pub fn from_json(text: &str) -> Result<Vec<Beacon>, String> {
    let v: Value = serde_json::from_str(text).map_err(|e| format!("not JSON: {e}"))?;
    let Some(obj) = v.as_object() else {
        return Err("not a JSON object".into());
    };
    let Some(arr) = obj.get("beacons") else {
        return Err("no \"beacons\" array".into());
    };
    let Some(arr) = arr.as_array() else {
        return Err("beacons must be an array".into());
    };
    if arr.len() > 100_000 {
        return Err("too many beacons".into());
    }
    let num = |o: &Map<String, Value>, k: &str| -> Option<f64> {
        match o.get(k)? {
            Value::Number(n) => n.as_f64(),
            Value::String(s) => s.trim().parse().ok(),
            _ => None,
        }
        .filter(|x| x.is_finite())
    };
    let text_of = |o: &Map<String, Value>, k: &str| -> String {
        o.get(k)
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .chars()
            .take(500)
            .collect()
    };
    let mut out = Vec::with_capacity(arr.len());
    for e in arr {
        let Some(o) = e.as_object() else {
            return Err("a beacon must be an object".into());
        };
        let mut b = Beacon {
            name: text_of(o, "name"),
            ncdxf_idx: -1,
            ncdxf_band: -1,
            dash_idx: -1,
            ..Beacon::default()
        };
        let khz = num(o, "khz").or_else(|| num(o, "mhz").map(|m| m * 1000.0));
        match khz {
            Some(k) if k > 0.0 && k < 1e6 => b.khz = k,
            _ => return Err(format!("beacon '{}' has no frequency", b.name)),
        }
        if b.name.is_empty() {
            b.name = format!("{:.1} kHz", b.khz);
        }
        b.kind = match text_of(o, "pattern").as_str() {
            "ncdxf" => Kind::Ncdxf,
            "letter" => Kind::Letter,
            "dashes" => Kind::Dashes,
            _ => Kind::Carrier,
        };
        b.letter = text_of(o, "letter")
            .chars()
            .next()
            .map(|c| c.to_ascii_uppercase())
            .unwrap_or('\0');
        b.ncdxf_idx = num(o, "ncdxf_index").map(|x| x as i32).unwrap_or(-1);
        b.ncdxf_band = num(o, "ncdxf_band").map(|x| x as i32).unwrap_or(-1);
        b.dash_idx = num(o, "dash_index").map(|x| x as i32).unwrap_or(-1);
        b.lat = num(o, "lat").unwrap_or(0.0);
        b.lon = num(o, "lon").unwrap_or(0.0);
        b.mode = text_of(o, "mode");
        b.schedule = text_of(o, "schedule");
        b.source = text_of(o, "source");
        b.uncertain = o
            .get("uncertain")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        b.search_hz = num(o, "search_hz").unwrap_or(0.0).clamp(0.0, 5000.0);
        if b.kind == Kind::Ncdxf
            && !((0..NCDXF_BEACONS).contains(&b.ncdxf_idx)
                && (0..NCDXF_BANDS).contains(&b.ncdxf_band))
        {
            return Err(format!(
                "beacon '{}': ncdxf_index 0-17 and ncdxf_band 0-4 needed",
                b.name
            ));
        }
        if b.kind == Kind::Letter && morse_of(b.letter).is_empty() {
            return Err(format!(
                "beacon '{}': letter must be one of D P S C A F K M",
                b.name
            ));
        }
        if b.kind == Kind::Dashes && b.dash_idx < 0 {
            b.dash_idx = 0;
        }
        b.dash_idx = b.dash_idx.min(8);
        if !(-90.0..=90.0).contains(&b.lat) || !(-180.0..=360.0).contains(&b.lon) {
            return Err(format!("beacon '{}': position out of range", b.name));
        }
        out.push(b);
    }
    Ok(out)
}

/// A radio centre and the beacons (indices) it covers.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Centre {
    pub center_hz: f64,
    pub beacons: Vec<usize>,
}

/// The radio centres that cover every beacon with a capture of `rate_hz` (usable span 80 % of the rate), fewest first;
/// beacons of `only` kind (None: all) are planned. A centre never lies below 100 kHz, nor within 20 kHz of a beacon.
pub fn plan_centres(b: &[Beacon], rate_hz: f64, only: Option<Kind>) -> Vec<Centre> {
    let mut idx: Vec<usize> = (0..b.len())
        .filter(|&i| only.is_none_or(|k| b[i].kind == k))
        .collect();
    idx.sort_by(|&x, &y| b[x].khz.total_cmp(&b[y].khz));
    let span = 0.8 * rate_hz - 8000.0;
    let half = 0.4 * rate_hz - 3000.0;
    let mut out = Vec::new();
    let mut i = 0;
    while i < idx.len() {
        let lo = b[idx[i]].khz * 1e3;
        let mut c = Centre::default();
        let mut j = i;
        while j < idx.len() && b[idx[j]].khz * 1e3 - lo <= span {
            c.beacons.push(idx[j]);
            j += 1;
        }
        if c.beacons.is_empty() {
            c.beacons.push(idx[i]);
            j = i + 1;
        }
        let hi = b[*c.beacons.last().unwrap_or(&idx[i])].khz * 1e3;
        c.center_hz = ((lo + hi) / 2.0).max(100e3);
        let fits = |cc: f64, spike: bool| {
            c.beacons.iter().all(|&bi| {
                let d = (b[bi].khz * 1e3 - cc).abs();
                d <= half && !(spike && d < 20e3)
            })
        };
        if !fits(c.center_hz, true) {
            let mut sh = 25e3;
            while sh < half {
                if fits(c.center_hz + sh, true) {
                    c.center_hz += sh;
                    break;
                }
                if c.center_hz - sh >= 100e3 && fits(c.center_hz - sh, true) {
                    c.center_hz -= sh;
                    break;
                }
                sh += 5e3;
            }
        }
        out.push(c);
        i = j;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn schedule_arithmetic() {
        // slot 0 at 00:00:00 of the cycle: 4U1UN on 14.100, YV5B on 18.110 (it stepped up from 14.100)
        assert_eq!(ncdxf_beacon_at(0, 0.0), 0);
        assert_eq!(ncdxf_beacon_at(1, 5.0), 17);
        assert_eq!(ncdxf_beacon_at(0, 179.9), 17);
        assert_eq!(ncdxf_beacon_at(4, 40.0), 0);
        assert_eq!(ncdxf_slot_at(-5.0), 17);
        // 4U1UN on 28.200 at slot 4: 40 s into the cycle
        assert_eq!(
            ncdxf_next_start(0, 4, 1000.0 * 180.0 + 1.0),
            1000.0 * 180.0 + 40.0
        );
        assert_eq!(ncdxf_next_start(0, 0, 1000.0 * 180.0 + 1.0), 1001.0 * 180.0);
        assert_eq!(band_index_of(14100.0), 4);
        assert_eq!(BAND_NAMES[band_index_of(3594.7)], "other below 10 MHz");
    }

    #[test]
    fn default_list_and_json() {
        let d = default_beacons();
        assert_eq!(d.len(), 90 + 8 + 72);
        assert!(
            d.iter()
                .any(|b| b.name.starts_with("4U1UN") && b.khz == 28200.0)
        );
        assert_eq!(
            d.iter()
                .filter(|b| b.kind == Kind::Letter && b.uncertain)
                .count(),
            3
        );
        let j = to_json(&d);
        let back = from_json(&j).unwrap();
        assert_eq!(back.len(), d.len());
        for (a, b) in d.iter().zip(&back) {
            assert_eq!(a.name, b.name);
            assert!((a.khz - b.khz).abs() < 1e-3);
            assert_eq!(
                (a.kind, a.letter, a.ncdxf_idx, a.ncdxf_band, a.dash_idx),
                (b.kind, b.letter, b.ncdxf_idx, b.ncdxf_band, b.dash_idx)
            );
        }
        assert!(from_json("[]").is_err());
        assert!(from_json("{\"beacons\": [{\"name\": \"x\"}]}").is_err());
        assert!(
            from_json(
                "{\"beacons\": [{\"khz\": 7000, \"pattern\": \"letter\", \"letter\": \"Z\"}]}"
            )
            .is_err()
        );
        assert!(from_json("{\"beacons\": [{\"khz\": 7000, \"pattern\": \"ncdxf\"}]}").is_err());
        let one = from_json(
            "{\"x\": [1, {\"a\": 2}], \"beacons\": [{\"mhz\": \"7.0395\", \"lat\": 10}]}",
        )
        .unwrap();
        assert_eq!(one[0].kind, Kind::Carrier);
        assert!((one[0].khz - 7039.5).abs() < 1e-9 && one[0].name == "7039.5 kHz");
    }

    #[test]
    fn centres_cover_the_list() {
        let d = default_beacons();
        let c = plan_centres(&d, 10e6, None);
        let mut seen = vec![false; d.len()];
        for x in &c {
            for &bi in &x.beacons {
                seen[bi] = true;
                assert!((d[bi].khz * 1e3 - x.center_hz).abs() <= 0.4 * 10e6 - 3000.0);
            }
            assert!(x.center_hz >= 100e3);
        }
        assert!(seen.iter().all(|&s| s));
        assert!(c.len() <= 4, "{} centres", c.len());
        let n = plan_centres(&d, 2.4e6, Some(Kind::Ncdxf));
        assert_eq!(n.len(), 5);
    }
}
