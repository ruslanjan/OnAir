// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The airport table: airports and their radio frequencies from OurAirports
//! (public domain, <https://ourairports.com/data/>, through
//! `data/airports/airports.tsv`), search by code, name or city, airports
//! near a position, and the airband channels of an airport. Port of
//! `core/src/airports/airports.cpp`.
//!
//! Community data that can be out of date or wrong: never use it for
//! navigation or flight planning.
//!
//! Frequencies are whole kHz: 118500 is the 25 kHz channel 118.500; 118505
//! is the 8.33 kHz channel named 118.505 (118.500 MHz with 8.33 kHz
//! spacing), 118510 is 118.50833 MHz.

use crate::locator::great_circle;
use std::sync::OnceLock;

/// The built-in table (the text of `data/airports/airports.tsv`).
pub const BUILTIN_TSV: &str = include_str!("../../../../data/airports/airports.tsv");

/// One frequency of an airport.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AirportFreq {
    /// TWR GND ATIS APP ... (upper case, as OurAirports writes them).
    pub kind: String,
    /// The description; empty when it only repeats the type.
    pub desc: String,
    pub khz: u32,
}

impl AirportFreq {
    pub fn airband(&self) -> bool {
        (118_000..=137_000).contains(&self.khz)
    }

    /// The radio frequency, Hz, and whether it is an 8.33 kHz channel.
    pub fn hz(&self) -> (f64, bool) {
        channel_hz(self.khz)
    }
}

/// The frequency (Hz) of a channel name in whole kHz, and whether it is an
/// 8.33 kHz channel (airband only; elsewhere the kHz are the frequency).
pub fn channel_hz(khz: u32) -> (f64, bool) {
    if !(118_000..=137_000).contains(&khz) {
        return (f64::from(khz) * 1e3, false);
    }
    let base = f64::from(khz - khz % 25) * 1e3;
    match khz % 25 {
        5 => (base, true),
        10 => (base + 25e3 / 3.0, true),
        15 => (base + 50e3 / 3.0, true),
        _ => (f64::from(khz) * 1e3, false),
    }
}

/// One airport.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Airport {
    /// ICAO code, or the local identifier where there is none.
    pub icao: String,
    pub iata: String,
    pub name: String,
    pub city: String,
    /// Two-letter ISO code.
    pub country: String,
    pub lat: f64,
    pub lon: f64,
    pub elev_ft: i32,
    /// L large, M medium, S small, W seaplane base.
    pub kind: char,
    /// Has scheduled airline service.
    pub scheduled: bool,
    pub freqs: Vec<AirportFreq>,
}

impl Airport {
    pub fn airband_count(&self) -> usize {
        self.freqs.iter().filter(|f| f.airband()).count()
    }
}

/// A frequency in MHz as typed in a data file to whole kHz on the raster;
/// None when it is not a usable radio frequency. In the airband a value on
/// neither the 25 kHz nor the 8.33 kHz raster moves to the nearest 25 kHz
/// channel when it is within 5 kHz of one, else it is refused.
pub fn airport_khz(mhz: f64) -> Option<u32> {
    if !mhz.is_finite() || mhz <= 0.0 {
        return None;
    }
    let k = (mhz * 1000.0).round();
    if k > 3_000_000.0 {
        return None;
    }
    let k = k as u32;
    if (118_000..=137_000).contains(&k) {
        let r = k % 25;
        return match r {
            0 | 5 | 10 | 15 => Some(k),
            1..=4 => Some(k - r),
            20..=24 => Some(k - r + 25),
            _ => None,
        };
    }
    (k >= 100).then_some(k)
}

/// "TWR" gives "Tower".
pub fn type_name(t: &str) -> &str {
    match t {
        "TWR" => "Tower",
        "GND" => "Ground",
        "APP" => "Approach",
        "DEP" => "Departure",
        "UNICOM" => "Unicom",
        "CLD" => "Clearance",
        "FSS" => "Flight service",
        "OPS" => "Operations",
        "ARR" => "Arrival",
        "DIR" => "Director",
        "A/D" => "Arrival/Departure",
        "CNTR" => "Centre",
        "ACC" => "Area control",
        "INFO" => "Information",
        "RDO" | "RADIO" => "Radio",
        "A/G" => "Air/ground",
        "RMP" => "Ramp",
        "RDR" => "Radar",
        "PMSV" => "Met",
        "RCO" => "Remote radio",
        "TCA" => "TMA",
        "FIS" => "Flight info",
        "TML" => "Terminal",
        "MISC" => "",
        _ => t,
    }
}

/// What reading a table gave.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct AirportReport {
    pub airports: usize,
    pub freqs: usize,
    pub skipped: usize,
}

/// A search result: the index in [`AirportDb::all`] and the distance from
/// the position given (None when none was given).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AirportHit {
    pub index: usize,
    pub km: Option<f64>,
}

/// A labelled airband channel of an airport.
#[derive(Debug, Clone, PartialEq)]
pub struct AirbandChannel {
    pub hz: f64,
    pub is_833: bool,
    /// "EGLL Tower", "EGLL Ground 2".
    pub label: String,
}

/// The airport table.
#[derive(Debug, Clone, Default)]
pub struct AirportDb {
    v: Vec<Airport>,
}

fn lower(s: &str) -> String {
    s.to_lowercase()
}

fn kind_rank(k: char) -> u8 {
    match k {
        'L' => 0,
        'M' => 1,
        'S' => 2,
        _ => 3,
    }
}

impl AirportDb {
    /// Read the table text (lines "A\tident\tiata\tname\tcity\tcountry\tlat\tlon\telev\tkind\tscheduled"
    /// and "F\ttype\tkHz\tdescription" for the airport above). Damaged lines
    /// are skipped and counted.
    pub fn parse_tsv(text: &str) -> (AirportDb, AirportReport) {
        let mut rep = AirportReport::default();
        let mut v: Vec<Airport> = Vec::new();
        let mut last_ok = false;
        for line in text.lines() {
            let line = line.trim_end_matches('\r');
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let f: Vec<&str> = line.split('\t').collect();
            match f[0] {
                "A" => {
                    last_ok = false;
                    if f.len() < 11 {
                        rep.skipped += 1;
                        continue;
                    }
                    let (lat, lon) = (f[6].trim().parse::<f64>(), f[7].trim().parse::<f64>());
                    let (Ok(lat), Ok(lon)) = (lat, lon) else {
                        rep.skipped += 1;
                        continue;
                    };
                    if f[1].is_empty() || !(lat.abs() <= 90.0 && lon.abs() <= 180.0) {
                        rep.skipped += 1;
                        continue;
                    }
                    v.push(Airport {
                        icao: f[1].into(),
                        iata: f[2].into(),
                        name: f[3].into(),
                        city: f[4].into(),
                        country: f[5].into(),
                        lat,
                        lon,
                        elev_ft: f[8].trim().parse::<f64>().map_or(0, |e| e as i32),
                        kind: f[9].chars().next().unwrap_or('S'),
                        scheduled: f[10].trim() == "1",
                        freqs: Vec::new(),
                    });
                    last_ok = true;
                    rep.airports += 1;
                }
                "F" => {
                    let k = f.get(2).and_then(|k| k.trim().parse::<u32>().ok());
                    match (k, v.last_mut()) {
                        (Some(k), Some(a)) if last_ok && k > 0 && k <= 3_000_000 => {
                            a.freqs.push(AirportFreq {
                                kind: f[1].into(),
                                khz: k,
                                desc: f.get(3).copied().unwrap_or("").into(),
                            });
                            rep.freqs += 1;
                        }
                        _ => rep.skipped += 1,
                    }
                }
                _ => rep.skipped += 1,
            }
        }
        (AirportDb { v }, rep)
    }

    /// The built-in table, read once (about 40 000 airports; the first call
    /// takes some tens of milliseconds: call it from a worker thread).
    pub fn builtin() -> &'static AirportDb {
        static DB: OnceLock<AirportDb> = OnceLock::new();
        DB.get_or_init(|| AirportDb::parse_tsv(BUILTIN_TSV).0)
    }

    pub fn len(&self) -> usize {
        self.v.len()
    }

    pub fn is_empty(&self) -> bool {
        self.v.is_empty()
    }

    pub fn all(&self) -> &[Airport] {
        &self.v
    }

    /// The table in the format of `data/airports/airports.tsv`.
    pub fn to_tsv(&self) -> String {
        let mut o = String::from(
            "# Airports and their radio frequencies (see data/airports/airports.tsv for the format)\n",
        );
        for a in &self.v {
            o += &format!(
                "A\t{}\t{}\t{}\t{}\t{}\t{:.4}\t{:.4}\t{}\t{}\t{}\n",
                a.icao,
                a.iata,
                a.name,
                a.city,
                a.country,
                a.lat,
                a.lon,
                a.elev_ft,
                a.kind,
                u8::from(a.scheduled)
            );
            for f in &a.freqs {
                o += &format!("F\t{}\t{}\t{}\n", f.kind, f.khz, f.desc);
            }
        }
        o
    }

    /// The airport of an ICAO or IATA code, any case.
    pub fn find(&self, code: &str) -> Option<&Airport> {
        let c = code.trim();
        if c.is_empty() {
            return None;
        }
        self.v
            .iter()
            .find(|a| a.icao.eq_ignore_ascii_case(c))
            .or_else(|| {
                self.v
                    .iter()
                    .find(|a| !a.iata.is_empty() && a.iata.eq_ignore_ascii_case(c))
            })
    }

    /// Text search: ICAO / IATA code first (exact, then prefix), then words
    /// of the name and city (every word must match, as a word prefix, then
    /// anywhere). Airports with scheduled service first; then the nearest
    /// to `from`, or the larger ones.
    pub fn search(
        &self,
        text: &str,
        max_hits: usize,
        from: Option<(f64, f64)>,
        with_freq_only: bool,
    ) -> Vec<AirportHit> {
        let tok: Vec<String> = text
            .split([' ', ',', '\t'])
            .filter(|t| !t.is_empty())
            .map(lower)
            .collect();
        if tok.is_empty() {
            return Vec::new();
        }
        let mut sc: Vec<(usize, u8, Option<f64>)> = Vec::new();
        for (i, a) in self.v.iter().enumerate() {
            if with_freq_only && a.airband_count() == 0 {
                continue;
            }
            let (icao, iata, name, city) = (
                lower(&a.icao),
                lower(&a.iata),
                lower(&a.name),
                lower(&a.city),
            );
            let mut worst = 0;
            for t in &tok {
                worst = worst.max(token_score(a, &icao, &iata, &name, &city, t));
                if worst == 9 {
                    break;
                }
            }
            if worst == 9 {
                continue;
            }
            sc.push((
                i,
                worst,
                from.map(|(la, lo)| great_circle(la, lo, a.lat, a.lon).0),
            ));
        }
        sc.sort_by(|x, y| {
            let (a, b) = (&self.v[x.0], &self.v[y.0]);
            x.1.cmp(&y.1)
                .then(b.scheduled.cmp(&a.scheduled))
                .then_with(|| match (x.2, y.2) {
                    (Some(p), Some(q)) if (p - q).abs() > 0.5 => p.total_cmp(&q),
                    (Some(_), Some(_)) => std::cmp::Ordering::Equal,
                    _ => kind_rank(a.kind).cmp(&kind_rank(b.kind)),
                })
                .then_with(|| a.icao.cmp(&b.icao))
        });
        sc.into_iter()
            .take(max_hits)
            .map(|(index, _, km)| AirportHit { index, km })
            .collect()
    }

    /// Airports within `radius_km` of a position, nearest first; only those
    /// with an airband frequency when `airband_only`.
    pub fn nearby(
        &self,
        lat: f64,
        lon: f64,
        radius_km: f64,
        max_hits: usize,
        airband_only: bool,
    ) -> Vec<AirportHit> {
        let dlat = radius_km / 111.0 + 0.01;
        let mut out: Vec<AirportHit> = self
            .v
            .iter()
            .enumerate()
            .filter(|(_, a)| {
                (a.lat - lat).abs() <= dlat && (!airband_only || a.airband_count() > 0)
            })
            .filter_map(|(i, a)| {
                let d = great_circle(lat, lon, a.lat, a.lon).0;
                (d <= radius_km).then_some(AirportHit {
                    index: i,
                    km: Some(d),
                })
            })
            .collect();
        out.sort_by(|x, y| x.km.unwrap_or(0.0).total_cmp(&y.km.unwrap_or(0.0)));
        out.truncate(max_hits);
        out
    }
}

// 0 exact code, 1 code prefix, 2 word prefix in name or city, 3 anywhere in
// name or city or the country code; 9 no match.
fn token_score(a: &Airport, icao: &str, iata: &str, name: &str, city: &str, t: &str) -> u8 {
    if icao == t || (!iata.is_empty() && iata == t) {
        return 0;
    }
    if icao.starts_with(t) || (!iata.is_empty() && iata.starts_with(t)) {
        return 1;
    }
    let word_prefix = |s: &str| {
        s.match_indices(t).any(|(i, _)| {
            s[..i]
                .chars()
                .next_back()
                .is_none_or(|c| !c.is_alphanumeric())
        })
    };
    if word_prefix(name) || word_prefix(city) {
        return 2;
    }
    if name.contains(t) || city.contains(t) || a.country.eq_ignore_ascii_case(t) {
        return 3;
    }
    9
}

/// The channels of an airport for the airband mode: every frequency in
/// 118 - 137 MHz once (a frequency with two roles gets both names), labelled
/// "EGLL Tower", "EGLL ATIS", "EGLL Ground 2"; by frequency.
pub fn airband_channels(a: &Airport) -> Vec<AirbandChannel> {
    let mut v: Vec<(u32, Vec<String>)> = Vec::new();
    for f in a.freqs.iter().filter(|f| f.airband()) {
        let mut nm = type_name(&f.kind).to_owned();
        if nm.is_empty() {
            nm = if f.desc.is_empty() {
                "Misc".into()
            } else {
                f.desc.clone()
            };
        }
        let i = match v.iter().position(|o| o.0 == f.khz) {
            Some(i) => i,
            None => {
                v.push((f.khz, Vec::new()));
                v.len() - 1
            }
        };
        if !v[i].1.contains(&nm) {
            v[i].1.push(nm);
        }
    }
    v.sort_by_key(|o| o.0);
    let base: Vec<String> = v
        .iter()
        .map(|o| format!("{} {}", a.icao, o.1.join("/")))
        .collect();
    let mut seen = std::collections::HashMap::<&str, usize>::new();
    v.iter()
        .zip(&base)
        .map(|(o, b)| {
            let (hz, is_833) = channel_hz(o.0);
            let total = base.iter().filter(|x| *x == b).count();
            let label = if total > 1 {
                let n = seen.entry(b).or_default();
                *n += 1;
                format!("{b} {n}")
            } else {
                b.clone()
            };
            AirbandChannel { hz, is_833, label }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frequency_rules() {
        assert_eq!(airport_khz(118.5), Some(118_500));
        assert_eq!(airport_khz(118.505), Some(118_505));
        assert_eq!(airport_khz(118.510), Some(118_510));
        assert_eq!(airport_khz(118.52), Some(118_525));
        assert_eq!(airport_khz(118.998), Some(119_000));
        assert_eq!(airport_khz(118.502), Some(118_500));
        assert_eq!(airport_khz(118.512), None);
        assert_eq!(airport_khz(243.0), Some(243_000));
        for bad in [0.0, -5.0, f64::NAN, f64::INFINITY, 9000.0, 0.05] {
            assert_eq!(airport_khz(bad), None, "{bad}");
        }
        assert_eq!(channel_hz(118_505), (118.5e6, true));
        let (hz, n) = channel_hz(118_510);
        assert!(n && (hz - 118.508_333e6).abs() < 1.0);
        assert_eq!(channel_hz(121_500), (121.5e6, false));
    }

    #[test]
    fn builtin_table_and_search() {
        let db = AirportDb::builtin();
        assert!(db.len() > 10_000, "{}", db.len());
        let lhr = db.find("egll").unwrap();
        assert_eq!(db.find("LHR").unwrap().icao, "EGLL");
        assert!(lhr.airband_count() > 3 && lhr.kind == 'L');
        let hits = db.search("vilnius", 10, None, false);
        assert_eq!(db.all()[hits[0].index].icao, "EYVI");
        let hits = db.search("EYV", 10, None, false);
        assert!(db.all()[hits[0].index].icao.starts_with("EYV"));
        assert!(db.search("", 10, None, false).is_empty());
        assert!(db.search("zzqqxxyy", 10, None, false).is_empty());
        // from a position: equal matches by distance
        let h = db.search("international", 5, Some((54.687, 25.28)), false);
        assert_eq!(h.len(), 5);
        assert!(h.iter().all(|x| x.km.is_some()));
        // scheduled airports first, then the nearest
        let s: Vec<bool> = h.iter().map(|x| db.all()[x.index].scheduled).collect();
        assert!(s.windows(2).all(|w| w[0] >= w[1]));
        let near = db.nearby(54.687, 25.28, 30.0, 50, true);
        assert_eq!(db.all()[near[0].index].icao, "EYVI");
        assert!(near.iter().all(|h| h.km.unwrap() <= 30.0));
        let ch = airband_channels(lhr);
        assert!(ch.len() >= 3);
        assert!(
            ch.iter()
                .all(|c| c.label.starts_with("EGLL ") && (118e6..=137.1e6).contains(&c.hz))
        );
        assert!(ch.windows(2).all(|w| w[0].hz <= w[1].hz));
    }

    #[test]
    fn damaged_text_and_round_trip() {
        let t = "# x\nA\tTEST\tTST\tTest Field\tTown\tLT\t54.0\t25.0\t500\tM\t1\nF\tTWR\t118505\t\nF\tGND\tx\t\nA\tBAD\t\t\t\t\t95\t0\t0\tS\t0\nF\tTWR\t118500\t\nZ\tjunk\nA\tshort\n";
        let (db, rep) = AirportDb::parse_tsv(t);
        assert_eq!(
            rep,
            AirportReport {
                airports: 1,
                freqs: 1,
                skipped: 5
            }
        );
        let (back, _) = AirportDb::parse_tsv(&db.to_tsv());
        assert_eq!(back.all(), db.all());
        let ch = airband_channels(&back.all()[0]);
        assert_eq!(ch[0].label, "TEST Tower");
        assert!(ch[0].is_833);
        let (e, r) = AirportDb::parse_tsv("");
        assert!(e.is_empty() && r == AirportReport::default());
    }
}
