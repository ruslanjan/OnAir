// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The export formats of the History panel. The table and map formats of
//! [`rusty_air_sdr_store::export`] are built in memory, so they take at most
//! [`TABLE_LIMIT`] decodes. The streamed formats have no limit: they read
//! one day file at a time and write as they go.
//!
//! - JSON lines: every decode, one JSON object per line (the lines of the
//!   day files).
//! - AVR: the raw ADS-B / Mode S frames, `*8D4840D6202CC371C32CE0576098;`
//!   (the `hex` field of the ADS-B decodes; dump1090 `--net-ro-port`).
//! - SBS-1 (BaseStation): the ADS-B decodes as port 30003 lines.

use super::*;
use rusty_air_sdr_store::history::for_each_match;
use std::io::Write;

/// Most decodes in a table or map export.
pub(super) const TABLE_LIMIT: usize = 1_000_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum HistFormat {
    Table(Format),
    JsonLines,
    Avr,
    Sbs,
}

impl HistFormat {
    pub(super) fn all() -> impl Iterator<Item = HistFormat> {
        Format::ALL
            .into_iter()
            .map(HistFormat::Table)
            .chain([HistFormat::JsonLines, HistFormat::Avr, HistFormat::Sbs])
    }

    pub(super) fn name(self) -> &'static str {
        match self {
            HistFormat::Table(f) => f.name(),
            HistFormat::JsonLines => "JSON lines (all decodes)",
            HistFormat::Avr => "AVR raw ADS-B frames (all)",
            HistFormat::Sbs => "SBS-1 BaseStation ADS-B (all)",
        }
    }

    pub(super) fn ext(self) -> &'static str {
        match self {
            HistFormat::Table(f) => f.ext(),
            HistFormat::JsonLines => "jsonl",
            HistFormat::Avr => "avr",
            HistFormat::Sbs => "sbs",
        }
    }

    pub(super) fn file_name(self) -> String {
        let stamp = util::stamp(util::now_ms());
        match self {
            HistFormat::Table(f) => export::safe_file_name("rusty-air-sdr-history", &stamp, f),
            _ => format!("rusty-air-sdr-history-{}.{}", util::safe_name(&stamp), self.ext()),
        }
    }
}

fn is_mode_s(r: &Record) -> bool {
    r.mode == "adsb" || r.mode.starts_with("adsb") || r.mode == "modes"
}

/// The line of a record in a streamed format; None: the record has none
/// (not ADS-B, or no raw frame in an old record).
pub(super) fn stream_line(f: HistFormat, r: &Record) -> Option<String> {
    match f {
        HistFormat::Table(_) => None,
        HistFormat::JsonLines => serde_json::to_string(r).ok().map(|l| l + "\n"),
        HistFormat::Avr => {
            let hex = r.field("hex").filter(|_| is_mode_s(r))?;
            let ok = matches!(hex.len(), 14 | 28) && hex.bytes().all(|b| b.is_ascii_hexdigit());
            ok.then(|| format!("*{};\n", hex.to_ascii_uppercase()))
        }
        HistFormat::Sbs => {
            if !is_mode_s(r) {
                return None;
            }
            let e = rusty_air_sdr_remote::policy::Event::from_decode(&r.to_decode(), r.hz.unwrap_or(0.0));
            let m = rusty_air_sdr_remote::feeds::mode_s_of(&e)?;
            let l = rusty_air_sdr_remote::feeds_fmt::sbs_line(&m, r.t);
            (!l.is_empty()).then_some(l)
        }
    }
}

/// Write the export (on a job thread). Ok: the text for the status line.
pub(super) fn write(
    f: HistFormat,
    dir: &std::path::Path,
    mut q: Query,
    path: &std::path::Path,
    station: &rusty_air_sdr_core::Station,
) -> Result<String, String> {
    q.offset = 0;
    let HistFormat::Table(tf) = f else {
        // oldest first, as a log is read
        q.oldest_first = true;
        let part = path.with_extension(format!("{}.part", f.ext()));
        let file = std::fs::File::create(&part).map_err(|e| format!("cannot write {}: {e}", part.display()))?;
        let mut w = std::io::BufWriter::with_capacity(1 << 20, file);
        let mut lines = 0u64;
        for_each_match(dir, &q, |r| {
            if let Some(l) = stream_line(f, r) {
                lines += 1;
                w.write_all(l.as_bytes())?;
            }
            Ok(())
        })
        .and_then(|_| w.flush())
        .and_then(|_| std::fs::rename(&part, path))
        .map_err(|e: std::io::Error| {
            let _ = std::fs::remove_file(&part);
            format!("cannot write {}: {e}", path.display())
        })?;
        return Ok(format!("{lines} lines written to {}", path.display()));
    };
    q.limit = TABLE_LIMIT;
    let page = rusty_air_sdr_store::history::query(dir, &q);
    let text = export::export_records(&page.records, tf, Some(station), "RustyAirSDR history")?;
    util::write_atomic(path, text.as_bytes()).map_err(|e| e.to_string())?;
    let n = page.records.len();
    Ok(if page.total > n {
        format!("the newest {n} of {} decodes written to {} (JSON lines has no limit)", page.total, path.display())
    } else {
        format!("{n} decodes written to {}", path.display())
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn adsb() -> Record {
        let f = |k: &str, v: &str| (k.to_owned(), v.to_owned());
        Record {
            t: 1_792_658_400_250,
            mode: "adsb".into(),
            sess: 3,
            hz: Some(1090e6),
            s: "4840D6 KLM1023".into(),
            f: vec![
                f("icao", "4840D6"),
                f("df", "17"),
                f("tc", "4"),
                f("callsign", "KLM1023"),
                f("hex", "8d4840d6202cc371c32ce0576098"),
            ],
            pos: None,
        }
    }

    #[test]
    fn streamed_lines() {
        let r = adsb();
        assert_eq!(stream_line(HistFormat::Avr, &r).unwrap(), "*8D4840D6202CC371C32CE0576098;\n");
        let sbs = stream_line(HistFormat::Sbs, &r).unwrap();
        assert!(sbs.starts_with("MSG,1,"), "{sbs}");
        assert!(sbs.contains(",4840D6,") && sbs.contains("KLM1023") && sbs.ends_with("\r\n"), "{sbs}");
        assert!(sbs.contains("2026/10/22,08:40:00.250"), "{sbs}");
        let j = stream_line(HistFormat::JsonLines, &r).unwrap();
        assert_eq!(serde_json::from_str::<Record>(j.trim_end()).unwrap(), r);

        // no raw frame (an old record), or not ADS-B: no AVR line
        let mut old = adsb();
        old.f.retain(|(k, _)| k != "hex");
        assert!(stream_line(HistFormat::Avr, &old).is_none());
        let mut ais = adsb();
        ais.mode = "ais".into();
        assert!(stream_line(HistFormat::Avr, &ais).is_none());
        assert!(stream_line(HistFormat::Sbs, &ais).is_none());
        assert!(stream_line(HistFormat::JsonLines, &ais).is_some());
        let mut bad = adsb();
        bad.f[4].1 = "8D48;".into();
        assert!(stream_line(HistFormat::Avr, &bad).is_none());
    }

    #[test]
    fn formats_have_names_and_extensions() {
        let all: Vec<HistFormat> = HistFormat::all().collect();
        assert_eq!(all.len(), Format::ALL.len() + 3);
        for f in all {
            assert!(!f.name().is_empty());
            assert!(f.file_name().ends_with(&format!(".{}", f.ext())), "{}", f.file_name());
        }
    }
}
