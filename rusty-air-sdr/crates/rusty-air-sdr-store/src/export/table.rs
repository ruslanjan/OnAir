// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn round6(v: f64) -> f64 {
    (v * 1e6).round() / 1e6
}

/// CSV: UTF-8, a header row, CRLF.
pub fn to_csv(t: &Table) -> String {
    let mut o = String::new();
    let line = |cells: &[String]| {
        cells
            .iter()
            .map(|c| csv_cell(c))
            .collect::<Vec<_>>()
            .join(",")
    };
    o.push_str(&line(&t.cols));
    o.push_str("\r\n");
    for r in &t.rows {
        o.push_str(&line(r));
        o.push_str("\r\n");
    }
    o
}

fn looks_numeric(s: &str) -> bool {
    // JSON number syntax only (no leading '+', no "inf", no leading zeros)
    let b = s.strip_prefix('-').unwrap_or(s);
    !b.is_empty()
        && !(b.len() > 1 && b.starts_with('0') && !b.starts_with("0."))
        && b.chars().next().is_some_and(|c| c.is_ascii_digit())
        && s.parse::<f64>().is_ok_and(f64::is_finite)
        && s.chars()
            .all(|c| c.is_ascii_digit() || matches!(c, '-' | '.' | 'e' | 'E' | '+'))
}

/// JSON: an array of objects keyed by column; cells that look like numbers
/// stay numbers.
pub fn to_json(t: &Table) -> String {
    let mut o = String::from("[");
    for (i, r) in t.rows.iter().enumerate() {
        o.push_str(if i > 0 { ",\n" } else { "\n" });
        o.push('{');
        for (k, c) in t.cols.iter().enumerate() {
            if k > 0 {
                o.push(',');
            }
            let v = r.get(k).map(String::as_str).unwrap_or("");
            o.push_str(&serde_json::to_string(c).unwrap_or_default());
            o.push(':');
            if looks_numeric(v) {
                o.push_str(v);
            } else {
                o.push_str(&serde_json::to_string(v).unwrap_or_default());
            }
        }
        o.push('}');
    }
    o.push_str(if t.rows.is_empty() { "]\n" } else { "\n]\n" });
    o
}

/// Plain text with aligned columns.
pub fn to_text(t: &Table) -> String {
    let n = t.cols.len();
    let mut w: Vec<usize> = t.cols.iter().map(|c| c.chars().count()).collect();
    for r in &t.rows {
        for (k, c) in r.iter().enumerate().take(n) {
            w[k] = w[k].max(c.chars().count().min(60));
        }
    }
    let line = |cells: &[String]| {
        let mut s = String::new();
        for (k, wk) in w.iter().enumerate() {
            let c: String = cells
                .get(k)
                .map(|c| c.replace(['\n', '\r', '\t'], " "))
                .unwrap_or_default();
            if k + 1 < n {
                s.push_str(&format!("{c:<width$}  ", width = *wk));
            } else {
                s.push_str(&c);
            }
        }
        s.trim_end().to_string() + "\n"
    };
    let mut o = line(&t.cols);
    for r in &t.rows {
        o.push_str(&line(r));
    }
    o
}

/// History records as a table.
pub fn records_table(recs: &[Record]) -> Table {
    let mut keys: Vec<String> = Vec::new();
    for r in recs {
        for (k, _) in &r.f {
            if keys.len() < 64 && !keys.contains(k) && !RECORD_COLS.contains(&k.as_str()) {
                keys.push(k.clone());
            }
        }
    }
    let mut t = Table {
        cols: RECORD_COLS
            .iter()
            .map(|s| s.to_string())
            .chain(keys.iter().cloned())
            .collect(),
        rows: Vec::with_capacity(recs.len()),
    };
    for r in recs {
        let (lat, lon) = r
            .pos
            .map(|(a, b)| (num_text(a, 6), num_text(b, 6)))
            .unwrap_or_default();
        let mut row = vec![
            util::iso_utc(r.t),
            r.mode.clone(),
            r.hz.map(|h| freq_mhz_text(h.max(0.0).round() as u64))
                .unwrap_or_default(),
            if r.sess != 0 {
                r.sess.to_string()
            } else {
                String::new()
            },
            r.s.clone(),
            lat,
            lon,
        ];
        let fields: BTreeMap<&str, &str> =
            r.f.iter().map(|(k, v)| (k.as_str(), v.as_str())).collect();
        row.extend(keys.iter().map(|k| {
            fields
                .get(k.as_str())
                .map(|v| v.to_string())
                .unwrap_or_default()
        }));
        t.rows.push(row);
    }
    t
}

fn alt_field(r: &Record) -> Option<f64> {
    ["alt_m", "altitude_m", "alt"]
        .iter()
        .find_map(|k| r.field(k))
        .and_then(|v| v.trim().trim_end_matches('m').trim().parse::<f64>().ok())
        .or_else(|| {
            ["alt_ft", "altitude_ft", "altitude"]
                .iter()
                .find_map(|k| r.field(k))
                .and_then(|v| v.trim().trim_end_matches("ft").trim().parse::<f64>().ok())
                .map(|ft| ft * 0.3048)
        })
        .filter(|a| a.is_finite())
}

fn rec_point(r: &Record) -> Option<GeoPoint> {
    let (lat, lon) = r.pos?;
    Some(GeoPoint {
        name: r
            .ident()
            .map(String::from)
            .unwrap_or_else(|| r.mode.clone()),
        desc: r.s.clone(),
        lat,
        lon,
        alt_m: alt_field(r),
        time_ms: r.t,
    })
}

/// The records with a position as map points.
pub fn records_points(recs: &[Record]) -> Vec<GeoPoint> {
    recs.iter().filter_map(rec_point).collect()
}

/// The positions of each sender ([`Record::ident`], within one mode) as a
/// track in time order. Senders with one position give no track.
pub fn records_tracks(recs: &[Record]) -> Vec<GeoTrack> {
    let mut by: BTreeMap<(String, String), Vec<GeoPoint>> = BTreeMap::new();
    for r in recs {
        if let (Some(id), Some(p)) = (r.ident(), rec_point(r)) {
            by.entry((r.mode.clone(), id.to_string()))
                .or_default()
                .push(p);
        }
    }
    by.into_iter()
        .filter(|(_, v)| v.len() >= 2)
        .map(|((mode, id), mut pts)| {
            pts.sort_by_key(|p| p.time_ms);
            GeoTrack {
                name: id.clone(),
                desc: format!("{mode} {id}, {} positions", pts.len()),
                pts,
            }
        })
        .collect()
}

/// The receiving station as a point ("RustyAirSDR station"), when it has a
/// position.
pub fn station_point(st: &Station) -> Option<GeoPoint> {
    let (lat, lon) = st.position?;
    Some(GeoPoint {
        name: if st.callsign.is_empty() {
            "Receiver".into()
        } else {
            st.callsign.clone()
        },
        desc: st
            .locator()
            .map(|l| format!("Locator {l}"))
            .unwrap_or_default(),
        lat,
        lon,
        alt_m: (st.altitude_m != 0.0).then_some(st.altitude_m),
        time_ms: 0,
    })
}

/// Render records in a format. A map format without a valid position gives
/// Err (nothing to write). The station, when given, is a point of the map.
pub fn export_records(
    recs: &[Record],
    f: Format,
    station: Option<&Station>,
    doc_name: &str,
) -> Result<String, String> {
    if f.is_geo() {
        let mut pts = records_points(recs);
        let tracks = records_tracks(recs);
        if !pts.iter().any(|p| valid_lat_lon(p.lat, p.lon)) {
            return Err("no decode has a position".into());
        }
        if let Some(sp) = station.and_then(station_point) {
            pts.insert(0, sp);
        }
        return Ok(match f {
            Format::Kml => to_kml(&pts, &tracks, doc_name),
            Format::Gpx => to_gpx(&pts, &tracks, doc_name),
            _ => to_geojson(&pts, &tracks),
        });
    }
    let t = records_table(recs);
    Ok(match f {
        Format::Csv => to_csv(&t),
        Format::Json => to_json(&t),
        _ => to_text(&t),
    })
}
