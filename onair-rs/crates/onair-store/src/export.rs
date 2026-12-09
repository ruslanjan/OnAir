// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Exports: pure writers that turn records into file text (CSV, JSON, plain
//! text, KML, GPX, GeoJSON). Port of core/src/export/exporters.cpp. No
//! clock and no files: the same input gives the same text. Numbers use '.';
//! times are UTC ISO 8601.
//!
//! Coordinates: KML and GeoJSON are lon,lat[,alt]; GPX has lat= and lon=
//! attributes. A point with a latitude outside -90..90, a longitude outside
//! -180..180, or a NaN is left out (never written as 0,0).

use crate::history::Record;
use crate::listfmt::xml_escape;
use crate::memory::freq_mhz_text;
use crate::util::{self, csv_cell, num_text};
use onair_core::Station;
use std::collections::BTreeMap;

/// One point for a map file.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct GeoPoint {
    pub name: String,
    pub desc: String,
    pub lat: f64,
    pub lon: f64,
    /// Metres.
    pub alt_m: Option<f64>,
    /// UTC milliseconds; 0 = not known.
    pub time_ms: i64,
}

/// A line of points in time order.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct GeoTrack {
    pub name: String,
    pub desc: String,
    pub pts: Vec<GeoPoint>,
}

/// A table of text cells.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Table {
    pub cols: Vec<String>,
    pub rows: Vec<Vec<String>>,
}

/// The export formats.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Format {
    Csv,
    Json,
    Txt,
    Kml,
    Gpx,
    GeoJson,
}

impl Format {
    pub const ALL: [Format; 6] = [
        Format::Csv,
        Format::Json,
        Format::Txt,
        Format::Kml,
        Format::Gpx,
        Format::GeoJson,
    ];
    pub fn ext(self) -> &'static str {
        match self {
            Format::Csv => "csv",
            Format::Json => "json",
            Format::Txt => "txt",
            Format::Kml => "kml",
            Format::Gpx => "gpx",
            Format::GeoJson => "geojson",
        }
    }
    pub fn mime(self) -> &'static str {
        match self {
            Format::Csv => "text/csv",
            Format::Json => "application/json",
            Format::Txt => "text/plain",
            Format::Kml => "application/vnd.google-earth.kml+xml",
            Format::Gpx => "application/gpx+xml",
            Format::GeoJson => "application/geo+json",
        }
    }
    pub fn name(self) -> &'static str {
        match self {
            Format::Csv => "CSV",
            Format::Json => "JSON",
            Format::Txt => "Text",
            Format::Kml => "KML (Google Earth)",
            Format::Gpx => "GPX",
            Format::GeoJson => "GeoJSON",
        }
    }
    /// A map format (needs positions).
    pub fn is_geo(self) -> bool {
        matches!(self, Format::Kml | Format::Gpx | Format::GeoJson)
    }
    /// From a file name's extension; `def` when unknown.
    pub fn from_path(path: &str, def: Format) -> Format {
        let ext = path.rsplit('.').next().unwrap_or("").to_lowercase();
        Format::ALL
            .into_iter()
            .find(|f| f.ext() == ext)
            .unwrap_or(def)
    }
}

/// "<base>-<stamp>.ext" with only safe characters.
pub fn safe_file_name(base: &str, stamp: &str, f: Format) -> String {
    let b = util::safe_name(base).replace('_', "-");
    if stamp.is_empty() {
        format!("{b}.{}", f.ext())
    } else {
        format!("{b}-{}.{}", util::safe_name(stamp), f.ext())
    }
}

pub fn valid_lat_lon(lat: f64, lon: f64) -> bool {
    lat.is_finite()
        && lon.is_finite()
        && (-90.0..=90.0).contains(&lat)
        && (-180.0..=180.0).contains(&lon)
}

fn valid(v: &[GeoPoint]) -> impl Iterator<Item = &GeoPoint> {
    v.iter().filter(|p| valid_lat_lon(p.lat, p.lon))
}

fn time_text(ms: i64) -> Option<String> {
    (ms != 0).then(|| util::iso_utc(ms))
}

fn alt_of(p: &GeoPoint) -> Option<f64> {
    p.alt_m.filter(|a| a.is_finite())
}

fn coord_kml(p: &GeoPoint, force_alt: bool) -> String {
    let mut s = format!("{},{}", num_text(p.lon, 6), num_text(p.lat, 6));
    match alt_of(p) {
        Some(a) => s.push_str(&format!(",{}", num_text(a, 1))),
        None if force_alt => s.push_str(",0"),
        None => {}
    }
    s
}

/// KML 2.2: a placemark per point, a LineString per track (2+ points).
pub fn to_kml(points: &[GeoPoint], tracks: &[GeoTrack], doc_name: &str) -> String {
    let mut o = format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<kml xmlns=\"http://www.opengis.net/kml/2.2\">\n<Document>\n<name>{}</name>\n",
        xml_escape(doc_name)
    );
    for p in valid(points) {
        o.push_str("<Placemark>");
        if !p.name.is_empty() {
            o.push_str(&format!("<name>{}</name>", xml_escape(&p.name)));
        }
        if !p.desc.is_empty() {
            o.push_str(&format!(
                "<description>{}</description>",
                xml_escape(&p.desc)
            ));
        }
        if let Some(t) = time_text(p.time_ms) {
            o.push_str(&format!("<TimeStamp><when>{t}</when></TimeStamp>"));
        }
        o.push_str("<Point>");
        if alt_of(p).is_some() {
            o.push_str("<altitudeMode>absolute</altitudeMode>");
        }
        o.push_str(&format!(
            "<coordinates>{}</coordinates></Point></Placemark>\n",
            coord_kml(p, false)
        ));
    }
    for tr in tracks {
        let v: Vec<&GeoPoint> = valid(&tr.pts).collect();
        if v.len() < 2 {
            continue;
        }
        let alt = v.iter().any(|p| alt_of(p).is_some());
        o.push_str("<Placemark>");
        if !tr.name.is_empty() {
            o.push_str(&format!("<name>{}</name>", xml_escape(&tr.name)));
        }
        if !tr.desc.is_empty() {
            o.push_str(&format!(
                "<description>{}</description>",
                xml_escape(&tr.desc)
            ));
        }
        o.push_str("<LineString>");
        if alt {
            o.push_str("<altitudeMode>absolute</altitudeMode>");
        }
        let c: Vec<String> = v.iter().map(|p| coord_kml(p, alt)).collect();
        o.push_str(&format!(
            "<coordinates>{}</coordinates></LineString></Placemark>\n",
            c.join(" ")
        ));
    }
    o.push_str("</Document>\n</kml>\n");
    o
}

/// GPX 1.1: a waypoint per point, a track per track.
pub fn to_gpx(points: &[GeoPoint], tracks: &[GeoTrack], doc_name: &str) -> String {
    let mut o = format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"OnAir\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n<metadata><name>{}</name></metadata>\n",
        xml_escape(doc_name)
    );
    let pt = |tag: &str, p: &GeoPoint, named: bool| {
        let mut s = format!(
            "<{tag} lat=\"{}\" lon=\"{}\">",
            num_text(p.lat, 6),
            num_text(p.lon, 6)
        );
        // GPX order: ele, time, name, desc
        if let Some(a) = alt_of(p) {
            s.push_str(&format!("<ele>{}</ele>", num_text(a, 1)));
        }
        if let Some(t) = time_text(p.time_ms) {
            s.push_str(&format!("<time>{t}</time>"));
        }
        if named && !p.name.is_empty() {
            s.push_str(&format!("<name>{}</name>", xml_escape(&p.name)));
        }
        if named && !p.desc.is_empty() {
            s.push_str(&format!("<desc>{}</desc>", xml_escape(&p.desc)));
        }
        s.push_str(&format!("</{tag}>"));
        s
    };
    for p in valid(points) {
        o.push_str(&pt("wpt", p, true));
        o.push('\n');
    }
    for tr in tracks {
        let v: Vec<&GeoPoint> = valid(&tr.pts).collect();
        if v.is_empty() {
            continue;
        }
        o.push_str("<trk>");
        if !tr.name.is_empty() {
            o.push_str(&format!("<name>{}</name>", xml_escape(&tr.name)));
        }
        if !tr.desc.is_empty() {
            o.push_str(&format!("<desc>{}</desc>", xml_escape(&tr.desc)));
        }
        o.push_str("<trkseg>");
        for p in v {
            o.push_str(&pt("trkpt", p, false));
        }
        o.push_str("</trkseg></trk>\n");
    }
    o.push_str("</gpx>\n");
    o
}

/// GeoJSON (RFC 7946): Point and LineString features.
pub fn to_geojson(points: &[GeoPoint], tracks: &[GeoTrack]) -> String {
    let coord = |p: &GeoPoint| {
        let mut v = vec![round6(p.lon), round6(p.lat)];
        if let Some(a) = alt_of(p) {
            v.push((a * 10.0).round() / 10.0);
        }
        serde_json::json!(v)
    };
    let props = |name: &str, desc: &str, time: i64| {
        let mut m = serde_json::Map::new();
        if !name.is_empty() {
            m.insert("name".into(), name.into());
        }
        if !desc.is_empty() {
            m.insert("description".into(), desc.into());
        }
        if let Some(t) = time_text(time) {
            m.insert("time".into(), t.into());
        }
        serde_json::Value::Object(m)
    };
    let mut feats = Vec::new();
    for p in valid(points) {
        feats.push(serde_json::json!({"type":"Feature","geometry":{"type":"Point","coordinates":coord(p)},"properties":props(&p.name,&p.desc,p.time_ms)}));
    }
    for tr in tracks {
        let v: Vec<&GeoPoint> = valid(&tr.pts).collect();
        if v.len() < 2 {
            continue;
        }
        let c: Vec<serde_json::Value> = v.iter().map(|p| coord(p)).collect();
        let t0 = v[0].time_ms;
        feats.push(serde_json::json!({"type":"Feature","geometry":{"type":"LineString","coordinates":c},"properties":props(&tr.name,&tr.desc,t0)}));
    }
    let mut lines: Vec<String> = feats.iter().map(|f| f.to_string()).collect();
    if lines.is_empty() {
        return "{\"type\":\"FeatureCollection\",\"features\":[]}\n".into();
    }
    for l in &mut lines {
        l.insert(0, '\n');
    }
    format!(
        "{{\"type\":\"FeatureCollection\",\"features\":[{}\n]}}\n",
        lines.join(",")
    )
}

fn round6(v: f64) -> f64 {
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

/// The fixed columns of a history table; the fields that the records have
/// follow them (in the order of first use, at most 64).
pub const RECORD_COLS: [&str; 7] = [
    "time", "mode", "freq_mhz", "session", "summary", "lat", "lon",
];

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

/// The receiving station as a point ("OnAir station"), when it has a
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

#[cfg(test)]
mod tests {
    use super::*;

    const T: i64 = 1_792_658_400_000; // 2026-10-22T08:40:00Z

    fn pt(name: &str, lat: f64, lon: f64) -> GeoPoint {
        GeoPoint {
            name: name.into(),
            lat,
            lon,
            time_ms: T,
            ..Default::default()
        }
    }

    #[test]
    fn kml_known_answer() {
        let mut p = pt("A&B", 54.5, 25.25);
        p.alt_m = Some(100.0);
        let bad = pt("bad", 95.0, 0.0);
        let nan = pt("nan", f64::NAN, 0.0);
        let tr = GeoTrack {
            name: "T".into(),
            desc: String::new(),
            pts: vec![pt("", 1.0, 2.0), pt("", 1.5, 2.5)],
        };
        let k = to_kml(&[p, bad, nan], &[tr], "Doc");
        assert_eq!(
            k,
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<kml xmlns=\"http://www.opengis.net/kml/2.2\">\n<Document>\n<name>Doc</name>\n\
<Placemark><name>A&amp;B</name><TimeStamp><when>2026-10-22T08:40:00Z</when></TimeStamp><Point><altitudeMode>absolute</altitudeMode><coordinates>25.25,54.5,100</coordinates></Point></Placemark>\n\
<Placemark><name>T</name><LineString><coordinates>2,1 2.5,1.5</coordinates></LineString></Placemark>\n\
</Document>\n</kml>\n"
        );
    }

    #[test]
    fn gpx_known_answer() {
        let g = to_gpx(&[pt("W<1>", -33.5, 151.25)], &[], "D");
        assert_eq!(
            g,
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"OnAir\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n<metadata><name>D</name></metadata>\n\
<wpt lat=\"-33.5\" lon=\"151.25\"><time>2026-10-22T08:40:00Z</time><name>W&lt;1&gt;</name></wpt>\n</gpx>\n"
        );
        let tr = GeoTrack {
            name: "x".into(),
            desc: String::new(),
            pts: vec![pt("ignored", 1.0, 2.0)],
        };
        assert!(
            to_gpx(&[], &[tr], "D")
                .contains("<trk><name>x</name><trkseg><trkpt lat=\"1\" lon=\"2\"><time>")
        );
    }

    #[test]
    fn geojson_parses_and_is_lon_lat() {
        let j = to_geojson(&[pt("p", 10.0, 20.0)], &[]);
        let v: serde_json::Value = serde_json::from_str(&j).unwrap();
        assert_eq!(
            v["features"][0]["geometry"]["coordinates"],
            serde_json::json!([20.0, 10.0])
        );
        assert_eq!(
            v["features"][0]["properties"]["time"],
            "2026-10-22T08:40:00Z"
        );
        assert_eq!(
            to_geojson(&[], &[]),
            "{\"type\":\"FeatureCollection\",\"features\":[]}\n"
        );
    }

    #[test]
    fn tables() {
        let t = Table {
            cols: vec!["a".into(), "b".into()],
            rows: vec![
                vec!["1.5".into(), "x,\"y\"".into()],
                vec!["007".into(), "".into()],
            ],
        };
        assert_eq!(to_csv(&t), "a,b\r\n1.5,\"x,\"\"y\"\"\"\r\n007,\r\n");
        let j: serde_json::Value = serde_json::from_str(&to_json(&t)).unwrap();
        assert_eq!(j[0]["a"], serde_json::json!(1.5));
        assert_eq!(j[1]["a"], "007");
        assert_eq!(to_text(&t), "a    b\n1.5  x,\"y\"\n007\n");
        assert_eq!(to_json(&Table::default()), "[]\n");
    }

    fn rec(t: i64, id: &str, pos: Option<(f64, f64)>) -> Record {
        Record {
            t,
            mode: "adsb".into(),
            sess: 0,
            hz: Some(1090e6),
            s: format!("{id} at FL350"),
            f: vec![
                ("icao".into(), id.into()),
                ("alt_ft".into(), "35000".into()),
            ],
            pos,
        }
    }

    #[test]
    fn records_out() {
        let recs = vec![
            rec(T + 2000, "4CA7B1", Some((54.1, 25.1))),
            rec(T, "4CA7B1", Some((54.0, 25.0))),
            rec(T, "ABCDEF", Some((50.0, 20.0))),
            rec(T, "000001", None),
        ];
        let t = records_table(&recs);
        assert_eq!(t.cols[..3], ["time", "mode", "freq_mhz"]);
        assert_eq!(t.cols[7..], ["icao", "alt_ft"]);
        assert_eq!(t.rows[1][0], "2026-10-22T08:40:00Z");
        assert_eq!(t.rows[1][2], "1090.000");
        let tracks = records_tracks(&recs);
        assert_eq!(tracks.len(), 1);
        assert_eq!(tracks[0].pts[0].time_ms, T);
        assert!((tracks[0].pts[0].alt_m.unwrap() - 10668.0).abs() < 0.01);
        let st = Station {
            callsign: "LY1XX".into(),
            ..Default::default()
        }
        .at(54.7, 25.3);
        let kml = export_records(&recs, Format::Kml, Some(&st), "OnAir").unwrap();
        assert!(kml.contains("<name>LY1XX</name>"));
        assert!(kml.contains("<LineString>"));
        assert!(export_records(&recs[3..], Format::Gpx, None, "x").is_err());
        let csv = export_records(&recs, Format::Csv, None, "x").unwrap();
        assert_eq!(csv.lines().count(), 5);
        assert_eq!(Format::from_path("a/b.GPX", Format::Csv), Format::Gpx);
        assert_eq!(
            safe_file_name("my history", "20261022-084000", Format::Kml),
            "my-history-20261022-084000.kml"
        );
    }
}
