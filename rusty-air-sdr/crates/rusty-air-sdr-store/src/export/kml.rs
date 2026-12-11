// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"RustyAirSDR\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n<metadata><name>{}</name></metadata>\n",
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
