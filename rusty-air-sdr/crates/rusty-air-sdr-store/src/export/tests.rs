// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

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
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"RustyAirSDR\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n<metadata><name>D</name></metadata>\n\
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
    let kml = export_records(&recs, Format::Kml, Some(&st), "RustyAirSDR").unwrap();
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
