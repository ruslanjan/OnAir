// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn entry(wall: i64, text: &str) -> TranscriptEntry {
    TranscriptEntry {
        wall,
        freq_hz: 118.7e6,
        mode: "airband".into(),
        channel: "118.700 Tower".into(),
        dur_sec: 2.5,
        text: text.into(),
        confidence: 0.875,
        turn: 3,
        ..Default::default()
    }
}

#[test]
fn json_line_round_trip_and_cpp_format() {
    let mut e = entry(1_800_000_000, "Speedbird \"four\" seven,\ntwo");
    e.lang = "de".into();
    e.translation = "hello".into();
    e.callsign = "BAW472".into();
    e.speaker = "ATC".into();
    let line = transcript_to_json(&e);
    assert!(!line.contains('\n'));
    assert_eq!(transcript_from_json(&line), Some(e.clone()));
    // a line that the C++ program wrote
    let cpp = r#"{"t":1800000000,"f":118700000,"d":2.50,"p":0.875,"n":3,"ca":false,"m":"airband","c":"118.700 Tower","x":"aAb","r":"N123AB"}"#;
    let c = transcript_from_json(cpp).unwrap();
    assert_eq!(c.text, "aAb");
    assert_eq!(c.reg, "N123AB");
    assert!(!c.confidence_available);
    assert_eq!(c.turn, 3);
    assert_eq!(transcript_from_json("{\"t\":1}"), None);
    assert_eq!(transcript_from_json("not json"), None);
}

#[test]
fn normalised_names() {
    assert_eq!(norm_flight("dlh 0123"), "DLH123");
    assert_eq!(norm_flight("BAW0"), "BAW0");
    assert_eq!(norm_reg("n-123ab"), "N123AB");
}

#[test]
fn find_filters_and_limits() {
    let s = TranscriptStore::new();
    let mut a = entry(100, "Lufthansa climb");
    a.callsign = "DLH123".into();
    s.add(a);
    let mut b = entry(200, "Securite securite");
    b.mode = "marine".into();
    b.freq_hz = 156.8e6;
    b.channel = "Marine VHF".into();
    s.add(b);
    s.add(entry(300, "contact Vilnius tower"));
    let f = TranscriptFilter::default();
    let all = s.find(&f, 0);
    assert_eq!(all.len(), 3);
    assert_eq!(all[0].wall, 300, "newest first");
    assert_eq!(s.find(&f, 2).len(), 2);
    let q = |f: TranscriptFilter| s.find(&f, 0).len();
    assert_eq!(
        q(TranscriptFilter {
            mode: "marine".into(),
            ..Default::default()
        }),
        1
    );
    assert_eq!(
        q(TranscriptFilter {
            freq_hz: 118.702e6,
            ..Default::default()
        }),
        2
    );
    assert_eq!(
        q(TranscriptFilter {
            query: "TOWER vilnius".into(),
            ..Default::default()
        }),
        1
    );
    assert_eq!(
        q(TranscriptFilter {
            aircraft: "dlh0123".into(),
            ..Default::default()
        }),
        1
    );
    assert_eq!(
        q(TranscriptFilter {
            airport: "vilnius".into(),
            ..Default::default()
        }),
        1
    );
    assert_eq!(
        q(TranscriptFilter {
            from: 150,
            to: 250,
            ..Default::default()
        }),
        1
    );
    assert_eq!(s.for_aircraft("DLH 123", "", 0).len(), 1);
    assert!(s.for_aircraft("", "", 0).is_empty());
    let v = s.version();
    s.clear();
    assert!(s.is_empty() && s.version() > v);
}

#[test]
fn file_and_retention() {
    let dir = std::env::temp_dir().join(format!("onair-transcript-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let path = dir.join("t").join("transcripts.jsonl");
    let now = now_wall();
    {
        let s = TranscriptStore::new();
        s.attach_file(&path).unwrap();
        s.add(entry(now - 10 * 86400, "old"));
        s.add(entry(now - 60, "new"));
    }
    let text = std::fs::read_to_string(&path).unwrap();
    assert_eq!(text.lines().count(), 2);
    std::fs::write(&path, format!("{text}garbage\n")).unwrap();
    let s = TranscriptStore::new();
    s.set_limits(100, 7);
    s.attach_file(&path).unwrap();
    assert_eq!(s.len(), 1, "the old entry and the bad line go");
    assert_eq!(std::fs::read_to_string(&path).unwrap().lines().count(), 1);
    s.prune(now);
    assert_eq!(s.len(), 1);
    s.prune(now + 8 * 86400);
    assert!(s.is_empty(), "the retention removes the entry a week later");
    assert_eq!(std::fs::read_to_string(&path).unwrap(), "");
    // the size limit: trimmed in steps of a tenth
    s.set_limits(10, 0);
    for i in 0..12 {
        s.add(entry(now + i, "x"));
    }
    assert_eq!(s.len(), 10);
    assert_eq!(std::fs::read_to_string(&path).unwrap().lines().count(), 10);
    s.clear();
    assert_eq!(std::fs::read_to_string(&path).unwrap(), "");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn exports() {
    let mut a = entry(1_800_000_000, "guten Tag");
    a.id = 1;
    a.lang = "de".into();
    a.translation = "good day".into();
    a.speaker = "ATC".into();
    a.callsign = "DLH123".into();
    let mut b = entry(1_800_000_010, "say \"again\", please");
    b.id = 2;
    b.channel = String::new();
    b.confidence_available = false;
    let v = vec![b, a]; // any order in: oldest first out
    let txt = transcripts_txt(&v);
    assert!(txt.starts_with(
        "2027-01-15 08:00:00Z  118.700 Tower  ATC  DLH123\nguten Tag\n(de > EN) good day\n\n"
    ));
    assert!(txt.contains("2027-01-15 08:00:10Z  118.700 MHz\nsay"));
    let srt = transcripts_srt(&v);
    assert!(srt.starts_with(
        "1\n00:00:00,000 --> 00:00:02,500\n[118.700 Tower] guten Tag\n[EN] good day\n\n2\n00:00:10,000 --> 00:00:12,500\n[118.700 MHz] say"
    ));
    assert_eq!(transcripts_srt(&[]), "");
    let json = transcripts_json(&v);
    let parsed: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(parsed.as_array().unwrap().len(), 2);
    assert_eq!(parsed[0]["x"], "guten Tag");
    let csv = transcripts_csv(&v);
    let rows: Vec<&str> = csv.split("\r\n").collect();
    assert!(rows[0].starts_with("time_utc,frequency_mhz,mode,channel,"));
    assert_eq!(
        rows[1],
        "2027-01-15 08:00:00Z,118.7000,airband,118.700 Tower,2.50,0.88,ATC,DLH123,,,de,guten Tag,good day"
    );
    assert_eq!(
        rows[2],
        "2027-01-15 08:00:10Z,118.7000,airband,,2.50,,,,,,,\"say \"\"again\"\", please\","
    );
}
