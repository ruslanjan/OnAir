// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The file line of a transcript and the exports of a list.

use super::TranscriptEntry;
use rusty_air_sdr_audio::timefmt::Utc;
use serde_json::{Map, Value, json};

/// One entry as one line of JSON (the keys of the C++ file).
pub fn transcript_to_json(e: &TranscriptEntry) -> String {
    let mut m = Map::new();
    m.insert("t".into(), json!(e.wall));
    m.insert("f".into(), json!(e.freq_hz.round() as i64));
    m.insert("d".into(), json!((e.dur_sec * 100.0).round() / 100.0));
    m.insert(
        "p".into(),
        json!((f64::from(e.confidence) * 1000.0).round() / 1000.0),
    );
    m.insert("n".into(), json!(e.turn));
    if !e.confidence_available {
        m.insert("ca".into(), json!(false));
    }
    m.insert("m".into(), json!(e.mode));
    m.insert("c".into(), json!(e.channel));
    m.insert("x".into(), json!(e.text));
    for (k, v) in [
        ("l", &e.lang),
        ("tr", &e.translation),
        ("s", &e.speaker),
        ("cs", &e.callsign),
        ("r", &e.reg),
        ("a", &e.aircraft),
    ] {
        if !v.is_empty() {
            m.insert(k.into(), json!(v));
        }
    }
    Value::Object(m).to_string()
}

/// The entry of a file line; None for a line that is not one.
pub fn transcript_from_json(line: &str) -> Option<TranscriptEntry> {
    let v: Value = serde_json::from_str(line).ok()?;
    let o = v.as_object()?;
    let s = |k: &str| {
        o.get(k)
            .and_then(Value::as_str)
            .unwrap_or_default()
            .to_owned()
    };
    let n = |k: &str| o.get(k).and_then(Value::as_f64).unwrap_or(0.0);
    let text = o.get("x")?.as_str()?.to_owned();
    Some(TranscriptEntry {
        id: 0,
        wall: o.get("t")?.as_f64()? as i64,
        start_ms: 0,
        freq_hz: n("f"),
        mode: s("m"),
        channel: s("c"),
        dur_sec: n("d"),
        text,
        lang: s("l"),
        translation: s("tr"),
        confidence: n("p") as f32,
        confidence_available: !matches!(o.get("ca"), Some(Value::Bool(false))),
        turn: n("n") as u32,
        speaker: s("s"),
        callsign: s("cs"),
        reg: s("r"),
        aircraft: s("a"),
    })
}

/// "00:01:02,500"
fn clock(sec: f64) -> String {
    let ms = (sec.max(0.0) * 1000.0).round() as i64;
    format!(
        "{:02}:{:02}:{:02},{:03}",
        ms / 3_600_000,
        ms / 60_000 % 60,
        ms / 1000 % 60,
        ms % 1000
    )
}

/// "2026-10-17 10:15:00Z"
fn stamp(wall: i64) -> String {
    let u = Utc::from_unix(wall);
    format!(
        "{:04}-{:02}-{:02} {:02}:{:02}:{:02}Z",
        u.year, u.month, u.day, u.hour, u.minute, u.second
    )
}

fn label(e: &TranscriptEntry) -> String {
    if !e.channel.is_empty() {
        e.channel.clone()
    } else if e.freq_hz > 0.0 {
        format!("{:.3} MHz", e.freq_hz / 1e6)
    } else {
        String::new()
    }
}

fn csv_field(s: &str) -> String {
    if s.contains([',', '"', '\n', '\r']) {
        format!("\"{}\"", s.replace('"', "\"\""))
    } else {
        s.to_owned()
    }
}

fn oldest_first(v: &[TranscriptEntry]) -> Vec<&TranscriptEntry> {
    let mut o: Vec<&TranscriptEntry> = v.iter().collect();
    o.sort_by_key(|e| (e.wall, e.id));
    o
}

/// Plain text: a heading line, the words, the translation, an empty line.
pub fn transcripts_txt(v: &[TranscriptEntry]) -> String {
    let mut o = String::new();
    for e in oldest_first(v) {
        o += &format!("{}  {}", stamp(e.wall), label(e));
        if !e.speaker.is_empty() {
            o += &format!("  {}", e.speaker);
        }
        if !e.callsign.is_empty() {
            o += &format!("  {}", e.callsign);
        } else if !e.reg.is_empty() {
            o += &format!("  {}", e.reg);
        }
        o += &format!("\n{}\n", e.text);
        if !e.translation.is_empty() {
            let from = if e.lang.is_empty() {
                "EN".to_owned()
            } else {
                format!("{} > EN", e.lang)
            };
            o += &format!("({from}) {}\n", e.translation);
        }
        o.push('\n');
    }
    o
}

/// SubRip. The times are offsets from the first entry; each cue is
/// "[channel] text".
pub fn transcripts_srt(v: &[TranscriptEntry]) -> String {
    let v = oldest_first(v);
    let Some(t0) = v.first().map(|e| e.wall) else {
        return String::new();
    };
    let mut o = String::new();
    for (n, e) in v.iter().enumerate() {
        let a = (e.wall - t0) as f64;
        let b = a + e.dur_sec.max(1.0);
        o += &format!(
            "{}\n{} --> {}\n[{}] {}\n",
            n + 1,
            clock(a),
            clock(b),
            label(e),
            e.text
        );
        if !e.translation.is_empty() {
            o += &format!("[EN] {}\n", e.translation);
        }
        o.push('\n');
    }
    o
}

/// A JSON array of the file lines.
pub fn transcripts_json(v: &[TranscriptEntry]) -> String {
    let lines: Vec<String> = oldest_first(v)
        .into_iter()
        .map(transcript_to_json)
        .collect();
    format!("[{}]\n", lines.join(",\n"))
}

/// RFC 4180, a header row, UTF-8.
pub fn transcripts_csv(v: &[TranscriptEntry]) -> String {
    let mut o = String::from(
        "time_utc,frequency_mhz,mode,channel,duration_s,confidence,speaker,callsign,registration,aircraft,language,text,translation\r\n",
    );
    for e in oldest_first(v) {
        let conf = if e.confidence_available {
            format!("{:.2}", e.confidence)
        } else {
            String::new()
        };
        let cells = [
            stamp(e.wall),
            format!("{:.4}", e.freq_hz / 1e6),
            csv_field(&e.mode),
            csv_field(&e.channel),
            format!("{:.2}", e.dur_sec),
            conf,
            csv_field(&e.speaker),
            csv_field(&e.callsign),
            csv_field(&e.reg),
            csv_field(&e.aircraft),
            csv_field(&e.lang),
            csv_field(&e.text),
            csv_field(&e.translation),
        ];
        o += &cells.join(",");
        o += "\r\n";
    }
    o
}
