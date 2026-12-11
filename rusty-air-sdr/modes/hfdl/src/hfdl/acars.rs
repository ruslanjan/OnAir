// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The ACARS block of an HFDL HFNPDU (C++ `hfdlReadAcars`) through `rust/rusty_air_sdr_acars`: registration, label, flight,
//! text, the short reading, and a position from the text where the text carries one in a known form (C++
//! `aeroParseTextPosition`: label 16 / 12 positions and `POS` / `/PS` reports). FANS-1/A ADS-C and CPDLC are not decoded.

use rusty_air_sdr_acars::block::{self, DECODED_CAP, Stage};
use rusty_air_sdr_acars::label;
use std::fmt::Write;

/// What the block says.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Acars {
    pub crc_ok: bool,
    pub mode: char,
    pub reg: String,
    pub label: String,
    pub label_text: String,
    pub block_id: char,
    pub msg_num: String,
    pub flight: String,
    pub text: String,
    pub reading: String,
    pub pos: Option<(f64, f64)>,
    pub alt_ft: Option<i32>,
    pub pos_kind: String,
    pub summary: String,
    pub detail: String,
}

fn s(b: &[u8]) -> String {
    String::from_utf8_lossy(b).into_owned()
}

/// Reads `p` (the octets after the HFNPDU's FF FF).
pub fn read(p: &[u8]) -> Acars {
    let mut a = Acars::default();
    let p = if p.first() == Some(&0x01) { &p[1..] } else { p };
    let end = if p.last() == Some(&0x7F) {
        p.len() - 1
    } else {
        p.len()
    };
    if end < 15 {
        a.summary = "ACARS: cut short".into();
        a.detail = format!("ACARS: {} octets, too short\n", p.len());
        return a;
    }
    let bl = end - 2;
    a.crc_ok = rusty_air_sdr_acars::crc::crc(&p[..bl + 2], 0) == 0;
    let t7: Vec<u8> = p[..bl].iter().map(|&c| c & 0x7F).collect();
    let mut dec = vec![0u8; DECODED_CAP];
    let (f, dn) = block::parse(&t7, &mut dec);
    if f.stage == Stage::Rejected || f.stage == Stage::Header {
        a.summary = "ACARS: not a valid block".into();
        a.detail = "ACARS: the block layout is not valid\n".into();
        return a;
    }
    a.mode = f.mode as char;
    a.reg = s(&f.reg[..f.reg_len]);
    a.label = s(&f.label);
    a.label_text = label::label_text(f.label[0], f.label[1]).to_owned();
    a.block_id = f.block_id as char;
    if f.has_msg_num {
        let mut m = s(&f.msg_num);
        if f.msg_seq != 0 {
            m.push(f.msg_seq as char);
        }
        a.msg_num = m;
        a.flight = s(&f.flight_id).trim().to_owned();
    }
    a.text = s(&f.text[..f.text_len]);
    a.reading = s(&dec[..dn]);
    let mut sm = format!("ACARS {}", a.label);
    if !a.label_text.is_empty() {
        let _ = write!(sm, " ({})", a.label_text);
    }
    if !a.flight.is_empty() {
        let _ = write!(sm, " {}", a.flight);
    }
    let one: String = a
        .text
        .chars()
        .map(|c| if c == '\n' || c == '\r' { ' ' } else { c })
        .collect();
    if !one.is_empty() {
        if one.chars().count() > 80 {
            let _ = write!(sm, ": {}...", one.chars().take(80).collect::<String>());
        } else {
            let _ = write!(sm, ": {one}");
        }
    }
    a.summary = sm;
    let _ = writeln!(
        a.detail,
        "ACARS: mode {}, registration {}, label {}{}{}, block id {}{}",
        if f.mode != 0 { a.mode } else { '-' },
        if a.reg.is_empty() { "-" } else { &a.reg },
        a.label,
        if a.label_text.is_empty() { "" } else { " " },
        a.label_text,
        if f.block_id != 0 { a.block_id } else { '-' },
        if a.crc_ok {
            ""
        } else {
            ", check sequence FAILED"
        }
    );
    if !a.msg_num.is_empty() || !a.flight.is_empty() {
        let _ = writeln!(
            a.detail,
            "  message {}, flight {}",
            if a.msg_num.is_empty() {
                "-"
            } else {
                &a.msg_num
            },
            if a.flight.is_empty() { "-" } else { &a.flight }
        );
    }
    if !a.reading.is_empty() {
        let _ = writeln!(a.detail, "  reading: {}", a.reading);
    }
    if let Some(p) = text_position(&a.label, &a.text) {
        a.pos = Some((p.lat, p.lon));
        a.alt_ft = p.alt_ft;
        a.pos_kind = p.kind.to_owned();
        let _ = writeln!(
            a.detail,
            "  position {:.4} {:.4}{} ({})",
            p.lat,
            p.lon,
            p.alt_ft.map(|v| format!(" {v} ft")).unwrap_or_default(),
            p.kind
        );
    }
    a
}

/// A position read from ACARS text.
#[derive(Clone, Debug, PartialEq)]
pub struct TextPos {
    pub lat: f64,
    pub lon: f64,
    pub alt_ft: Option<i32>,
    pub sec_of_day: Option<i32>,
    pub kind: &'static str,
}

fn digits(s: &[u8], a: usize, n: usize) -> bool {
    a + n <= s.len() && s[a..a + n].iter().all(u8::is_ascii_digit)
}
fn num(s: &[u8], a: usize, n: usize) -> i32 {
    s[a..a + n]
        .iter()
        .fold(0, |v, &c| v * 10 + (c - b'0') as i32)
}

/// `[NS]ddddd[ ][EW]dddddd` at p (DDMMm when `minutes`, else thousandths of a degree); the end.
fn coords(s: &[u8], p: usize, minutes: bool) -> Option<(f64, f64, usize)> {
    if p >= s.len() || (s[p] != b'N' && s[p] != b'S') || !digits(s, p + 1, 5) {
        return None;
    }
    let mut q = p + 6;
    if q < s.len() && s[q] == b' ' {
        q += 1;
    }
    if q >= s.len() || (s[q] != b'E' && s[q] != b'W') || !digits(s, q + 1, 6) {
        return None;
    }
    let (a, b) = (num(s, p + 1, 5), num(s, q + 1, 6));
    let (mut lat, mut lon) = if minutes {
        if a % 1000 >= 600 || b % 1000 >= 600 {
            return None;
        }
        (
            (a / 1000) as f64 + (a % 1000) as f64 / 600.0,
            (b / 1000) as f64 + (b % 1000) as f64 / 600.0,
        )
    } else {
        (a as f64 / 1000.0, b as f64 / 1000.0)
    };
    if lat > 90.0 || lon > 180.0 {
        return None;
    }
    if s[p] == b'S' {
        lat = -lat;
    }
    if s[q] == b'W' {
        lon = -lon;
    }
    Some((lat, lon, q + 7))
}

/// `,[waypoint,]HHMMSS,FL` after a position.
fn time_and_level(s: &[u8], e: usize, out: &mut TextPos) {
    let mut f: Vec<&[u8]> = Vec::new();
    let mut i = e;
    while i < s.len() && s[i] == b',' && f.len() < 4 {
        let mut j = i + 1;
        while j < s.len() && !matches!(s[j], b',' | b'/' | b'\r' | b'\n') {
            j += 1;
        }
        f.push(&s[i + 1..j]);
        i = j;
    }
    let is_time = |t: &[u8]| {
        t.len() == 6
            && digits(t, 0, 6)
            && num(t, 0, 2) < 24
            && num(t, 2, 2) < 60
            && num(t, 4, 2) < 60
    };
    let k = if !f.is_empty() && !is_time(f[0]) {
        1
    } else {
        0
    };
    if k < f.len() && is_time(f[k]) {
        out.sec_of_day = Some(num(f[k], 0, 2) * 3600 + num(f[k], 2, 2) * 60 + num(f[k], 4, 2));
        if let Some(fl) = f.get(k + 1)
            && !fl.is_empty()
            && fl.len() <= 3
            && digits(fl, 0, fl.len())
        {
            out.alt_ft = Some(num(fl, 0, fl.len()) * 100);
        }
    }
}

/// A leading decimal number of `s`; the value and the bytes it took.
fn strtod(s: &str) -> Option<(f64, usize)> {
    let b = s.as_bytes();
    let mut n = 0;
    if n < b.len() && (b[n] == b'-' || b[n] == b'+') {
        n += 1;
    }
    let d0 = n;
    while n < b.len() && (b[n].is_ascii_digit() || b[n] == b'.') {
        n += 1;
    }
    if n == d0 {
        return None;
    }
    s[..n].parse().ok().map(|v| (v, n))
}

fn label16(s: &str) -> Option<TextPos> {
    let b = s.as_bytes();
    if b.len() < 6 || (b[0] != b'N' && b[0] != b'S') || b[1] != b' ' {
        return None;
    }
    let (la, n) = strtod(&s[2..])?;
    let mut i = 2 + n;
    if i >= b.len() || (b[i] != b',' && b[i] != b'/') {
        return None;
    }
    i += 1;
    if i >= b.len() || (b[i] != b'E' && b[i] != b'W') {
        return None;
    }
    let ew = b[i];
    i += 1;
    while i < b.len() && b[i] == b' ' {
        i += 1;
    }
    let (lo, n) = strtod(&s[i..])?;
    i += n;
    if la > 90.0 || lo > 180.0 {
        return None;
    }
    let mut p = TextPos {
        lat: if b[0] == b'S' { -la } else { la },
        lon: if ew == b'W' { -lo } else { lo },
        alt_ft: None,
        sec_of_day: None,
        kind: "label 16 position",
    };
    if i < b.len() && b[i] == b',' {
        let a = &s[i + 1..];
        let dl = a.bytes().take_while(u8::is_ascii_digit).count();
        if dl > 0 {
            p.alt_ft = a[..dl].parse().ok();
        } else if a.starts_with("GRD") {
            p.alt_ft = Some(0);
        }
    }
    Some(p)
}

/// A position in ACARS text (C++ `aeroParseTextPosition` without its fallback through the ACARS text interpreter).
pub fn text_position(label: &str, text: &str) -> Option<TextPos> {
    if (label == "16" || label == "12")
        && let Some(p) = label16(text)
    {
        return Some(p);
    }
    let tenths = label != "20";
    let b = text.as_bytes();
    for key in ["POS", "/PS"] {
        let mut f = 0;
        while let Some(o) = text[f..].find(key) {
            let at = f + o;
            if let Some((lat, lon, e)) = coords(b, at + 3, tenths) {
                let mut p = TextPos {
                    lat,
                    lon,
                    alt_ft: None,
                    sec_of_day: None,
                    kind: if label == "20" {
                        "label 20 POS report"
                    } else {
                        "POS report"
                    },
                };
                time_and_level(b, e, &mut p);
                return Some(p);
            }
            f = at + 1;
        }
    }
    None
}
