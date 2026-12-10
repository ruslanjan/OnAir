// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Format knowledge about IDA reassembly and SBD headers as documented by iridium-toolkit (no code copied); not checked against a
// real recording. SafetyCast: the message layer (C codes, text, NNNN) is from the published manual; that it travels in the
// payload of SBD packets is INFERRED and unverified on air, as in the C++.

use super::*;

pub(super) fn service_name(c2: i32) -> &'static str {
    match c2 {
        0 => "all ships call",
        4 => "warning, rectangular area",
        13 => "coastal warning",
        14 => "distress alert relay",
        24 => "warning, circular area",
        31 => "NAVAREA/METAREA warning",
        34 => "SAR coordination, rectangle",
        44 => "SAR coordination, circle",
        _ => "",
    }
}

pub(super) fn all_digits(s: &[u8], a: usize, n: usize) -> bool {
    a + n <= s.len() && s[a..a + n].iter().all(|c| c.is_ascii_digit())
}

pub(super) fn num(s: &[u8], a: usize, n: usize) -> i32 {
    s[a..a + n]
        .iter()
        .fold(0, |v, &c| v * 10 + (c - b'0') as i32)
}

pub(super) fn lat_lon(s: &[u8]) -> Option<(f64, f64, i32, i32)> {
    if !all_digits(s, 0, 2)
        || !(s[2] == b'N' || s[2] == b'S')
        || !all_digits(s, 3, 3)
        || !(s[6] == b'E' || s[6] == b'W')
    {
        return None;
    }
    let (la, lo) = (num(s, 0, 2), num(s, 3, 3));
    if la > 90 || lo > 180 {
        return None;
    }
    let lat = if s[2] == b'S' { -la } else { la } as f64;
    let lon = if s[6] == b'W' { -lo } else { lo } as f64;
    Some((lat, lon, la, lo))
}

pub(super) fn parse_address(r: &mut SafetyCast) -> bool {
    let a = r.c3.as_bytes();
    match r.c2 {
        0 => {
            r.area_kind = 0;
            r.area = "all ships".into();
            a.is_empty() || (a.len() <= 2 && all_digits(a, 0, a.len()))
        }
        31 => {
            if a.len() != 2 || !all_digits(a, 0, 2) {
                return false;
            }
            let n = num(a, 0, 2);
            if !(1..=21).contains(&n) {
                return false;
            }
            r.area_kind = 1;
            r.area = format!("NAVAREA/METAREA {n:02}");
            true
        }
        13 => {
            if a.len() != 4 || !all_digits(a, 0, 2) {
                return false;
            }
            let n = num(a, 0, 2);
            if !(1..=21).contains(&n)
                || !a[2].is_ascii_uppercase()
                || (a[3] != b'A' && a[3] != b'L')
            {
                return false;
            }
            r.area_kind = 2;
            r.area = format!("coastal {n:02} {} {}", a[2] as char, a[3] as char);
            true
        }
        4 | 34 => {
            if a.len() != 12 || !all_digits(a, 7, 5) {
                return false;
            }
            let Some((lat, lon, la, lo)) = lat_lon(a) else {
                return false;
            };
            r.lat = lat;
            r.lon = lon;
            r.ext_lat = num(a, 7, 2);
            r.ext_lon = num(a, 9, 3);
            r.area_kind = 3;
            r.area = format!(
                "SW {la:02}{} {lo:03}{} +{}N +{}E",
                a[2] as char, a[6] as char, r.ext_lat, r.ext_lon
            );
            true
        }
        24 | 44 | 14 => {
            if a.len() != 10 || !all_digits(a, 7, 3) {
                return false;
            }
            let Some((lat, lon, la, lo)) = lat_lon(a) else {
                return false;
            };
            r.lat = lat;
            r.lon = lon;
            r.radius_nm = num(a, 7, 3);
            r.area_kind = 4;
            r.area = format!(
                "{la:02}{} {lo:03}{} r{} nm",
                a[2] as char, a[6] as char, r.radius_nm
            );
            true
        }
        _ => false,
    }
}

/// Parses the message layer (header, text, NNNN). Anything that does not satisfy the manual's syntax is rejected.
pub fn parse_safetycast(s: &[u8]) -> Option<SafetyCast> {
    let mut p = 0;
    let mut tok: Vec<String> = Vec::new();
    while tok.len() < 6 {
        while p < s.len() && (s[p] == b' ' || s[p] == b':') {
            p += 1;
        }
        let mut e = p;
        while e < s.len() && !matches!(s[e], b' ' | b':' | b'\r' | b'\n') {
            e += 1;
        }
        if e == p {
            break;
        }
        tok.push(String::from_utf8_lossy(&s[p..e]).into_owned());
        p = e;
    }
    if tok.len() == 5 {
        tok.insert(3, String::new());
    }
    if tok.len() != 6 {
        return None;
    }
    let tb: Vec<&[u8]> = tok.iter().map(|t| t.as_bytes()).collect();
    if tb[0].len() != 1
        || !all_digits(tb[0], 0, 1)
        || tb[1].len() != 1
        || !(b'0'..=b'3').contains(&tb[1][0])
    {
        return None;
    }
    for k in [2, 4, 5] {
        if tb[k].len() != 2 || !all_digits(tb[k], 0, 2) {
            return None;
        }
    }
    let mut r = SafetyCast {
        c1: num(tb[1], 0, 1),
        c2: num(tb[2], 0, 2),
        c3: tok[3].clone(),
        c4: num(tb[4], 0, 2),
        msg_id: -1,
        ..Default::default()
    };
    if service_name(r.c2).is_empty() || num(tb[5], 0, 2) != 0 || !parse_address(&mut r) {
        return None;
    }
    let mut end = s.len();
    while end > p && matches!(s[end - 1], b'\r' | b'\n' | b' ' | 0) {
        end -= 1;
    }
    if end < p + 4 || &s[end - 4..end] != b"NNNN" {
        return None;
    }
    end -= 4;
    let text = &s[p..end];
    if text
        .iter()
        .any(|&c| (c < 0x20 && c != b'\r' && c != b'\n') || c > 0x7e)
    {
        return None;
    }
    let text = String::from_utf8_lossy(text)
        .trim_matches(|c| c == '\r' || c == '\n' || c == ' ')
        .to_string();
    if text.is_empty() {
        return None;
    }
    r.priority = ["routine", "safety", "urgency", "distress"][r.c1 as usize].into();
    r.service = service_name(r.c2).into();
    r.test = text.contains("TEST MESSAGE");
    r.text = text;
    Some(r)
}

/// SafetyCast in the payload of an SBD packet that is not ACARS.
pub fn safetycast_from_sbd(sbd: &Sbd) -> Option<SafetyCast> {
    if sbd.acars.is_some() || sbd.payload.len() < 12 {
        return None;
    }
    let mut r = parse_safetycast(&sbd.payload)?;
    let h = &sbd.header;
    if h.len() >= 3 && h[h.len() - 3] == 0x10 {
        r.msg_id = h[h.len() - 1] as i32;
    }
    Some(r)
}

/// Test signal: the message as an SBD packet (type 0x7608, message header with the counter).
pub fn build_sbd_safetycast(
    c1: i32,
    c2: i32,
    c3: &str,
    c4: i32,
    text: &str,
    msg_id: u8,
    colons: bool,
) -> Vec<u8> {
    let sep = if colons { ':' } else { ' ' };
    let s = format!("0{sep}{c1}{sep}{c2:02}{sep}{c3}{sep}{c4:02}{sep}00\r\n{text}\r\nNNNN");
    let mut p = vec![
        0x76,
        0x08,
        0x20,
        0,
        0,
        0,
        0,
        0x10,
        s.len().min(255) as u8,
        msg_id,
    ];
    p.extend(s.bytes());
    p
}
