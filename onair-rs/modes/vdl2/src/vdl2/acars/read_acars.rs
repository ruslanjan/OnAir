// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn line(d: &mut String, s: &str) {
    d.push_str(s);
    d.push('\n');
}

/// Decodes a frame without its FCS into a message; None when it is too short to be AVLC.
pub fn parse_frame(f: &[u8]) -> Option<Msg> {
    let p = Box::new(onair_vdl2::avlc::parse_frame(f)?);
    let s = |b: &[u8]| String::from_utf8_lossy(b).into_owned();
    let mut m = Msg {
        src: p.src,
        dst: p.dst,
        src_type: p.src_type,
        dst_type: p.dst_type,
        from_air: p.from_air != 0,
        on_ground: p.on_ground != 0,
        frame_name: s(p.frame_name.as_bytes()),
        proto: s(p.proto.as_bytes()),
        summary: s(p.summary.as_bytes()),
        detail: s(p.detail.as_bytes()),
        pos_kind: s(p.pos_kind.as_bytes()),
        ..Msg::default()
    };
    if p.has_pos != 0 {
        m.has_pos = true;
        m.lat = p.lat;
        m.lon = p.lon;
    }
    if p.has_alt != 0 {
        m.has_alt = true;
        m.alt_ft = p.alt_ft;
    }
    if p.acars_at >= 0 && (p.acars_at as usize) < f.len() {
        read_acars(&f[p.acars_at as usize..], &mut m);
    }
    if m.summary.is_empty() {
        m.summary = format!("{} frame", m.frame_name);
    }
    Some(m)
}

/// Reads an ACARS block from its SOH.
pub(super) fn read_acars(p: &[u8], m: &mut Msg) {
    m.proto = "ACARS".into();
    m.acars = true;
    let mut end = p.len();
    if end > 0 && p[end - 1] == 0x7F {
        end -= 1;
    }
    if end < 1 + 13 + 2 {
        m.summary = "ACARS: cut short".into();
        line(
            &mut m.detail,
            &format!("ACARS: {} octets, too short", p.len()),
        );
        return;
    }
    let blk = &p[1..end];
    let bl = blk.len() - 2;
    m.acars_crc_ok = onair_acars::crc::crc(blk, 0) == 0;
    let t7: Vec<u8> = blk[..bl].iter().map(|c| c & 0x7F).collect();
    let mut dec = vec![0u8; onair_acars::block::DECODED_CAP];
    let (a, dl) = onair_acars::block::parse(&t7, &mut dec);
    if a.stage == onair_acars::block::Stage::Rejected
        || a.stage == onair_acars::block::Stage::Header
    {
        m.summary = "ACARS: not a valid block".into();
        line(&mut m.detail, "ACARS: the block layout is not valid");
        return;
    }
    let s = |b: &[u8]| String::from_utf8_lossy(b).into_owned();
    m.acars_final = a.final_block;
    m.acars_seq = a.msg_seq;
    m.reg = s(&a.reg[..a.reg_len]);
    if a.has_msg_num {
        m.msg_num = s(&a.msg_num);
        m.flight = s(&a.flight_id).trim().to_string();
    }
    m.label = s(&a.label);
    m.label_text =
        onair_acars::text::strip_nul(onair_acars::label::label_text(a.label[0], a.label[1]))
            .to_string();
    m.acars_text = s(&a.text[..a.text_len]);
    m.block_id = a.block_id;
    m.summary = acars_summary(m);
    line(
        &mut m.detail,
        &format!(
            "ACARS: mode {}, registration {}, label {}{}{}, block id {}{}",
            if a.mode != 0 { a.mode as char } else { '-' },
            if m.reg.is_empty() { "-" } else { &m.reg },
            m.label,
            if m.label_text.is_empty() { "" } else { " " },
            m.label_text,
            if a.block_id != 0 {
                a.block_id as char
            } else {
                '-'
            },
            if m.acars_crc_ok {
                ""
            } else {
                ", check sequence FAILED"
            }
        ),
    );
    if !m.msg_num.is_empty() || !m.flight.is_empty() {
        let ms = if m.msg_num.is_empty() {
            "-".to_string()
        } else {
            m.msg_num.clone()
        };
        let fl = if m.flight.is_empty() {
            "-".to_string()
        } else {
            m.flight.clone()
        };
        line(&mut m.detail, &format!("  message {ms}, flight {fl}"));
    }
    if dl > 0 {
        line(&mut m.detail, &format!("  reading: {}", s(&dec[..dl])));
    }
    if !m.acars_text.is_empty() {
        line(
            &mut m.detail,
            &format!("  text: {}", one_line(&m.acars_text, 400)),
        );
    }
    if m.acars_crc_ok {
        let (label, text) = (m.label.clone(), m.acars_text.clone());
        analyse_text(m, &label, &text);
    }
}

pub(super) fn acars_summary(m: &Msg) -> String {
    let mut s = format!("ACARS {}", m.label);
    if !m.label_text.is_empty() {
        s += &format!(" ({})", m.label_text);
    }
    if !m.flight.is_empty() {
        s += &format!(" {}", m.flight);
    }
    let one = one_line(&m.acars_text, 80);
    if !one.is_empty() {
        s += &format!(": {one}");
    }
    s
}

/// Rebuilds summary, position and detail from the joined text of a multi-block message.
pub fn reanalyse_joined(m: &mut Msg) {
    m.has_pos = false;
    m.has_kin = false;
    m.has_alt = false;
    m.pos_kind.clear();
    line(
        &mut m.detail,
        &format!(
            "Joined message of {} blocks{}:",
            m.acars_blocks,
            if m.acars_incomplete {
                " (the last block did not arrive)"
            } else {
                ""
            }
        ),
    );
    m.summary = acars_summary(m);
    let (label, text) = (m.label.clone(), m.acars_text.clone());
    analyse_text(m, &label, &text);
}

/// ADS-C, text positions and the CPDLC envelope in an ACARS text.
pub(super) fn analyse_text(m: &mut Msg, label: &str, text: &str) {
    let uplink = !m.from_air;
    if let Some(a) = decode_adsc(text, uplink) {
        line(&mut m.detail, "ADS-C (FANS-1/A):");
        m.detail += &describe_adsc(&a);
        if a.crc_ok {
            if let Some(e) = a.earth.filter(|e| e.valid) {
                m.has_kin = true;
                m.track_deg = e.track_deg;
                m.ground_kt = e.ground_kt;
                m.vs_fpm = e.vs_fpm;
            }
            if let Some(p) = &a.pos {
                m.has_pos = true;
                m.lat = p.lat;
                m.lon = p.lon;
                m.has_alt = true;
                m.alt_ft = p.alt_ft;
                m.pos_kind = format!("ADS-C {}", adsc_tag_name(p.tag));
            }
            if !a.flight_id.is_empty() && m.flight.is_empty() {
                m.flight = a.flight_id.clone();
            }
        }
        m.summary = format!(
            "ACARS {label} ADS-C{}",
            if m.has_pos {
                " position report"
            } else if m.has_kin {
                " earth reference"
            } else {
                ""
            }
        );
    }
    if !m.has_pos
        && let Some(p) = text_position(label, text)
    {
        m.has_pos = true;
        m.lat = p.lat;
        m.lon = p.lon;
        m.has_alt = p.alt_ft.is_some();
        m.alt_ft = p.alt_ft.unwrap_or(0);
        m.pos_kind = p.kind.into();
    }
    if let Some(c) = cpdlc_envelope(text) {
        let what = match c.imi.as_str() {
            "AT1" => "CPDLC message",
            "CR1" => "CPDLC connect request",
            "CC1" => "CPDLC connect confirm",
            _ => "CPDLC disconnect",
        };
        line(
            &mut m.detail,
            &format!(
                "FANS-1/A {what} ({}), ground facility {}, aircraft {}{}",
                c.imi,
                c.ground,
                c.reg,
                if c.crc_ok { "" } else { ", CRC FAILED" }
            ),
        );
        line(
            &mut m.detail,
            &format!("  body (ASN.1 PER, not decoded): {}", c.body_hex),
        );
        m.summary = format!("ACARS {label} FANS-1/A {what}");
    }
    if m.has_pos {
        let alt = if m.has_alt {
            format!(" {} ft", m.alt_ft)
        } else {
            String::new()
        };
        line(
            &mut m.detail,
            &format!("  position {:.4} {:.4}{alt} ({})", m.lat, m.lon, m.pos_kind),
        );
    }
}

pub(super) fn digits(s: &[u8], a: usize, n: usize) -> bool {
    a + n <= s.len() && s[a..a + n].iter().all(|c| c.is_ascii_digit())
}

pub(super) fn num(s: &[u8], a: usize, n: usize) -> i32 {
    s[a..a + n]
        .iter()
        .fold(0, |v, &c| v * 10 + (c - b'0') as i32)
}

/// [NS]ddddd[ ][EW]dddddd at `p`; `minutes`: DDMMm (else thousandths of a degree). Returns the end.
pub(super) fn coords(s: &[u8], p: usize, minutes: bool) -> Option<(usize, f64, f64)> {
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
    Some((q + 7, lat, lon))
}

/// ",[waypoint,]HHMMSS,FL" after the position: the flight level.
pub(super) fn level_after(s: &[u8], e: usize) -> Option<i32> {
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
    if k < f.len() && is_time(f[k]) && k + 1 < f.len() {
        let fl = f[k + 1];
        if !fl.is_empty() && fl.len() <= 3 && digits(fl, 0, fl.len()) {
            return Some(num(fl, 0, fl.len()) * 100);
        }
    }
    None
}

/// A leading decimal number (as strtod for plain decimals): the value and the bytes it took.
pub(super) fn number(s: &[u8]) -> Option<(f64, usize)> {
    let mut n = 0;
    if n < s.len() && (s[n] == b'-' || s[n] == b'+') {
        n += 1;
    }
    let d0 = n;
    while n < s.len() && (s[n].is_ascii_digit() || s[n] == b'.') {
        n += 1;
    }
    if n == d0 {
        return None;
    }
    std::str::from_utf8(&s[..n])
        .ok()?
        .parse()
        .ok()
        .map(|v| (v, n))
}

pub(super) fn label16(s: &[u8]) -> Option<TextPos> {
    if s.len() < 6 || (s[0] != b'N' && s[0] != b'S') || s[1] != b' ' {
        return None;
    }
    let (la, n) = number(&s[2..])?;
    let mut p = 2 + n;
    if p >= s.len() || (s[p] != b',' && s[p] != b'/') {
        return None;
    }
    p += 1;
    if p >= s.len() || (s[p] != b'E' && s[p] != b'W') {
        return None;
    }
    let ew = s[p];
    p += 1;
    while p < s.len() && s[p] == b' ' {
        p += 1;
    }
    let (lo, n) = number(&s[p..])?;
    p += n;
    if !(la.is_finite() && lo.is_finite()) || la.abs() > 90.0 || lo.abs() > 180.0 {
        return None;
    }
    let mut alt = None;
    if p < s.len() && s[p] == b',' {
        let a = &s[p + 1..];
        if a.first().is_some_and(|c| c.is_ascii_digit()) {
            let k = a.iter().take_while(|c| c.is_ascii_digit()).count().min(9);
            alt = Some(num(a, 0, k));
        } else if a.starts_with(b"GRD") {
            alt = Some(0);
        }
    }
    Some(TextPos {
        lat: if s[0] == b'S' { -la } else { la },
        lon: if ew == b'W' { -lo } else { lo },
        alt_ft: alt,
        kind: "label 16 position",
    })
}

/// A position in the text of an ACARS message: label 16 / 12 "N 51.470,W 0.450,35000", or a "POS" / "/PS" report.
pub fn text_position(label: &str, text: &str) -> Option<TextPos> {
    let s = text.as_bytes();
    if (label == "16" || label == "12")
        && let Some(p) = label16(s)
    {
        return Some(p);
    }
    let tenths = label != "20";
    for key in [&b"POS"[..], &b"/PS"[..]] {
        let mut f = 0;
        while f + 3 <= s.len() {
            if &s[f..f + 3] == key
                && let Some((e, lat, lon)) = coords(s, f + 3, tenths)
            {
                if lat == 0.0 && lon == 0.0 {
                    return None;
                }
                return Some(TextPos {
                    lat,
                    lon,
                    alt_ft: level_after(s, e),
                    kind: if label == "20" {
                        "label 20 POS report"
                    } else {
                        "POS report"
                    },
                });
            }
            f += 1;
        }
    }
    None
}

// ---------------------------------------------------------------- ARINC 622 envelope, ADS-C

/// CRC-16/CCITT-FALSE register (no inversion) of ARINC 622; an intact block leaves 0x1D0F.
pub fn arinc_crc(p: &[u8], init: u16) -> u16 {
    let mut crc = init;
    for &b in p {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

pub(super) fn upper_or_digit(s: &[u8]) -> bool {
    s.iter()
        .all(|c| c.is_ascii_uppercase() || c.is_ascii_digit())
}

pub(super) fn hex_val(c: u8) -> Option<u8> {
    (c as char).to_digit(16).map(|v| v as u8)
}

/// Name of an ADS-C group tag.
pub fn adsc_tag_name(tag: u8) -> &'static str {
    match tag {
        3 => "Acknowledgement",
        4 => "Negative acknowledgement",
        5 => "Noncompliance notification",
        6 => "Cancel emergency mode",
        7 => "Basic report",
        9 => "Emergency basic report",
        10 => "Lateral deviation change event",
        12 => "Flight ID",
        13 => "Predicted route",
        14 => "Earth reference",
        15 => "Air reference",
        16 => "Meteorological data",
        17 => "Airframe ID",
        18 => "Vertical rate change event",
        19 => "Altitude range event",
        20 => "Waypoint change event",
        22 => "Intermediate projection",
        23 => "Fixed projection",
        _ => "unknown group",
    }
}

impl Bits<'_> {
    pub(super) fn get(&mut self, k: usize) -> u32 {
        let mut v = 0u32;
        for _ in 0..k {
            let b = self
                .p
                .get(self.pos >> 3)
                .map_or(0, |o| (o >> (7 - (self.pos & 7))) & 1);
            v = (v << 1) | b as u32;
            self.pos += 1;
        }
        v
    }
}

pub(super) fn sext(v: u32, bits: u32) -> i32 {
    let m = 1u32 << (bits - 1);
    (v ^ m) as i32 - m as i32
}
