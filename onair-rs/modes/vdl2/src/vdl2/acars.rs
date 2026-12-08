// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! What an AVLC frame carries above the link: the ACARS block (ARINC 618, with `onair_acars`), the positions in its text (label 16 /
//! 12, POS and /PS reports), FANS-1/A ADS-C downlink reports (ARINC 745 groups in the ARINC 622 envelope) and the envelope of FANS-1/A
//! CPDLC messages. Also the builders of the ADS-C groups for the test signal, and the joining of multi-block ACARS messages.

use crate::common::one_line;

/// A decoded frame (the C++ `Vdl2Message`).
#[derive(Clone, Debug, Default)]
pub struct Msg {
    pub src: u32,
    pub dst: u32,
    pub src_type: i32,
    pub dst_type: i32,
    pub from_air: bool,
    pub on_ground: bool,
    pub frame_name: String,
    pub proto: String,
    pub summary: String,
    pub detail: String,
    pub has_pos: bool,
    pub lat: f64,
    pub lon: f64,
    pub has_alt: bool,
    pub alt_ft: i32,
    pub pos_kind: String,
    pub has_kin: bool,
    pub track_deg: f64,
    pub ground_kt: f64,
    pub vs_fpm: i32,
    // ACARS
    pub acars: bool,
    pub acars_crc_ok: bool,
    pub acars_final: bool,
    pub acars_seq: u8,
    pub acars_blocks: u32,
    pub acars_incomplete: bool,
    pub reg: String,
    pub flight: String,
    pub label: String,
    pub label_text: String,
    pub msg_num: String,
    pub block_id: u8,
    pub acars_text: String,
}

fn line(d: &mut String, s: &str) {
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
fn read_acars(p: &[u8], m: &mut Msg) {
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

fn acars_summary(m: &Msg) -> String {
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
fn analyse_text(m: &mut Msg, label: &str, text: &str) {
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

// ---------------------------------------------------------------- positions in the text

/// A position read from a text report.
#[derive(Debug, Clone, PartialEq)]
pub struct TextPos {
    pub lat: f64,
    pub lon: f64,
    pub alt_ft: Option<i32>,
    pub kind: &'static str,
}

fn digits(s: &[u8], a: usize, n: usize) -> bool {
    a + n <= s.len() && s[a..a + n].iter().all(|c| c.is_ascii_digit())
}
fn num(s: &[u8], a: usize, n: usize) -> i32 {
    s[a..a + n]
        .iter()
        .fold(0, |v, &c| v * 10 + (c - b'0') as i32)
}

/// [NS]ddddd[ ][EW]dddddd at `p`; `minutes`: DDMMm (else thousandths of a degree). Returns the end.
fn coords(s: &[u8], p: usize, minutes: bool) -> Option<(usize, f64, f64)> {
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
fn level_after(s: &[u8], e: usize) -> Option<i32> {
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
fn number(s: &[u8]) -> Option<(f64, usize)> {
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

fn label16(s: &[u8]) -> Option<TextPos> {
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

fn upper_or_digit(s: &[u8]) -> bool {
    s.iter()
        .all(|c| c.is_ascii_uppercase() || c.is_ascii_digit())
}
fn hex_val(c: u8) -> Option<u8> {
    (c as char).to_digit(16).map(|v| v as u8)
}

/// A position report group (basic, emergency or event report).
#[derive(Debug, Clone, PartialEq)]
pub struct AdscPos {
    pub tag: u8,
    pub lat: f64,
    pub lon: f64,
    pub alt_ft: i32,
    pub time_sec: f64,
    pub accuracy: u8,
    pub redundancy_ok: bool,
    pub tcas_ok: bool,
}

/// Earth or air reference group.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AdscRef {
    pub valid: bool,
    pub track_deg: f64,
    pub ground_kt: f64,
    pub vs_fpm: i32,
}

/// A decoded ADS-C downlink.
#[derive(Debug, Clone, Default)]
pub struct Adsc {
    pub ground: String,
    pub reg: String,
    pub disconnect: bool,
    pub uplink: bool,
    pub crc_ok: bool,
    pub complete: bool,
    pub tags: Vec<u8>,
    pub pos: Option<AdscPos>,
    pub flight_id: String,
    pub icao: u32,
    pub earth: Option<AdscRef>,
    pub air: Option<AdscRef>,
    pub acks: Vec<u8>,
    pub meteo: Option<(f64, f64, f64)>,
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

struct Bits<'a> {
    p: &'a [u8],
    pos: usize,
}
impl Bits<'_> {
    fn get(&mut self, k: usize) -> u32 {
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

fn sext(v: u32, bits: u32) -> i32 {
    let m = 1u32 << (bits - 1);
    (v ^ m) as i32 - m as i32
}
fn angle(v: u32, bits: u32, msb: f64) -> f64 {
    sext(v, bits) as f64 * msb / (1u32 << (bits - 2)) as f64
}

fn group_len(tag: u8) -> Option<usize> {
    Some(match tag {
        3 => 1,
        6 => 0,
        7 | 9 | 10 | 18 | 19 | 20 => 10,
        12 => 6,
        13 => 17,
        14 | 15 => 5,
        16 => 4,
        17 => 3,
        22 => 8,
        23 => 9,
        _ => return None,
    })
}

fn parse_groups(p: &[u8], out: &mut Adsc) -> bool {
    let mut i = 0;
    while i < p.len() {
        let tag = p[i];
        i += 1;
        let len = if tag == 4 {
            if i + 1 < p.len() && matches!(p[i + 1], 1 | 2 | 7) {
                3
            } else {
                2
            }
        } else {
            match group_len(tag) {
                Some(l) => l,
                None => return false,
            }
        };
        if i + len > p.len() {
            return false;
        }
        out.tags.push(tag);
        let g = &p[i..i + len];
        let mut b = Bits { p: g, pos: 0 };
        match tag {
            3 => out.acks.push(g[0]),
            7 | 9 | 10 | 18 | 19 | 20 => {
                if out.pos.as_ref().is_none_or(|q| q.tag != 7) {
                    let lat = angle(b.get(21), 21, 90.0);
                    let lon = angle(b.get(21), 21, 90.0);
                    let alt_ft = sext(b.get(16), 16) * 4;
                    let time_sec = b.get(15) as f64 * 0.125;
                    let fom = b.get(7);
                    out.pos = Some(AdscPos {
                        tag,
                        lat,
                        lon,
                        alt_ft,
                        time_sec,
                        accuracy: ((fom >> 1) & 7) as u8,
                        redundancy_ok: fom & 1 != 0,
                        tcas_ok: (fom >> 4) & 1 != 0,
                    });
                }
            }
            12 => {
                let id: String = (0..8)
                    .map(|_| {
                        let mut c = b.get(6);
                        if c & 0x20 == 0 {
                            c += 0x40;
                        }
                        c as u8 as char
                    })
                    .collect();
                out.flight_id = id.trim_end().to_string();
            }
            14 | 15 => {
                let invalid = b.get(1) != 0;
                let mut h = angle(b.get(12), 12, 90.0);
                if h < 0.0 {
                    h += 360.0;
                }
                let spd = b.get(13);
                let vs = sext(b.get(12), 12) * 16;
                let r = AdscRef {
                    valid: !invalid,
                    track_deg: h,
                    ground_kt: if tag == 14 {
                        spd as f64 / 2.0
                    } else {
                        spd as f64 / 2000.0
                    },
                    vs_fpm: vs,
                };
                if tag == 14 {
                    out.earth = Some(r);
                } else {
                    out.air = Some(r);
                }
            }
            16 => {
                let wind = b.get(9) as f64 / 2.0;
                let _invalid = b.get(1);
                let mut d = angle(b.get(9), 9, 90.0);
                if d < 0.0 {
                    d += 360.0;
                }
                let t = sext(b.get(12), 12) as f64 * 0.25;
                out.meteo = Some((wind, d, t));
            }
            17 => out.icao = (g[0] as u32) << 16 | (g[1] as u32) << 8 | g[2] as u32,
            _ => {}
        }
        i += len;
    }
    true
}

/// Finds and decodes a FANS-1/A ADS-C message (IMI ADS or DIS) in an ACARS text. Uplink contract requests are recognised, not read.
pub fn decode_adsc(text: &str, uplink: bool) -> Option<Adsc> {
    let s = text.as_bytes();
    let mut found = None;
    'imi: for (k, imi) in [&b".ADS."[..], &b".DIS."[..]].iter().enumerate() {
        let mut f = 0;
        while f + imi.len() <= s.len() {
            if &s[f..f + imi.len()] == *imi {
                for gl in [7usize, 4] {
                    if f < gl || !upper_or_digit(&s[f - gl..f]) {
                        continue;
                    }
                    let st = f - gl;
                    if st == 0 || s[st - 1] == b'/' || s[st - 1] == b' ' {
                        found = Some((f, k, st, gl));
                        break 'imi;
                    }
                }
            }
            f += 1;
        }
    }
    let (at, which, st, gl) = found?;
    let (imi, reg, hexat) = (at + 1, at + 4, at + 11);
    if s.len() < hexat + 4 {
        return None;
    }
    let mut out = Adsc {
        ground: String::from_utf8_lossy(&s[st..st + gl]).into_owned(),
        reg: String::from_utf8_lossy(&s[reg..reg + 7])
            .trim_start_matches('.')
            .to_string(),
        disconnect: which == 1,
        uplink,
        ..Adsc::default()
    };
    let mut buf: Vec<u8> = s[imi..hexat].to_vec();
    let head = buf.len();
    let mut k = hexat;
    while k + 1 < s.len() {
        match (hex_val(s[k]), hex_val(s[k + 1])) {
            (Some(h), Some(l)) => buf.push(h * 16 + l),
            _ => break,
        }
        k += 2;
    }
    if buf.len() < head + 2 {
        return Some(out);
    }
    out.crc_ok = arinc_crc(&buf, 0xFFFF) == 0x1D0F;
    let bin = &buf[head..buf.len() - 2];
    if out.disconnect || uplink {
        out.complete = true;
        return Some(out);
    }
    let mut o = out;
    o.complete = parse_groups(bin, &mut o);
    Some(o)
}

/// The detail lines of an ADS-C message.
pub fn describe_adsc(m: &Adsc) -> String {
    let mut s = format!(
        "ADS-C {} from {}, ground {}, CRC {}{}\n",
        if m.disconnect {
            "disconnect"
        } else if m.uplink {
            "uplink (contract request, not read)"
        } else {
            "report"
        },
        m.reg,
        m.ground,
        if m.crc_ok { "good" } else { "FAILED" },
        if m.complete || m.uplink {
            ""
        } else {
            ", groups cut short or unknown"
        }
    );
    if let Some(p) = &m.pos {
        const ACC: [&str; 8] = [
            "navigation lost",
            "< 30 nm",
            "< 15 nm",
            "< 8 nm",
            "< 4 nm",
            "< 1 nm",
            "< 0.25 nm",
            "< 0.05 nm",
        ];
        let mm = (p.time_sec / 60.0) as i32;
        s += &format!(
            "  {}: {:.5} {:.5}, {} ft, at {:02}:{:06.3} past the hour, accuracy {}{}{}\n",
            adsc_tag_name(p.tag),
            p.lat,
            p.lon,
            p.alt_ft,
            mm,
            p.time_sec - mm as f64 * 60.0,
            ACC[(p.accuracy & 7) as usize],
            if p.redundancy_ok {
                ""
            } else {
                ", navigation redundancy lost"
            },
            if p.tcas_ok {
                ""
            } else {
                ", TCAS not available"
            }
        );
    }
    if !m.flight_id.is_empty() {
        s += &format!("  flight id: {}\n", m.flight_id);
    }
    if m.icao != 0 {
        s += &format!("  airframe: ICAO {:06X}\n", m.icao);
    }
    if let Some(e) = m.earth {
        s += &format!(
            "  earth reference: track {:.1} deg{}, ground speed {:.1} kt, vertical {} ft/min\n",
            e.track_deg,
            if e.valid { "" } else { " (invalid)" },
            e.ground_kt,
            e.vs_fpm
        );
    }
    if let Some(a) = m.air {
        s += &format!(
            "  air reference: heading {:.1} deg{}, Mach {:.3}, vertical {} ft/min\n",
            a.track_deg,
            if a.valid { "" } else { " (invalid)" },
            a.ground_kt,
            a.vs_fpm
        );
    }
    if let Some((w, d, t)) = m.meteo {
        s += &format!("  meteo: wind {d:.0} deg {w:.1} kt, temperature {t:.2} C\n");
    }
    for a in &m.acks {
        s += &format!("  contract {a} acknowledged\n");
    }
    s
}

/// The ARINC 622 envelope of a FANS-1/A CPDLC message.
#[derive(Debug, Clone)]
pub struct Cpdlc {
    pub imi: String,
    pub ground: String,
    pub reg: String,
    pub crc_ok: bool,
    pub body_hex: String,
}

/// Finds the envelope of a CPDLC message (IMI AT1, CR1, CC1, DR1) and checks its CRC; the ASN.1 body is kept as hex.
pub fn cpdlc_envelope(text: &str) -> Option<Cpdlc> {
    let at = [".AT1", ".CR1", ".CC1", ".DR1"]
        .iter()
        .filter_map(|i| text.find(i))
        .min()?;
    let s = text.as_bytes();
    let gl = if at >= 7 && upper_or_digit(&s[at - 7..at]) {
        7
    } else if at >= 4 && upper_or_digit(&s[at - 4..at]) {
        4
    } else {
        return None;
    };
    let st = at - gl;
    if st > 0 && gl == 7 && upper_or_digit(&s[st - 1..st]) {
        return None;
    }
    let pay = &s[at + 1..];
    if pay.len() < 3 + 7 + 4 {
        return None;
    }
    let mut body = Vec::new();
    let mut i = 10;
    while i + 1 < pay.len() {
        match (hex_val(pay[i]), hex_val(pay[i + 1])) {
            (Some(h), Some(l)) => body.push(h * 16 + l),
            _ => break,
        }
        i += 2;
    }
    let mut crc_ok = false;
    if body.len() >= 2 {
        let mut c: Vec<u8> = pay[..10].to_vec();
        c.extend_from_slice(&body);
        crc_ok = arinc_crc(&c, 0xFFFF) == 0x1D0F;
        body.truncate(body.len() - 2);
    }
    let reg = String::from_utf8_lossy(&pay[3..10]);
    Some(Cpdlc {
        imi: String::from_utf8_lossy(&pay[..3]).into_owned(),
        ground: String::from_utf8_lossy(&s[st..at]).into_owned(),
        reg: reg.trim_matches(|c| c == '.' || c == ' ').to_string(),
        crc_ok,
        body_hex: crate::common::hex(&body),
    })
}

// ---------------------------------------------------------------- ADS-C builders (test signal)

struct BitOut {
    b: Vec<u8>,
    pos: usize,
}
impl BitOut {
    fn new(n: usize) -> BitOut {
        BitOut {
            b: vec![0; n],
            pos: 0,
        }
    }
    fn put(&mut self, v: u32, k: usize) {
        for i in (0..k).rev() {
            if (v >> i) & 1 != 0 {
                self.b[self.pos >> 3] |= 0x80 >> (self.pos & 7);
            }
            self.pos += 1;
        }
    }
}
fn to_field(r: i64, bits: u32) -> u32 {
    let lo = -(1i64 << (bits - 1));
    let hi = (1i64 << (bits - 1)) - 1;
    (r.clamp(lo, hi) as u32) & ((1u32 << bits) - 1)
}
fn from_angle(mut deg: f64, bits: u32, msb: f64) -> u32 {
    if deg > 180.0 {
        deg -= 360.0;
    }
    to_field(
        (deg * (1u32 << (bits - 2)) as f64 / msb).round() as i64,
        bits,
    )
}

/// Basic report group (tag 7).
pub fn adsc_basic_group(lat: f64, lon: f64, alt_ft: i32, sec_past_hour: f64) -> Vec<u8> {
    let mut o = BitOut::new(10);
    o.put(from_angle(lat, 21, 90.0), 21);
    o.put(from_angle(lon, 21, 90.0), 21);
    o.put(to_field((alt_ft as f64 / 4.0).round() as i64, 16), 16);
    o.put(((sec_past_hour * 8.0).round() as u32) & 0x7FFF, 15);
    o.put((1 << 4) | (3 << 1) | 1, 7);
    let mut g = vec![7];
    g.extend(o.b);
    g
}

/// Flight id group (tag 12).
pub fn adsc_flight_id_group(id: &str) -> Vec<u8> {
    let mut o = BitOut::new(6);
    let b = id.as_bytes();
    for k in 0..8 {
        let c = b.get(k).map_or(b' ', |c| c.to_ascii_uppercase());
        o.put((c & 0x3F) as u32, 6);
    }
    let mut g = vec![12];
    g.extend(o.b);
    g
}

/// Earth reference group (tag 14).
pub fn adsc_earth_ref_group(track_deg: f64, ground_kt: f64, vs_fpm: i32) -> Vec<u8> {
    let mut o = BitOut::new(5);
    o.put(0, 1);
    o.put(from_angle(track_deg, 12, 90.0), 12);
    o.put(((ground_kt * 2.0).round() as u32) & 0x1FFF, 13);
    o.put(to_field((vs_fpm as f64 / 16.0).round() as i64, 12), 12);
    let mut g = vec![14];
    g.extend(o.b);
    g
}

/// The ACARS text of an ADS-C downlink: "/" ground address "." "ADS" registration, the groups and the CRC in hex.
pub fn adsc_text(ground: &str, reg: &str, groups: &[u8]) -> String {
    let r: String = reg.chars().take(7).collect();
    let head = format!("ADS{}{r}", ".".repeat(7 - r.len()));
    let mut buf = head.clone().into_bytes();
    buf.extend_from_slice(groups);
    let crc = !arinc_crc(&buf, 0xFFFF);
    format!("/{ground}.{head}{}{:04X}", crate::common::hex(groups), crc)
}

// ---------------------------------------------------------------- multi-block messages

/// Holds the blocks of multi-block ACARS messages (ETB) until the last (ETX) one arrives, or the time runs out.
#[derive(Default)]
pub struct Reassembler {
    held: Vec<(String, f64, Vec<Msg>)>,
}

/// What [`Reassembler::feed`] did with a block.
pub enum Fed {
    /// Not part of a multi-block message: show it as it is.
    Single(Box<Msg>),
    /// Held: more blocks to come.
    Held,
    /// The last block arrived: the joined message.
    Joined(Box<Msg>),
}

/// Seconds a message waits for its next block.
pub const REASM_TIMEOUT: f64 = 60.0;

impl Reassembler {
    fn key(m: &Msg) -> String {
        format!(
            "{}@{:06X}/{}/{}/{}",
            m.reg,
            m.src,
            m.label,
            m.from_air,
            m.msg_num.get(..3).unwrap_or("")
        )
    }

    /// One good ACARS block.
    pub fn feed(&mut self, m: Msg, t: f64) -> Fed {
        let k = Self::key(&m);
        let pos = self.held.iter().position(|h| h.0 == k);
        if m.acars_final {
            let Some(i) = pos else {
                return Fed::Single(Box::new(m));
            };
            let (_, _, mut parts) = self.held.remove(i);
            if parts
                .iter()
                .any(|p| p.block_id == m.block_id && p.acars_text == m.acars_text)
            {
                return Fed::Single(Box::new(m));
            }
            parts.push(m);
            return Fed::Joined(Box::new(join(parts, false)));
        }
        match pos {
            Some(i) => {
                let h = &mut self.held[i];
                if !h
                    .2
                    .iter()
                    .any(|p| p.block_id == m.block_id && p.acars_text == m.acars_text)
                    && h.2.len() < 32
                {
                    h.2.push(m);
                }
                h.1 = t;
            }
            None => {
                if self.held.len() >= 256 {
                    self.held.remove(0);
                }
                self.held.push((k, t, vec![m]));
            }
        }
        Fed::Held
    }

    /// Messages whose next block did not come in time, joined as incomplete.
    pub fn flush(&mut self, now: f64) -> Vec<Msg> {
        let mut out = Vec::new();
        let mut i = 0;
        while i < self.held.len() {
            if now - self.held[i].1 > REASM_TIMEOUT {
                let (_, _, parts) = self.held.remove(i);
                out.push(join(parts, true));
            } else {
                i += 1;
            }
        }
        out
    }

    pub fn clear(&mut self) {
        self.held.clear();
    }
}

fn join(mut parts: Vec<Msg>, incomplete: bool) -> Msg {
    let n = parts.len() as u32;
    let text: String = parts.iter().map(|p| p.acars_text.as_str()).collect();
    let mut m = parts.pop().unwrap_or_default();
    m.acars_text = text;
    m.acars_blocks = n;
    m.acars_incomplete = incomplete;
    m.acars_final = true;
    reanalyse_joined(&mut m);
    m
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn text_positions() {
        let p = text_position("16", "N 51.470,W 0.450,35000,6, 290").unwrap();
        assert!(
            (p.lat - 51.47).abs() < 1e-9 && (p.lon + 0.45).abs() < 1e-9 && p.alt_ft == Some(35000)
        );
        let p = text_position("H1", "POSN51283W001234,ABC,123456,350").unwrap();
        assert!(
            (p.lat - (51.0 + 283.0 / 600.0)).abs() < 1e-9
                && (p.lon + 1.0 + 234.0 / 600.0).abs() < 1e-9
                && p.alt_ft == Some(35000)
        );
        let p = text_position("20", "/PSN51300 E002300,,101010,240").unwrap();
        assert!((p.lat - 51.3).abs() < 1e-9 && (p.lon - 2.3).abs() < 1e-9);
        assert!(text_position("H1", "nothing here").is_none());
        assert!(text_position("16", "N x").is_none());
    }

    #[test]
    fn adsc_round_trip() {
        let mut g = adsc_basic_group(51.4, -0.45, 35000, 1234.5);
        g.extend(adsc_flight_id_group("BA0117"));
        g.extend(adsc_earth_ref_group(270.0, 450.0, -512));
        let t = adsc_text("LHRCAYA", "G-EUUA", &g);
        let a = decode_adsc(&t, false).unwrap();
        assert!(a.crc_ok && a.complete);
        let p = a.pos.unwrap();
        assert!((p.lat - 51.4).abs() < 1e-3 && (p.lon + 0.45).abs() < 1e-3 && p.alt_ft == 35000);
        assert_eq!(a.flight_id, "BA0117");
        let e = a.earth.unwrap();
        assert!((e.track_deg - 270.0).abs() < 0.1 && e.ground_kt == 450.0 && e.vs_fpm == -512);
        assert_eq!(a.reg, "G-EUUA");
        let mut bad = t.into_bytes();
        let n = bad.len();
        bad[n - 6] = if bad[n - 6] == b'0' { b'1' } else { b'0' };
        assert!(
            !decode_adsc(std::str::from_utf8(&bad).unwrap(), false)
                .unwrap()
                .crc_ok
        );
    }

    #[test]
    fn cpdlc_envelope_found() {
        let c = cpdlc_envelope("/LHRCAYA.AT1.G-EUUA0123456789ABCDEF").unwrap();
        assert_eq!(c.imi, "AT1");
        assert_eq!(c.ground, "LHRCAYA");
        assert!(!c.crc_ok);
    }

    #[test]
    fn multi_block_join() {
        let mk = |blk: u8, text: &str, last: bool| Msg {
            reg: "G-ABCD".into(),
            label: "H1".into(),
            msg_num: "M01".into(),
            block_id: blk,
            acars_text: text.into(),
            acars_final: last,
            acars: true,
            ..Msg::default()
        };
        let mut r = Reassembler::default();
        assert!(matches!(r.feed(mk(b'1', "FIRST ", false), 0.0), Fed::Held));
        match r.feed(mk(b'2', "SECOND", true), 1.0) {
            Fed::Joined(m) => {
                assert_eq!(m.acars_text, "FIRST SECOND");
                assert_eq!(m.acars_blocks, 2);
            }
            _ => panic!("not joined"),
        }
        assert!(matches!(r.feed(mk(b'3', "ALONE", false), 2.0), Fed::Held));
        assert!(r.flush(10.0).is_empty());
        let f = r.flush(100.0);
        assert_eq!(f.len(), 1);
        assert!(f[0].acars_incomplete);
    }
}
