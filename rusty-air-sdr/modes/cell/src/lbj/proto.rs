// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LBJ message layer: numeric POCSAG pages on the railway warning channel turned into train number, speed, kilometre
//! post, direction and (long messages) locomotive, route and position. Fixed fields and the single-use, five-second
//! basic / detail pairing are ported from railair-terminal (Frank1225 and contributors, GPL-3.0-or-later; THIRD_PARTY.md).

use super::loco::MODELS;
use super::pocsag::{NUM, Page};

pub const ADDR_BASIC: u32 = 1_234_000;
pub const ADDR_BASIC_ALT: u32 = 1_233_999;
pub const ADDR_DETAIL: u32 = 1_234_002;
pub const ADDR_DETAIL_ALT: u32 = 1_234_001;
pub const ADDR_TIME: u32 = 1_234_008;

pub fn is_lbj_address(ric: u32) -> bool {
    matches!(
        ric,
        ADDR_BASIC | ADDR_BASIC_ALT | ADDR_DETAIL | ADDR_DETAIL_ALT | ADDR_TIME
    )
}

/// One decoded LBJ message.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LbjMessage {
    pub time_sec: f64,
    pub train: String,
    pub train_base: String,
    pub prefix: String,
    pub direction: String,
    pub speed_kmh: String,
    pub km_marker: String,
    pub loco: String,
    pub loco_code: String,
    pub loco_serial: String,
    pub cab_end: String,
    pub route: String,
    pub unknown_tail: String,
    pub network_time: String,
    pub position: Option<(f64, f64)>,
    pub paired: bool,
    pub time_sync: bool,
    pub detailed: bool,
    pub crc_ok: bool,
    pub address: u32,
    pub corrected_bits: i32,
}

/// What one train has told us in the last seconds (the long message arrives right after the short one).
#[derive(Clone, Debug)]
pub struct Session {
    pending_basic: LbjMessage,
    pending_detail: LbjMessage,
    basic_sec: f64,
    detail_sec: f64,
    pub empty_frames: u64,
    pub rejected: u64,
}

impl Default for Session {
    fn default() -> Self {
        Session {
            pending_basic: LbjMessage::default(),
            pending_detail: LbjMessage::default(),
            basic_sec: -1e9,
            detail_sec: -1e9,
            empty_frames: 0,
            rejected: 0,
        }
    }
}

impl Session {
    /// Forget the pairing (a page of another address came between).
    pub fn break_pair(&mut self) {
        self.basic_sec = -1e9;
        self.detail_sec = -1e9;
    }
}

fn all_digits(s: &str) -> bool {
    !s.is_empty() && s.bytes().all(|c| c.is_ascii_digit())
}
fn blank(s: &str) -> bool {
    s.bytes().all(|c| b" -*?".contains(&c))
}
fn sub(s: &str, a: usize, n: usize) -> &str {
    let a = a.min(s.len());
    let e = (a + n).min(s.len());
    s.get(a..e).unwrap_or("")
}
fn atoi(s: &str) -> i64 {
    let t = s.trim_start();
    let (neg, t) = match t.as_bytes().first() {
        Some(b'-') => (true, &t[1..]),
        Some(b'+') => (false, &t[1..]),
        _ => (false, t),
    };
    let mut v: i64 = 0;
    for c in t.bytes() {
        if !c.is_ascii_digit() {
            break;
        }
        v = v.saturating_mul(10).saturating_add((c - b'0') as i64);
    }
    if neg { -v } else { v }
}

/// Pairs of numeric characters as hex nibbles ('.' = 10, ']' = 14, '[' = 15 are alternative spellings).
fn unhex(numeric: &str) -> Vec<u8> {
    let b = numeric.as_bytes();
    if !b.len().is_multiple_of(2) {
        return Vec::new();
    }
    let nib = |c: u8| match c {
        b'.' => Some(10),
        b']' => Some(14),
        b'[' => Some(15),
        _ => NUM.iter().position(|&x| x == c).map(|p| p as u8),
    };
    let mut out = Vec::new();
    for p in b.chunks(2) {
        match (nib(p[0]), nib(p[1])) {
            (Some(h), Some(l)) => out.push(h * 16 + l),
            _ => return Vec::new(),
        }
    }
    out
}

fn gbk(mut bytes: Vec<u8>) -> String {
    while matches!(bytes.last(), Some(0) | Some(255)) {
        bytes.pop();
    }
    if bytes.is_empty() {
        return String::new();
    }
    let (s, had_errors) = encoding_rs::GBK.decode_without_bom_handling(&bytes);
    if had_errors || s.chars().any(|c| (c as u32) < 32 || c as u32 == 127) {
        return String::new();
    }
    s.trim_matches(' ').to_string()
}

fn locomotive_model(code: u32) -> Option<&'static str> {
    MODELS.iter().find(|m| m.0 == code).map(|m| m.1)
}

/// Eight digits (four of type, four of serial) -> "MODEL-serial".
pub fn lbj_locomotive(raw: &str) -> String {
    if raw.len() != 8 || !all_digits(raw) {
        return String::new();
    }
    let code = &raw[..4];
    let numeric = atoi(code) as u32;
    let mut model = if numeric >= 1000 {
        locomotive_model(numeric)
    } else {
        None
    };
    if model.is_none() && code.ends_with('0') {
        model = locomotive_model(atoi(&code[..3]) as u32);
    }
    format!("{}-{}", model.unwrap_or(code), &raw[4..])
}

fn recent(now: f64, before: f64) -> bool {
    now >= before && now - before <= 5.0
}

fn merge_basic(basic: &LbjMessage, detail: &mut LbjMessage) {
    detail.train_base = basic.train_base.clone();
    detail.train = format!("{}{}", detail.prefix, basic.train_base);
    detail.speed_kmh = basic.speed_kmh.clone();
    detail.km_marker = basic.km_marker.clone();
    detail.direction = basic.direction.clone();
    detail.paired = true;
    detail.crc_ok = detail.crc_ok && basic.crc_ok;
    detail.corrected_bits += basic.corrected_bits;
}

fn parse_basic(p: &Page, st: &mut Session, out: &mut LbjMessage) -> bool {
    let text = if p.digits.len() >= 65 {
        sub(&p.digits, 0, 15)
    } else {
        p.digits.as_str()
    };
    if blank(text) {
        st.empty_frames += 1;
        return false;
    }
    let (train, speed, km): (String, String, String);
    if text.len() == 15 {
        train = sub(text, 0, 5).trim_matches(' ').into();
        speed = sub(text, 5, 5).trim_matches(' ').into();
        km = sub(text, 10, 5).trim_matches(' ').into();
    } else {
        let f: Vec<&str> = text.split_whitespace().collect();
        if f.len() != 3 {
            return false;
        }
        (train, speed, km) = (f[0].into(), f[1].into(), f[2].into());
    }
    if !all_digits(&train) || train.len() > 5 {
        return false;
    }
    let t = atoi(&train);
    out.train_base = t.to_string();
    out.train = out.train_base.clone();
    out.direction = if t % 2 != 0 { "down" } else { "up" }.into();
    if all_digits(&speed) && speed.len() <= 3 && atoi(&speed) <= 400 {
        out.speed_kmh = atoi(&speed).to_string();
    } else if !blank(&speed) {
        return false;
    }
    let magnitude = km.strip_prefix('-').unwrap_or(&km);
    if all_digits(magnitude) && magnitude.len() <= 5 {
        out.km_marker = format!("{:.1}", atoi(&km) as f64 / 10.0);
    } else if !blank(&km) {
        return false;
    }
    true
}

fn parse_detail(p: &Page, out: &mut LbjMessage) -> bool {
    if p.missing != 0 || p.digits.len() < 47 || !p.digits.is_ascii() {
        return false;
    }
    let s = p.digits.as_str();
    let mut prefix = unhex(&s[0..4]);
    if prefix.iter().any(|&c| c != 0 && !(32..=126).contains(&c)) {
        prefix.clear();
    }
    prefix.retain(|&c| c != 0);
    out.prefix = String::from_utf8_lossy(&prefix)
        .trim_matches(' ')
        .to_string();
    let (code, serial) = (&s[4..8], &s[8..12]);
    if all_digits(code) {
        out.loco_code = code.into();
    }
    if all_digits(serial) {
        out.loco_serial = serial.into();
    }
    if !out.loco_code.is_empty() && !out.loco_serial.is_empty() {
        out.loco = lbj_locomotive(&format!("{code}{serial}"));
    }
    out.cab_end = s[12..14].into();
    out.route = gbk(unhex(&s[14..30]));
    out.unknown_tail = sub(s, 47, 3).into();
    if all_digits(&s[30..47]) {
        let lon_min = atoi(&s[33..39]) as f64 / 10000.0;
        let lat_min = atoi(&s[41..47]) as f64 / 10000.0;
        let lon = atoi(&s[30..33]) as f64 + lon_min / 60.0;
        let lat = atoi(&s[39..41]) as f64 + lat_min / 60.0;
        if lon_min < 60.0
            && lat_min < 60.0
            && (70.0..=140.0).contains(&lon)
            && lat > 0.0
            && lat <= 60.0
        {
            out.position = Some((lat, lon));
        }
    }
    out.detailed = true;
    true
}

/// Parses one page; Some(message) when it carries a message to show.
pub fn parse_page(p: &Page, t: f64, st: &mut Session) -> Option<LbjMessage> {
    let mut out = LbjMessage {
        time_sec: t,
        address: p.ric,
        corrected_bits: p.fixed,
        crc_ok: p.missing == 0 && !p.digits.contains('?') && p.fixed <= 2,
        ..LbjMessage::default()
    };
    match p.ric {
        ADDR_TIME => {
            out.time_sync = true;
            let d = &p.digits;
            if d.len() >= 5 && all_digits(sub(d, 1, 4)) {
                let (h, m) = (atoi(sub(d, 1, 2)), atoi(sub(d, 3, 2)));
                if h < 24 && m < 60 {
                    out.network_time = format!("{}:{}", sub(d, 1, 2), sub(d, 3, 2));
                }
            }
            Some(out)
        }
        ADDR_BASIC | ADDR_BASIC_ALT => {
            let empty_before = st.empty_frames;
            if !parse_basic(p, st, &mut out) {
                st.break_pair();
                if st.empty_frames == empty_before {
                    st.rejected += 1;
                }
                return None;
            }
            if p.digits.len() < 65 && recent(t, st.detail_sec) {
                let mut merged = st.pending_detail.clone();
                merge_basic(&out, &mut merged);
                merged.time_sec = t;
                out = merged;
                st.basic_sec = -1e9;
            } else {
                st.pending_basic = out.clone();
                st.basic_sec = t;
            }
            st.detail_sec = -1e9;
            if p.digits.len() >= 65 {
                let q = Page {
                    ric: ADDR_DETAIL,
                    digits: p.digits[p.digits.len() - 50..].to_string(),
                    ..p.clone()
                };
                if let Some(ext) = parse_page(&q, t, st) {
                    out = ext;
                }
            }
            Some(out)
        }
        ADDR_DETAIL | ADDR_DETAIL_ALT => {
            if !parse_detail(p, &mut out) {
                st.break_pair();
                st.rejected += 1;
                return None;
            }
            if recent(t, st.basic_sec) {
                merge_basic(&st.pending_basic, &mut out);
                st.detail_sec = -1e9;
            } else {
                st.pending_detail = out.clone();
                st.detail_sec = t;
            }
            st.basic_sec = -1e9;
            Some(out)
        }
        _ => {
            st.break_pair();
            None
        }
    }
}

/// The basic message text: train(5), space, speed km/h (3, right aligned), space, km post in 0.1 km (5, right aligned).
pub fn format_basic(train: &str, speed_kmh: i32, km_tenths: i32) -> String {
    format!("{train:<5} {speed_kmh:>3} {km_tenths:>5}")
}

/// Hex text of bytes in the numeric alphabet (the inverse of `unhex`), for the generator.
pub fn to_numeric_hex(bytes: &[u8]) -> String {
    bytes
        .iter()
        .flat_map(|&b| {
            [
                NUM[(b >> 4) as usize] as char,
                NUM[(b & 15) as usize] as char,
            ]
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn basic_and_detail_pair() {
        let mut st = Session::default();
        let p = Page {
            ric: ADDR_BASIC,
            digits: format_basic("19533", 67, 382),
            ..Page::default()
        };
        let m = parse_page(&p, 1.0, &mut st).unwrap();
        assert_eq!((m.train.as_str(), m.km_marker.as_str()), ("19533", "38.2"));
        assert_eq!(m.direction, "down");
        // a long message: prefix "K", loco 0106 serial 1234, cab 01, route GBK, position
        let route = encoding_rs::GBK.encode("京沪").0.to_vec();
        let mut r8 = route.clone();
        r8.resize(8, 0);
        let digits = format!(
            "{}{}{}{}{}{}{}{}",
            to_numeric_hex(&[0, b'K']),
            "1060",
            "1234",
            "01",
            to_numeric_hex(&r8),
            "116234560",
            "39123450",
            "   "
        );
        let q = Page {
            ric: ADDR_DETAIL,
            digits,
            ..Page::default()
        };
        let d = parse_page(&q, 2.0, &mut st).unwrap();
        assert!(d.paired && d.detailed);
        assert_eq!(d.train, "K19533");
        assert_eq!(d.loco, "DF4C-1234");
        assert_eq!(d.route, "京沪");
        let (lat, lon) = d.position.unwrap();
        assert!(
            (lat - (39.0 + 12.345 / 60.0)).abs() < 1e-9
                && (lon - (116.0 + 23.456 / 60.0)).abs() < 1e-9
        );
    }
}
