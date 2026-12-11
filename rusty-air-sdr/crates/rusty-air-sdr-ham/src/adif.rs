// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ADIF: read and write the records of any logging program. Unknown fields
//! are kept for the round trip. Field lengths are bytes. Port of the ADIF
//! part of `core/src/ham/ham_log.cpp`.

use crate::band::band_name_for;
use std::collections::BTreeMap;

/// Upper-case field name -> value.
pub type AdifFields = BTreeMap<String, String>;

/// One QSO with all its ADIF fields.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LogQso {
    /// Unique in the book while it is open (not written to ADIF).
    pub id: u64,
    pub call: String,
    pub grid: String,
    pub mode: String,
    pub submode: String,
    pub band: String,
    pub freq_hz: f64,
    /// UTC seconds since 1970 (0: not known).
    pub start_utc: f64,
    pub end_utc: f64,
    pub rst_sent: String,
    pub rst_rcvd: String,
    pub name: String,
    pub qth: String,
    pub comment: String,
    pub state: String,
    pub country: String,
    pub cont: String,
    pub my_call: String,
    pub my_grid: String,
    pub tx_pwr: String,
    /// 0: not known.
    pub dxcc: u32,
    pub cqz: u32,
    pub ituz: u32,
    pub qsl_sent: bool,
    pub qsl_rcvd: bool,
    pub lotw_rcvd: bool,
    /// Contest exchange as sent / received, and the CONTEST_ID.
    pub stx: String,
    pub srx: String,
    pub contest_id: String,
    /// Every other ADIF field, written back unchanged.
    pub extra: BTreeMap<String, String>,
}

impl LogQso {
    pub fn confirmed(&self) -> bool {
        self.qsl_rcvd || self.lotw_rcvd
    }
}

/// The header that this program writes.
pub fn adif_header() -> &'static str {
    "RustyAirSDR ADIF export\n<ADIF_VER:5>3.1.4 <PROGRAMID:11>RustyAirSDR <EOH>\n"
}

fn days_from_civil(y: i64, m: u32, d: u32) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = if y >= 0 { y } else { y - 399 } / 400;
    let yoe = (y - era * 400) as u64;
    let mp = if m > 2 { m - 3 } else { m + 9 } as u64;
    let doy = (153 * mp + 2) / 5 + u64::from(d) - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe as i64 - 719_468
}

/// (year, month, day, hour, minute, second) of a UTC time.
pub fn civil(utc: f64) -> (i64, u32, u32, u32, u32, u32) {
    let t = if utc.is_finite() {
        utc.floor() as i64
    } else {
        0
    };
    let mut z = t.div_euclid(86_400);
    let secs = t.rem_euclid(86_400);
    z += 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let mo = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    let y = yoe as i64 + era * 400 + i64::from(mo <= 2);
    (
        y,
        mo,
        d,
        (secs / 3600) as u32,
        (secs / 60 % 60) as u32,
        (secs % 60) as u32,
    )
}

/// "20261022".
pub fn adif_date(utc: f64) -> String {
    let (y, m, d, ..) = civil(utc);
    format!("{y:04}{m:02}{d:02}")
}

/// "120530".
pub fn adif_time(utc: f64) -> String {
    let (.., h, mi, s) = civil(utc);
    format!("{h:02}{mi:02}{s:02}")
}

fn num(s: &str) -> i64 {
    let t = s.trim_start();
    let end = t
        .bytes()
        .enumerate()
        .take_while(|(i, b)| b.is_ascii_digit() || (*i == 0 && (*b == b'-' || *b == b'+')))
        .count();
    t[..end].parse().unwrap_or(0)
}

/// UTC seconds of an ADIF date and time; 0 when the date does not read.
pub fn adif_utc(date: &str, time: &str) -> f64 {
    let db = date.as_bytes();
    if db.len() < 8 || !db[..8].iter().all(u8::is_ascii_digit) {
        return 0.0;
    }
    let (y, mo, d) = (num(&date[0..4]), num(&date[4..6]), num(&date[6..8]));
    if !(1..=12).contains(&mo) || !(1..=31).contains(&d) {
        return 0.0;
    }
    let tb = time.as_bytes();
    let part = |a: usize| -> i64 { std::str::from_utf8(&tb[a..a + 2]).map(num).unwrap_or(0) };
    let (mut h, mut mi, mut s) = (0, 0, 0);
    if tb.len() >= 4 {
        h = part(0);
        mi = part(2);
    }
    if tb.len() >= 6 {
        s = part(4);
    }
    (days_from_civil(y, mo as u32, d as u32) * 86_400 + h * 3600 + mi * 60 + s) as f64
}

/// "CW", "PHONE" or "DIGI" (the DXCC award columns); "" for no mode.
pub fn mode_class(m: &str) -> &'static str {
    let u = m.to_ascii_uppercase();
    match u.as_str() {
        "" => "",
        "CW" => "CW",
        "SSB" | "USB" | "LSB" | "AM" | "FM" | "PH" | "PHONE" | "DIGITALVOICE" | "DSTAR"
        | "C4FM" | "DMR" | "FREEDV" | "M17" => "PHONE",
        _ => "DIGI",
    }
}

fn find_ci(hay_upper: &[u8], needle: &[u8], from: usize) -> Option<usize> {
    if from > hay_upper.len() {
        return None;
    }
    hay_upper[from..]
        .windows(needle.len())
        .position(|w| w == needle)
        .map(|p| p + from)
}

/// The records of an ADIF text. The header (before `<EOH>`) is skipped.
pub fn read_records(text: &str) -> Vec<AdifFields> {
    let s = text.as_bytes();
    let mut out = Vec::new();
    let mut cur = AdifFields::new();
    let mut i = 0;
    {
        let head: Vec<u8> = s[..s.len().min(1 << 16)].to_ascii_uppercase();
        if let Some(eoh) = find_ci(&head, b"<EOH>", 0) {
            let call = find_ci(&head, b"<CALL", 0);
            if (!s.is_empty() && s[0] != b'<') || call.is_none_or(|c| c > eoh) {
                i = eoh + 5;
            }
        }
    }
    while i < s.len() {
        let Some(lt) = s[i..].iter().position(|&b| b == b'<').map(|p| p + i) else {
            break;
        };
        let Some(gt) = s[lt..].iter().position(|&b| b == b'>').map(|p| p + lt) else {
            break;
        };
        let tag = &s[lt + 1..gt];
        i = gt + 1;
        let c1 = tag.iter().position(|&b| b == b':');
        let name = String::from_utf8_lossy(&tag[..c1.unwrap_or(tag.len())]).to_ascii_uppercase();
        if name == "EOR" {
            if !cur.is_empty() {
                out.push(std::mem::take(&mut cur));
            }
            continue;
        }
        if name == "EOH" {
            cur.clear();
            continue;
        }
        let Some(c1) = c1 else { continue };
        let rest = String::from_utf8_lossy(&tag[c1 + 1..]);
        let len = num(&rest);
        if len < 0 || i + len as usize > s.len() {
            break;
        }
        let len = len as usize;
        cur.insert(name, String::from_utf8_lossy(&s[i..i + len]).into_owned());
        i += len;
    }
    if cur.contains_key("CALL") {
        out.push(cur);
    }
    out
}

const KNOWN: &[&str] = &[
    "CALL",
    "GRIDSQUARE",
    "MODE",
    "SUBMODE",
    "BAND",
    "FREQ",
    "QSO_DATE",
    "TIME_ON",
    "QSO_DATE_OFF",
    "TIME_OFF",
    "RST_SENT",
    "RST_RCVD",
    "NAME",
    "QTH",
    "COMMENT",
    "STATE",
    "COUNTRY",
    "CONT",
    "STATION_CALLSIGN",
    "OPERATOR",
    "MY_GRIDSQUARE",
    "TX_PWR",
    "DXCC",
    "CQZ",
    "ITUZ",
    "QSL_SENT",
    "QSL_RCVD",
    "LOTW_QSL_RCVD",
    "STX_STRING",
    "SRX_STRING",
    "STX",
    "SRX",
    "CONTEST_ID",
];

fn yes(v: &str) -> bool {
    matches!(v.bytes().next(), Some(b'Y' | b'y' | b'V' | b'v'))
}

/// One record as a QSO.
pub fn to_qso(f: &AdifFields) -> LogQso {
    let g = |k: &str| f.get(k).cloned().unwrap_or_default();
    let or = |a: &str, b: &str| if g(a).is_empty() { g(b) } else { g(a) };
    let mut q = LogQso {
        call: g("CALL").to_ascii_uppercase(),
        grid: g("GRIDSQUARE").to_ascii_uppercase(),
        mode: g("MODE").to_ascii_uppercase(),
        submode: g("SUBMODE").to_ascii_uppercase(),
        band: g("BAND").to_ascii_lowercase(),
        ..LogQso::default()
    };
    let fr = g("FREQ");
    if !fr.is_empty() {
        q.freq_hz = fr.trim().parse::<f64>().unwrap_or(0.0) * 1e6;
        if !q.freq_hz.is_finite() {
            q.freq_hz = 0.0;
        }
    }
    if q.band.is_empty() && q.freq_hz > 0.0 {
        q.band = band_name_for(q.freq_hz).to_owned();
    }
    q.start_utc = adif_utc(&g("QSO_DATE"), &g("TIME_ON"));
    let doff = or("QSO_DATE_OFF", "QSO_DATE");
    q.end_utc = if g("TIME_OFF").is_empty() {
        q.start_utc
    } else {
        adif_utc(&doff, &g("TIME_OFF"))
    };
    if q.end_utc < q.start_utc && q.end_utc > 0.0 {
        q.end_utc += 86_400.0;
    }
    q.rst_sent = g("RST_SENT");
    q.rst_rcvd = g("RST_RCVD");
    q.name = g("NAME");
    q.qth = g("QTH");
    q.comment = g("COMMENT");
    q.state = g("STATE").to_ascii_uppercase();
    q.country = g("COUNTRY");
    q.cont = g("CONT").to_ascii_uppercase();
    q.my_call = or("STATION_CALLSIGN", "OPERATOR").to_ascii_uppercase();
    q.my_grid = g("MY_GRIDSQUARE").to_ascii_uppercase();
    q.tx_pwr = g("TX_PWR");
    let u = |k: &str| num(&g(k)).max(0) as u32;
    q.dxcc = u("DXCC");
    q.cqz = u("CQZ");
    q.ituz = u("ITUZ");
    q.qsl_sent = yes(&g("QSL_SENT"));
    q.qsl_rcvd = yes(&g("QSL_RCVD"));
    q.lotw_rcvd = yes(&g("LOTW_QSL_RCVD"));
    q.stx = or("STX_STRING", "STX");
    q.srx = or("SRX_STRING", "SRX");
    q.contest_id = g("CONTEST_ID");
    for (k, v) in f {
        if !KNOWN.contains(&k.as_str()) {
            q.extra.insert(k.clone(), v.clone());
        }
    }
    if f.contains_key("OPERATOR") && f.contains_key("STATION_CALLSIGN") {
        q.extra.insert("OPERATOR".into(), g("OPERATOR"));
    }
    q
}

fn field(o: &mut String, name: &str, v: &str) {
    if !v.is_empty() {
        o.push_str(&format!("<{name}:{}>{v} ", v.len()));
    }
}

/// One record ending with `<EOR>` and a new line.
pub fn from_qso(q: &LogQso) -> String {
    let mut o = String::new();
    field(&mut o, "CALL", &q.call);
    field(&mut o, "GRIDSQUARE", &q.grid);
    field(&mut o, "MODE", &q.mode);
    field(&mut o, "SUBMODE", &q.submode);
    let band = if q.band.is_empty() {
        band_name_for(q.freq_hz)
    } else {
        &q.band
    };
    field(&mut o, "BAND", band);
    if q.freq_hz > 0.0 {
        field(&mut o, "FREQ", &format!("{:.6}", q.freq_hz / 1e6));
    }
    if q.start_utc > 0.0 {
        field(&mut o, "QSO_DATE", &adif_date(q.start_utc));
        field(&mut o, "TIME_ON", &adif_time(q.start_utc));
    }
    if q.end_utc > 0.0 {
        field(&mut o, "QSO_DATE_OFF", &adif_date(q.end_utc));
        field(&mut o, "TIME_OFF", &adif_time(q.end_utc));
    }
    for (k, v) in [
        ("RST_SENT", &q.rst_sent),
        ("RST_RCVD", &q.rst_rcvd),
        ("NAME", &q.name),
        ("QTH", &q.qth),
        ("COMMENT", &q.comment),
        ("STATE", &q.state),
        ("COUNTRY", &q.country),
        ("CONT", &q.cont),
    ] {
        field(&mut o, k, v);
    }
    for (k, v) in [("DXCC", q.dxcc), ("CQZ", q.cqz), ("ITUZ", q.ituz)] {
        if v > 0 {
            field(&mut o, k, &v.to_string());
        }
    }
    field(&mut o, "STATION_CALLSIGN", &q.my_call);
    field(&mut o, "MY_GRIDSQUARE", &q.my_grid);
    field(&mut o, "TX_PWR", &q.tx_pwr);
    for (k, v) in [
        ("QSL_SENT", q.qsl_sent),
        ("QSL_RCVD", q.qsl_rcvd),
        ("LOTW_QSL_RCVD", q.lotw_rcvd),
    ] {
        if v {
            field(&mut o, k, "Y");
        }
    }
    field(&mut o, "STX_STRING", &q.stx);
    field(&mut o, "SRX_STRING", &q.srx);
    field(&mut o, "CONTEST_ID", &q.contest_id);
    for (k, v) in &q.extra {
        field(&mut o, k, v);
    }
    o.push_str("<EOR>\n");
    o
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dates() {
        assert_eq!(adif_date(0.0), "19700101");
        assert_eq!(adif_time(0.0), "000000");
        assert_eq!(adif_utc("20261022", "123456"), 1_792_672_496.0);
        assert_eq!(adif_date(1_792_672_496.0), "20261022");
        assert_eq!(adif_time(1_792_672_496.0), "123456");
        assert_eq!(adif_utc("2026", ""), 0.0);
        assert_eq!(adif_utc("20261322", "0000"), 0.0);
        assert_eq!(adif_utc("20000229", "2359"), 951_868_740.0);
        assert_eq!(adif_utc("2026x022", "0000"), 0.0);
    }

    #[test]
    fn mode_classes() {
        assert_eq!(mode_class("FT8"), "DIGI");
        assert_eq!(mode_class("usb"), "PHONE");
        assert_eq!(mode_class("CW"), "CW");
        assert_eq!(mode_class(""), "");
    }

    #[test]
    fn round_trip_every_field() {
        let t0 = 1_792_672_496.0;
        let mut f = LogQso {
            call: "VK2ABC".into(),
            freq_hz: 14.0745e6,
            mode: "FT8".into(),
            start_utc: t0,
            grid: "QF56OD".into(),
            my_call: "LY1ABC".into(),
            my_grid: "KO24".into(),
            end_utc: t0 + 90.0,
            rst_sent: "-12".into(),
            rst_rcvd: "+03".into(),
            name: "Bob".into(),
            qth: "Sydney".into(),
            comment: "first VK, 73".into(),
            state: "NSW".into(),
            country: "Australia".into(),
            cont: "OC".into(),
            tx_pwr: "50".into(),
            dxcc: 150,
            cqz: 30,
            ituz: 59,
            qsl_sent: true,
            lotw_rcvd: true,
            stx: "001".into(),
            srx: "123".into(),
            contest_id: "CQ-WPX-RTTY".into(),
            ..LogQso::default()
        };
        f.extra.insert("APP_OTHER_X".into(), "<odd:3> text".into());
        f.extra.insert("SIG".into(), "POTA".into());
        let rec = from_qso(&f);
        let recs = read_records(&format!("{}{rec}", adif_header()));
        assert_eq!(recs.len(), 1);
        let g = to_qso(&recs[0]);
        assert_eq!(g.band, "20m");
        assert!((g.freq_hz - f.freq_hz).abs() < 1.0);
        let mut f2 = f.clone();
        f2.band = "20m".into();
        f2.freq_hz = g.freq_hz;
        assert_eq!(g, f2);
        assert!(g.confirmed());
        assert_eq!(from_qso(&g), rec);
    }

    #[test]
    fn utf8_lengths_are_bytes() {
        let r = read_records("<CALL:5>LY1AA <NAME:6>Jonas <QTH:8>Kaunas\u{0117} <EOR>");
        assert_eq!(r.len(), 1);
        assert_eq!(r[0]["QTH"], "Kaunas\u{0117}");
        assert_eq!(r[0]["NAME"], "Jonas ");
    }

    #[test]
    fn bad_input_does_not_panic() {
        for t in [
            "",
            "<",
            "<CALL:99>X",
            "<CALL:-1>",
            "<EOH>",
            "\u{0101}<CALL:1>\u{0101}<EOR>",
            "<:3>abc<EOR>",
        ] {
            let _ = read_records(t);
        }
    }
}
