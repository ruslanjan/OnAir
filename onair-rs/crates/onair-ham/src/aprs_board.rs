// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The APRS board: weather stations (metric values and a 24 h history),
//! messages, acks and bulletins (APRS101 chapters 12 and 14), and the last
//! position of each station. It reads the decodes of the `aprs` mode (the
//! TNC2 line in the summary) and parses the information field again with
//! `onair_ax25::aprs`. Port of `core/src/packet/aprs_board.cpp`.

use onair_ax25::aprs::{self as ax, Info, T_MESSAGE};
use onair_ax25::arena::{Arena, Span};
use onair_core::Decode;
use std::collections::BTreeMap;

/// One weather report, metric. NaN: not sent.
#[derive(Debug, Clone, Copy)]
pub struct AprsWx {
    pub time_sec: f64,
    pub temp_c: f32,
    pub wind_dir_deg: f32,
    pub wind_kmh: f32,
    pub gust_kmh: f32,
    pub rain_1h_mm: f32,
    pub rain_24h_mm: f32,
    pub rain_midnight_mm: f32,
    pub humidity_pct: f32,
    pub pressure_hpa: f32,
}

impl Default for AprsWx {
    fn default() -> Self {
        let n = f32::NAN;
        AprsWx {
            time_sec: 0.0,
            temp_c: n,
            wind_dir_deg: n,
            wind_kmh: n,
            gust_kmh: n,
            rain_1h_mm: n,
            rain_24h_mm: n,
            rain_midnight_mm: n,
            humidity_pct: n,
            pressure_hpa: n,
        }
    }
}

type WxField = fn(&mut AprsWx) -> &mut f32;
const WX_FIELDS: [WxField; 9] = [
    |w| &mut w.temp_c,
    |w| &mut w.wind_dir_deg,
    |w| &mut w.wind_kmh,
    |w| &mut w.gust_kmh,
    |w| &mut w.rain_1h_mm,
    |w| &mut w.rain_24h_mm,
    |w| &mut w.rain_midnight_mm,
    |w| &mut w.humidity_pct,
    |w| &mut w.pressure_hpa,
];

impl AprsWx {
    pub fn any(&self) -> bool {
        let mut c = *self;
        WX_FIELDS.iter().any(|f| !f(&mut c).is_nan())
    }

    /// From the values as sent (mph, F, inches, mbar). Impossible values are dropped.
    pub fn from_report(w: &onair_ax25::aprs_wx::Weather, time_sec: f64) -> AprsWx {
        const KMH_PER_MPH: f64 = 1.609344;
        const MM_PER_IN: f64 = 25.4;
        let f = |v: f64| v as f32;
        let mut o = AprsWx {
            time_sec,
            temp_c: f((w.temp_f - 32.0) * 5.0 / 9.0),
            wind_dir_deg: f(w.wind_dir_deg),
            wind_kmh: f(w.wind_mph * KMH_PER_MPH),
            gust_kmh: f(w.gust_mph * KMH_PER_MPH),
            rain_1h_mm: f(w.rain_1h_in * MM_PER_IN),
            rain_24h_mm: f(w.rain_24h_in * MM_PER_IN),
            rain_midnight_mm: f(w.rain_midnight_in * MM_PER_IN),
            humidity_pct: f(w.humidity_pct),
            pressure_hpa: f(w.pressure_mbar),
        };
        let clip = |v: &mut f32, lo: f32, hi: f32| {
            if !v.is_finite() || *v < lo || *v > hi {
                *v = f32::NAN;
            }
        };
        clip(&mut o.temp_c, -90.0, 65.0);
        clip(&mut o.humidity_pct, 0.0, 100.0);
        clip(&mut o.pressure_hpa, 800.0, 1100.0);
        clip(&mut o.wind_dir_deg, 0.0, 360.0);
        for v in [
            &mut o.wind_kmh,
            &mut o.gust_kmh,
            &mut o.rain_1h_mm,
            &mut o.rain_24h_mm,
            &mut o.rain_midnight_mm,
        ] {
            clip(v, 0.0, 10_000.0);
        }
        o
    }

    /// "12.3 °C  NW 14 km/h": the short text for a label; "" when nothing is known.
    pub fn label(&self) -> String {
        let mut o = String::new();
        if !self.temp_c.is_nan() {
            o.push_str(&format!("{:.1} \u{b0}C", self.temp_c));
        }
        if !self.wind_kmh.is_nan() {
            if !o.is_empty() {
                o.push_str("  ");
            }
            if !self.wind_dir_deg.is_nan() && self.wind_kmh > 0.5 {
                o.push_str(&format!(
                    "{} {:.0} km/h",
                    compass(self.wind_dir_deg),
                    self.wind_kmh
                ));
            } else {
                o.push_str(&format!("{:.0} km/h", self.wind_kmh));
            }
        }
        if o.is_empty() && !self.humidity_pct.is_nan() {
            o = format!("{:.0} %", self.humidity_pct);
        }
        if o.is_empty() && !self.pressure_hpa.is_nan() {
            o = format!("{:.1} hPa", self.pressure_hpa);
        }
        o
    }
}

/// The history keeps 24 h, one point per 5 minutes at most.
pub const WX_HISTORY_SEC: f64 = 24.0 * 3600.0;
pub const WX_STEP_SEC: f64 = 300.0;

/// "N", "NE"... (8 points); "" for NaN.
pub fn compass(deg: f32) -> &'static str {
    if deg.is_nan() {
        return "";
    }
    const K: [&str; 8] = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"];
    K[(((deg + 22.5 + 360.0) % 360.0) / 45.0).floor() as usize & 7]
}

/// Merge the newest report into the last values (a missing value keeps the
/// one before for at most 2 h) and into the history.
pub fn wx_add(last: &mut AprsWx, hist: &mut Vec<AprsWx>, r: &AprsWx) {
    if !r.any() {
        return;
    }
    let keep =
        last.any() && r.time_sec - last.time_sec >= 0.0 && r.time_sec - last.time_sec < 7200.0;
    let mut m = *r;
    if keep {
        let mut l = *last;
        for f in WX_FIELDS {
            if f(&mut m).is_nan() {
                *f(&mut m) = *f(&mut l);
            }
        }
    }
    *last = m;
    match hist.last_mut() {
        Some(b) if r.time_sec >= b.time_sec && r.time_sec - b.time_sec < WX_STEP_SEC => {
            let t0 = b.time_sec;
            let mut p = *r;
            for f in WX_FIELDS {
                if f(&mut p).is_nan() {
                    *f(&mut p) = *f(b);
                }
            }
            p.time_sec = t0;
            *b = p;
        }
        Some(b) if r.time_sec < b.time_sec => {
            let at = hist.partition_point(|x| x.time_sec <= r.time_sec);
            hist.insert(at, *r);
        }
        _ => hist.push(*r),
    }
    let newest = hist.last().map_or(0.0, |w| w.time_sec);
    let drop = hist
        .iter()
        .take_while(|w| newest - w.time_sec > WX_HISTORY_SEC)
        .count();
    hist.drain(..drop);
    let cap = (WX_HISTORY_SEC / WX_STEP_SEC) as usize + 16;
    if hist.len() > cap {
        let n = hist.len() - cap;
        hist.drain(..n);
    }
}

// ---- messages ----

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AprsMsgKind {
    Message,
    Bulletin,
    Announcement,
    GroupBulletin,
    Nws,
}

impl AprsMsgKind {
    pub fn name(self) -> &'static str {
        match self {
            AprsMsgKind::Message => "message",
            AprsMsgKind::Bulletin => "bulletin",
            AprsMsgKind::Announcement => "announcement",
            AprsMsgKind::GroupBulletin => "group bulletin",
            AprsMsgKind::Nws => "weather service",
        }
    }
}

/// The kind of a message from its addressee.
pub fn addressee_kind(addressee: &str) -> AprsMsgKind {
    let a = addressee.trim().to_ascii_uppercase();
    let b = a.as_bytes();
    if b.len() >= 4 && a.starts_with("BLN") {
        let c = b[3];
        if b.len() == 4 {
            if c.is_ascii_digit() {
                return AprsMsgKind::Bulletin;
            }
            if c.is_ascii_uppercase() {
                return AprsMsgKind::Announcement;
            }
        } else if c.is_ascii_digit() {
            return AprsMsgKind::GroupBulletin;
        } else if c.is_ascii_uppercase() {
            return AprsMsgKind::Announcement;
        }
    }
    if a.starts_with("NWS-") || a.starts_with("NWS_") {
        return AprsMsgKind::Nws;
    }
    if b.len() >= 4
        && (a.starts_with("SKY") || a.starts_with("CWA") || a.starts_with("BOM"))
        && (b[3] == b'-' || b[3] == b'_' || b[3].is_ascii_alphabetic())
    {
        return AprsMsgKind::Nws;
    }
    AprsMsgKind::Message
}

fn base(c: &str) -> &str {
    c.split('-').next().unwrap_or(c)
}

/// The addressee is the user's call. Without an SSID the call matches every SSID.
pub fn is_for_call(addressee: &str, my_call: &str) -> bool {
    let a = addressee.trim().to_ascii_uppercase();
    let m = my_call.trim().to_ascii_uppercase();
    if a.is_empty() || m.is_empty() {
        return false;
    }
    if m.contains('-') {
        return a == m || (m.len() > 2 && m.ends_with("-0") && a == base(&m));
    }
    base(&a) == m
}

fn same_call(a: &str, b: &str) -> bool {
    a.trim().eq_ignore_ascii_case(b.trim())
}

#[derive(Debug, Clone, PartialEq)]
pub struct AprsMessage {
    pub time_sec: f64,
    pub last_sec: f64,
    pub from: String,
    pub to: String,
    pub text: String,
    pub msg_no: String,
    pub kind: AprsMsgKind,
    pub acked: bool,
    pub rejected: bool,
    pub to_me: bool,
    pub from_me: bool,
    pub copies: u32,
}

/// One message packet as the board needs it.
#[derive(Debug, Clone, Default)]
pub struct MsgInfo {
    pub addressee: String,
    pub text: String,
    pub msg_no: String,
    pub is_ack: bool,
    pub is_rej: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Added {
    No,
    New,
    Again,
    Ack,
}

#[derive(Debug, Clone)]
pub struct AprsMessageLog {
    list: Vec<AprsMessage>,
    my: String,
    max: usize,
}

impl Default for AprsMessageLog {
    fn default() -> Self {
        AprsMessageLog {
            list: Vec::new(),
            my: String::new(),
            max: 500,
        }
    }
}

impl AprsMessageLog {
    pub fn set_my_call(&mut self, call: &str) {
        self.my = call.to_owned();
        for m in &mut self.list {
            m.to_me = m.kind == AprsMsgKind::Message && is_for_call(&m.to, call);
            m.from_me = is_for_call(&m.from, call);
        }
    }
    pub fn my_call(&self) -> &str {
        &self.my
    }
    pub fn set_max(&mut self, n: usize) {
        self.max = n.max(20);
    }
    /// Oldest first.
    pub fn list(&self) -> &[AprsMessage] {
        &self.list
    }
    pub fn clear(&mut self) {
        self.list.clear();
    }

    /// One message packet from `from`.
    pub fn add(&mut self, t: f64, from: &str, a: &MsgInfo) -> Added {
        let to = a.addressee.trim();
        if to.is_empty() {
            return Added::No;
        }
        if a.is_ack || a.is_rej {
            if a.msg_no.is_empty() {
                return Added::No;
            }
            for m in self.list.iter_mut().rev() {
                if m.kind != AprsMsgKind::Message || m.msg_no != a.msg_no {
                    continue;
                }
                if !same_call(&m.from, to) || !same_call(&m.to, from) {
                    continue;
                }
                if a.is_ack {
                    m.acked = true;
                } else {
                    m.rejected = true;
                }
                return Added::Ack;
            }
            return Added::No;
        }
        if ["PARM.", "UNIT.", "EQNS.", "BITS."]
            .iter()
            .any(|p| a.text.starts_with(p))
        {
            return Added::No;
        }
        let kind = addressee_kind(to);
        let window = if kind == AprsMsgKind::Message {
            3600.0
        } else {
            12.0 * 3600.0
        };
        for m in self.list.iter_mut().rev() {
            if t - m.last_sec > window {
                continue;
            }
            if !same_call(&m.from, from)
                || !same_call(&m.to, to)
                || m.msg_no != a.msg_no
                || m.text != a.text
            {
                continue;
            }
            m.copies += 1;
            m.last_sec = m.last_sec.max(t);
            return Added::Again;
        }
        self.list.push(AprsMessage {
            time_sec: t,
            last_sec: t,
            from: from.to_owned(),
            to: to.to_owned(),
            text: a.text.clone(),
            msg_no: a.msg_no.clone(),
            kind,
            acked: false,
            rejected: false,
            to_me: kind == AprsMsgKind::Message && is_for_call(to, &self.my),
            from_me: is_for_call(from, &self.my),
            copies: 1,
        });
        if self.list.len() > self.max {
            let n = self.list.len() - self.max;
            self.list.drain(..n);
        }
        Added::New
    }
}

/// The conversation of a message: "A <> B"; bulletins "BLN1 from X".
pub fn thread_key(m: &AprsMessage) -> String {
    if m.kind != AprsMsgKind::Message {
        return format!(
            "{} from {}",
            m.to.to_ascii_uppercase(),
            m.from.to_ascii_uppercase()
        );
    }
    let (mut a, mut b) = (m.from.to_ascii_uppercase(), m.to.to_ascii_uppercase());
    if b < a {
        std::mem::swap(&mut a, &mut b);
    }
    format!("{a} <> {b}")
}

// ---- the board ----

/// One station heard.
#[derive(Debug, Clone, Default)]
pub struct AprsStation {
    pub call: String,
    pub last_sec: f64,
    pub packets: u32,
    pub position: Option<(f64, f64)>,
    pub symbol: String,
    pub comment: String,
    pub wx: Option<AprsWx>,
    pub wx_hist: Vec<AprsWx>,
}

/// Most stations kept (the oldest leave first).
pub const MAX_STATIONS: usize = 2000;

/// Stations, weather and messages from APRS decodes.
#[derive(Debug, Clone, Default)]
pub struct AprsBoard {
    pub stations: BTreeMap<String, AprsStation>,
    pub messages: AprsMessageLog,
    pub packets: u64,
}

fn span(buf: &[u8], s: Span) -> String {
    let (o, n) = (s.off as usize, s.len as usize);
    buf.get(o..o + n)
        .map(|b| String::from_utf8_lossy(b).into_owned())
        .unwrap_or_default()
}

/// The parts of a TNC2 line "FROM>TO,PATH:info".
pub fn split_tnc2(line: &str) -> Option<(&str, &str, &str)> {
    let gt = line.find('>')?;
    let colon = line[gt..].find(':')? + gt;
    let from = &line[..gt];
    let to = line[gt + 1..colon].split(',').next().unwrap_or("");
    Some((from, to, &line[colon + 1..]))
}

impl AprsBoard {
    /// Take one decode; decodes of other modes are ignored. True when it was an APRS packet.
    pub fn feed(&mut self, d: &Decode) -> bool {
        if d.mode.0 != "aprs" {
            return false;
        }
        let t = d
            .time
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0.0, |x| x.as_secs_f64());
        self.feed_tnc2(t, &d.summary)
    }

    /// Take one TNC2 line heard at `t` (Unix seconds).
    pub fn feed_tnc2(&mut self, t: f64, line: &str) -> bool {
        let Some((from, to, info)) = split_tnc2(line) else {
            return false;
        };
        if from.is_empty() || from.len() > 12 {
            return false;
        }
        self.packets += 1;
        let dest = base(to).as_bytes();
        let mut buf = vec![0u8; 4096];
        let mut o = Info::default();
        let ok = {
            let mut a = Arena::new(&mut buf);
            ax::parse(dest, info.as_bytes(), &mut o, &mut a)
        };
        let from_u = from.to_ascii_uppercase();
        if ok && o.kind == T_MESSAGE {
            let m = MsgInfo {
                addressee: span(&buf, o.name),
                text: span(&buf, o.text),
                msg_no: span(&buf, o.msg_no),
                is_ack: o.is_ack,
                is_rej: o.is_rej,
            };
            self.messages.add(t, &from_u, &m);
        }
        if !self.stations.contains_key(&from_u) && self.stations.len() >= MAX_STATIONS {
            let oldest = self
                .stations
                .iter()
                .min_by(|a, b| a.1.last_sec.total_cmp(&b.1.last_sec))
                .map(|(k, _)| k.clone());
            if let Some(k) = oldest {
                self.stations.remove(&k);
            }
        }
        let st = self.stations.entry(from_u.clone()).or_default();
        st.call = from_u;
        st.last_sec = st.last_sec.max(t);
        st.packets += 1;
        if ok {
            if o.has_pos
                && o.lat.abs() <= 90.0
                && o.lon.abs() <= 180.0
                && o.kind != ax::T_OBJECT
                && o.kind != ax::T_ITEM
            {
                st.position = Some((o.lat, o.lon));
            }
            if o.sym_code != 0 {
                st.symbol = format!("{}{}", o.sym_table as char, o.sym_code as char);
            }
            let c = span(&buf, o.comment);
            if !c.is_empty() && o.kind != T_MESSAGE {
                st.comment = c;
            }
            if o.has_wx {
                let r = AprsWx::from_report(&o.wx, t);
                let mut last = st.wx.unwrap_or_default();
                wx_add(&mut last, &mut st.wx_hist, &r);
                if last.any() {
                    st.wx = Some(last);
                }
            }
        }
        true
    }

    pub fn weather_stations(&self) -> impl Iterator<Item = &AprsStation> {
        self.stations.values().filter(|s| s.wx.is_some())
    }

    pub fn clear(&mut self) {
        self.stations.clear();
        self.messages.clear();
        self.packets = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn msg(to: &str, text: &str, no: &str, ack: bool, rej: bool) -> MsgInfo {
        MsgInfo {
            addressee: to.into(),
            text: text.into(),
            msg_no: no.into(),
            is_ack: ack,
            is_rej: rej,
        }
    }
    fn m(to: &str, text: &str, no: &str) -> MsgInfo {
        msg(to, text, no, false, false)
    }

    #[test]
    fn kinds() {
        use AprsMsgKind::*;
        for (a, k) in [
            ("BLN0", Bulletin),
            ("BLN9     ", Bulletin),
            ("BLNA", Announcement),
            ("blnq", Announcement),
            ("BLN3WX", GroupBulletin),
            ("NWS-TSTRM", Nws),
            ("SKYMRX", Nws),
            ("CWAOKC", Nws),
            ("LY2XX-7", Message),
            ("BLN", Message),
            ("SKY", Message),
        ] {
            assert_eq!(addressee_kind(a), k, "{a}");
        }
        assert!(is_for_call("LY2XX-7", "LY2XX"));
        assert!(is_for_call("ly2xx", "LY2XX"));
        assert!(is_for_call("LY2XX  ", "LY2XX-0"));
        assert!(!is_for_call("LY2XX-7", "LY2XX-9"));
        assert!(is_for_call("LY2XX-9", "LY2XX-9"));
        assert!(!is_for_call("LY2XXA", "LY2XX"));
        assert!(!is_for_call("LY2XX", ""));
    }

    #[test]
    fn messages() {
        let mut log = AprsMessageLog::default();
        log.set_my_call("LY2XX");
        assert_eq!(
            log.add(10.0, "LY1AB-9", &m("LY2XX-7", "hello", "12")),
            Added::New
        );
        assert!(log.list()[0].to_me && !log.list()[0].from_me);
        assert_eq!(
            log.add(40.0, "LY1AB-9", &m("LY2XX-7", "hello", "12")),
            Added::Again
        );
        assert!(log.list()[0].copies == 2 && log.list()[0].last_sec == 40.0);
        assert_eq!(
            log.add(41.0, "LY2XX-7", &msg("LY1AB-9", "", "13", true, false)),
            Added::No
        );
        assert_eq!(
            log.add(42.0, "LY3ZZ", &msg("LY1AB-9", "", "12", true, false)),
            Added::No
        );
        assert_eq!(
            log.add(43.0, "ly2xx-7", &msg("LY1AB-9", "", "12", true, false)),
            Added::Ack
        );
        assert!(log.list()[0].acked);
        assert_eq!(
            log.add(50.0, "LY2XX-7", &m("LY1AB-9", "hi back", "5")),
            Added::New
        );
        assert!(log.list()[1].from_me && !log.list()[1].to_me);
        assert_eq!(thread_key(&log.list()[0]), thread_key(&log.list()[1]));
        assert_eq!(
            log.add(51.0, "LY1AB-9", &msg("LY2XX-7", "", "5", false, true)),
            Added::Ack
        );
        assert!(log.list()[1].rejected && !log.list()[1].acked);
        assert_eq!(
            log.add(60.0, "LY4WX", &m("LY4WX", "PARM.Volt,Temp", "")),
            Added::No
        );
        assert_eq!(
            log.add(70.0, "LY1AB-9", &m("LY2XX-7", "hello", "12")),
            Added::Again
        );
        assert_eq!(
            log.add(3770.0, "LY1AB-9", &m("LY2XX-7", "hello", "12")),
            Added::New
        );
        assert_eq!(
            log.add(100.0, "LY5B", &m("BLN1", "Net tonight 20:00", "")),
            Added::New
        );
        assert!(log.list().last().unwrap().kind == AprsMsgKind::Bulletin);
        assert_eq!(
            log.add(
                100.0 + 6.0 * 3600.0,
                "LY5B",
                &m("BLN1", "Net tonight 20:00", "")
            ),
            Added::Again
        );
        assert_eq!(log.add(110.0, "LY5B", &m("", "x", "")), Added::No);
        let mut l2 = AprsMessageLog::default();
        l2.add(1.0, "A", &m("B-3", "x", "1"));
        assert!(!l2.list()[0].to_me);
        l2.set_my_call("b");
        assert!(l2.list()[0].to_me);
        let mut l3 = AprsMessageLog::default();
        l3.set_max(20);
        for i in 0..50 {
            l3.add(f64::from(i), "A", &m("B", &format!("m{i}"), &i.to_string()));
        }
        assert!(l3.list().len() == 20 && l3.list()[0].text == "m30");
    }

    fn near(a: f32, b: f64, tol: f64) -> bool {
        (f64::from(a) - b).abs() <= tol
    }

    #[test]
    fn weather() {
        let w = onair_ax25::aprs_wx::Weather {
            wind_dir_deg: 220.0,
            wind_mph: 4.0,
            gust_mph: 5.0,
            temp_f: 98.0,
            rain_1h_in: 0.10,
            rain_24h_in: 1.0,
            rain_midnight_in: 0.5,
            humidity_pct: 45.0,
            pressure_mbar: 1009.8,
            ..Default::default()
        };
        let x = AprsWx::from_report(&w, 100.0);
        assert!(
            near(x.temp_c, 36.67, 0.01)
                && near(x.wind_kmh, 6.437, 0.01)
                && near(x.gust_kmh, 8.047, 0.01)
        );
        assert!(
            near(x.rain_1h_mm, 2.54, 0.001)
                && near(x.rain_24h_mm, 25.4, 0.001)
                && near(x.rain_midnight_mm, 12.7, 0.001)
        );
        assert!(
            near(x.humidity_pct, 45.0, 0.0)
                && near(x.pressure_hpa, 1009.8, 0.01)
                && near(x.wind_dir_deg, 220.0, 0.0)
        );
        assert_eq!(x.label(), "36.7 \u{b0}C  SW 6 km/h");
        let bad = onair_ax25::aprs_wx::Weather {
            temp_f: 400.0,
            humidity_pct: 140.0,
            pressure_mbar: 20.0,
            ..Default::default()
        };
        assert!(!AprsWx::from_report(&bad, 0.0).any());
        assert_eq!(compass(0.0), "N");
        assert_eq!(compass(359.0), "N");
        assert_eq!(compass(90.0), "E");
        assert_eq!(compass(f32::NAN), "");

        let mut last = AprsWx::default();
        let mut hist = Vec::new();
        wx_add(&mut last, &mut hist, &x);
        let w2 = onair_ax25::aprs_wx::Weather {
            wind_mph: 10.0,
            ..Default::default()
        };
        wx_add(&mut last, &mut hist, &AprsWx::from_report(&w2, 1000.0));
        assert!(near(last.temp_c, 36.67, 0.01) && near(last.wind_kmh, 16.09, 0.01));
        assert!(hist.len() == 2 && hist[1].temp_c.is_nan());
        wx_add(
            &mut last,
            &mut hist,
            &AprsWx::from_report(&w2, 1000.0 + 3.0 * 3600.0),
        );
        assert!(last.temp_c.is_nan());

        let (mut l2, mut h2) = (AprsWx::default(), Vec::new());
        for i in 0..26 * 60 {
            let q = onair_ax25::aprs_wx::Weather {
                temp_f: 50.0 + f64::from(i % 10),
                ..Default::default()
            };
            wx_add(
                &mut l2,
                &mut h2,
                &AprsWx::from_report(&q, f64::from(i) * 60.0),
            );
        }
        assert!(
            h2.len() <= (WX_HISTORY_SEC / WX_STEP_SEC) as usize + 1 && h2.len() >= 280,
            "{}",
            h2.len()
        );
        assert!(h2.last().unwrap().time_sec - h2[0].time_sec <= WX_HISTORY_SEC);
        assert!(h2.windows(2).all(|w| w[0].time_sec <= w[1].time_sec));

        let (mut l3, mut h3) = (AprsWx::default(), Vec::new());
        let q = onair_ax25::aprs_wx::Weather {
            temp_f: 50.0,
            ..Default::default()
        };
        for t in [0.0, 1000.0, 500.0] {
            wx_add(&mut l3, &mut h3, &AprsWx::from_report(&q, t));
        }
        assert!(h3.len() == 3 && h3[1].time_sec == 500.0);
        wx_add(&mut l3, &mut h3, &AprsWx::default());
        assert_eq!(h3.len(), 3);
    }

    #[test]
    fn board_from_decodes() {
        let mut b = AprsBoard::default();
        b.messages.set_my_call("LY2XX");
        let mk = |s: &str| {
            let mut d = Decode::new(onair_core::ModeId("aprs"), s);
            d.time = std::time::UNIX_EPOCH + std::time::Duration::from_secs(1000);
            d
        };
        assert!(b.feed(&mk(
            "LY4WX>APRS,WIDE1-1:@092345z5440.00N/02516.00E_220/004g005t098r010p100P050h45b10098"
        )));
        assert!(b.feed(&mk("LY1AB-9>APRS::LY2XX-7  :hello{12")));
        assert!(b.feed(&mk("LY2XX-7>APRS::LY1AB-9  :ack12")));
        assert!(b.feed(&mk("N0CALL-9>APRS:!4903.50N/07201.75W>088/036 test")));
        assert!(!b.feed(&Decode::new(onair_core::ModeId("ais"), "LY1>APRS:x")));
        assert!(!b.feed(&mk("no tnc2 line")));
        let wx = b.stations["LY4WX"].wx.unwrap();
        assert!(
            near(wx.temp_c, 36.67, 0.01) && near(wx.humidity_pct, 45.0, 0.0),
            "{wx:?}"
        );
        assert_eq!(b.weather_stations().count(), 1);
        let p = b.stations["N0CALL-9"].position.unwrap();
        assert!(
            (p.0 - 49.0583).abs() < 1e-3 && (p.1 + 72.0292).abs() < 1e-3,
            "{p:?}"
        );
        let msgs = b.messages.list();
        assert_eq!(msgs.len(), 1);
        assert!(
            msgs[0].to_me && msgs[0].acked && msgs[0].text == "hello",
            "{msgs:?}"
        );
        for junk in [
            "",
            ">",
            "A>B:",
            "A>B:\u{0101}\u{0102}",
            "A>B::",
            "A>B:!",
            "A>B:`",
        ] {
            b.feed_tnc2(0.0, junk);
        }
    }
}
