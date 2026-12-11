// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

impl AprsWx {
    pub fn any(&self) -> bool {
        let mut c = *self;
        WX_FIELDS.iter().any(|f| !f(&mut c).is_nan())
    }

    /// From the values as sent (mph, F, inches, mbar). Impossible values are dropped.
    pub fn from_report(w: &rusty_air_sdr_ax25::aprs_wx::Weather, time_sec: f64) -> AprsWx {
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
