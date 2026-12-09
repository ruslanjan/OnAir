// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Watchlists and alerts (C++ `watchlist/watchlist.cpp`): lists of
//! aircraft, ships, APRS call signs, frequencies and words. A decode event
//! that matches an entry raises an alert. Alerts are rate limited, a repeat
//! of the same entry and station is silent for a cooldown, and quiet hours
//! mute them.
//!
//! The push requests (ntfy, Telegram, a webhook) are built here; the
//! tokens never go into the history or a status line. Sending them needs
//! the HTTP client of the net package: until then the panel shows the
//! alert and says that the push was not sent.

use crate::automation::WebRequest;
use crate::event::Event;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet, VecDeque};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Kind {
    #[default]
    Aircraft,
    Ship,
    Aprs,
    Frequency,
    Words,
}

impl Kind {
    pub const ALL: [Kind; 5] = [
        Kind::Aircraft,
        Kind::Ship,
        Kind::Aprs,
        Kind::Frequency,
        Kind::Words,
    ];
    pub fn name(self) -> &'static str {
        match self {
            Kind::Aircraft => "aircraft",
            Kind::Ship => "ship",
            Kind::Aprs => "aprs",
            Kind::Frequency => "frequency",
            Kind::Words => "words",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct List {
    pub id: String,
    pub name: String,
    pub kind: Kind,
    pub enabled: bool,
    /// aircraft: hex, registration, call sign; ship: MMSI or name; aprs:
    /// call sign (no SSID: any SSID); frequency: "162.025" (MHz),
    /// "162025 kHz", "144-146" (MHz range); words: a word or phrase. A
    /// trailing `*` is a prefix.
    pub values: Vec<String>,
    /// Frequency entries: how far from the frequency still counts.
    pub tol_hz: f64,
}

impl Default for List {
    fn default() -> Self {
        List {
            id: String::new(),
            name: "List".into(),
            kind: Kind::Aircraft,
            enabled: true,
            values: Vec::new(),
            tol_hz: 5000.0,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Channels {
    pub notify: bool,
    pub ntfy: bool,
    pub ntfy_server: String,
    pub ntfy_topic: String,
    pub ntfy_token: String,
    pub telegram: bool,
    pub telegram_token: String,
    pub telegram_chat: String,
    pub webhook: bool,
    pub webhook_url: String,
    pub webhook_token: String,
}

impl Default for Channels {
    fn default() -> Self {
        Channels {
            notify: true,
            ntfy: false,
            ntfy_server: "https://ntfy.sh".into(),
            ntfy_topic: String::new(),
            ntfy_token: String::new(),
            telegram: false,
            telegram_token: String::new(),
            telegram_chat: String::new(),
            webhook: false,
            webhook_url: String::new(),
            webhook_token: String::new(),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub enabled: bool,
    pub ch: Channels,
    /// All alerts together; 0: no limit.
    pub max_per_hour: u32,
    /// The same entry and station again: at most this often.
    pub cooldown_s: f64,
    pub quiet_on: bool,
    /// Minutes after midnight, local time.
    pub quiet_start_min: u32,
    pub quiet_end_min: u32,
    pub tz_offset_s: i32,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            enabled: true,
            ch: Channels::default(),
            max_per_hour: 30,
            cooldown_s: 300.0,
            quiet_on: false,
            quiet_start_min: 22 * 60,
            quiet_end_min: 7 * 60,
            tz_offset_s: 0,
        }
    }
}

/// One alert (delivered or not).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Hit {
    pub time: f64,
    pub list: String,
    pub kind: String,
    pub matched: String,
    pub event_type: String,
    pub mode: String,
    /// Who: hex, MMSI, call sign.
    pub ident: String,
    pub summary: String,
    pub delivered: bool,
    /// Not delivered: "quiet hours", "rate limit".
    pub why: String,
}

/// Call signs, hex addresses and names without case, spaces and dashes.
pub fn norm_id(s: &str) -> String {
    s.chars()
        .filter(|c| !matches!(c, ' ' | '-' | '_'))
        .flat_map(char::to_uppercase)
        .collect()
}

fn id_eq(want: &str, prefix: bool, have: &str) -> bool {
    if prefix {
        have.starts_with(want)
    } else {
        have == want
    }
}

/// A frequency entry as a range, Hz.
pub fn freq_range(e: &str, tol: f64) -> Option<(f64, f64)> {
    let mut s = e.trim().to_lowercase();
    let mut mult = 1e6;
    for (u, m) in [("ghz", 1e9), ("mhz", 1e6), ("khz", 1e3), ("hz", 1.0)] {
        if let Some(x) = s.strip_suffix(u) {
            mult = m;
            s = x.trim().to_owned();
            break;
        }
    }
    let num = |t: &str| {
        t.trim()
            .parse::<f64>()
            .ok()
            .filter(|v| v.is_finite() && *v > 0.0)
    };
    match s.get(1..).and_then(|r| r.find('-')).map(|d| d + 1) {
        Some(d) => {
            let (a, b) = (num(&s[..d])?, num(&s[d + 1..])?);
            Some((a.min(b) * mult, a.max(b) * mult))
        }
        None => {
            let a = num(&s)?;
            Some((a * mult - tol, a * mult + tol))
        }
    }
}

fn field(ev: &Event, k: &str) -> String {
    let v = ev.get(k);
    if v.is_null() { String::new() } else { v.text() }
}

fn first_of(ev: &Event, keys: &[&str]) -> String {
    keys.iter()
        .map(|k| field(ev, k))
        .find(|v| !v.is_empty())
        .unwrap_or_default()
}

/// The words of `hay` hold `w` (as a whole word, or a word start when
/// `prefix`).
fn word_in(hay: &str, w: &str, prefix: bool) -> bool {
    if w.is_empty() {
        return false;
    }
    let is_word = |c: char| c.is_alphanumeric();
    let mut from = 0;
    while let Some(p) = hay[from..].find(w) {
        let a = from + p;
        let b = a + w.len();
        let before = hay[..a].chars().next_back().is_none_or(|c| !is_word(c));
        let after = prefix || hay[b..].chars().next().is_none_or(|c| !is_word(c));
        if before && after {
            return true;
        }
        from = a + w.chars().next().map_or(1, char::len_utf8);
    }
    false
}

/// Does the list match the event? Returns (entry, who).
pub fn match_list(l: &List, ev: &Event) -> Option<(String, String)> {
    if l.values.is_empty() {
        return None;
    }
    let keys: &[&str] = match l.kind {
        Kind::Aircraft => &["hex", "icao", "callsign", "flight", "tail", "registration"],
        Kind::Ship => &["mmsi", "name", "callsign", "from_mmsi", "to_mmsi"],
        Kind::Aprs => &["from", "to", "source", "callsign"],
        Kind::Frequency => {
            if !(ev.freq_hz > 0.0) {
                return None;
            }
            return l.values.iter().find_map(|e| {
                let (lo, hi) = freq_range(e, l.tol_hz)?;
                (ev.freq_hz >= lo && ev.freq_hz <= hi).then(|| (e.trim().to_owned(), String::new()))
            });
        }
        Kind::Words => {
            let hay: String = [
                "text",
                "info",
                "summary",
                "destination",
                "name",
                "callsign",
                "message",
            ]
            .iter()
            .map(|k| field(ev, k).to_lowercase())
            .filter(|v| !v.is_empty())
            .collect::<Vec<_>>()
            .join("\n");
            if hay.is_empty() {
                return None;
            }
            return l.values.iter().find_map(|e| {
                let w = e.trim();
                let (body, pre) = match w.strip_suffix('*') {
                    Some(b) => (b, true),
                    None => (w, false),
                };
                word_in(&hay, &body.to_lowercase(), pre).then(|| {
                    (
                        w.to_owned(),
                        first_of(
                            ev,
                            &[
                                "tail", "hex", "icao", "mmsi", "from", "src", "serial", "id",
                                "address",
                            ],
                        ),
                    )
                })
            });
        }
    };
    let cand: Vec<String> = keys
        .iter()
        .map(|k| field(ev, k))
        .filter(|v| !v.is_empty())
        .collect();
    for raw in &l.values {
        let e = raw.trim();
        if e.is_empty() {
            continue;
        }
        let (body, pre) = match e.strip_suffix('*') {
            Some(b) => (b, true),
            None => (e, false),
        };
        for c in &cand {
            let hit = if l.kind == Kind::Aprs {
                let want = body.to_uppercase();
                let have = c.trim().to_uppercase();
                let has_ssid = want.contains('-');
                let base = have.split('-').next().unwrap_or("");
                id_eq(&want, pre, if has_ssid { &have } else { base })
                    || (!has_ssid && id_eq(&want, pre, &have))
            } else {
                id_eq(&norm_id(body), pre, &norm_id(c))
            };
            if hit {
                return Some((e.to_owned(), c.clone()));
            }
        }
    }
    None
}

pub fn in_quiet_hours(s: &Settings, t: f64) -> bool {
    if !s.quiet_on || s.quiet_start_min == s.quiet_end_min {
        return false;
    }
    let sec = (t.floor() as i64 + i64::from(s.tz_offset_s)).rem_euclid(86_400);
    let m = (sec / 60) as u32;
    if s.quiet_start_min < s.quiet_end_min {
        m >= s.quiet_start_min && m < s.quiet_end_min
    } else {
        m >= s.quiet_start_min || m < s.quiet_end_min
    }
}

fn chars_ok(s: &str, extra: &str, max: usize) -> bool {
    !s.is_empty()
        && s.len() <= max
        && s.chars()
            .all(|c| c.is_ascii_alphanumeric() || extra.contains(c))
}

fn token_ok(s: &str) -> bool {
    !s.is_empty() && s.len() <= 300 && s.bytes().all(|c| c.is_ascii_graphic())
}

fn url_ok(u: &str) -> bool {
    (u.starts_with("https://") || u.starts_with("http://"))
        && u.len() > 10
        && u.bytes().all(|c| c.is_ascii_graphic())
}

fn ascii_line(s: &str, max: usize) -> String {
    s.chars()
        .map(|c| {
            if c.is_ascii_graphic() || c == ' ' {
                c
            } else {
                '?'
            }
        })
        .take(max)
        .collect()
}

pub fn build_ntfy(c: &Channels, title: &str, body: &str) -> Result<WebRequest, String> {
    let server = c.ntfy_server.trim().trim_end_matches('/');
    if !url_ok(server) {
        return Err("the ntfy server address is not a web address".into());
    }
    if !chars_ok(&c.ntfy_topic, "_-", 64) {
        return Err("the ntfy topic may hold letters, digits, - and _ only".into());
    }
    let mut headers = vec![format!("Title: {}", ascii_line(title, 100))];
    if !c.ntfy_token.is_empty() {
        if !token_ok(&c.ntfy_token) {
            return Err("the ntfy token has odd characters".into());
        }
        headers.push(format!("Authorization: Bearer {}", c.ntfy_token));
    }
    Ok(WebRequest {
        label: "ntfy".into(),
        url: format!("{server}/{}", c.ntfy_topic),
        content_type: "text/plain; charset=utf-8".into(),
        body: body.into(),
        headers,
    })
}

pub fn build_telegram(c: &Channels, title: &str, body: &str) -> Result<WebRequest, String> {
    if !chars_ok(&c.telegram_token, ":_-", 100) || !c.telegram_token.contains(':') {
        return Err("the Telegram bot token is not valid".into());
    }
    if !chars_ok(&c.telegram_chat, "-@_", 64) {
        return Err("the Telegram chat id is not valid".into());
    }
    Ok(WebRequest {
        label: "telegram".into(),
        url: format!(
            "https://api.telegram.org/bot{}/sendMessage",
            c.telegram_token
        ),
        content_type: "application/json".into(),
        body: serde_json::json!({"chat_id": c.telegram_chat, "text": format!("{title}\n{body}")})
            .to_string(),
        headers: Vec::new(),
    })
}

pub fn build_webhook(c: &Channels, h: &Hit, ev: &Event) -> Result<WebRequest, String> {
    if !url_ok(c.webhook_url.trim()) {
        return Err("the webhook address is not a web address".into());
    }
    let mut headers = Vec::new();
    if !c.webhook_token.is_empty() {
        if !token_ok(&c.webhook_token) {
            return Err("the webhook token has odd characters".into());
        }
        headers.push(format!("Authorization: Bearer {}", c.webhook_token));
    }
    Ok(WebRequest {
        label: "webhook".into(),
        url: c.webhook_url.trim().into(),
        content_type: "application/json".into(),
        body: serde_json::json!({
            "list": h.list, "kind": h.kind, "matched": h.matched, "ident": h.ident,
            "summary": h.summary, "time": h.time.floor(), "type": ev.kind, "mode": ev.mode,
            "freq_hz": ev.freq_hz, "fields": ev.fields,
        })
        .to_string(),
        headers,
    })
}

/// Entries from text: one per line or separated by `,` / `;`; blanks
/// removed, repeats dropped, at most 500 of at most 120 characters.
pub fn split_values(text: &str) -> Vec<String> {
    let mut seen = HashSet::new();
    text.split(['\n', '\r', ',', ';'])
        .map(str::trim)
        .filter(|t| !t.is_empty() && t.len() <= 120)
        .filter(|t| seen.insert(t.to_lowercase()))
        .take(500)
        .map(str::to_owned)
        .collect()
}

pub fn join_values(v: &[String]) -> String {
    v.join("\n")
}

/// An alert to deliver: the notification text and the push requests.
#[derive(Debug, Clone, PartialEq)]
pub struct Alert {
    pub hit: Hit,
    pub title: String,
    pub body: String,
    pub requests: Vec<WebRequest>,
    /// Push channels that are on but set up wrongly (no tokens in the text).
    pub errors: Vec<String>,
}

/// The matcher with its limits.
#[derive(Debug, Clone, Default)]
pub struct Watcher {
    pub lists: Vec<List>,
    pub settings: Settings,
    last_alert: HashMap<String, f64>,
    send_times: VecDeque<f64>,
    history: VecDeque<Hit>,
    sent: u64,
}

const HISTORY_MAX: usize = 300;

impl Watcher {
    pub fn new(lists: Vec<List>, settings: Settings) -> Watcher {
        Watcher {
            lists,
            settings,
            ..Watcher::default()
        }
    }

    /// Match and limit one event; returns the alerts to deliver.
    pub fn process(&mut self, ev: &Event, now: f64) -> Vec<Alert> {
        let mut out = Vec::new();
        if !self.settings.enabled {
            return out;
        }
        for l in self.lists.iter().filter(|l| l.enabled) {
            let Some((matched, ident)) = match_list(l, ev) else {
                continue;
            };
            let mut h = Hit {
                time: now,
                list: if l.name.is_empty() {
                    l.kind.name().into()
                } else {
                    l.name.clone()
                },
                kind: l.kind.name().into(),
                matched,
                ident,
                event_type: ev.kind.clone(),
                mode: ev.mode.clone(),
                ..Hit::default()
            };
            let txt = first_of(
                ev,
                &["text", "info", "summary", "name", "callsign", "destination"],
            )
            .replace(['\n', '\r'], " ");
            let who = if l.kind == Kind::Frequency && ev.freq_hz > 0.0 {
                format!("{:.4} MHz", ev.freq_hz / 1e6)
            } else {
                h.ident.clone()
            };
            let head = if ev.mode.is_empty() {
                &ev.kind
            } else {
                &ev.mode
            };
            let mut s = head.clone();
            if !who.is_empty() {
                s += &format!(" {who}");
            }
            if !txt.is_empty() {
                s += &format!(": {txt}");
            }
            h.summary = crate::util::cut(&s, 220).to_owned();
            let key = format!("{}|{}|{}", l.id, h.matched, h.ident);
            if self
                .last_alert
                .get(&key)
                .is_some_and(|&t| now >= t && now - t < self.settings.cooldown_s)
            {
                continue;
            }
            if self.last_alert.len() > 20_000 {
                self.last_alert.clear();
            }
            self.last_alert.insert(key, now);
            while self.send_times.front().is_some_and(|&t| now - t > 3600.0) {
                self.send_times.pop_front();
            }
            if in_quiet_hours(&self.settings, now) {
                h.why = "quiet hours".into();
            } else if self.settings.max_per_hour > 0
                && self.send_times.len() >= self.settings.max_per_hour as usize
            {
                h.why = "rate limit".into();
            } else {
                h.delivered = true;
                self.send_times.push_back(now);
                self.sent += 1;
                out.push(self.alert(h.clone(), ev));
            }
            self.history.push_back(h);
            while self.history.len() > HISTORY_MAX {
                self.history.pop_front();
            }
        }
        out
    }

    fn alert(&self, hit: Hit, ev: &Event) -> Alert {
        let title = format!("Watchlist: {}", hit.list);
        let body = hit.summary.clone();
        let c = &self.settings.ch;
        let mut requests = Vec::new();
        let mut errors = Vec::new();
        let mut add = |r: Result<WebRequest, String>, label: &str| match r {
            Ok(r) => requests.push(r),
            Err(e) => errors.push(format!("{label}: {e}")),
        };
        if c.ntfy {
            add(build_ntfy(c, &title, &body), "ntfy");
        }
        if c.telegram {
            add(build_telegram(c, &title, &body), "telegram");
        }
        if c.webhook {
            add(build_webhook(c, &hit, ev), "webhook");
        }
        Alert {
            hit,
            title,
            body,
            requests,
            errors,
        }
    }

    /// Oldest first, the last 300.
    pub fn history(&self) -> Vec<Hit> {
        self.history.iter().cloned().collect()
    }
    pub fn clear_history(&mut self) {
        self.history.clear();
    }
    pub fn alerts_sent(&self) -> u64 {
        self.sent
    }
}

/// The lists and settings as JSON.
pub fn to_json(lists: &[List], s: &Settings) -> String {
    serde_json::to_string_pretty(&serde_json::json!({"lists": lists, "settings": s}))
        .unwrap_or_default()
}

pub fn from_json(text: &str) -> Result<(Vec<List>, Settings), String> {
    #[derive(Deserialize)]
    struct F {
        #[serde(default)]
        lists: Vec<List>,
        #[serde(default)]
        settings: Settings,
    }
    let f: F = serde_json::from_str(text).map_err(|e| e.to_string())?;
    Ok((f.lists, f.settings))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn list(kind: Kind, v: &[&str]) -> List {
        List {
            id: kind.name().into(),
            name: kind.name().into(),
            kind,
            values: v.iter().map(|s| (*s).to_owned()).collect(),
            ..List::default()
        }
    }

    #[test]
    fn matching() {
        let plane = Event::new("adsb.decode")
            .str("hex", "3C6444")
            .str("callsign", "DLH4AB");
        assert_eq!(
            match_list(&list(Kind::Aircraft, &["3c-6444"]), &plane),
            Some(("3c-6444".into(), "3C6444".into()))
        );
        assert!(match_list(&list(Kind::Aircraft, &["DLH*"]), &plane).is_some());
        assert!(match_list(&list(Kind::Aircraft, &["BAW*"]), &plane).is_none());
        let aprs = Event::new("aprs.decode").str("from", "LY2ABC-9");
        assert!(match_list(&list(Kind::Aprs, &["ly2abc"]), &aprs).is_some());
        assert!(match_list(&list(Kind::Aprs, &["LY2ABC-9"]), &aprs).is_some());
        assert!(match_list(&list(Kind::Aprs, &["LY2ABC-7"]), &aprs).is_none());
        let f = Event::new("fm.decode").at(0.0, "fm", 162.0251e6);
        assert!(match_list(&list(Kind::Frequency, &["162.025"]), &f).is_some());
        assert!(match_list(&list(Kind::Frequency, &["162-163"]), &f).is_some());
        assert!(match_list(&list(Kind::Frequency, &["162100 kHz"]), &f).is_none());
        let w = Event::new("pager.decode").str("text", "Fire at the harbour, unit 7");
        assert!(match_list(&list(Kind::Words, &["fire"]), &w).is_some());
        assert!(match_list(&list(Kind::Words, &["harb*"]), &w).is_some());
        assert!(match_list(&list(Kind::Words, &["harb"]), &w).is_none());
        assert!(match_list(&list(Kind::Words, &["at the"]), &w).is_some());
        assert_eq!(freq_range("144-146", 0.0), Some((144e6, 146e6)));
        assert_eq!(freq_range("x", 0.0), None);
    }

    #[test]
    fn cooldown_rate_and_quiet() {
        let mut w = Watcher::new(
            vec![list(Kind::Aircraft, &["DLH*"])],
            Settings {
                max_per_hour: 2,
                cooldown_s: 100.0,
                ..Settings::default()
            },
        );
        let p = |c: &str| Event::new("adsb.decode").str("callsign", c);
        assert_eq!(w.process(&p("DLH1"), 0.0).len(), 1);
        assert_eq!(w.process(&p("DLH1"), 50.0).len(), 0, "repeat");
        assert_eq!(w.process(&p("DLH2"), 60.0).len(), 1);
        assert_eq!(w.process(&p("DLH3"), 70.0).len(), 0, "rate limit");
        assert_eq!(w.history().last().unwrap().why, "rate limit");
        assert_eq!(w.process(&p("DLH1"), 3700.0).len(), 1);
        let s = Settings {
            quiet_on: true,
            tz_offset_s: 3600,
            ..Settings::default()
        };
        assert!(in_quiet_hours(&s, 22.5 * 3600.0));
        assert!(!in_quiet_hours(&s, 12.0 * 3600.0));
        assert!(in_quiet_hours(&s, 5.0 * 3600.0));
    }

    #[test]
    fn push_requests_keep_tokens_out_of_the_text() {
        let ch = Channels {
            ntfy: true,
            ntfy_topic: "alerts".into(),
            ntfy_token: "tk_secret".into(),
            telegram: true,
            telegram_token: "123:abc".into(),
            telegram_chat: "@chan".into(),
            webhook: true,
            webhook_url: "bad".into(),
            ..Channels::default()
        };
        let mut w = Watcher::new(
            vec![list(Kind::Aircraft, &["X"])],
            Settings {
                ch,
                ..Settings::default()
            },
        );
        let a = w.process(&Event::new("adsb.decode").str("hex", "x"), 0.0);
        assert_eq!(a[0].requests.len(), 2);
        assert_eq!(a[0].requests[0].url, "https://ntfy.sh/alerts");
        assert!(
            a[0].requests[0]
                .headers
                .contains(&"Authorization: Bearer tk_secret".into())
        );
        assert_eq!(a[0].errors.len(), 1);
        assert!(!a[0].errors[0].contains("secret"));
        assert!(!format!("{:?}", w.history()).contains("secret"));
        assert!(build_telegram(&Channels::default(), "a", "b").is_err());
    }

    #[test]
    fn values_and_json() {
        assert_eq!(split_values("a, b;\nA\n\n c "), vec!["a", "b", "c"]);
        let l = vec![list(Kind::Ship, &["123"])];
        let (l2, s2) = from_json(&to_json(&l, &Settings::default())).unwrap();
        assert_eq!(l2, l);
        assert_eq!(s2, Settings::default());
    }
}
