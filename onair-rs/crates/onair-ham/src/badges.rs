// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Map badges, the app side (ported from the C++ `core/src/badges/badges_client.cpp`). One OnAir GitHub sign-in serves the plugin
//! marketplace and the live map: the map share reads the marketplace session and sends the token with its posts, only while the user
//! has "Earn badges" on. The server keeps the statistics. This module only reads the session, builds the request parts, and reads the
//! answers of the server for the toast and the Badges panel. No network here.

use serde_json::{Map, Value, json};
use std::collections::{BTreeSet, VecDeque};
use std::path::{Path, PathBuf};
use std::sync::Mutex;

/// The marketplace sign-in.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Session {
    pub token: String,
    pub login: String,
    /// Seconds since 1970.
    pub expires: i64,
}

impl Session {
    pub fn valid(&self, now: i64) -> bool {
        !self.token.is_empty() && !self.login.is_empty() && self.expires > now
    }
}

fn token_chars(t: &str) -> bool {
    (20..=2000).contains(&t.len())
        && t.bytes()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, b'-' | b'_' | b'.'))
}
fn login_chars(l: &str) -> bool {
    !l.is_empty() && l.len() <= 39 && l.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'-')
}
fn clip(s: &str, n: usize) -> String {
    let mut e = n.min(s.len());
    while !s.is_char_boundary(e) {
        e -= 1;
    }
    s[..e].to_string()
}
fn safe_id(s: &str) -> bool {
    !s.is_empty() && s.len() <= 24 && s.bytes().all(|c| c.is_ascii_lowercase() || c == b'_')
}
fn vstr<'a>(v: &'a Value, k: &str) -> &'a str {
    v.get(k).and_then(Value::as_str).unwrap_or("")
}
fn vnum(v: &Value, k: &str) -> f64 {
    v.get(k).and_then(Value::as_f64).unwrap_or(0.0)
}
fn vflag(v: &Value, k: &str, dflt: bool) -> bool {
    v.get(k).and_then(Value::as_bool).unwrap_or(dflt)
}
fn read_small(p: &Path, max: usize) -> String {
    match std::fs::read(p) {
        Ok(b) if b.len() <= max => String::from_utf8_lossy(&b).into_owned(),
        _ => String::new(),
    }
}

/// The sign-in from `<dir>/session.json`. Empty when it is missing, expired or bad, or when the token has characters that a token
/// cannot have (so nothing strange goes into an HTTP header).
pub fn read_session(dir: &Path, now: i64) -> Session {
    let t = read_small(&dir.join("session.json"), 8192);
    let Ok(v) = serde_json::from_str::<Value>(&t) else {
        return Session::default();
    };
    let s = Session {
        token: vstr(&v, "token").into(),
        login: vstr(&v, "login").into(),
        expires: vnum(&v, "expires") as i64,
    };
    if !token_chars(&s.token) || !login_chars(&s.login) || s.expires <= now {
        Session::default()
    } else {
        s
    }
}

/// "Authorization: Bearer <token>" for a valid session, "" if not.
pub fn auth_header(s: &Session, now: i64) -> String {
    if s.valid(now) && token_chars(&s.token) {
        format!("Authorization: Bearer {}", s.token)
    } else {
        String::new()
    }
}

/// The 6-character locator of a position ("" when it is not a real position).
pub fn locator6(lat: f64, lon: f64) -> String {
    if !lat.is_finite()
        || !lon.is_finite()
        || !(-90.0..=90.0).contains(&lat)
        || !(-180.0..=180.0).contains(&lon)
        || (lat == 0.0 && lon == 0.0)
    {
        return String::new();
    }
    let (mut x, mut y) = ((lon + 180.0).min(359.999999), (lat + 90.0).min(179.999999));
    let mut b = String::new();
    b.push((b'A' + (x / 20.0) as u8) as char);
    b.push((b'A' + (y / 10.0) as u8) as char);
    x %= 20.0;
    y %= 10.0;
    b.push((b'0' + (x / 2.0) as u8) as char);
    b.push((b'0' + y as u8) as char);
    x %= 2.0;
    y %= 1.0;
    b.push((b'a' + (x * 12.0) as u8) as char);
    b.push((b'a' + (y * 24.0) as u8) as char);
    b
}

/// A badge earned.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Award {
    pub id: String,
    pub name: String,
    pub icon: String,
    pub tier: i32,
}

/// The account part of an /ingest answer.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct IngestAccount {
    pub present: bool,
    pub login: String,
    /// The token was refused (sign in again).
    pub error: String,
    /// Why this post earned nothing ("duplicate", ...).
    pub note: String,
    pub badges_on: bool,
    pub is_public: bool,
    pub awards: Vec<Award>,
}

pub fn parse_ingest_reply(body: &str) -> IngestAccount {
    let mut a = IngestAccount::default();
    let Ok(v) = serde_json::from_str::<Value>(body) else {
        return a;
    };
    if !v.is_object() {
        return a;
    }
    a.error = clip(vstr(&v, "account_error"), 200);
    if let Some(ac) = v.get("account").filter(|x| x.is_object()) {
        a.present = true;
        a.login = clip(vstr(ac, "login"), 39);
        a.badges_on = vflag(ac, "badges", false);
        a.is_public = vflag(ac, "public", false);
        a.note = clip(vstr(ac, "note"), 40);
    }
    if let Some(aw) = v.get("awards").and_then(Value::as_array) {
        for x in aw {
            if a.awards.len() >= 40 {
                break;
            }
            let w = Award {
                id: vstr(x, "id").into(),
                name: clip(vstr(x, "name"), 60),
                icon: clip(vstr(x, "icon"), 16),
                tier: vnum(x, "tier") as i32,
            };
            if safe_id(&w.id) && (1..=4).contains(&w.tier) && !w.name.is_empty() {
                a.awards.push(w);
            }
        }
    }
    a
}

/// One line for the toast.
pub fn toast_text(a: &Award) -> String {
    format!("Badge earned: {}", a.name)
}

/// Awards that wait for the toast. Thread-safe. An award (id and tier) is shown once, also across restarts when a file is given.
pub struct ToastQueue {
    file: Option<PathBuf>,
    inner: Mutex<(VecDeque<Award>, BTreeSet<String>, bool)>,
}

impl ToastQueue {
    pub fn new(file: Option<PathBuf>) -> Self {
        ToastQueue {
            file,
            inner: Mutex::new((VecDeque::new(), BTreeSet::new(), false)),
        }
    }

    pub fn push(&self, awards: &[Award]) {
        let mut g = self.inner.lock().expect("lock");
        let (q, shown, loaded) = &mut *g;
        if !*loaded {
            *loaded = true;
            if let Some(f) = &self.file {
                for l in read_small(f, 64 * 1024).lines() {
                    if !l.is_empty() && l.len() < 40 {
                        shown.insert(l.to_string());
                    }
                }
            }
        }
        let mut changed = false;
        for a in awards {
            let k = format!("{}:{}", a.id, a.tier);
            if shown.contains(&k) || shown.len() > 2000 {
                continue;
            }
            shown.insert(k);
            changed = true;
            if q.len() < 20 {
                q.push_back(a.clone());
            }
        }
        if changed && let Some(f) = &self.file {
            if let Some(d) = f.parent() {
                let _ = std::fs::create_dir_all(d);
            }
            let text: String = shown.iter().map(|k| format!("{k}\n")).collect();
            let _ = std::fs::write(f, text);
        }
    }

    pub fn pop(&self) -> Option<Award> {
        self.inner.lock().expect("lock").0.pop_front()
    }
    pub fn pending(&self) -> usize {
        self.inner.lock().expect("lock").0.len()
    }
}

/// "Bronze", "Silver", "Gold", "Platinum" ("" for 0).
pub fn tier_name(t: i32) -> &'static str {
    match t {
        1 => "Bronze",
        2 => "Silver",
        3 => "Gold",
        4 => "Platinum",
        _ => "",
    }
}

/// "1,234" / "3.5" / "321 km".
pub fn fmt_value(v: f64, unit: &str) -> String {
    let s = if (v - v.round()).abs() < 1e-9 || v.abs() >= 100.0 {
        let n = v.round() as i64;
        let d = n.unsigned_abs().to_string();
        let mut o = String::new();
        for (i, c) in d.chars().enumerate() {
            if i > 0 && (d.len() - i).is_multiple_of(3) {
                o.push(',');
            }
            o.push(c);
        }
        if n < 0 { format!("-{o}") } else { o }
    } else {
        format!("{v:.1}")
    };
    if unit.is_empty() {
        s
    } else {
        format!("{s} {unit}")
    }
}

/// One row of the Badges panel.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BadgeRow {
    pub id: String,
    pub name: String,
    pub desc: String,
    pub icon: String,
    pub unit: String,
    pub tier: i32,
    pub max_tier: i32,
    pub earned_at: i64,
    pub value: f64,
    pub next: f64,
    pub frac: f64,
    pub progress: String,
}

/// The Badges panel model, from GET /api/me.
#[derive(Clone, Debug, PartialEq)]
pub struct Profile {
    pub ok: bool,
    pub signed_in: bool,
    pub configured: bool,
    pub badges_on: bool,
    pub is_public: bool,
    pub login: String,
    pub by: String,
    pub error: String,
    pub apps: i64,
    pub hours: f64,
    pub range_km: f64,
    pub days: i64,
    pub streak: i64,
    pub best_streak: i64,
    pub objects: i64,
    pub countries: i64,
    pub aircraft: i64,
    pub ships: i64,
    pub sondes: i64,
    pub aprs: i64,
    pub sats: i64,
    pub ham: i64,
    pub fixes: i64,
    pub acars: i64,
    /// Earned first (highest tier, newest), then the others by progress.
    pub badges: Vec<BadgeRow>,
}

impl Default for Profile {
    fn default() -> Self {
        Profile {
            ok: false,
            signed_in: false,
            configured: true,
            badges_on: false,
            is_public: false,
            login: String::new(),
            by: String::new(),
            error: String::new(),
            apps: 0,
            hours: 0.0,
            range_km: 0.0,
            days: 0,
            streak: 0,
            best_streak: 0,
            objects: 0,
            countries: 0,
            aircraft: 0,
            ships: 0,
            sondes: 0,
            aprs: 0,
            sats: 0,
            ham: 0,
            fixes: 0,
            acars: 0,
            badges: Vec::new(),
        }
    }
}

impl Profile {
    pub fn earned_count(&self) -> usize {
        self.badges.iter().filter(|b| b.tier > 0).count()
    }
}

pub fn parse_me(body: &str) -> Profile {
    let mut p = Profile::default();
    let v = match serde_json::from_str::<Value>(body) {
        Ok(v) if v.is_object() => v,
        _ => {
            p.error = "The map server sent an answer OnAir could not read.".into();
            return p;
        }
    };
    p.ok = true;
    p.signed_in = vflag(&v, "signedIn", false);
    p.configured = vflag(&v, "configured", true);
    p.error = clip(vstr(&v, "error"), 200);
    if !p.signed_in {
        return p;
    }
    p.login = clip(vstr(&v, "login"), 39);
    p.by = clip(vstr(&v, "by"), 24);
    p.badges_on = vflag(&v, "badges", false);
    p.is_public = vflag(&v, "public", false);
    p.apps = vnum(&v, "apps") as i64;
    let Some(pr) = v.get("profile").filter(|x| x.is_object()) else {
        return p;
    };
    if let Some(st) = pr.get("stats").filter(|x| x.is_object()) {
        p.hours = vnum(st, "hours");
        p.range_km = vnum(st, "rangeKm");
        p.days = vnum(st, "days") as i64;
        p.streak = vnum(st, "streak") as i64;
        p.best_streak = vnum(st, "bestStreak") as i64;
        p.objects = vnum(st, "objects") as i64;
        p.countries = st
            .get("countries")
            .and_then(Value::as_array)
            .map(|a| a.len() as i64)
            .unwrap_or(0);
        if let Some(c) = st.get("counts").filter(|x| x.is_object()) {
            p.aircraft = vnum(c, "aircraft") as i64;
            p.ships = vnum(c, "vessel") as i64;
            p.sondes = vnum(c, "sonde") as i64;
            p.aprs = vnum(c, "aprs") as i64;
            p.sats = vnum(c, "sat") as i64;
            p.ham = vnum(c, "ham") as i64;
            p.fixes = vnum(c, "fix") as i64;
            p.acars = vnum(c, "acars") as i64;
        }
    }
    if let Some(bs) = pr.get("badges").and_then(Value::as_array) {
        for x in bs {
            if p.badges.len() >= 64 {
                break;
            }
            let id = vstr(x, "id");
            if !safe_id(id) {
                continue;
            }
            let name = x.get("name").and_then(Value::as_str).unwrap_or(id);
            let mut r = BadgeRow {
                id: id.into(),
                name: clip(name, 60),
                desc: clip(vstr(x, "desc"), 300),
                icon: clip(vstr(x, "icon"), 16),
                unit: clip(vstr(x, "unit"), 4),
                tier: (vnum(x, "tier") as i32).clamp(0, 4),
                value: vnum(x, "value"),
                ..Default::default()
            };
            let tiers: Vec<f64> = x
                .get("tiers")
                .and_then(Value::as_array)
                .map(|a| a.iter().filter_map(Value::as_f64).take(4).collect())
                .unwrap_or_default();
            r.max_tier = tiers.len() as i32;
            if let Some(last) = x
                .get("earned")
                .and_then(Value::as_array)
                .and_then(|a| a.last())
            {
                r.earned_at = vnum(last, "at") as i64;
            }
            if r.tier < r.max_tier {
                let lo = if r.tier > 0 {
                    tiers[r.tier as usize - 1]
                } else {
                    0.0
                };
                let hi = tiers[r.tier as usize];
                r.next = hi;
                r.frac = if hi > lo {
                    ((r.value - lo) / (hi - lo)).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                r.progress = format!(
                    "{} of {}",
                    fmt_value(r.value, &r.unit),
                    fmt_value(hi, &r.unit)
                );
            } else {
                r.next = 0.0;
                r.frac = 1.0;
                r.progress = "Top tier".into();
            }
            if r.tier > 0 && r.max_tier > 1 {
                r.name += &format!(" ({})", tier_name(r.tier));
            }
            p.badges.push(r);
        }
    }
    p.badges.sort_by(|a, b| {
        use std::cmp::Ordering;
        match (a.tier > 0, b.tier > 0) {
            (true, false) => Ordering::Less,
            (false, true) => Ordering::Greater,
            (true, true) => b.tier.cmp(&a.tier).then(b.earned_at.cmp(&a.earned_at)),
            (false, false) => b.frac.partial_cmp(&a.frac).unwrap_or(Ordering::Equal),
        }
    });
    p
}

/// The body for POST /api/me/settings. None leaves a value as it is.
pub fn settings_body(badges: Option<bool>, is_public: Option<bool>, by: Option<&str>) -> String {
    let mut o = Map::new();
    if let Some(b) = badges {
        o.insert("badges".into(), json!(b));
    }
    if let Some(b) = is_public {
        o.insert("public".into(), json!(b));
    }
    if let Some(b) = by {
        o.insert("by".into(), json!(clip(b, 80)));
    }
    Value::Object(o).to_string()
}

/// `<origin>/u/<login>`.
pub fn profile_url(origin: &str, login: &str) -> String {
    let o = origin.trim_end_matches('/');
    if login_chars(login) {
        format!("{o}/u/{login}")
    } else {
        format!("{o}/leaders")
    }
}

/// What the Badges panel asks the user to do next.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PanelStep {
    NotConfigured,
    SignIn,
    TurnOnBadges,
    TurnOnSharing,
    Earning,
}

impl PanelStep {
    pub fn text(self) -> &'static str {
        match self {
            PanelStep::NotConfigured => "Badges are not set up on the map server yet.",
            PanelStep::SignIn => {
                "Sign in with GitHub to earn badges for what you share to the live map."
            }
            PanelStep::TurnOnBadges => "Turn on Earn badges to count what you share.",
            PanelStep::TurnOnSharing => {
                "Turn on Server > Send data to map server: badges come from what you share."
            }
            PanelStep::Earning => "Earning badges: every object you share counts once.",
        }
    }
}

pub fn panel_step(session: bool, me: Option<&Profile>, earn: bool, sharing: bool) -> PanelStep {
    let me = me.filter(|m| m.ok);
    if me.is_some_and(|m| !m.configured) {
        PanelStep::NotConfigured
    } else if !session || me.is_some_and(|m| !m.signed_in) {
        PanelStep::SignIn
    } else if !earn || me.is_some_and(|m| !m.badges_on) {
        PanelStep::TurnOnBadges
    } else if !sharing {
        PanelStep::TurnOnSharing
    } else {
        PanelStep::Earning
    }
}

/// The map post carries the token only when the user chose to earn badges and the sign-in is valid.
pub fn send_token(earn: bool, s: &Session, now: i64) -> bool {
    earn && s.valid(now)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn session_file() {
        let d = std::env::temp_dir().join(format!("onair-ham-badges-{}", std::process::id()));
        let _ = std::fs::create_dir_all(&d);
        let tok = "abcdefghijklmnopqrstuvwxyz0123";
        std::fs::write(
            d.join("session.json"),
            format!(r#"{{"token":"{tok}","login":"ly1abc","expires":2000}}"#),
        )
        .unwrap();
        let s = read_session(&d, 1000);
        assert!(s.valid(1000));
        assert_eq!(
            auth_header(&s, 1000),
            format!("Authorization: Bearer {tok}")
        );
        assert!(!read_session(&d, 3000).valid(3000));
        std::fs::write(
            d.join("session.json"),
            r#"{"token":"bad token with spaces in it!!","login":"x","expires":2000}"#,
        )
        .unwrap();
        assert_eq!(read_session(&d, 1000), Session::default());
        assert!(send_token(true, &s, 1000) && !send_token(false, &s, 1000));
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn locator_and_values() {
        assert_eq!(locator6(54.6872, 25.2797), "KO24pq");
        assert_eq!(locator6(0.0, 0.0), "");
        assert_eq!(locator6(f64::NAN, 1.0), "");
        assert_eq!(fmt_value(1234.0, ""), "1,234");
        assert_eq!(fmt_value(3.5, ""), "3.5");
        assert_eq!(fmt_value(321.4, "km"), "321 km");
        assert_eq!(fmt_value(-1234567.0, ""), "-1,234,567");
        assert_eq!(
            profile_url("https://map.on-air.dev/", "ly1abc"),
            "https://map.on-air.dev/u/ly1abc"
        );
        assert_eq!(
            profile_url("https://map.on-air.dev", "bad/login"),
            "https://map.on-air.dev/leaders"
        );
        assert_eq!(
            settings_body(Some(true), None, Some("Kris")),
            r#"{"badges":true,"by":"Kris"}"#
        );
    }

    #[test]
    fn ingest_and_toasts() {
        let a = parse_ingest_reply(
            r#"{"account":{"login":"ly1abc","badges":true,"note":"duplicate"},"awards":[{"id":"plane_spotter","name":"Plane spotter","tier":3},{"id":"BAD ID","name":"x","tier":1},{"id":"ok","name":"y","tier":9}]}"#,
        );
        assert!(a.present && a.badges_on);
        assert_eq!(a.note, "duplicate");
        assert_eq!(a.awards.len(), 1);
        assert_eq!(toast_text(&a.awards[0]), "Badge earned: Plane spotter");
        let f =
            std::env::temp_dir().join(format!("onair-ham-toasts-{}/shown.txt", std::process::id()));
        let q = ToastQueue::new(Some(f.clone()));
        q.push(&a.awards);
        q.push(&a.awards);
        assert_eq!(q.pending(), 1);
        assert!(q.pop().is_some() && q.pop().is_none());
        let q2 = ToastQueue::new(Some(f.clone()));
        q2.push(&a.awards);
        assert_eq!(q2.pending(), 0, "shown once, also after a restart");
        let _ = std::fs::remove_dir_all(f.parent().unwrap());
        assert!(!parse_ingest_reply("not json").present);
    }

    #[test]
    fn me_profile() {
        let p = parse_me(
            r#"{"signedIn":true,"login":"ly1abc","badges":true,"profile":{"stats":{"hours":12.5,"countries":["LT","LV"],"counts":{"aircraft":150,"aprs":7}},
            "badges":[{"id":"aprs","name":"APRS","tier":0,"value":7,"tiers":[10,100]},
                      {"id":"plane","name":"Plane spotter","tier":1,"value":150,"tiers":[100,1000,5000],"earned":[{"at":5}]},
                      {"id":"far","name":"Far","tier":0,"value":1,"tiers":[100]}]}}"#,
        );
        assert!(p.ok && p.signed_in && p.badges_on);
        assert_eq!((p.countries, p.aircraft, p.aprs), (2, 150, 7));
        assert_eq!(p.earned_count(), 1);
        assert_eq!(p.badges[0].name, "Plane spotter (Bronze)");
        assert_eq!(p.badges[0].progress, "150 of 1,000");
        assert_eq!(p.badges[1].id, "aprs");
        assert!((p.badges[1].frac - 0.7).abs() < 1e-9);
        assert_eq!(
            panel_step(true, Some(&p), true, false),
            PanelStep::TurnOnSharing
        );
        assert_eq!(panel_step(false, None, true, true), PanelStep::SignIn);
        assert_eq!(panel_step(true, Some(&p), true, true), PanelStep::Earning);
        assert!(!parse_me("<html>").ok);
    }
}
