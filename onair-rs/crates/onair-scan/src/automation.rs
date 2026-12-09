// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Automation rules (C++ `automation/rules.cpp`, `engine.cpp`): a rule has a
//! trigger (an event type, a family `adsb.*` or `*`), conditions (builder
//! rows and an expression, see [`crate::expr`]), limits (cooldown per key,
//! a limit per hour, a time window, a geofence) and actions.
//!
//! [`RuleEngine::process`] runs one event through the rules and gives the
//! actions to an [`ActionSink`]; [`AutoRunner`] does that on its own thread
//! from a bounded queue (a full queue drops the event and counts it).
//!
//! Actions done here: `log` (a CSV line in the log folder). Actions given to
//! the sink: `notify`, `tune`, `sound`, `webhook` (the request is built; the
//! sink sends it or says why not), `memory`, `record_iq`, `record_audio`.
//! `run` (start a program) is not ported: it is always refused.

use crate::event::{Event, Value, trigger_matches};
use crate::expr::{Env, Expr, distance_km, parse_polygon, point_in_polygon};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap, VecDeque};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

/// The action types.
pub const ACTION_TYPES: &[&str] = &[
    "notify",
    "sound",
    "record_iq",
    "record_audio",
    "tune",
    "memory",
    "log",
    "webhook",
    "run",
];
/// The operators of the condition rows.
pub const COND_OPS: &[&str] = &[
    "==",
    "!=",
    "<",
    "<=",
    ">",
    ">=",
    "contains",
    "startswith",
    "endswith",
    "matches",
    "in",
    "has",
];
const MAX_ACTIONS: usize = 8;
const KEY_MAX: usize = 5000;
const MAX_RENDERED: usize = 8000;

/// One action: a type and its settings; each value is a template
/// (`{{callsign}} squawks {{squawk}}`).
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct ActionSpec {
    #[serde(rename = "type")]
    pub kind: String,
    #[serde(default)]
    pub p: BTreeMap<String, String>,
}

impl ActionSpec {
    pub fn new(kind: &str, p: &[(&str, &str)]) -> ActionSpec {
        ActionSpec {
            kind: kind.into(),
            p: p.iter().map(|(k, v)| ((*k).into(), (*v).into())).collect(),
        }
    }
    fn get(&self, k: &str) -> &str {
        self.p.get(k).map_or("", String::as_str)
    }
}

#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct Cond {
    pub field: String,
    pub op: String,
    pub value: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Geo {
    #[default]
    Off,
    Circle,
    Polygon,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Rule {
    pub id: String,
    pub name: String,
    pub note: String,
    pub enabled: bool,
    pub trigger: String,
    /// An expression for what the rows cannot say; empty: always.
    pub when: String,
    pub conds: Vec<Cond>,
    /// The rows are joined by "or" (else "and").
    pub cond_any: bool,
    pub cooldown_s: f64,
    /// An event field that tells things apart ("hex"): one cooldown each.
    pub cooldown_key: String,
    /// 0: no limit.
    pub max_per_hour: u32,
    /// Local hours; -1: any time.
    pub window_from_hour: i32,
    pub window_to_hour: i32,
    pub geo: Geo,
    /// The circle is round the receiver position.
    pub geo_home: bool,
    pub geo_lat: f64,
    pub geo_lon: f64,
    pub geo_radius_km: f64,
    pub geo_polygon: String,
    /// Fire when inside (false: when outside).
    pub geo_inside: bool,
    /// Fire only when the thing comes in (needs `cooldown_key`).
    pub geo_enter_only: bool,
    pub actions: Vec<ActionSpec>,
}

impl Default for Rule {
    fn default() -> Self {
        Rule {
            id: String::new(),
            name: "Rule".into(),
            note: String::new(),
            enabled: true,
            trigger: "*".into(),
            when: String::new(),
            conds: Vec::new(),
            cond_any: false,
            cooldown_s: 60.0,
            cooldown_key: String::new(),
            max_per_hour: 30,
            window_from_hour: -1,
            window_to_hour: -1,
            geo: Geo::Off,
            geo_home: false,
            geo_lat: 0.0,
            geo_lon: 0.0,
            geo_radius_km: 20.0,
            geo_polygon: String::new(),
            geo_inside: true,
            geo_enter_only: false,
            actions: Vec::new(),
        }
    }
}

/// "Squawk 7700!" -> "squawk-7700".
pub fn make_id(name: &str) -> String {
    let mut o = String::new();
    for c in name.chars() {
        if c.is_ascii_alphanumeric() {
            o.push(c.to_ascii_lowercase());
        } else if !o.is_empty() && !o.ends_with('-') {
            o.push('-');
        }
    }
    let mut o = crate::util::cut(o.trim_end_matches('-'), 48)
        .trim_end_matches('-')
        .to_owned();
    if o.is_empty() {
        o = "rule".into();
    }
    o
}

pub fn valid_id(id: &str) -> bool {
    !id.is_empty()
        && id.len() <= 48
        && id
            .bytes()
            .all(|c| c.is_ascii_alphanumeric() || c == b'-' || c == b'_')
}

fn valid_field(f: &str) -> bool {
    let b = f.as_bytes();
    !b.is_empty()
        && b.len() <= 40
        && (b[0].is_ascii_alphabetic() || b[0] == b'_')
        && b.iter()
            .all(|c| c.is_ascii_alphanumeric() || *c == b'_' || *c == b'.')
}

/// A number (also with a unit), true / false, or a quoted text.
fn literal_of(v: &str) -> String {
    let v = v.trim();
    if v == "true" || v == "false" {
        return v.into();
    }
    let num_end = v
        .char_indices()
        .skip_while(|(i, c)| *i == 0 && *c == '-')
        .find(|(_, c)| !(c.is_ascii_digit() || *c == '.'))
        .map_or(v.len(), |(i, _)| i);
    let digits = &v[..num_end];
    if digits.chars().any(|c| c.is_ascii_digit()) {
        let unit = v[num_end..].to_lowercase();
        const UNITS: &[&str] = &[
            "", "hz", "khz", "mhz", "ghz", "ms", "s", "min", "h", "km", "nm", "mi", "ft", "kt",
        ];
        if UNITS.contains(&unit.as_str()) && unit.chars().all(|c| c.is_ascii_alphabetic()) {
            return v.into();
        }
    }
    let mut o = String::from("'");
    for c in v.chars() {
        if c == '\\' || c == '\'' {
            o.push('\\');
        }
        o.push(if c == '\n' { ' ' } else { c });
    }
    o + "'"
}

/// The condition the engine evaluates: the rows joined, then `when`.
pub fn condition_expr(r: &Rule) -> String {
    let mut rows = String::new();
    for c in &r.conds {
        let t = match c.op.as_str() {
            "has" => format!("has('{}')", c.field),
            "in" => format!(
                "{} in [{}]",
                c.field,
                c.value
                    .split(',')
                    .map(literal_of)
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
            op => format!("{} {op} {}", c.field, literal_of(&c.value)),
        };
        if !rows.is_empty() {
            rows += if r.cond_any { " or " } else { " and " };
        }
        rows += &t;
    }
    if rows.is_empty() {
        r.when.clone()
    } else if r.when.trim().is_empty() {
        rows
    } else {
        format!("({rows}) and ({})", r.when)
    }
}

/// None when the rule is fine, else the first problem.
pub fn validate_rule(r: &Rule) -> Option<String> {
    if !valid_id(&r.id) {
        return Some("the id may hold only letters, digits, '-' and '_' (48 at most)".into());
    }
    if r.name.trim().is_empty() {
        return Some("the rule has no name".into());
    }
    if r.conds.len() > 12 {
        return Some("too many condition rows (12 at most)".into());
    }
    for (i, c) in r.conds.iter().enumerate() {
        if !valid_field(&c.field) {
            return Some(format!("condition row {}: bad field name", i + 1));
        }
        if !COND_OPS.contains(&c.op.as_str()) {
            return Some(format!("condition row {}: unknown operator", i + 1));
        }
        if c.value.len() > 400 {
            return Some(format!("condition row {}: value too long", i + 1));
        }
    }
    if let Err(e) = Expr::parse(&condition_expr(r)) {
        return Some(format!("condition: {e}"));
    }
    if !(0.0..=7.0 * 86_400.0).contains(&r.cooldown_s) {
        return Some("cooldown must be between 0 and a week".into());
    }
    if r.max_per_hour > 10_000 {
        return Some("limit per hour out of range".into());
    }
    let (a, b) = (r.window_from_hour, r.window_to_hour);
    if !(-1..=23).contains(&a) || !(-1..=23).contains(&b) || ((a < 0) != (b < 0)) {
        return Some("time window hours must be 0 to 23, both or neither".into());
    }
    match r.geo {
        Geo::Circle => {
            if !r.geo_home && !(r.geo_lat.abs() <= 90.0 && r.geo_lon.abs() <= 180.0) {
                return Some("geofence centre out of range".into());
            }
            if !(r.geo_radius_km > 0.0 && r.geo_radius_km <= 20_000.0) {
                return Some("geofence radius must be between 0 and 20000 km".into());
            }
        }
        Geo::Polygon if parse_polygon(&r.geo_polygon).is_none() => {
            return Some(
                "geofence polygon: write 3 to 64 points as \"lat,lon; lat,lon; ...\"".into(),
            );
        }
        _ => {}
    }
    if r.actions.is_empty() {
        return Some("the rule has no action".into());
    }
    if r.actions.len() > MAX_ACTIONS {
        return Some("too many actions (8 at most)".into());
    }
    for a in &r.actions {
        let need = |k: &str, what: &str| (a.get(k).is_empty()).then(|| what.to_owned());
        let p = match a.kind.as_str() {
            "notify" if a.get("title").is_empty() && a.get("body").is_empty() => {
                Some("notify needs a title or a text".into())
            }
            "tune" => need("freq_mhz", "tune needs a frequency"),
            "memory" => need("name", "memory needs a name"),
            "log" => need("file", "log needs a file name"),
            "run" => Some("'run' actions are not available in this version".into()),
            "webhook" => build_webhook(a, &Event::default(), "x")
                .err()
                .map(|e| format!("webhook: {e}")),
            k if !ACTION_TYPES.contains(&k) => Some(format!("unknown action '{k}'")),
            _ => None,
        };
        if p.is_some() {
            return p;
        }
    }
    None
}

fn json_escape(s: &str) -> String {
    let j = serde_json::to_string(s).unwrap_or_default();
    j[1..j.len().saturating_sub(1).max(1)].to_owned()
}

/// Fill `{{name}}` from the event (also `type mode rule freq freq_mhz time
/// time_iso`); an unknown name gives nothing. `as_json`: the values are
/// escaped for the inside of a JSON string. At most 8000 characters.
pub fn render_template(tpl: &str, ev: &Event, rule: &str, as_json: bool) -> String {
    let mut out = String::new();
    let mut rest = tpl;
    while !rest.is_empty() && out.len() < MAX_RENDERED {
        if let Some(body) = rest.strip_prefix("{{")
            && let Some(e) = body.find("}}")
            && e < 68
        {
            let k = body[..e].trim();
            let v = match k {
                "type" => ev.kind.clone(),
                "mode" => ev.mode.clone(),
                "rule" => rule.to_owned(),
                "freq" => Value::Num(ev.freq_hz).text(),
                "freq_mhz" => format!("{:.4}", ev.freq_hz / 1e6),
                "time" => Value::Num(ev.time.floor()).text(),
                "time_iso" => {
                    let s = crate::util::iso_utc_ms((ev.time * 1000.0) as i64);
                    format!("{}Z", &s[..19])
                }
                _ => ev.get(k).text(),
            };
            out += &if as_json { json_escape(&v) } else { v };
            rest = &body[e + 2..];
            continue;
        }
        let c = rest.chars().next().unwrap_or(' ');
        out.push(c);
        rest = &rest[c.len_utf8()..];
    }
    crate::util::cut(&out, MAX_RENDERED).to_owned()
}

/// A request for a web service (sent by the sink; the net package has the
/// HTTP client).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct WebRequest {
    pub label: String,
    pub url: String,
    pub content_type: String,
    pub body: String,
    /// "Name: value".
    pub headers: Vec<String>,
}

fn check_url(u: &str) -> Result<(), String> {
    if !(u.starts_with("https://") || u.starts_with("http://")) || u.len() < 10 {
        return Err("the address must start with https:// or http://".into());
    }
    if u.chars().any(|c| c.is_whitespace() || c.is_control()) {
        return Err("the address has spaces or control characters".into());
    }
    Ok(())
}

/// The request of a webhook action. preset: generic (the body template, or
/// a JSON of the event), discord, slack, ntfy (`server`, `topic`).
pub fn build_webhook(a: &ActionSpec, ev: &Event, rule: &str) -> Result<WebRequest, String> {
    let preset = if a.get("preset").is_empty() {
        "generic"
    } else {
        a.get("preset")
    };
    let text_tpl = if a.get("text").is_empty() {
        "{{rule}}: {{type}}"
    } else {
        a.get("text")
    };
    let text = render_template(text_tpl, ev, rule, true);
    let mut r = WebRequest {
        label: "webhook".into(),
        content_type: "application/json".into(),
        ..WebRequest::default()
    };
    match preset {
        "generic" => {
            r.url = a.get("url").into();
            r.body = if a.get("body").is_empty() {
                serde_json::json!({
                    "rule": rule, "type": ev.kind, "mode": ev.mode, "freq_hz": ev.freq_hz,
                    "time": ev.time.floor(), "fields": ev.fields,
                })
                .to_string()
            } else {
                render_template(a.get("body"), ev, rule, true)
            };
        }
        "discord" => {
            r.url = a.get("url").into();
            r.body = format!("{{\"content\":\"{text}\"}}");
        }
        "slack" => {
            r.url = a.get("url").into();
            r.body = format!("{{\"text\":\"{text}\"}}");
        }
        "ntfy" => {
            let topic = a.get("topic");
            if topic.is_empty()
                || !topic
                    .bytes()
                    .all(|c| c.is_ascii_alphanumeric() || c == b'-' || c == b'_')
            {
                return Err("ntfy needs a topic of letters, digits, '-' and '_'".into());
            }
            let server = if a.get("server").is_empty() {
                "https://ntfy.sh"
            } else {
                a.get("server")
            };
            r.url = format!("{}/{topic}", server.trim_end_matches('/'));
            r.content_type = "text/plain".into();
            r.body = render_template(text_tpl, ev, rule, false);
        }
        p => return Err(format!("unknown preset '{p}'")),
    }
    check_url(&r.url)?;
    Ok(r)
}

/// The 64-bit FNV-1a of a text, in hex.
pub fn hash_text(s: &str) -> String {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in s.bytes() {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x0100_0000_01b3);
    }
    format!("{h:016x}")
}

// ---------------------------------------------------------------- the engine

/// What happens outside the engine. `kind`: notify, sound, tune, memory,
/// webhook, record_iq, record_audio. `p`: the values filled in. Must not
/// block. Returns what was done, or why not.
pub trait ActionSink: Send {
    fn perform(
        &mut self,
        kind: &str,
        p: &BTreeMap<String, String>,
        web: Option<&WebRequest>,
    ) -> Result<String, String>;
}

/// One time a rule fired.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Firing {
    pub time: f64,
    pub rule: String,
    pub event_type: String,
    pub summary: String,
    pub ok: bool,
    pub actions: Vec<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct RuleStats {
    pub matched: u64,
    pub fired: u64,
    pub suppressed: u64,
    pub errors: u64,
    pub last_fired: f64,
}

#[derive(Default)]
struct RuleRt {
    src: String,
    expr: Option<Result<Expr, String>>,
    last_fire: HashMap<String, f64>,
    hour_fires: VecDeque<f64>,
    geo_state: HashMap<String, bool>,
    stats: RuleStats,
    last_error: String,
}

/// Settings of the engine.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct EngineSettings {
    pub tz_offset_s: i32,
    /// All rules together.
    pub max_actions_per_minute: u32,
    /// Where `log` writes (empty: `log` fails).
    pub log_dir: String,
}

impl Default for EngineSettings {
    fn default() -> Self {
        EngineSettings {
            tz_offset_s: 0,
            max_actions_per_minute: 60,
            log_dir: String::new(),
        }
    }
}

/// The rule engine (single thread; see [`AutoRunner`]).
#[derive(Default)]
pub struct RuleEngine {
    rules: Vec<Rule>,
    rt: HashMap<String, RuleRt>,
    pub settings: EngineSettings,
    pub station: Option<(f64, f64)>,
    minute: VecDeque<f64>,
    firings: VecDeque<Firing>,
}

const MAX_FIRINGS: usize = 500;

impl RuleEngine {
    pub fn set_rules(&mut self, r: Vec<Rule>) {
        self.rt.retain(|id, _| r.iter().any(|x| &x.id == id));
        self.rules = r;
    }
    pub fn rules(&self) -> &[Rule] {
        &self.rules
    }
    pub fn stats(&self, id: &str) -> (RuleStats, String) {
        self.rt
            .get(id)
            .map(|r| (r.stats, r.last_error.clone()))
            .unwrap_or_default()
    }
    /// Oldest first, the last 500.
    pub fn firings(&self) -> Vec<Firing> {
        self.firings.iter().cloned().collect()
    }

    fn local_hour(&self, now: f64) -> i32 {
        ((now.floor() as i64 + i64::from(self.settings.tz_offset_s)).rem_euclid(86_400) / 3600)
            as i32
    }

    /// Run one event through the rules at time `now`. Returns the firings.
    pub fn process(&mut self, ev0: &Event, now: f64, sink: &mut dyn ActionSink) -> Vec<Firing> {
        let mut ev = ev0.clone();
        if let (Some((sl, so)), Some(la), Some(lo)) =
            (self.station, ev.get("lat").num(), ev.get("lon").num())
            && !ev.fields.contains_key("distance_km")
        {
            ev.fields.insert(
                "distance_km".into(),
                Value::Num(distance_km(sl, so, la, lo)),
            );
        }
        let mut out = Vec::new();
        for r in self.rules.clone() {
            if !r.enabled || !trigger_matches(&r.trigger, &ev.kind) {
                continue;
            }
            if r.window_from_hour >= 0 {
                let h = self.local_hour(now);
                let (a, b) = (r.window_from_hour, r.window_to_hour);
                let inside = if a == b {
                    true
                } else if a < b {
                    h >= a && h < b
                } else {
                    h >= a || h < b
                };
                if !inside {
                    continue;
                }
            }
            let env = Env {
                ev: Some(&ev),
                now,
                tz_offset_s: self.settings.tz_offset_s,
                station: self.station,
            };
            let rr = self.rt.entry(r.id.clone()).or_default();
            let src = condition_expr(&r);
            if rr.expr.is_none() || rr.src != src {
                rr.expr = Some(Expr::parse(&src).map_err(|e| e.to_string()));
                rr.src = src;
            }
            let pass = match rr.expr.as_ref() {
                Some(Ok(x)) => match x.eval(&env) {
                    Ok(v) => v.truthy(),
                    Err(e) => {
                        rr.stats.errors += 1;
                        rr.last_error = e;
                        false
                    }
                },
                Some(Err(e)) => {
                    rr.stats.errors += 1;
                    rr.last_error = format!("condition: {e}");
                    false
                }
                None => false,
            };
            if !pass {
                continue;
            }
            let key = if r.cooldown_key.is_empty() {
                String::new()
            } else {
                crate::util::cut(&ev.get(&r.cooldown_key).text(), 200).to_owned()
            };
            if r.geo != Geo::Off {
                let (Some(la), Some(lo)) = (ev.get("lat").num(), ev.get("lon").num()) else {
                    continue;
                };
                let inside = match r.geo {
                    Geo::Circle => {
                        let c = if r.geo_home {
                            self.station
                        } else {
                            Some((r.geo_lat, r.geo_lon))
                        };
                        let Some((cl, co)) = c else { continue };
                        distance_km(la, lo, cl, co) <= r.geo_radius_km
                    }
                    _ => match parse_polygon(&r.geo_polygon) {
                        Some(p) => point_in_polygon(la, lo, &p),
                        None => continue,
                    },
                };
                let ok = inside == r.geo_inside;
                if r.geo_enter_only {
                    if rr.geo_state.len() > KEY_MAX {
                        rr.geo_state.clear();
                    }
                    let was = rr.geo_state.insert(key.clone(), ok).unwrap_or(false);
                    if !ok || was {
                        continue;
                    }
                } else if !ok {
                    continue;
                }
            }
            rr.stats.matched += 1;
            let cooling = r.cooldown_s > 0.0
                && rr
                    .last_fire
                    .get(&key)
                    .is_some_and(|t| now - t < r.cooldown_s);
            while rr.hour_fires.front().is_some_and(|t| now - t > 3600.0) {
                rr.hour_fires.pop_front();
            }
            let over = r.max_per_hour > 0 && rr.hour_fires.len() >= r.max_per_hour as usize;
            while self.minute.front().is_some_and(|t| now - t > 60.0) {
                self.minute.pop_front();
            }
            let throttled =
                self.minute.len() >= self.settings.max_actions_per_minute.max(1) as usize;
            if cooling || over || throttled {
                rr.stats.suppressed += 1;
                continue;
            }
            if rr.last_fire.len() > KEY_MAX {
                rr.last_fire.clear();
            }
            rr.last_fire.insert(key, now);
            rr.hour_fires.push_back(now);
            rr.stats.fired += 1;
            rr.stats.last_fired = now;
            self.minute.push_back(now);
            let (acts, ok) = self.run_actions(&r, &ev, sink);
            if !ok && let Some(rr) = self.rt.get_mut(&r.id) {
                rr.stats.errors += 1;
                rr.last_error = "an action failed".into();
            }
            let f = Firing {
                time: now,
                rule: r.name.clone(),
                event_type: ev.kind.clone(),
                summary: ev.summary(),
                ok,
                actions: acts,
            };
            self.firings.push_back(f.clone());
            while self.firings.len() > MAX_FIRINGS {
                self.firings.pop_front();
            }
            out.push(f);
        }
        out
    }

    fn run_actions(&self, r: &Rule, ev: &Event, sink: &mut dyn ActionSink) -> (Vec<String>, bool) {
        let mut out = Vec::new();
        let mut ok = true;
        for a in &r.actions {
            let p: BTreeMap<String, String> =
                a.p.iter()
                    .map(|(k, v)| (k.clone(), render_template(v, ev, &r.name, false)))
                    .collect();
            let res = match a.kind.as_str() {
                "run" => Err("not available in this version".to_owned()),
                "log" => self.log_line(&p, ev, &r.name),
                "webhook" => match build_webhook(a, ev, &r.name) {
                    Ok(w) => sink.perform("webhook", &p, Some(&w)),
                    Err(e) => Err(e),
                },
                k => sink.perform(k, &p, None),
            };
            match res {
                Ok(d) => out.push(format!("{}: {d}", a.kind)),
                Err(e) => {
                    ok = false;
                    out.push(format!("{}: failed: {e}", a.kind));
                }
            }
        }
        (out, ok)
    }

    /// `log`: one CSV line (time, rule, type, mode, freq, summary, and the
    /// `fields` template) to `<log_dir>/<file>.csv`.
    fn log_line(
        &self,
        p: &BTreeMap<String, String>,
        ev: &Event,
        rule: &str,
    ) -> Result<String, String> {
        use crate::util::csv_field_safe as f;
        if self.settings.log_dir.is_empty() {
            return Err("no log folder is set".into());
        }
        let name = crate::sched::sanitize_name(p.get("file").map_or("", String::as_str));
        let name = name.trim_matches(|c: char| c == '.' || c == ' ');
        if name.is_empty() {
            return Err("no file name".into());
        }
        let path = std::path::Path::new(&self.settings.log_dir).join(format!("{name}.csv"));
        let line = format!(
            "{},{},{},{},{},{},{}\n",
            crate::util::iso_utc_ms((ev.time * 1000.0) as i64),
            f(rule),
            f(&ev.kind),
            f(&ev.mode),
            ev.freq_hz,
            f(&ev.summary()),
            f(p.get("text").map_or("", String::as_str))
        );
        use std::io::Write;
        std::fs::create_dir_all(&self.settings.log_dir).map_err(|e| e.to_string())?;
        std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(&path)
            .and_then(|mut fh| fh.write_all(line.as_bytes()))
            .map_err(|e| e.to_string())?;
        Ok(format!("written to {}", path.display()))
    }

    /// The test button: does the rule match the event (no limits), and what
    /// would the actions be.
    pub fn dry_run(&self, r: &Rule, ev: &Event, now: f64) -> Result<Vec<String>, String> {
        if !trigger_matches(&r.trigger, &ev.kind) {
            return Err(format!(
                "the trigger '{}' does not take '{}'",
                r.trigger, ev.kind
            ));
        }
        let x = Expr::parse(&condition_expr(r)).map_err(|e| format!("condition: {e}"))?;
        let env = Env {
            ev: Some(ev),
            now,
            tz_offset_s: self.settings.tz_offset_s,
            station: self.station,
        };
        if !x
            .eval(&env)
            .map_err(|e| format!("condition fault: {e}"))?
            .truthy()
        {
            return Err("the condition is false for this event".into());
        }
        Ok(r.actions
            .iter()
            .map(|a| {
                let p: Vec<String> =
                    a.p.iter()
                        .map(|(k, v)| format!("{k}={}", render_template(v, ev, &r.name, false)))
                        .collect();
                format!("{}: {}", a.kind, p.join(", "))
            })
            .collect())
    }
}

// ---------------------------------------------------------------- the thread

/// What the rule thread asks of the panel.
#[derive(Debug, Clone, PartialEq)]
pub struct ActionRequest {
    pub kind: String,
    pub p: BTreeMap<String, String>,
    pub web: Option<WebRequest>,
}

struct QueueSink {
    tx: crossbeam_channel::Sender<ActionRequest>,
}

impl ActionSink for QueueSink {
    fn perform(
        &mut self,
        kind: &str,
        p: &BTreeMap<String, String>,
        web: Option<&WebRequest>,
    ) -> Result<String, String> {
        match kind {
            "notify" | "tune" | "sound" | "webhook" => {}
            "memory" => return Err("memories come with the store package".into()),
            "record_iq" | "record_audio" => {
                return Err("recording comes with the audio package".into());
            }
            k => return Err(format!("'{k}' is not available")),
        }
        self.tx
            .try_send(ActionRequest {
                kind: kind.into(),
                p: p.clone(),
                web: web.cloned(),
            })
            .map(|_| "queued".to_owned())
            .map_err(|_| "the app is busy (queue full)".to_owned())
    }
}

/// Commands of the rule thread.
#[derive(Debug, Clone)]
pub enum AutoCmd {
    Rules(Vec<Rule>),
    Settings(EngineSettings),
    Station(Option<(f64, f64)>),
}

/// The recent firings and, per rule, the id, the counters and the last error.
pub type FiringView = (Vec<Firing>, Vec<(String, RuleStats, String)>);

/// The rule engine on its own thread.
pub struct AutoRunner {
    ev_tx: crossbeam_channel::Sender<Event>,
    cmd_tx: crossbeam_channel::Sender<AutoCmd>,
    req_rx: crossbeam_channel::Receiver<ActionRequest>,
    firings: Arc<Mutex<FiringView>>,
    dropped: Arc<AtomicU64>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl AutoRunner {
    pub fn spawn() -> AutoRunner {
        let (ev_tx, ev_rx) = crossbeam_channel::bounded::<Event>(4096);
        let (cmd_tx, cmd_rx) = crossbeam_channel::bounded::<AutoCmd>(64);
        let (req_tx, req_rx) = crossbeam_channel::bounded(256);
        let firings = Arc::new(Mutex::new((Vec::new(), Vec::new())));
        let f2 = firings.clone();
        let thread = std::thread::Builder::new()
            .name("onair-rules".into())
            .spawn(move || {
                let mut eng = RuleEngine::default();
                let mut sink = QueueSink { tx: req_tx };
                loop {
                    crossbeam_channel::select! {
                        recv(cmd_rx) -> c => match c {
                            Ok(AutoCmd::Rules(r)) => eng.set_rules(r),
                            Ok(AutoCmd::Settings(s)) => eng.settings = s,
                            Ok(AutoCmd::Station(s)) => eng.station = s,
                            Err(_) => return,
                        },
                        recv(ev_rx) -> e => match e {
                            Ok(e) => {
                                let fired = eng.process(&e, crate::util::wall_now(), &mut sink);
                                let update = !fired.is_empty() || eng.rules().iter().any(|r| eng.stats(&r.id).0.errors > 0);
                                if update && let Ok(mut g) = f2.lock()
                                {
                                    g.0 = eng.firings();
                                    g.1 = eng.rules().iter().map(|r| {
                                        let (s, e) = eng.stats(&r.id);
                                        (r.id.clone(), s, e)
                                    }).collect();
                                }
                            }
                            Err(_) => return,
                        },
                    }
                }
            })
            .ok();
        AutoRunner {
            ev_tx,
            cmd_tx,
            req_rx,
            firings,
            dropped: Default::default(),
            thread,
        }
    }

    /// Queue an event; never blocks (a full queue drops it and counts it).
    pub fn submit(&self, e: Event) {
        if self.ev_tx.try_send(e).is_err() {
            self.dropped.fetch_add(1, Ordering::Relaxed);
        }
    }
    pub fn send(&self, c: AutoCmd) -> bool {
        self.cmd_tx.try_send(c).is_ok()
    }
    pub fn take_requests(&self) -> Vec<ActionRequest> {
        self.req_rx.try_iter().take(64).collect()
    }
    /// The firings (oldest first) and the stats of each rule.
    pub fn firings(&self) -> (Vec<Firing>, Vec<(String, RuleStats, String)>) {
        self.firings.lock().map(|g| g.clone()).unwrap_or_default()
    }
    pub fn dropped(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }
}

impl Drop for AutoRunner {
    fn drop(&mut self) {
        // closing the queues ends the thread
        let (t1, _) = crossbeam_channel::bounded(1);
        let (t2, _) = crossbeam_channel::bounded(1);
        self.ev_tx = t1;
        self.cmd_tx = t2;
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct Rec(Vec<(String, BTreeMap<String, String>)>);
    impl ActionSink for Rec {
        fn perform(
            &mut self,
            k: &str,
            p: &BTreeMap<String, String>,
            _w: Option<&WebRequest>,
        ) -> Result<String, String> {
            self.0.push((k.into(), p.clone()));
            Ok("ok".into())
        }
    }

    fn plane(hex: &str, sq: &str, lat: f64) -> Event {
        Event::new("adsb.decode")
            .at(1000.0, "adsb", 1090e6)
            .str("hex", hex)
            .str("squawk", sq)
            .num("lat", lat)
            .num("lon", 25.0)
    }

    fn rule() -> Rule {
        Rule {
            id: "sq".into(),
            name: "Emergency".into(),
            trigger: "adsb.*".into(),
            conds: vec![Cond {
                field: "squawk".into(),
                op: "in".into(),
                value: "7500,7600,7700".into(),
            }],
            cooldown_s: 60.0,
            cooldown_key: "hex".into(),
            actions: vec![ActionSpec::new(
                "notify",
                &[("title", "{{hex}} squawks {{squawk}}")],
            )],
            ..Rule::default()
        }
    }

    #[test]
    fn fires_with_cooldown_per_key() {
        let mut e = RuleEngine::default();
        e.set_rules(vec![rule()]);
        let mut s = Rec::default();
        assert_eq!(e.process(&plane("a1", "7700", 54.0), 0.0, &mut s).len(), 1);
        assert_eq!(s.0[0].1["title"], "a1 squawks 7700");
        assert!(
            e.process(&plane("a1", "7700", 54.0), 10.0, &mut s)
                .is_empty()
        );
        assert_eq!(e.process(&plane("b2", "7700", 54.0), 10.0, &mut s).len(), 1);
        assert!(
            e.process(&plane("c3", "1200", 54.0), 10.0, &mut s)
                .is_empty()
        );
        assert_eq!(e.process(&plane("a1", "7700", 54.0), 61.0, &mut s).len(), 1);
        let (st, _) = e.stats("sq");
        assert_eq!((st.matched, st.fired, st.suppressed), (4, 3, 1));
        assert_eq!(e.firings().len(), 3);
    }

    #[test]
    fn geofence_enter_only_and_window() {
        let mut r = rule();
        r.conds.clear();
        r.cooldown_s = 0.0;
        r.geo = Geo::Circle;
        r.geo_home = true;
        r.geo_radius_km = 50.0;
        r.geo_enter_only = true;
        let mut e = RuleEngine {
            station: Some((54.0, 25.0)),
            ..RuleEngine::default()
        };
        e.set_rules(vec![r.clone()]);
        let mut s = Rec::default();
        assert!(
            e.process(&plane("a", "1", 56.0), 0.0, &mut s).is_empty(),
            "outside"
        );
        assert_eq!(
            e.process(&plane("a", "1", 54.1), 1.0, &mut s).len(),
            1,
            "comes in"
        );
        assert!(
            e.process(&plane("a", "1", 54.2), 2.0, &mut s).is_empty(),
            "stays in"
        );
        // the distance from the station is a field
        let mut r2 = rule();
        r2.id = "d".into();
        r2.conds.clear();
        r2.when = "distance_km < 20".into();
        r2.window_from_hour = 22;
        r2.window_to_hour = 6;
        e.set_rules(vec![r2]);
        assert!(
            e.process(&plane("a", "1", 54.1), 12.0 * 3600.0, &mut s)
                .is_empty(),
            "noon"
        );
        assert_eq!(
            e.process(&plane("a", "1", 54.1), 23.0 * 3600.0, &mut s)
                .len(),
            1
        );
    }

    #[test]
    fn limits_per_hour_and_minute() {
        let mut r = rule();
        r.conds.clear();
        r.cooldown_s = 0.0;
        r.max_per_hour = 3;
        let mut e = RuleEngine::default();
        e.set_rules(vec![r]);
        let mut s = Rec::default();
        let n: usize = (0..10)
            .map(|i| e.process(&plane("a", "1", 0.0), f64::from(i), &mut s).len())
            .sum();
        assert_eq!(n, 3);
        assert_eq!(e.process(&plane("a", "1", 0.0), 3700.0, &mut s).len(), 1);
    }

    #[test]
    fn condition_text_and_validation() {
        let r = Rule {
            conds: vec![
                Cond {
                    field: "alt".into(),
                    op: ">".into(),
                    value: "10km".into(),
                },
                Cond {
                    field: "name".into(),
                    op: "contains".into(),
                    value: "o'k".into(),
                },
                Cond {
                    field: "x".into(),
                    op: "has".into(),
                    value: String::new(),
                },
            ],
            cond_any: true,
            when: "a == 1".into(),
            ..Rule::default()
        };
        assert_eq!(
            condition_expr(&r),
            "(alt > 10km or name contains 'o\\'k' or has('x')) and (a == 1)"
        );
        let mut ok = rule();
        assert_eq!(validate_rule(&ok), None);
        ok.actions.push(ActionSpec::new("run", &[("program", "x")]));
        assert!(validate_rule(&ok).is_some());
        let mut bad = rule();
        bad.when = "(".into();
        assert!(validate_rule(&bad).unwrap().starts_with("condition"));
        bad = rule();
        bad.window_from_hour = 3;
        assert!(validate_rule(&bad).is_some());
        bad = rule();
        bad.actions = vec![ActionSpec::new("webhook", &[("url", "ftp://x")])];
        assert!(validate_rule(&bad).is_some());
        assert_eq!(make_id("Squawk 7700!"), "squawk-7700");
        assert_eq!(make_id("!!!"), "rule");
        assert_eq!(hash_text(""), "cbf29ce484222325");
    }

    #[test]
    fn templates_and_webhooks() {
        let e = plane("a\"1", "7700", 54.0);
        assert_eq!(
            render_template("{{hex}}/{{ mode }}/{{freq_mhz}}/{{nope}}", &e, "R", false),
            "a\"1/adsb/1090.0000/"
        );
        assert_eq!(render_template("{{hex}}", &e, "R", true), "a\\\"1");
        assert_eq!(
            render_template("{{time_iso}}", &e, "R", false),
            "1970-01-01T00:16:40Z"
        );
        let w = build_webhook(
            &ActionSpec::new("webhook", &[("url", "https://example.org/h")]),
            &e,
            "R",
        )
        .unwrap();
        let j: serde_json::Value = serde_json::from_str(&w.body).unwrap();
        assert_eq!(j["fields"]["hex"], "a\"1");
        let w = build_webhook(
            &ActionSpec::new("webhook", &[("preset", "ntfy"), ("topic", "t1")]),
            &e,
            "R",
        )
        .unwrap();
        assert_eq!(w.url, "https://ntfy.sh/t1");
        assert!(
            build_webhook(
                &ActionSpec::new("webhook", &[("preset", "ntfy"), ("topic", "a/b")]),
                &e,
                "R"
            )
            .is_err()
        );
        let w = build_webhook(
            &ActionSpec::new(
                "webhook",
                &[
                    ("preset", "slack"),
                    ("url", "https://h.example/x"),
                    ("text", "{{hex}}"),
                ],
            ),
            &e,
            "R",
        )
        .unwrap();
        assert!(serde_json::from_str::<serde_json::Value>(&w.body).is_ok());
    }

    #[test]
    fn log_action_writes_csv() {
        let dir = std::env::temp_dir().join(format!("onair-rules-{}", std::process::id()));
        let mut e = RuleEngine::default();
        e.settings.log_dir = dir.to_string_lossy().into();
        let mut r = rule();
        r.actions = vec![ActionSpec::new(
            "log",
            &[("file", "../planes"), ("text", "=cmd")],
        )];
        e.set_rules(vec![r]);
        let f = e.process(&plane("a", "7700", 1.0), 0.0, &mut Rec::default());
        assert!(f[0].ok, "{:?}", f[0]);
        let text = std::fs::read_to_string(dir.join("_planes.csv")).unwrap();
        assert!(text.contains(",'=cmd\n"), "{text}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn runner_thread() {
        let r = AutoRunner::spawn();
        r.send(AutoCmd::Rules(vec![rule()]));
        std::thread::sleep(std::time::Duration::from_millis(50));
        r.submit(plane("a", "7700", 1.0));
        let mut got = Vec::new();
        for _ in 0..100 {
            got.extend(r.take_requests());
            if !got.is_empty() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert_eq!(got[0].kind, "notify");
        assert_eq!(r.firings().0.len(), 1);
    }
}
