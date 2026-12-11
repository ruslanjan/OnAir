// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl ActionSpec {
    pub fn new(kind: &str, p: &[(&str, &str)]) -> ActionSpec {
        ActionSpec {
            kind: kind.into(),
            p: p.iter().map(|(k, v)| ((*k).into(), (*v).into())).collect(),
        }
    }
    pub(super) fn get(&self, k: &str) -> &str {
        self.p.get(k).map_or("", String::as_str)
    }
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

impl Default for EngineSettings {
    fn default() -> Self {
        EngineSettings {
            tz_offset_s: 0,
            max_actions_per_minute: 60,
            log_dir: String::new(),
        }
    }
}
