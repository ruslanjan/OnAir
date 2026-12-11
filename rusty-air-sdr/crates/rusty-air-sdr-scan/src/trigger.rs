// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "Record on decode" (C++ `trigger/trigger.cpp`): rules that look at each
//! decode event, a planner that turns the matches into clip windows
//! (seconds before the first match, seconds after the last one, windows
//! that touch are joined), the oldest-first disk limit, and the SigMF
//! annotations of the matched text.
//!
//! No I/O: the panel feeds events and a clock. Saving the clip needs the
//! IQ ring of the audio package (see the README).

use crate::event::{Event, Value};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Kind {
    #[serde(rename = "any")]
    AnyDecode,
    #[default]
    Text,
    Regex,
    #[serde(rename = "callsign")]
    CallSign,
    Id,
}

impl Kind {
    pub const ALL: [Kind; 5] = [
        Kind::AnyDecode,
        Kind::Text,
        Kind::Regex,
        Kind::CallSign,
        Kind::Id,
    ];
    pub fn name(self) -> &'static str {
        match self {
            Kind::AnyDecode => "any",
            Kind::Text => "text",
            Kind::Regex => "regex",
            Kind::CallSign => "callsign",
            Kind::Id => "id",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Rule {
    pub id: String,
    pub name: String,
    pub enabled: bool,
    pub kind: Kind,
    /// Empty or "*": each mode; else the event's mode (no case).
    pub mode: String,
    /// The field to look at; empty: the usual fields of the kind.
    pub column: String,
    /// Text: contained (no case). Regex: searched (no case). CallSign:
    /// equal without case, spaces, dashes (a trailing `*` is a prefix). Id:
    /// equal.
    pub pattern: String,
}

impl Default for Rule {
    fn default() -> Self {
        Rule {
            id: String::new(),
            name: "Trigger".into(),
            enabled: true,
            kind: Kind::Text,
            mode: String::new(),
            column: String::new(),
            pattern: String::new(),
        }
    }
}

const ID_FIELDS: &[&str] = &[
    "hex",
    "icao",
    "mmsi",
    "talkgroup",
    "tg",
    "capcode",
    "ric",
    "address",
    "id",
    "src_id",
    "dst_id",
    "tid",
];
const CALL_FIELDS: &[&str] = &["callsign", "call", "from", "src", "ident", "sender"];

fn norm_id(s: &str) -> String {
    s.chars()
        .filter(|c| !matches!(c, ' ' | '-' | '_'))
        .flat_map(char::to_uppercase)
        .collect()
}

fn regex(p: &str) -> Result<regex::Regex, String> {
    regex::RegexBuilder::new(p)
        .case_insensitive(true)
        .size_limit(1 << 20)
        .build()
        .map_err(|e| format!("the regular expression is not valid: {e}"))
}

/// Why a rule is not usable (None: it is).
pub fn rule_problem(r: &Rule) -> Option<String> {
    if r.kind == Kind::AnyDecode {
        return None;
    }
    if r.pattern.is_empty() {
        return Some("the rule has nothing to look for".into());
    }
    if r.kind == Kind::Regex {
        return regex(&r.pattern).err();
    }
    None
}

/// A rule with its regular expression compiled once.
#[derive(Debug, Clone)]
pub struct Compiled {
    pub rule: Rule,
    re: Option<regex::Regex>,
    ok: bool,
}

impl Compiled {
    pub fn new(rule: Rule) -> Compiled {
        let ok = rule_problem(&rule).is_none();
        let re = if rule.kind == Kind::Regex && ok {
            regex(&rule.pattern).ok()
        } else {
            None
        };
        Compiled { rule, re, ok }
    }

    /// The "field: value" that matched, or None.
    pub fn matches(&self, ev: &Event) -> Option<String> {
        let r = &self.rule;
        if !r.enabled || !self.ok {
            return None;
        }
        if !(r.mode.is_empty() || r.mode == "*" || r.mode.eq_ignore_ascii_case(&ev.mode)) {
            return None;
        }
        if r.kind == Kind::AnyDecode {
            return Some(ev.kind.clone());
        }
        let pat = r.pattern.to_lowercase();
        for (name, v) in &ev.fields {
            if matches!(v, Value::Null | Value::Bool(_)) {
                continue;
            }
            let text = v.text();
            let is_str = matches!(v, Value::Str(_));
            let col_ok = |list: &[&str]| {
                if r.column.is_empty() {
                    list.contains(&name.as_str())
                } else {
                    name == &r.column
                }
            };
            let hit = match r.kind {
                Kind::Text => {
                    is_str
                        && (r.column.is_empty() || name == &r.column)
                        && text.to_lowercase().contains(&pat)
                }
                Kind::Regex => {
                    is_str
                        && (r.column.is_empty() || name == &r.column)
                        && self.re.as_ref().is_some_and(|re| re.is_match(&text))
                }
                Kind::CallSign => {
                    col_ok(CALL_FIELDS) && {
                        let p = norm_id(&r.pattern);
                        let t = norm_id(&text);
                        match p.strip_suffix('*') {
                            Some(pre) => t.starts_with(pre),
                            None => t == p,
                        }
                    }
                }
                Kind::Id => col_ok(ID_FIELDS) && norm_id(&text) == norm_id(&r.pattern),
                Kind::AnyDecode => false,
            };
            if hit {
                return Some(format!("{name}: {text}"));
            }
        }
        None
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub pre_s: f64,
    pub post_s: f64,
    /// How far back the IQ ring reaches (0: not known); the pre-trigger is
    /// cut to it.
    pub ring_s: f64,
    /// A longer run of matches is split.
    pub max_clip_s: f64,
    /// 0: no limit.
    pub max_clips: usize,
    /// 0: no limit.
    pub max_bytes: u64,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            pre_s: 5.0,
            post_s: 10.0,
            ring_s: 0.0,
            max_clip_s: 600.0,
            max_clips: 200,
            max_bytes: 0,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Match {
    pub time: f64,
    pub rule: String,
    pub text: String,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Clip {
    /// Unix seconds.
    pub start: f64,
    pub end: f64,
    pub mode: String,
    pub freq_hz: f64,
    pub matches: Vec<Match>,
}

/// Turns matches into clips (see the module text).
#[derive(Debug, Clone, Default)]
pub struct Planner {
    pub settings: Settings,
    open: Option<Clip>,
    done: Vec<Clip>,
}

impl Planner {
    pub fn effective_pre(&self) -> f64 {
        if self.settings.ring_s > 0.0 {
            self.settings.pre_s.min(self.settings.ring_s)
        } else {
            self.settings.pre_s
        }
    }

    pub fn on_match(&mut self, t: f64, rule: &str, text: &str, mode: &str, freq_hz: f64) {
        let s = t - self.effective_pre();
        let e = t + self.settings.post_s;
        let m = Match {
            time: t,
            rule: rule.into(),
            text: text.into(),
        };
        let mk = |start: f64| Clip {
            start,
            end: e,
            mode: mode.into(),
            freq_hz,
            matches: vec![m.clone()],
        };
        if let Some(mut w) = self.open.take() {
            if s <= w.end && t >= w.start {
                if e - w.start <= self.settings.max_clip_s {
                    w.end = w.end.max(e);
                    w.matches.push(m);
                    self.open = Some(w);
                    return;
                }
                w.end = w.start.max(w.end.min(w.start + self.settings.max_clip_s));
                let next = mk(s.max(w.end));
                self.done.push(w);
                self.open = Some(next);
                return;
            }
            self.done.push(w);
            if self.done.len() > 1000 {
                self.done.remove(0);
            }
        }
        self.open = Some(mk(s));
    }

    /// The windows that ended by `now`, oldest first.
    pub fn poll(&mut self, now: f64) -> Vec<Clip> {
        let mut out = std::mem::take(&mut self.done);
        if self.open.as_ref().is_some_and(|w| now >= w.end) {
            out.extend(self.open.take());
        }
        out
    }

    pub fn is_open(&self) -> bool {
        self.open.is_some() || !self.done.is_empty()
    }
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct ClipFile {
    pub path: String,
    pub bytes: u64,
    pub time: f64,
}

/// The files to delete, oldest first, so that at most `max_clips` files and
/// `max_bytes` bytes stay; the newest is never in the list.
pub fn plan_eviction(mut files: Vec<ClipFile>, max_clips: usize, max_bytes: u64) -> Vec<String> {
    files.sort_by(|a, b| a.time.total_cmp(&b.time));
    let mut total: u64 = files.iter().map(|f| f.bytes).sum();
    let mut count = files.len();
    let mut out = Vec::new();
    for f in files.iter().take(files.len().saturating_sub(1)) {
        let too_many = max_clips > 0 && count > max_clips;
        let too_big = max_bytes > 0 && total > max_bytes;
        if !too_many && !too_big {
            break;
        }
        out.push(f.path.clone());
        total -= total.min(f.bytes);
        count -= 1;
    }
    out
}

/// Add one SigMF annotation per match to a `.sigmf-meta` text. Text that is
/// not a JSON object comes back unchanged.
pub fn sigmf_add_annotations(meta: &str, clip: &Clip, rate_hz: f64, total_samples: u64) -> String {
    let Ok(serde_json::Value::Object(mut obj)) = serde_json::from_str::<serde_json::Value>(meta)
    else {
        return meta.to_owned();
    };
    if clip.matches.is_empty() {
        return meta.to_owned();
    }
    let ann = obj
        .entry("annotations")
        .or_insert_with(|| serde_json::Value::Array(Vec::new()));
    let Some(arr) = ann.as_array_mut() else {
        return meta.to_owned();
    };
    let mut add = Vec::new();
    for m in &clip.matches {
        let off = (m.time - clip.start) * rate_hz;
        let mut st = if off > 0.0 && off.is_finite() {
            off as u64
        } else {
            0
        };
        if total_samples > 0 && st >= total_samples {
            st = total_samples - 1;
        }
        let cnt = if total_samples > st {
            total_samples - st
        } else {
            1
        };
        add.push(serde_json::json!({
            "core:sample_start": st,
            "core:sample_count": cnt,
            "core:label": "trigger",
            "core:comment": format!("{}: {}", m.rule, m.text),
            "rusty_air_sdr:rule": m.rule,
        }));
    }
    add.append(arr);
    *arr = add;
    serde_json::to_string_pretty(&serde_json::Value::Object(obj))
        .unwrap_or_else(|_| meta.to_owned())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ev() -> Event {
        Event::new("aprs.decode")
            .at(0.0, "aprs", 144.8e6)
            .str("from", "LY2-ABC")
            .str("text", "Hello WORLD 123")
            .str("hex", "3C 6444")
            .num("tg", 9.0)
    }

    fn r(kind: Kind, pattern: &str) -> Compiled {
        Compiled::new(Rule {
            kind,
            pattern: pattern.into(),
            ..Rule::default()
        })
    }

    #[test]
    fn matching() {
        assert_eq!(
            r(Kind::Text, "world").matches(&ev()),
            Some("text: Hello WORLD 123".into())
        );
        assert_eq!(
            r(Kind::Regex, r"w\w+d \d+").matches(&ev()).as_deref(),
            Some("text: Hello WORLD 123")
        );
        assert!(r(Kind::CallSign, "ly2abc").matches(&ev()).is_some());
        assert!(r(Kind::CallSign, "LY2*").matches(&ev()).is_some());
        assert!(r(Kind::CallSign, "LY3*").matches(&ev()).is_none());
        assert!(r(Kind::Id, "3c6444").matches(&ev()).is_some());
        assert!(r(Kind::Id, "9").matches(&ev()).is_some());
        assert!(r(Kind::AnyDecode, "").matches(&ev()).is_some());
        let mut c = r(Kind::Text, "hello");
        c.rule.mode = "ais".into();
        assert!(Compiled::new(c.rule).matches(&ev()).is_none());
        assert!(
            rule_problem(&Rule {
                kind: Kind::Regex,
                pattern: "(".into(),
                ..Rule::default()
            })
            .is_some()
        );
        assert!(r(Kind::Regex, "(").matches(&ev()).is_none());
        assert!(rule_problem(&Rule::default()).is_some());
    }

    #[test]
    fn planner_joins_and_splits() {
        let mut p = Planner::default();
        p.on_match(100.0, "r", "a", "fm", 1.0);
        p.on_match(108.0, "r", "b", "fm", 1.0);
        assert!(p.poll(117.0).is_empty());
        let c = p.poll(118.0);
        assert_eq!(c.len(), 1);
        assert_eq!((c[0].start, c[0].end, c[0].matches.len()), (95.0, 118.0, 2));
        p.on_match(200.0, "r", "c", "fm", 1.0);
        p.on_match(300.0, "r", "d", "fm", 1.0);
        let c = p.poll(301.0);
        assert_eq!(c.len(), 1);
        assert_eq!(c[0].end, 210.0);
        // split at max_clip_s
        p.settings.max_clip_s = 20.0;
        p.poll(1e9);
        p.on_match(1000.0, "r", "x", "", 0.0);
        p.on_match(1012.0, "r", "y", "", 0.0);
        let c = p.poll(1e9);
        assert_eq!(c.len(), 2);
        assert_eq!((c[0].start, c[0].end), (995.0, 1010.0));
        assert_eq!(c[1].start, 1010.0);
        // the ring limits the pre-trigger
        p.settings.ring_s = 2.0;
        assert_eq!(p.effective_pre(), 2.0);
    }

    #[test]
    fn eviction() {
        let f = |p: &str, b: u64, t: f64| ClipFile {
            path: p.into(),
            bytes: b,
            time: t,
        };
        let files = vec![f("c", 10, 3.0), f("a", 10, 1.0), f("b", 10, 2.0)];
        assert_eq!(plan_eviction(files.clone(), 2, 0), vec!["a"]);
        assert_eq!(plan_eviction(files.clone(), 0, 15), vec!["a", "b"]);
        assert_eq!(plan_eviction(files.clone(), 1, 1), vec!["a", "b"]);
        assert!(plan_eviction(files, 0, 0).is_empty());
    }

    #[test]
    fn sigmf() {
        let clip = Clip {
            start: 10.0,
            end: 20.0,
            matches: vec![Match {
                time: 12.0,
                rule: "r\"1".into(),
                text: "t".into(),
            }],
            ..Clip::default()
        };
        let out = sigmf_add_annotations("{\"global\":{}}", &clip, 1000.0, 10_000);
        let v: serde_json::Value = serde_json::from_str(&out).unwrap();
        assert_eq!(v["annotations"][0]["core:sample_start"], 2000);
        assert_eq!(v["annotations"][0]["core:sample_count"], 8000);
        assert_eq!(v["annotations"][0]["rusty_air_sdr:rule"], "r\"1");
        let out2 = sigmf_add_annotations(&out, &clip, 1000.0, 10_000);
        let v: serde_json::Value = serde_json::from_str(&out2).unwrap();
        assert_eq!(v["annotations"].as_array().unwrap().len(), 2);
        assert_eq!(sigmf_add_annotations("[1]", &clip, 1.0, 1), "[1]");
    }
}
