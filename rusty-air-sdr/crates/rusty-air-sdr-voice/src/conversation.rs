// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Conversations (port of the C++ `voice/conversation`): the monitor's
//! calls grouped into runs on the same carrier and slot between the same
//! parties (one talkgroup, or the same two radios in either direction) with
//! no more than `gap_sec` of quiet between two calls. Pure functions of the
//! call list. Exports as CSV and JSON.

use crate::monitor::{CallEntry, CallInfo, Verdict};
use rusty_air_sdr_audio::timefmt::Utc;
use std::collections::BTreeMap;

/// Which calls to keep.
#[derive(Debug, Clone, PartialEq)]
pub struct ConvFilter {
    /// Any part of target, source, alias, label, access or state (case
    /// ignored); empty: everything.
    pub query: String,
    /// Calls shorter than this are left out.
    pub min_seconds: f64,
    /// Calls with a worse bit error rate are left out (<0: off).
    pub max_error_rate: f32,
    pub played_only: bool,
    pub with_audio_only: bool,
    pub hide_encrypted: bool,
    /// Only this slot (0: all).
    pub slot: i32,
    /// Only calls that started at or after this Unix time (0: all).
    pub since_wall: i64,
}

impl Default for ConvFilter {
    fn default() -> Self {
        ConvFilter {
            query: String::new(),
            min_seconds: 0.0,
            max_error_rate: -1.0,
            played_only: false,
            with_audio_only: false,
            hide_encrypted: false,
            slot: 0,
            since_wall: 0,
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Talker {
    pub who: String,
    pub calls: usize,
    pub seconds: f64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Conversation {
    /// carrier|slot|parties
    pub key: String,
    /// "TG 91" or "1234 <-> 5678"
    pub title: String,
    pub label: String,
    pub access: String,
    pub slot: i32,
    pub carrier_hz: f64,
    pub group: bool,
    pub first_wall: i64,
    pub last_wall: i64,
    pub talk_seconds: f64,
    pub played: usize,
    pub with_audio: usize,
    pub encrypted: usize,
    pub emergency: usize,
    pub avg_error: f32,
    pub worst_error: f32,
    /// A call of it is still going on.
    pub active: bool,
    /// Busiest first.
    pub talkers: Vec<Talker>,
    /// Oldest first.
    pub calls: Vec<CallEntry>,
}

fn src_id(c: &CallInfo) -> String {
    if !c.src_text.is_empty() {
        c.src_text.clone()
    } else if c.src != 0 {
        c.src.to_string()
    } else {
        String::new()
    }
}

fn dst_id(c: &CallInfo) -> String {
    if !c.dst_text.is_empty() {
        c.dst_text.clone()
    } else if c.dst != 0 {
        c.dst.to_string()
    } else {
        String::new()
    }
}

fn end_wall(c: &CallEntry) -> i64 {
    c.wall_end.max(c.wall_start)
}

fn state_text(c: &CallEntry) -> &'static str {
    if c.played > 0 {
        "played"
    } else {
        c.verdict.text()
    }
}

/// "good" (under 2 % bit errors), "fair" (under 8 %), "poor", "-".
pub fn signal_label(e: f32) -> &'static str {
    if e < 0.0 {
        "-"
    } else if e < 0.02 {
        "good"
    } else if e < 0.08 {
        "fair"
    } else {
        "poor"
    }
}

/// The who-talks-to-whom key (a private call gives the same key in either
/// direction).
pub fn parties_key(c: &CallInfo) -> String {
    if c.group {
        let d = dst_id(c);
        return format!("G:{}", if d.is_empty() { "?" } else { &d });
    }
    let (mut a, mut b) = (src_id(c), dst_id(c));
    if b < a {
        std::mem::swap(&mut a, &mut b);
    }
    format!("P:{a}<>{b}")
}

/// "2026-10-31 12:34:56" UTC, "-" for 0.
pub fn utc_text(t: i64) -> String {
    if t <= 0 {
        "-".into()
    } else {
        Utc::from_unix(t).text()
    }
}

pub fn call_matches(c: &CallEntry, f: &ConvFilter) -> bool {
    if f.min_seconds > 0.0 && c.seconds() < f.min_seconds {
        return false;
    }
    if f.max_error_rate >= 0.0 && c.error_rate >= 0.0 && c.error_rate > f.max_error_rate {
        return false;
    }
    if (f.played_only && c.played == 0)
        || (f.with_audio_only && c.file.as_os_str().is_empty())
        || (f.hide_encrypted && (c.info.encrypted || c.verdict == Verdict::Encrypted))
        || (f.slot > 0 && c.info.slot != f.slot)
        || (f.since_wall > 0 && c.wall_start < f.since_wall)
    {
        return false;
    }
    if !f.query.is_empty() {
        let hay = format!(
            "{}\n{}\n{}\n{}\n{}\n{}",
            c.info.target_text(),
            c.info.source_text(),
            c.info.alias,
            c.label,
            c.info.access,
            state_text(c)
        )
        .to_lowercase();
        if !hay.contains(&f.query.to_lowercase()) {
            return false;
        }
    }
    true
}

/// Groups calls (any order) into conversations, newest first.
pub fn group_conversations(input: &[CallEntry], gap_sec: f64, f: &ConvFilter) -> Vec<Conversation> {
    let mut calls: Vec<&CallEntry> = input.iter().filter(|c| call_matches(c, f)).collect();
    calls.sort_by(|a, b| a.wall_start.cmp(&b.wall_start).then(a.id.cmp(&b.id)));
    let mut out: Vec<Conversation> = Vec::new();
    let mut open: BTreeMap<String, usize> = BTreeMap::new();
    for c in calls {
        let key = format!(
            "{:.0}|{}|{}",
            c.info.carrier_hz,
            c.info.slot,
            parties_key(&c.info)
        );
        let idx = match open.get(&key) {
            Some(&i) if (c.wall_start - out[i].last_wall) as f64 <= gap_sec => i,
            _ => {
                let title = if c.info.group {
                    c.info.target_text()
                } else {
                    let (mut a, mut b) = (src_id(&c.info), dst_id(&c.info));
                    if b < a {
                        std::mem::swap(&mut a, &mut b);
                    }
                    let q = |s: String| if s.is_empty() { "?".to_owned() } else { s };
                    format!("{} <-> {}", q(a), q(b))
                };
                out.push(Conversation {
                    key: key.clone(),
                    title,
                    group: c.info.group,
                    slot: c.info.slot,
                    carrier_hz: c.info.carrier_hz,
                    first_wall: c.wall_start,
                    avg_error: -1.0,
                    worst_error: -1.0,
                    ..Default::default()
                });
                open.insert(key, out.len() - 1);
                out.len() - 1
            }
        };
        let v = &mut out[idx];
        v.calls.push(c.clone());
        v.last_wall = v.last_wall.max(end_wall(c));
        if v.label.is_empty() {
            v.label.clone_from(&c.label);
        }
        if v.access.is_empty() {
            v.access.clone_from(&c.info.access);
        }
        v.talk_seconds += c.seconds();
        v.played += usize::from(c.played > 0);
        v.with_audio += usize::from(!c.file.as_os_str().is_empty());
        v.encrypted += usize::from(c.info.encrypted || c.verdict == Verdict::Encrypted);
        v.emergency += usize::from(c.info.emergency);
        v.active |= c.active;
    }
    for v in &mut out {
        let mut t: BTreeMap<String, Talker> = BTreeMap::new();
        let (mut sum, mut n) = (0.0f64, 0usize);
        for c in &v.calls {
            let who = c.info.source_text();
            let k = t.entry(who.clone()).or_insert_with(|| Talker {
                who,
                ..Default::default()
            });
            k.calls += 1;
            k.seconds += c.seconds();
            if c.error_rate >= 0.0 {
                sum += f64::from(c.error_rate);
                n += 1;
                v.worst_error = v.worst_error.max(c.error_rate);
            }
        }
        if n > 0 {
            v.avg_error = (sum / n as f64) as f32;
        }
        v.talkers = t.into_values().collect();
        v.talkers
            .sort_by(|a, b| b.seconds.total_cmp(&a.seconds).then(a.who.cmp(&b.who)));
    }
    out.sort_by_key(|c| std::cmp::Reverse(c.last_wall));
    out
}

/// A CSV cell; text that starts with = + - @ gets a ' so a spreadsheet
/// does not run it as a formula.
fn csv_cell(s: &str) -> String {
    let v = if s.starts_with(['=', '+', '-', '@']) {
        format!("'{s}")
    } else {
        s.to_owned()
    };
    if !v.contains([',', '"', '\n', '\r']) {
        return v;
    }
    format!("\"{}\"", v.replace('"', "\"\""))
}

/// One line per call, with the conversation number (oldest is 1).
pub fn conversations_csv(conv: &[Conversation]) -> String {
    let mut s = String::from(
        "conversation,start_utc,end_utc,seconds,target,source,alias,slot,access,bit_error_percent,signal,state,recording\n",
    );
    let mut order: Vec<&Conversation> = conv.iter().collect();
    order.sort_by_key(|c| c.first_wall);
    for (n, v) in order.iter().enumerate() {
        for c in &v.calls {
            s += &format!(
                "{},{},{},{:.1},{},{},{},{},{},{},{},{},{}\n",
                n + 1,
                utc_text(c.wall_start),
                utc_text(end_wall(c)),
                c.seconds(),
                csv_cell(&c.info.target_text()),
                csv_cell(&c.info.source_text()),
                csv_cell(&c.info.alias),
                c.info.slot,
                csv_cell(&c.info.access),
                if c.error_rate >= 0.0 {
                    format!("{:.1}", c.error_rate * 100.0)
                } else {
                    String::new()
                },
                signal_label(c.error_rate),
                state_text(c),
                csv_cell(&c.file.to_string_lossy())
            );
        }
    }
    s
}

/// The conversations with their calls as JSON.
pub fn conversations_json(conv: &[Conversation], mode: &str) -> String {
    use serde_json::json;
    let r1 = |v: f64| (v * 10.0).round() / 10.0;
    let list: Vec<_> = conv
        .iter()
        .map(|v| {
            json!({
                "title": v.title, "label": v.label, "access": v.access, "slot": v.slot,
                "start_utc": utc_text(v.first_wall), "end_utc": utc_text(v.last_wall),
                "calls": v.calls.len(), "talk_seconds": r1(v.talk_seconds),
                "recordings": v.with_audio, "encrypted_calls": v.encrypted,
                "talkers": v.talkers.iter().map(|t| json!({"who": t.who, "calls": t.calls, "seconds": r1(t.seconds)})).collect::<Vec<_>>(),
                "call_list": v.calls.iter().map(|c| json!({
                    "start_utc": utc_text(c.wall_start), "seconds": r1(c.seconds()),
                    "source": c.info.source_text(), "alias": c.info.alias,
                    "bit_error": if c.error_rate >= 0.0 { json!((f64::from(c.error_rate) * 1e4).round() / 1e4) } else { json!(null) },
                    "state": state_text(c), "recording": c.file.to_string_lossy(),
                })).collect::<Vec<_>>(),
            })
        })
        .collect();
    serde_json::to_string_pretty(&json!({"mode": mode, "conversations": list})).unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn entry(id: u64, src: u32, dst: u32, group: bool, start: i64, secs: f64) -> CallEntry {
        CallEntry {
            id,
            info: CallInfo {
                src,
                dst,
                group,
                slot: 1,
                ..Default::default()
            },
            wall_start: start,
            wall_end: start + secs as i64,
            first_sec: 0.0,
            last_sec: secs,
            played: 1,
            error_rate: 0.01,
            ..Default::default()
        }
    }

    #[test]
    fn grouping() {
        let calls = vec![
            entry(1, 1, 91, true, 1000, 5.0),
            entry(2, 2, 91, true, 1010, 3.0),
            entry(3, 1, 91, true, 1200, 2.0), // after a 60 s gap: a new conversation
            entry(4, 5, 6, false, 1001, 4.0),
            entry(5, 6, 5, false, 1008, 4.0), // the reply: the same conversation
        ];
        let c = group_conversations(&calls, 60.0, &ConvFilter::default());
        assert_eq!(c.len(), 3);
        assert_eq!(c[0].title, "TG 91");
        assert_eq!(c[0].calls.len(), 1);
        let p = c.iter().find(|v| !v.group).unwrap();
        assert_eq!(p.title, "5 <-> 6");
        assert_eq!(p.calls.len(), 2);
        let g = c.iter().find(|v| v.group && v.calls.len() == 2).unwrap();
        assert_eq!(g.talkers[0].who, "1");
        assert_eq!(g.talk_seconds, 8.0);
        assert!((g.avg_error - 0.01).abs() < 1e-6);
        let f = ConvFilter {
            query: "tg 91".into(),
            min_seconds: 2.5,
            ..Default::default()
        };
        assert_eq!(group_conversations(&calls, 60.0, &f).len(), 1);
    }

    #[test]
    fn exports() {
        let mut e = entry(1, 1, 91, true, 1_792_232_100, 5.0);
        e.info.alias = "=cmd".into();
        e.info.access = "CC 1, x".into();
        let c = group_conversations(&[e], 60.0, &ConvFilter::default());
        let csv = conversations_csv(&c);
        assert!(csv.lines().nth(1).unwrap().starts_with("1,2026-10-17 10:15:00,2026-10-17 10:15:05,5.0,TG 91,1,'=cmd,1,\"CC 1, x\",1.0,good,played,"), "{csv}");
        let js: serde_json::Value = serde_json::from_str(&conversations_json(&c, "dmr")).unwrap();
        assert_eq!(js["conversations"][0]["call_list"][0]["bit_error"], 0.01);
        assert_eq!(signal_label(-1.0), "-");
        assert_eq!(signal_label(0.1), "poor");
    }
}
