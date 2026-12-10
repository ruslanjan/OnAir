// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Calls tab of the digital voice modes (as the C++ "Calls" list): the
//! decodes of a mode that name who talks to whom are folded into calls, with
//! start, length, event count and state, and a details pane with Keep, note
//! and tags.
//!
//! A decode belongs to a call when it has a source or a destination field
//! (the keys the voice modes use: `source`, `destination`, `talkgroup` ...).
//! The decode with `duration_s` ends the call. A call with no event for
//! [`IDLE`] is ended by the list itself.

mod ui;

#[cfg(test)]
mod tests;

use onair_core::{Decode, ModeId};
use onair_modes::registry;
use std::collections::VecDeque;
use std::time::{Duration, SystemTime};

/// Most calls kept; the oldest call without Keep goes first.
pub const MAX_CALLS: usize = 2000;
/// A call with no event for this long has ended.
pub const IDLE: Duration = Duration::from_secs(5);

const FROM_KEYS: [&str; 4] = ["source", "src", "from", "unit"];
const TO_KEYS: [&str; 5] = ["destination", "talkgroup", "dst", "to", "group"];

/// One call.
#[derive(Debug, Clone, PartialEq)]
pub struct Call {
    pub id: u64,
    pub mode: ModeId,
    pub start: SystemTime,
    pub last: SystemTime,
    /// The length the receiver gave at the end of the call, seconds.
    pub duration_s: Option<f64>,
    pub from: String,
    pub to: String,
    /// True when the destination is a talkgroup.
    pub group: bool,
    /// The time slot or channel, when the mode has one.
    pub slot: String,
    pub events: u32,
    pub active: bool,
    pub encrypted: bool,
    pub emergency: bool,
    pub errors_pct: Option<f64>,
    /// The fields of the latest event (algorithm, NAC, colour code ...).
    pub details: Vec<(String, String)>,
    pub keep: bool,
    pub note: String,
    pub tags: String,
}

fn known(v: &str) -> bool {
    !matches!(v.trim(), "" | "?" | "-1" | "-")
}

fn field<'a>(d: &'a Decode, keys: &[&str]) -> Option<(&'a str, &'a str)> {
    keys.iter().find_map(|k| {
        d.fields
            .iter()
            .find(|f| f.0 == *k)
            .map(|f| (f.0.as_str(), f.1.as_str()))
    })
}

fn get<'a>(d: &'a Decode, key: &str) -> Option<&'a str> {
    d.fields.iter().find(|f| f.0 == key).map(|f| f.1.as_str())
}

impl Call {
    /// Seconds from the start to the last event, or the receiver's own length.
    pub fn length_s(&self) -> f64 {
        self.duration_s.unwrap_or_else(|| {
            self.last
                .duration_since(self.start)
                .map_or(0.0, |d| d.as_secs_f64())
        })
    }

    /// "P25 TG 141" or "DMR 2145 -> 4601".
    pub fn name(&self) -> String {
        let mode = registry::name(self.mode);
        let from = if known(&self.from) {
            self.from.as_str()
        } else {
            "?"
        };
        match (self.group, known(&self.to)) {
            (true, true) => format!("{mode} TG {}", self.to),
            (false, true) => format!("{mode} {from} -> {}", self.to),
            (_, false) if known(&self.from) => format!("{mode} from {from}"),
            _ => format!("{mode} voice"),
        }
    }

    pub fn state(&self) -> &'static str {
        match (self.encrypted, self.emergency, self.active) {
            (true, _, _) => "encrypted",
            (false, true, _) => "emergency",
            (false, false, true) => "active",
            _ => "ended",
        }
    }

    /// The text the search box looks in (lower case).
    fn search_text(&self) -> String {
        format!(
            "{} {} {} {} {} {}",
            self.name(),
            self.from,
            self.state(),
            self.note,
            self.tags,
            self.slot
        )
        .to_lowercase()
    }
}

/// The order of the list.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Sort {
    #[default]
    ActiveNewest,
    Newest,
    Longest,
}

/// The calls and the state of the tab.
#[derive(Default)]
pub struct CallsPanel {
    calls: VecDeque<Call>,
    next_id: u64,
    pub search: String,
    pub only_active: bool,
    pub only_kept: bool,
    pub sort: Sort,
    pub selected: Option<u64>,
    pub message: Option<(String, bool)>,
}

impl CallsPanel {
    pub fn len(&self) -> usize {
        self.calls.len()
    }

    pub fn is_empty(&self) -> bool {
        self.calls.is_empty()
    }

    #[cfg(test)]
    pub fn calls(&self) -> impl Iterator<Item = &Call> {
        self.calls.iter()
    }

    /// The call that is on the air now and encrypted, if one is.
    pub fn active_encrypted(&self) -> Option<&Call> {
        self.calls.iter().rev().find(|c| c.active && c.encrypted)
    }

    pub fn clear(&mut self) {
        self.calls.retain(|c| c.keep);
        self.selected = None;
    }

    /// Take the decodes of a frame.
    pub fn push(&mut self, decodes: &[Decode]) {
        for d in decodes {
            self.push_one(d);
        }
    }

    /// End the calls that have been silent; `now` is the wall clock.
    pub fn tick(&mut self, now: SystemTime) {
        for c in self.calls.iter_mut().filter(|c| c.active) {
            if now.duration_since(c.last).is_ok_and(|d| d > IDLE) {
                c.active = false;
            }
        }
    }

    fn push_one(&mut self, d: &Decode) {
        let from = field(d, &FROM_KEYS);
        let to = field(d, &TO_KEYS);
        let ended = get(d, "duration_s");
        // the end of a call whose IDs never came still belongs to the list
        if from.is_none() && to.is_none() && (ended.is_none() || get(d, "voice_frames").is_none()) {
            return;
        }
        let from_v = from.map_or("", |f| f.1);
        let to_v = to.map_or("", |f| f.1);
        let slot = get(d, "slot").unwrap_or("").to_owned();
        let same = |a: &str, b: &str| !known(a) || !known(b) || a == b;
        let found = self.calls.iter().rposition(|c| {
            c.active
                && c.mode == d.mode
                && c.slot == slot
                && same(&c.to, to_v)
                && same(&c.from, from_v)
                && d.time
                    .duration_since(c.last)
                    .map_or(true, |g| g <= IDLE * 2)
        });
        let i = match found {
            Some(i) => i,
            None => {
                self.next_id += 1;
                self.calls.push_back(Call {
                    id: self.next_id,
                    mode: d.mode,
                    start: d.time,
                    last: d.time,
                    duration_s: None,
                    from: String::new(),
                    to: String::new(),
                    group: false,
                    slot,
                    events: 0,
                    active: true,
                    encrypted: false,
                    emergency: false,
                    errors_pct: None,
                    details: Vec::new(),
                    keep: false,
                    note: String::new(),
                    tags: String::new(),
                });
                self.trim();
                self.calls.len() - 1
            }
        };
        let c = &mut self.calls[i];
        c.events += 1;
        if d.time > c.last {
            c.last = d.time;
        }
        if known(from_v) {
            c.from = from_v.to_owned();
        }
        if known(to_v) {
            c.to = to_v.to_owned();
            let kind = get(d, "kind").unwrap_or("");
            c.group = to.is_some_and(|t| t.0 == "talkgroup" || t.0 == "group")
                || kind.starts_with("group")
                || kind == "all call";
        }
        let yes = |k: &str| get(d, k).is_some_and(|v| v == "yes" || v == "true");
        c.encrypted |= yes("encrypted");
        c.emergency |= yes("emergency");
        if let Some(e) = get(d, "errors_pct")
            .and_then(|v| v.parse::<f64>().ok())
            .filter(|v| v.is_finite())
        {
            c.errors_pct = Some(e);
        }
        c.details = d
            .fields
            .iter()
            .filter(|f| !FROM_KEYS.contains(&f.0.as_str()) && !TO_KEYS.contains(&f.0.as_str()))
            .cloned()
            .collect();
        if let Some(s) = ended {
            c.active = false;
            c.duration_s = s.parse::<f64>().ok().filter(|v| v.is_finite() && *v >= 0.0);
            // the receiver's length counts back from the end event
            if let Some(dur) = c.duration_s.filter(|_| c.events == 1)
                && let Some(t) = d
                    .time
                    .checked_sub(Duration::from_secs_f64(dur.min(86_400.0)))
            {
                c.start = t;
            }
        }
    }

    fn trim(&mut self) {
        while self.calls.len() > MAX_CALLS {
            match self.calls.iter().position(|c| !c.keep && !c.active) {
                Some(i) => {
                    self.calls.remove(i);
                }
                None => break,
            }
        }
    }

    /// The ids of the calls to show, in the order of the list.
    pub fn visible(&self) -> Vec<u64> {
        let tokens: Vec<String> = self
            .search
            .split_whitespace()
            .map(str::to_lowercase)
            .collect();
        let mut v: Vec<&Call> = self
            .calls
            .iter()
            .filter(|c| (!self.only_active || c.active) && (!self.only_kept || c.keep))
            .filter(|c| {
                tokens.is_empty() || {
                    let t = c.search_text();
                    tokens.iter().all(|k| t.contains(k))
                }
            })
            .collect();
        match self.sort {
            Sort::Newest => v.sort_by_key(|c| std::cmp::Reverse(c.start)),
            Sort::ActiveNewest => {
                v.sort_by(|a, b| b.active.cmp(&a.active).then(b.start.cmp(&a.start)))
            }
            Sort::Longest => v.sort_by(|a, b| b.length_s().total_cmp(&a.length_s())),
        }
        v.into_iter().map(|c| c.id).collect()
    }

    pub fn find(&self, id: u64) -> Option<&Call> {
        self.calls.iter().find(|c| c.id == id)
    }

    fn find_mut(&mut self, id: u64) -> Option<&mut Call> {
        self.calls.iter_mut().find(|c| c.id == id)
    }

    /// The shown calls as CSV.
    pub fn csv(&self) -> String {
        fn cell(t: &str) -> String {
            if t.contains([',', '"', '\n', '\r']) {
                format!("\"{}\"", t.replace('"', "\"\""))
            } else {
                t.to_owned()
            }
        }
        let mut out = String::from(
            "start_utc,mode,name,from,to,length_s,events,state,errors_pct,keep,note,tags\n",
        );
        for c in self.visible().into_iter().filter_map(|id| self.find(id)) {
            let row = [
                crate::format::iso_utc(c.start),
                c.mode.0.to_owned(),
                c.name(),
                c.from.clone(),
                c.to.clone(),
                format!("{:.2}", c.length_s()),
                c.events.to_string(),
                c.state().to_owned(),
                c.errors_pct.map_or(String::new(), |e| format!("{e:.1}")),
                c.keep.to_string(),
                c.note.clone(),
                c.tags.clone(),
            ];
            out.push_str(&row.iter().map(|v| cell(v)).collect::<Vec<_>>().join(","));
            out.push('\n');
        }
        out
    }
}
