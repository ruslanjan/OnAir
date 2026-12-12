// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Calls tab of the digital voice modes (as the C++ "Calls" list): the
//! decodes of a mode that name who talks to whom are folded into calls, with
//! start, length, event count and state, and a details pane with Keep, note
//! and tags.
//!
//! A decode belongs to a call when it has a source or a destination field
//! (the keys the voice modes use: `source`, `destination`, `talkgroup` ...)
//! or the call identifier of the network (`call_id`: TETRA shows no
//! addresses). The decode with `duration_s`, or with `released`, ends the
//! call. A call with no event for [`IDLE`] is ended by the list itself.
//!
//! A decode of `kind` "control" or "data" names two ends but is no call (a DMR aloha, acknowledgement or text
//! message). A decode of `type` "grant" is the set-up of a call on the `channel` it names, which a trunked network
//! may put on another frequency: the call is listed with its channel, and as "other channel" until its voice is heard.

mod ui;

#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Decode, ModeId};
use rusty_air_sdr_modes::registry;
use std::collections::VecDeque;
use std::time::{Duration, SystemTime};

/// Most calls kept; the oldest call without Keep goes first.
pub const MAX_CALLS: usize = 2000;
/// A call with no event for this long has ended.
pub const IDLE: Duration = Duration::from_secs(5);

/// A call that has a call identifier and went silent goes on when an event of it comes within this time.
pub const REJOIN: Duration = Duration::from_secs(60);
/// The receiver says the end of the voice this long after the release of the call, at most (it waits for the last bursts).
pub const RELEASE_TAIL: Duration = Duration::from_secs(4);
/// The receiver moved when it is tuned this far away, Hz: the calls of before are not the calls of now.
const RETUNE_HZ: f64 = 1000.0;

// the names the voice modes give the two ends (EDACS `lid` / `gid`, D-STAR `my` / `ur`, MPT 1327 `caller` / `called` ...)
const FROM_KEYS: [&str; 8] = ["source", "src", "from", "unit", "talker", "caller", "lid", "my"];
const TO_KEYS: [&str; 10] = ["destination", "talkgroup", "tg", "dst", "dest", "to", "called", "gid", "ur", "group"];
/// The destination keys that name a talkgroup.
const GROUP_KEYS: [&str; 4] = ["talkgroup", "tg", "gid", "group"];
/// The slot of the call: a grant says the slot of the channel it gives (`channel_slot`) beside the slot it came on.
const SLOT_KEYS: [&str; 3] = ["channel_slot", "slot", "timeslot"];
/// The kinds of decode that name two ends and are no call.
const NOT_CALL_KINDS: [&str; 2] = ["control", "data"];

/// How a call ended. A call that only went silent (the list ended it after [`IDLE`]) is still `Open`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum End {
    #[default]
    Open,
    /// The network released it, at this time; the end of its voice may still come.
    Released(SystemTime),
    /// The receiver gave its end and its length.
    Done,
}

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
    /// The call identifier of the network, when the mode has one (TETRA).
    pub call_id: String,
    /// The network of the call, when the mode says it (TETRA: MCC-MNC).
    pub network: String,
    /// The run of the receiver the call was heard in: see [`CallsPanel::scope`].
    pub session: u64,
    pub end: End,
    /// True when a set-up event of the call came: the next one is another call.
    pub setup: bool,
    /// The channel a grant gave the call (the network's channel number), when one came.
    pub channel: String,
    /// The frequency of that channel, when the grant said it (Hz).
    pub channel_hz: Option<f64>,
    /// True when an event other than a grant came: the voice of the call is heard here.
    pub heard: bool,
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

fn flag(v: &str) -> Option<bool> {
    match v.trim() {
        "yes" | "true" => Some(true),
        "no" | "false" => Some(false),
        _ => None,
    }
}

/// The first of the keys the decode has. Some modes use `group` for the flag "a group call", not for the group: that is no address.
fn field<'a>(d: &'a Decode, keys: &[&str]) -> Option<(&'a str, &'a str)> {
    keys.iter().find_map(|k| d.fields.iter().find(|f| f.0 == *k && !(*k == "group" && flag(&f.1).is_some())).map(|f| (f.0.as_str(), f.1.as_str())))
}

fn get<'a>(d: &'a Decode, key: &str) -> Option<&'a str> {
    d.fields.iter().find(|f| f.0 == key).map(|f| f.1.as_str())
}

impl Call {
    /// Seconds from the start to the last event, or the receiver's own length.
    pub fn length_s(&self) -> f64 {
        self.duration_s.unwrap_or_else(|| self.last.duration_since(self.start).map_or(0.0, |d| d.as_secs_f64()))
    }

    /// "P25 TG 141" or "DMR 2145 -> 4601".
    pub fn name(&self) -> String {
        let mode = registry::name(self.mode);
        let from = if known(&self.from) { self.from.as_str() } else { "?" };
        match (self.group, known(&self.to)) {
            (true, true) => format!("{mode} TG {}", self.to),
            (false, true) => format!("{mode} {from} -> {}", self.to),
            (_, false) if known(&self.from) => format!("{mode} from {from}"),
            _ if known(&self.call_id) => format!("{mode} call {}", self.call_id),
            _ => format!("{mode} voice"),
        }
    }

    /// True when only grants of the call came: its voice is on a channel the receiver does not hear.
    pub fn elsewhere(&self) -> bool {
        !self.heard && !self.channel.is_empty()
    }

    pub fn state(&self) -> &'static str {
        match (self.encrypted, self.emergency, self.active) {
            (true, _, _) => "encrypted",
            (false, true, _) => "emergency",
            _ if self.elsewhere() => "other channel",
            (false, false, true) => "active",
            _ => "ended",
        }
    }

    /// The text the search box looks in (lower case).
    fn search_text(&self) -> String {
        format!("{} {} {} {} {} {} {}", self.name(), self.from, self.state(), self.note, self.tags, self.slot, self.call_id).to_lowercase()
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
    /// Counts the runs of the receiver; the mode and the frequency of this one.
    session: u64,
    tuned: Option<(Option<ModeId>, f64)>,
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

    /// What the receiver listens to now. A stop, another mode or another frequency ends the calls of before: the
    /// decodes that come after are never tied to them, whatever call identifier or addresses they carry.
    pub fn scope(&mut self, running: bool, mode: Option<ModeId>, tuned_hz: f64) {
        let now = running.then_some((mode, tuned_hz));
        let same = match (self.tuned, now) {
            (Some(a), Some(b)) => a.0 == b.0 && (a.1 - b.1).abs() <= RETUNE_HZ,
            (None, None) => true,
            _ => false,
        };
        if !same {
            let mode_kept = matches!((self.tuned, now), (Some(a), Some(b)) if a.0 == b.0);
            self.tuned = now;
            self.session += 1;
            for c in self.calls.iter_mut() {
                // a call that was granted another channel goes on when the receiver went there (Follow calls):
                // its voice, heard now, belongs to its row
                if mode_kept && c.active && c.elsewhere() {
                    c.session = self.session;
                } else {
                    c.active = false;
                }
            }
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
        let call_id = get(d, "call_id").filter(|v| known(v)).unwrap_or("");
        let yes = |k: &str| get(d, k).and_then(flag) == Some(true);
        let ended = get(d, "duration_s");
        let dur = ended.and_then(|s| s.parse::<f64>().ok()).filter(|v| v.is_finite() && *v >= 0.0);
        // the network released the call: an end without a length
        let released = ended.is_none() && yes("released");
        // the end of a call whose IDs never came still belongs to the list
        if from.is_none() && to.is_none() && call_id.is_empty() && (ended.is_none() || get(d, "voice_frames").is_none()) {
            return;
        }
        if get(d, "kind").is_some_and(|k| NOT_CALL_KINDS.contains(&k)) {
            return;
        }
        let grant = get(d, "type") == Some("grant");
        let from_v = from.map_or("", |f| f.1);
        let to_v = to.map_or("", |f| f.1);
        let slot = field(d, &SLOT_KEYS).map_or("", |f| f.1).to_owned();
        let network = get(d, "network").unwrap_or("");
        let setup = get(d, "event") == Some("set-up");
        let same = |a: &str, b: &str| !known(a) || !known(b) || a == b;
        let gap = |c: &Call| d.time.duration_since(c.last).unwrap_or_default();
        // the list ended the call after IDLE, but the receiver's end event covers the time since: it is the same call
        let covers = |c: &Call| !c.active && c.end == End::Open && dur.is_some_and(|s| gap(c).as_secs_f64() <= s + IDLE.as_secs_f64());
        let session = self.session;
        let found = self.calls.iter().rposition(|c| {
            if c.mode != d.mode || c.session != session || !same(&c.network, network) {
                false
            } else if !call_id.is_empty() && known(&c.call_id) {
                // the call identifier ties the events, on whatever slot
                c.call_id == call_id
                    && match c.end {
                        End::Done => false,
                        // the end of the voice of a released call completes its row; nothing else belongs to it
                        End::Released(t) => dur.is_some() && d.time.duration_since(t).is_ok_and(|g| g <= RELEASE_TAIL),
                        // a second set-up is another call that got the same identifier
                        End::Open if setup && c.setup => false,
                        // a call that only went silent goes on
                        End::Open => covers(c) || gap(c) <= REJOIN,
                    }
            } else {
                (c.active || covers(c)) && c.slot == slot && same(&c.to, to_v) && same(&c.from, from_v) && (covers(c) || gap(c) <= IDLE * 2)
            }
        });
        // the release of a call that is not in the list (its voice ended it already) is no call
        if found.is_none() && released {
            return;
        }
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
                    slot: String::new(),
                    call_id: String::new(),
                    network: String::new(),
                    session,
                    end: End::Open,
                    setup: false,
                    channel: String::new(),
                    channel_hz: None,
                    heard: false,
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
        c.active = true;
        if c.slot.is_empty() {
            c.slot = slot;
        }
        if c.call_id.is_empty() {
            c.call_id = call_id.to_owned();
        }
        if c.network.is_empty() {
            c.network = network.to_owned();
        }
        c.setup |= setup;
        c.heard |= !grant;
        if grant && let Some(ch) = get(d, "channel").filter(|v| known(v)) {
            c.channel = ch.to_owned();
            c.channel_hz = get(d, "freq_hz").and_then(|v| v.parse::<f64>().ok()).filter(|f| f.is_finite() && *f > 0.0);
        }
        if d.time > c.last {
            c.last = d.time;
        }
        if known(from_v) {
            c.from = from_v.to_owned();
        }
        if known(to_v) {
            c.to = to_v.to_owned();
            let kind = get(d, "kind").or(get(d, "call_type")).unwrap_or("");
            c.group = get(d, "group")
                .and_then(flag)
                .unwrap_or_else(|| to.is_some_and(|t| GROUP_KEYS.contains(&t.0)) || kind.starts_with("group") || kind == "all call");
        }
        c.encrypted |= yes("encrypted");
        c.emergency |= yes("emergency");
        if let Some(e) = get(d, "errors_pct").and_then(|v| v.parse::<f64>().ok()).filter(|v| v.is_finite()) {
            c.errors_pct = Some(e);
        }
        c.details = d.fields.iter().filter(|f| !FROM_KEYS.contains(&f.0.as_str()) && !TO_KEYS.contains(&f.0.as_str())).cloned().collect();
        if released {
            c.active = false;
            c.end = End::Released(d.time);
            c.duration_s = c.last.duration_since(c.start).ok().map(|t| t.as_secs_f64());
        }
        if ended.is_some() {
            c.active = false;
            c.end = End::Done;
            c.duration_s = dur;
            // the receiver's length counts back from the end event
            if let Some(dur) = c.duration_s.filter(|_| c.events == 1)
                && let Some(t) = d.time.checked_sub(Duration::from_secs_f64(dur.min(86_400.0)))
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
        let tokens: Vec<String> = self.search.split_whitespace().map(str::to_lowercase).collect();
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
            Sort::ActiveNewest => v.sort_by(|a, b| b.active.cmp(&a.active).then(b.start.cmp(&a.start))),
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
            if t.contains([',', '"', '\n', '\r']) { format!("\"{}\"", t.replace('"', "\"\"")) } else { t.to_owned() }
        }
        let mut out = String::from("start_utc,mode,name,from,to,length_s,events,state,errors_pct,keep,note,tags\n");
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
