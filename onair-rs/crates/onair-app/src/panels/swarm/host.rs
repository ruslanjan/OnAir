// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! This node as paired peers see it. The network threads never touch the
//! engine: a control goes into a queue that the panel runs in its next
//! frame, and the answers come from values that the panel keeps up to date.

use onair_core::{Decode, ModeId};
use onair_remote::swarm::{Announce, Mem, SeqMsg, SwarmHost, TrackRow, encode_announce, mem_valid};
use onair_store::memory::{Memory, MemoryBank};
use std::collections::{HashMap, VecDeque};
use std::path::PathBuf;
use std::sync::{Mutex, MutexGuard};
use std::time::{SystemTime, UNIX_EPOCH};

/// Most controls that wait for the panel.
const MAX_QUEUE: usize = 32;
/// Most own messages kept for the peers.
const MAX_MSGS: usize = 2000;
/// Most own tracks kept; a track is dropped 2 minutes after its last report.
const MAX_TRACKS: usize = 2000;
const TRACK_KEEP_MS: i64 = 120_000;

/// A control that a paired peer asked for.
#[derive(Debug, Clone, PartialEq)]
pub(super) enum Ctl {
    Start,
    Stop,
    Frequency(f64),
    Mode(ModeId),
    Gain(f32),
    Rate(f64),
}

#[derive(Default)]
pub(super) struct HostState {
    pub announce: Announce,
    pub status: String,
    pub running: bool,
    pub controls: Vec<Ctl>,
    msgs: VecDeque<SeqMsg>,
    seq: u64,
    tracks: HashMap<String, TrackRow>,
    /// Memories from a peer that this node does not have (the panel adds them).
    pub new_mems: Vec<Mem>,
}

pub(super) struct AppHost {
    st: Mutex<HostState>,
    /// The data folder (the memories file is read from it).
    root: PathBuf,
}

pub(super) fn unix_ms() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as i64)
        .unwrap_or(0)
}

/// The kind of a message from the name of its mode: "ADS-B" -> "ads-b".
pub(super) fn kind_of(mode_name: &str) -> String {
    let mut k = String::new();
    for c in mode_name.chars() {
        if k.len() >= 16 {
            break;
        }
        match c {
            'A'..='Z' => k.push(c.to_ascii_lowercase()),
            'a'..='z' | '0'..='9' | '-' | '_' => k.push(c),
            ' ' | '/' | '.' => k.push('-'),
            _ => {}
        }
    }
    if k.is_empty() { "other".into() } else { k }
}

/// The stable key of a memory: its frequency and its mode.
pub(super) fn mem_key(freq_hz: u64, mode: &str) -> String {
    let mut k = format!("m{freq_hz}_");
    k.extend(
        mode.chars()
            .filter(|c| c.is_ascii_alphanumeric())
            .take(44usize.saturating_sub(k.len())),
    );
    k
}

fn cut(s: &str, max: usize) -> String {
    let mut o = String::new();
    for c in s.chars() {
        if o.len() + c.len_utf8() > max {
            break;
        }
        o.push(if c.is_control() { ' ' } else { c });
    }
    o
}

fn to_mem(m: &Memory) -> Mem {
    Mem {
        key: mem_key(m.freq_hz, &m.mode),
        name: cut(&m.name, 64),
        mode: cut(&m.mode, 32),
        freq_hz: m.freq_hz as f64,
        note: cut(&m.notes, 200),
        modified_ms: m.created.max(m.last_used).max(0) * 1000,
        deleted: false,
    }
}

impl AppHost {
    pub(super) fn new(root: PathBuf) -> AppHost {
        AppHost {
            st: Mutex::new(HostState {
                status: "not ready".into(),
                ..Default::default()
            }),
            root,
        }
    }

    pub(super) fn state(&self) -> MutexGuard<'_, HostState> {
        self.st.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn queue(&self, c: Ctl) -> Result<(), String> {
        let mut g = self.state();
        if g.controls.len() >= MAX_QUEUE {
            return Err("too many requests waiting".into());
        }
        g.controls.push(c);
        Ok(())
    }

    /// Keep the new decodes of this node for the peers.
    pub(super) fn add_decodes(&self, decodes: &[Decode]) {
        if decodes.is_empty() {
            return;
        }
        let mut g = self.state();
        for d in decodes {
            let time_ms = d
                .time
                .duration_since(UNIX_EPOCH)
                .map(|t| t.as_millis() as i64)
                .unwrap_or(0);
            let text = cut(&d.summary, 500);
            if !text.trim().is_empty() {
                g.seq += 1;
                let m = onair_remote::swarm::Msg {
                    kind: kind_of(onair_modes::registry::name(d.mode)),
                    text,
                    node_id: String::new(),
                    time_ms,
                };
                let seq = g.seq;
                g.msgs.push_back(SeqMsg { seq, m });
                if g.msgs.len() > MAX_MSGS {
                    g.msgs.pop_front();
                }
            }
            let Some((lat, lon)) = d.position else {
                continue;
            };
            let field = |k: &str| d.fields.iter().find(|f| f.0 == k).map(|f| f.1.as_str());
            let (kind, id) = match (field("icao"), field("mmsi")) {
                (Some(i), _) => ("adsb", i),
                (_, Some(i)) => ("ais", i),
                _ => continue,
            };
            let id: String = id
                .chars()
                .filter(|c| c.is_ascii_alphanumeric())
                .take(16)
                .collect();
            let key = format!("{kind}:{id}");
            if !id.is_empty() && (g.tracks.len() < MAX_TRACKS || g.tracks.contains_key(&key)) {
                g.tracks.insert(
                    key,
                    TrackRow {
                        kind: kind.into(),
                        id,
                        lat,
                        lon,
                        time_ms,
                    },
                );
            }
        }
        let now = unix_ms();
        g.tracks.retain(|_, t| now - t.time_ms <= TRACK_KEEP_MS);
    }

    fn bank(&self) -> MemoryBank {
        let mut b = MemoryBank::default();
        let _ = b.load(&self.root.join("memories.json"));
        b
    }
}

impl SwarmHost for AppHost {
    fn node_info(&self) -> String {
        encode_announce(&self.state().announce)["OASWARM1\n".len()..].to_string()
    }

    fn status(&self) -> String {
        self.state().status.clone()
    }

    fn start(&self) -> Result<(), String> {
        if self.state().running {
            return Err("already running".into());
        }
        self.queue(Ctl::Start)
    }

    fn stop(&self) -> Result<(), String> {
        self.queue(Ctl::Stop)
    }

    fn set_frequency_hz(&self, hz: f64) -> Result<(), String> {
        self.queue(Ctl::Frequency(hz))
    }

    fn set_mode(&self, name: &str) -> Result<(), String> {
        let found = onair_modes::registry::all().iter().find(|d| {
            d.info.name.eq_ignore_ascii_case(name) || d.info.id.0.eq_ignore_ascii_case(name)
        });
        match found {
            Some(d) => self.queue(Ctl::Mode(d.info.id)),
            None => Err("no such mode".into()),
        }
    }

    fn set_gain_db(&self, db: f64) -> Result<(), String> {
        self.queue(Ctl::Gain(db as f32))
    }

    fn set_sample_rate_hz(&self, hz: f64) -> Result<(), String> {
        if hz < 1000.0 {
            return Err("need a rate of 1000 Hz or more".into());
        }
        self.queue(Ctl::Rate(hz))
    }

    fn messages_since(&self, since: u64, max: usize) -> Vec<SeqMsg> {
        self.state()
            .msgs
            .iter()
            .filter(|m| m.seq > since)
            .take(max)
            .cloned()
            .collect()
    }

    fn latest_seq(&self) -> u64 {
        self.state().seq
    }

    fn tracks(&self) -> Vec<TrackRow> {
        self.state().tracks.values().cloned().collect()
    }

    fn memories(&self) -> Vec<Mem> {
        self.bank()
            .all()
            .iter()
            .map(to_mem)
            .filter(mem_valid)
            .collect()
    }

    /// New memories go to the Memories panel through the panel's next frame.
    /// A memory that this node has already is not changed, and a deletion is
    /// not applied.
    fn apply_memories(&self, m: &[Mem]) -> usize {
        let bank = self.bank();
        let mut g = self.state();
        let mut changed = 0;
        for r in m {
            if r.deleted || r.freq_hz < 1.0 || !mem_valid(r) || g.new_mems.len() >= 1000 {
                continue;
            }
            let known = bank.find_duplicate(r.freq_hz as u64, &r.mode, 0).is_some()
                || g.new_mems.iter().any(|x| x.key == r.key);
            if !known {
                g.new_mems.push(r.clone());
                changed += 1;
            }
        }
        changed
    }
}
