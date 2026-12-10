// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Pooled results: the decoded messages and the ADS-B / AIS tracks of all
//! nodes in one view, and the memory sync between the user's own nodes.

use super::{add_node, printable, sane_time, valid_kind};
use std::collections::{BTreeMap, HashMap, VecDeque};

/// A decoded message of a node.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Msg {
    /// adsb, ais, acars, aprs, pager, ... (1..16 of a-z 0-9 _ -).
    pub kind: String,
    /// The decoded content, at most 512 bytes.
    pub text: String,
    pub node_id: String,
    /// When it was received (the sender's clock, checked against ours).
    pub time_ms: i64,
}

/// A message with every node that heard it (the first one first, at most 16).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MergedRow {
    pub kind: String,
    pub text: String,
    pub time_ms: i64,
    pub nodes: Vec<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MergeResult {
    New,
    Duplicate,
    Rejected,
}

/// Same kind and same content (case and spacing ignored) within the window is
/// one row with several node tags.
#[derive(Debug, Clone)]
pub struct MessageMerger {
    window: i64,
    max: usize,
    rows: VecDeque<MergedRow>,
    /// Sequence number of `rows[0]`.
    base: u64,
    /// kind + normalised text -> sequence of its newest row.
    latest: HashMap<String, u64>,
}

impl Default for MessageMerger {
    fn default() -> Self {
        MessageMerger::new(2000, 5000)
    }
}

impl MessageMerger {
    pub fn new(window_ms: i64, max_rows: usize) -> MessageMerger {
        MessageMerger {
            window: window_ms,
            max: max_rows.max(1),
            rows: VecDeque::new(),
            base: 0,
            latest: HashMap::new(),
        }
    }

    /// Lower case, runs of white space become one space, none at the ends.
    pub fn normalise(t: &str) -> String {
        let mut o = String::with_capacity(t.len());
        let mut sp = false;
        for c in t.chars() {
            if matches!(c, ' ' | '\t' | '\r' | '\n') {
                sp = !o.is_empty();
                continue;
            }
            if sp {
                o.push(' ');
                sp = false;
            }
            o.push(c.to_ascii_lowercase());
        }
        o
    }

    pub fn add(&mut self, m: &Msg, now: i64) -> MergeResult {
        if !valid_kind(&m.kind)
            || m.text.is_empty()
            || m.text.len() > 512
            || !printable(&m.node_id, 32, false)
            || !sane_time(m.time_ms, now)
            || m.text.contains('\0')
        {
            return MergeResult::Rejected;
        }
        let norm = Self::normalise(&m.text);
        if norm.is_empty() {
            return MergeResult::Rejected;
        }
        let key = format!("{}\x1f{norm}", m.kind);
        if let Some(seq) = self.latest.get(&key)
            && *seq >= self.base
            && let Some(r) = self.rows.get_mut((*seq - self.base) as usize)
            && (m.time_ms - r.time_ms).abs() <= self.window
        {
            add_node(&mut r.nodes, &m.node_id);
            return MergeResult::Duplicate;
        }
        self.rows.push_back(MergedRow {
            kind: m.kind.clone(),
            text: m.text.clone(),
            time_ms: m.time_ms,
            nodes: vec![m.node_id.clone()],
        });
        self.latest
            .insert(key, self.base + self.rows.len() as u64 - 1);
        while self.rows.len() > self.max {
            self.rows.pop_front();
            self.base += 1;
        }
        if self.latest.len() > 2 * self.max + 16 {
            let base = self.base;
            self.latest.retain(|_, s| *s >= base);
        }
        MergeResult::New
    }

    pub fn rows(&self) -> &VecDeque<MergedRow> {
        &self.rows
    }
}

/// One aircraft or vessel of the combined map.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Track {
    /// adsb / ais.
    pub kind: String,
    /// ICAO address or MMSI.
    pub id: String,
    /// The node that heard it last.
    pub node_id: String,
    pub lat: f64,
    pub lon: f64,
    pub time_ms: i64,
    pub nodes: Vec<String>,
}

/// The combined ADS-B / AIS tracks: the newest report of an id wins.
#[derive(Debug, Clone)]
pub struct TrackBoard {
    max: usize,
    keep: i64,
    t: BTreeMap<String, Track>,
}

impl Default for TrackBoard {
    fn default() -> Self {
        TrackBoard::new(4000, 120_000)
    }
}

impl TrackBoard {
    pub fn new(max_tracks: usize, keep_ms: i64) -> TrackBoard {
        TrackBoard {
            max: max_tracks,
            keep: keep_ms,
            t: BTreeMap::new(),
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn update(
        &mut self,
        kind: &str,
        id: &str,
        lat: f64,
        lon: f64,
        node_id: &str,
        t: i64,
        now: i64,
    ) -> bool {
        if !valid_kind(kind)
            || id.is_empty()
            || id.len() > 16
            || !printable(node_id, 32, false)
            || !sane_time(t, now)
        {
            return false;
        }
        if !id.bytes().all(|c| c.is_ascii_alphanumeric()) {
            return false;
        }
        if !lat.is_finite()
            || !lon.is_finite()
            || !(-90.0..=90.0).contains(&lat)
            || !(-180.0..=180.0).contains(&lon)
            || (lat == 0.0 && lon == 0.0)
        {
            return false;
        }
        let key = format!("{kind}:{id}");
        match self.t.get_mut(&key) {
            None => {
                if self.t.len() >= self.max {
                    return false;
                }
                let tr = Track {
                    kind: kind.into(),
                    id: id.into(),
                    node_id: node_id.into(),
                    lat,
                    lon,
                    time_ms: t,
                    nodes: vec![node_id.into()],
                };
                self.t.insert(key, tr);
            }
            Some(tr) => {
                add_node(&mut tr.nodes, node_id);
                if t > tr.time_ms {
                    tr.lat = lat;
                    tr.lon = lon;
                    tr.time_ms = t;
                    tr.node_id = node_id.into();
                }
            }
        }
        true
    }

    pub fn expire(&mut self, now: i64) {
        let keep = self.keep;
        self.t.retain(|_, tr| now - tr.time_ms <= keep);
    }

    pub fn list(&self) -> Vec<Track> {
        self.t.values().cloned().collect()
    }

    pub fn len(&self) -> usize {
        self.t.len()
    }

    pub fn is_empty(&self) -> bool {
        self.t.is_empty()
    }
}

/// A memory (a stored frequency) as the nodes exchange it.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Mem {
    /// Stable id (at most 48 of a-z A-Z 0-9 _ - .).
    pub key: String,
    /// At most 64 printable characters.
    pub name: String,
    /// At most 32.
    pub mode: String,
    pub freq_hz: f64,
    /// At most 200.
    pub note: String,
    pub modified_ms: i64,
    /// A tombstone.
    pub deleted: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MemMergeStats {
    pub added: usize,
    pub updated: usize,
    pub removed: usize,
    pub kept: usize,
    pub rejected: usize,
}

pub fn mem_valid(m: &Mem) -> bool {
    !m.key.is_empty()
        && m.key.len() <= 48
        && m.key
            .bytes()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, b'_' | b'-' | b'.'))
        && printable(&m.name, 64, true)
        && printable(&m.mode, 32, true)
        && printable(&m.note, 200, true)
        && m.freq_hz.is_finite()
        && (0.0..=1e12).contains(&m.freq_hz)
        && m.modified_ms >= 0
}

/// Last write wins per key. Remote entries that are not valid are dropped and
/// counted. `local` is changed in place and holds at most 10000 entries.
pub fn merge_memories(local: &mut Vec<Mem>, remote: &[Mem]) -> MemMergeStats {
    let mut st = MemMergeStats::default();
    let mut idx: HashMap<String, usize> = local
        .iter()
        .enumerate()
        .map(|(i, m)| (m.key.clone(), i))
        .collect();
    for r in remote {
        if !mem_valid(r) {
            st.rejected += 1;
            continue;
        }
        match idx.get(&r.key) {
            None => {
                if local.len() >= 10_000 {
                    st.rejected += 1;
                    continue;
                }
                idx.insert(r.key.clone(), local.len());
                local.push(r.clone());
                st.added += 1;
            }
            Some(&i) if r.modified_ms > local[i].modified_ms => {
                let was_live = !local[i].deleted;
                local[i] = r.clone();
                if r.deleted && was_live {
                    st.removed += 1;
                } else {
                    st.updated += 1;
                }
            }
            Some(_) => st.kept += 1,
        }
    }
    st
}
