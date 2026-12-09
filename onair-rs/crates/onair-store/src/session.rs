// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Sessions: one listening run of the engine, from a start (or a change of
//! mode) to a stop (or the end of a file). Each decode in the history
//! carries the id of its session.
//!
//! File: `sessions.jsonl`, one whole session per line. A later line of the
//! same id replaces the earlier one (an update carries the whole session, so
//! a lost line is healed by the next), and `{"id":..,"deleted":true}` removes
//! it. The file is written again (compacted) when it has many more lines than
//! sessions. A session that was still open when the program stopped is
//! closed at the next open and marked `orphan`.

use crate::util;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::io::Write;
use std::path::{Path, PathBuf};

/// One listening run.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct Session {
    pub id: u64,
    /// Start and end, UTC milliseconds; end 0 = still running.
    pub start: i64,
    #[serde(default)]
    pub end: i64,
    pub mode: String,
    /// The frequency at the start (centre + offset), Hz.
    #[serde(default)]
    pub hz: f64,
    #[serde(default)]
    pub decodes: u64,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub note: String,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub starred: bool,
    /// Closed at open time because the program stopped while it ran.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub orphan: bool,
    /// Last decode time (for an orphan's end), UTC milliseconds.
    #[serde(default)]
    pub last: i64,
}

impl Session {
    pub fn active(&self) -> bool {
        self.end == 0
    }
    /// Length in milliseconds (up to `now` when still running).
    pub fn duration_ms(&self, now: i64) -> i64 {
        let end = if self.end == 0 { now } else { self.end };
        (end - self.start).max(0)
    }
}

#[derive(Deserialize)]
struct Line {
    #[serde(default)]
    deleted: bool,
    #[serde(flatten)]
    s: Session,
}

/// The sessions file and its contents.
pub struct SessionBook {
    path: PathBuf,
    map: BTreeMap<u64, Session>,
    lines: usize,
    /// Lines that did not parse at load.
    pub damaged: usize,
}

impl SessionBook {
    /// Load `path` (a missing file is an empty book). Open sessions are
    /// closed as orphans.
    pub fn open(path: &Path) -> SessionBook {
        let mut b = SessionBook {
            path: path.to_owned(),
            map: BTreeMap::new(),
            lines: 0,
            damaged: 0,
        };
        if let Ok(text) = std::fs::read(path) {
            for line in text.split(|c| *c == b'\n') {
                if line.iter().all(u8::is_ascii_whitespace) {
                    continue;
                }
                b.lines += 1;
                match serde_json::from_slice::<Line>(line) {
                    Ok(l) if l.deleted => {
                        b.map.remove(&l.s.id);
                    }
                    Ok(l) if l.s.id != 0 => {
                        b.map.insert(l.s.id, l.s);
                    }
                    _ => b.damaged += 1,
                }
            }
        }
        let open: Vec<u64> = b
            .map
            .values()
            .filter(|s| s.active())
            .map(|s| s.id)
            .collect();
        for id in open {
            if let Some(s) = b.map.get_mut(&id) {
                s.end = s.last.max(s.start);
                s.orphan = true;
            }
        }
        if b.damaged > 0 || b.lines > b.map.len() * 2 + 64 || b.map.values().any(|s| s.orphan) {
            let _ = b.compact();
        }
        b
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    /// The sessions, oldest first.
    pub fn all(&self) -> impl Iterator<Item = &Session> {
        self.map.values()
    }

    pub fn len(&self) -> usize {
        self.map.len()
    }

    pub fn is_empty(&self) -> bool {
        self.map.is_empty()
    }

    pub fn get(&self, id: u64) -> Option<&Session> {
        self.map.get(&id)
    }

    /// The highest id in the book (0 when empty).
    pub fn max_id(&self) -> u64 {
        self.map.keys().next_back().copied().unwrap_or(0)
    }

    fn append_line(&mut self, line: &[u8]) -> std::io::Result<()> {
        if let Some(d) = self.path.parent() {
            std::fs::create_dir_all(d)?;
        }
        let mut f = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(&self.path)?;
        let mut buf = line.to_vec();
        buf.push(b'\n');
        f.write_all(&buf)?;
        self.lines += 1;
        if self.lines > self.map.len() * 2 + 64 {
            self.compact()?;
        }
        Ok(())
    }

    /// Add or replace a session (the whole record).
    pub fn put(&mut self, s: Session) -> std::io::Result<()> {
        let line = serde_json::to_vec(&s).map_err(std::io::Error::other)?;
        self.map.insert(s.id, s);
        self.append_line(&line)
    }

    /// Replace a session in memory only (a later [`SessionBook::put`] or
    /// [`SessionBook::compact`] writes it).
    pub fn set_in_memory(&mut self, s: Session) {
        self.map.insert(s.id, s);
    }

    /// Change the note and the star. False when the id is unknown.
    pub fn edit(&mut self, id: u64, note: Option<String>, starred: Option<bool>) -> bool {
        let Some(s) = self.map.get(&id) else {
            return false;
        };
        let mut s = s.clone();
        if let Some(n) = note {
            s.note = n;
        }
        if let Some(st) = starred {
            s.starred = st;
        }
        self.put(s).is_ok()
    }

    /// Remove a session. False when the id is unknown.
    pub fn delete(&mut self, id: u64) -> bool {
        if self.map.remove(&id).is_none() {
            return false;
        }
        let _ = self.append_line(format!("{{\"id\":{id},\"deleted\":true}}").as_bytes());
        true
    }

    /// The ids of the sessions that ended before `before_ms` and are not
    /// starred (the retention removes them with their decodes).
    pub fn expired(&self, before_ms: i64) -> Vec<u64> {
        self.map
            .values()
            .filter(|s| !s.active() && !s.starred && s.end < before_ms)
            .map(|s| s.id)
            .collect()
    }

    /// Write the file again with one line per session.
    pub fn compact(&mut self) -> std::io::Result<()> {
        let mut out = Vec::new();
        for s in self.map.values() {
            out.extend(serde_json::to_vec(s).map_err(std::io::Error::other)?);
            out.push(b'\n');
        }
        util::write_atomic(&self.path, &out)?;
        self.lines = self.map.len();
        Ok(())
    }

    /// Remove every session.
    pub fn clear(&mut self) -> std::io::Result<()> {
        self.map.clear();
        self.compact()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::TempDir;

    #[test]
    fn put_edit_delete_reload() {
        let d = TempDir::new("sess");
        let p = d.path().join("sessions.jsonl");
        let mut b = SessionBook::open(&p);
        assert!(b.is_empty());
        for id in 1..=3 {
            b.put(Session {
                id,
                start: 1000 * id as i64,
                end: 0,
                mode: "ais".into(),
                hz: 162e6,
                ..Default::default()
            })
            .unwrap();
        }
        let mut s = b.get(1).unwrap().clone();
        s.end = 5000;
        s.decodes = 9;
        b.put(s).unwrap();
        assert!(b.edit(2, Some("good".into()), Some(true)));
        assert!(b.delete(3));
        assert!(!b.delete(3));
        // a damaged line
        std::fs::OpenOptions::new()
            .append(true)
            .open(&p)
            .unwrap()
            .write_all(b"{bad\n")
            .unwrap();
        let b = SessionBook::open(&p);
        assert_eq!(b.len(), 2);
        assert_eq!(b.damaged, 1);
        assert_eq!(b.get(1).unwrap().decodes, 9);
        assert!(!b.get(1).unwrap().orphan);
        let two = b.get(2).unwrap();
        assert_eq!(two.note, "good");
        assert!(two.starred && two.orphan && two.end == 2000);
        assert_eq!(b.expired(10_000), vec![1]);
        // compacted: one line per session
        let text = std::fs::read_to_string(&p).unwrap();
        assert_eq!(text.lines().count(), 2);
    }

    #[test]
    fn many_updates_compact() {
        let d = TempDir::new("sess2");
        let p = d.path().join("s.jsonl");
        let mut b = SessionBook::open(&p);
        let mut s = Session {
            id: 1,
            start: 1,
            mode: "fm".into(),
            ..Default::default()
        };
        for k in 0..500 {
            s.decodes = k;
            b.put(s.clone()).unwrap();
        }
        let lines = std::fs::read_to_string(&p).unwrap().lines().count();
        assert!(lines < 100, "{lines}");
        assert_eq!(SessionBook::open(&p).get(1).unwrap().decodes, 499);
    }
}
