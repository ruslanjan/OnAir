// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Transcripts (port of the C++ `transcribe/transcript`): what was said on
//! a voice channel, as text. Data and rules only (no radio, no UI, no speech
//! engine): the entry, a store that is searched and filtered, the exports
//! (TXT, SRT, JSON, CSV) and a file (one JSON object for each line) with a
//! retention limit. The file has the same format as the C++ file.

use std::collections::VecDeque;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::Mutex;

mod export;
#[cfg(test)]
mod tests;

pub use export::{
    transcript_from_json, transcript_to_json, transcripts_csv, transcripts_json, transcripts_srt,
    transcripts_txt,
};

/// One transcribed transmission.
#[derive(Debug, Clone, PartialEq)]
pub struct TranscriptEntry {
    /// Assigned by the store.
    pub id: u64,
    /// Unix seconds when the transmission started.
    pub wall: i64,
    /// The same in milliseconds (not in the file; 0 for loaded entries).
    pub start_ms: i64,
    /// 0 when not known.
    pub freq_hz: f64,
    /// "airband", "marine", "audio" (the sound of any other mode).
    pub mode: String,
    /// "118.700 Tower".
    pub channel: String,
    pub dur_sec: f64,
    /// As spoken.
    pub text: String,
    /// Language of `text` ("de"), "" when not known.
    pub lang: String,
    /// English translation of `text`, "" when none.
    pub translation: String,
    /// 0..1, mean probability of the words.
    pub confidence: f32,
    /// False when the speech engine gives no confidence.
    pub confidence_available: bool,
    /// Transmission counter on this channel since the start.
    pub turn: u32,
    /// A guess from the wording: "ATC", "Aircraft" or "".
    pub speaker: String,
    /// Flight id spoken in it, normalised ("DLH123"), "" when none.
    pub callsign: String,
    /// Registration spoken in it, normalised ("N123AB"), "" when none.
    pub reg: String,
    /// The aircraft on the screen it was matched to, "" when none.
    pub aircraft: String,
}

impl Default for TranscriptEntry {
    fn default() -> Self {
        TranscriptEntry {
            id: 0,
            wall: 0,
            start_ms: 0,
            freq_hz: 0.0,
            mode: String::new(),
            channel: String::new(),
            dur_sec: 0.0,
            text: String::new(),
            lang: String::new(),
            translation: String::new(),
            confidence: 0.0,
            confidence_available: true,
            turn: 0,
            speaker: String::new(),
            callsign: String::new(),
            reg: String::new(),
            aircraft: String::new(),
        }
    }
}

/// What `find` looks for. Empty and zero fields match everything.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TranscriptFilter {
    /// Every word must be in the text, translation, channel, callsign,
    /// registration or aircraft (case ignored).
    pub query: String,
    /// Within 5 kHz.
    pub freq_hz: f64,
    /// Callsign, registration or ICAO address.
    pub aircraft: String,
    /// Found in the channel name or the text.
    pub airport: String,
    pub mode: String,
    /// Unix seconds, 0 = open.
    pub from: i64,
    pub to: i64,
}

/// Upper case letters and digits only.
pub fn norm_reg(reg: &str) -> String {
    reg.chars()
        .filter(char::is_ascii_alphanumeric)
        .map(|c| c.to_ascii_uppercase())
        .collect()
}

/// As [`norm_reg`], and the zeros in front of the flight number go
/// ("DLH0123" gives "DLH123").
pub fn norm_flight(flight: &str) -> String {
    let o = norm_reg(flight);
    let b = o.as_bytes();
    let p = b.iter().take_while(|c| c.is_ascii_alphabetic()).count();
    let mut q = p;
    while q + 1 < b.len() && b[q] == b'0' {
        q += 1;
    }
    format!("{}{}", &o[..p], &o[q..])
}

struct Inner {
    /// Oldest first.
    v: VecDeque<TranscriptEntry>,
    max: usize,
    days: i64,
    next_id: u64,
    ver: u64,
    path: Option<PathBuf>,
}

/// The list of transcripts, in memory and (when a file is attached) in a
/// file. All methods may be called from every thread.
pub struct TranscriptStore {
    m: Mutex<Inner>,
}

impl Default for TranscriptStore {
    fn default() -> Self {
        TranscriptStore {
            m: Mutex::new(Inner {
                v: VecDeque::new(),
                max: 20000,
                days: 7,
                next_id: 1,
                ver: 0,
                path: None,
            }),
        }
    }
}

fn now_wall() -> i64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs() as i64)
}

impl Inner {
    fn rewrite(&self) {
        let Some(path) = &self.path else { return };
        let tmp = path.with_extension("jsonl.tmp");
        let done = std::fs::File::create(&tmp).and_then(|f| {
            let mut w = std::io::BufWriter::new(f);
            for e in &self.v {
                writeln!(w, "{}", transcript_to_json(e))?;
            }
            w.flush()
        });
        if done.is_err() || std::fs::rename(&tmp, path).is_err() {
            let _ = std::fs::remove_file(&tmp);
        }
    }
}

impl TranscriptStore {
    pub fn new() -> TranscriptStore {
        TranscriptStore::default()
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, Inner> {
        self.m.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// `retention_days` 0 or less: no limit of age.
    pub fn set_limits(&self, max_entries: usize, retention_days: i64) {
        let mut g = self.lock();
        g.max = max_entries.max(10);
        g.days = retention_days;
    }

    /// Assigns the id; appends to the file when one is attached.
    pub fn add(&self, mut e: TranscriptEntry) -> u64 {
        let mut g = self.lock();
        e.id = g.next_id;
        g.next_id += 1;
        g.ver += 1;
        if let Some(p) = &g.path
            && let Ok(mut f) = std::fs::OpenOptions::new()
                .append(true)
                .create(true)
                .open(p)
        {
            let _ = writeln!(f, "{}", transcript_to_json(&e));
        }
        let id = e.id;
        g.v.push_back(e);
        // trimmed in steps, so the file is not written again for every entry
        if g.v.len() > g.max + g.max / 10 {
            while g.v.len() > g.max {
                g.v.pop_front();
            }
            g.rewrite();
        }
        id
    }

    /// Newest first. `limit` 0: all.
    pub fn find(&self, f: &TranscriptFilter, limit: usize) -> Vec<TranscriptEntry> {
        let g = self.lock();
        let it = g.v.iter().rev().filter(|e| Self::matches(e, f)).cloned();
        if limit > 0 {
            it.take(limit).collect()
        } else {
            it.collect()
        }
    }

    /// Entries linked to an aircraft by the flight id or the registration
    /// spoken in them, newest first.
    pub fn for_aircraft(&self, callsign: &str, reg: &str, limit: usize) -> Vec<TranscriptEntry> {
        let (cs, rg) = (norm_flight(callsign), norm_reg(reg));
        if cs.is_empty() && rg.is_empty() {
            return Vec::new();
        }
        let g = self.lock();
        let it =
            g.v.iter()
                .rev()
                .filter(|e| (!cs.is_empty() && e.callsign == cs) || (!rg.is_empty() && e.reg == rg))
                .cloned();
        if limit > 0 {
            it.take(limit).collect()
        } else {
            it.collect()
        }
    }

    pub fn len(&self) -> usize {
        self.lock().v.len()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Grows with every change (for a screen that keeps a copy of the list).
    pub fn version(&self) -> u64 {
        self.lock().ver
    }

    pub fn clear(&self) {
        let mut g = self.lock();
        g.v.clear();
        g.ver += 1;
        g.rewrite();
    }

    /// Applies the retention and the size limit; writes the file again when
    /// something went.
    pub fn prune(&self, now: i64) {
        let mut g = self.lock();
        let before = g.v.len();
        if g.days > 0 {
            let oldest = now - g.days * 86400;
            while g.v.front().is_some_and(|e| e.wall < oldest) {
                g.v.pop_front();
            }
        }
        while g.v.len() > g.max {
            g.v.pop_front();
        }
        if g.v.len() != before {
            g.ver += 1;
            g.rewrite();
        }
    }

    /// Loads what the file holds (entries older than the retention are
    /// skipped), then every `add` is appended. Err: the file is not writable.
    pub fn attach_file(&self, path: &Path) -> Result<(), String> {
        let mut g = self.lock();
        g.path = None;
        if let Some(d) = path.parent() {
            let _ = std::fs::create_dir_all(d);
        }
        let mut dropped = false;
        if let Ok(text) = std::fs::read(path) {
            let oldest = now_wall() - g.days * 86400;
            for line in String::from_utf8_lossy(&text).lines() {
                if line.is_empty() {
                    continue;
                }
                match transcript_from_json(line) {
                    Some(e) if g.days > 0 && e.wall < oldest => dropped = true,
                    Some(mut e) => {
                        e.id = g.next_id;
                        g.next_id += 1;
                        g.v.push_back(e);
                    }
                    None => dropped = true,
                }
            }
            while g.v.len() > g.max {
                g.v.pop_front();
                dropped = true;
            }
        }
        std::fs::OpenOptions::new()
            .append(true)
            .create(true)
            .open(path)
            .map_err(|e| format!("cannot write {}: {e}", path.display()))?;
        g.path = Some(path.to_owned());
        g.ver += 1;
        if dropped {
            g.rewrite();
        }
        Ok(())
    }

    pub fn detach_file(&self) {
        self.lock().path = None;
    }

    pub fn matches(e: &TranscriptEntry, f: &TranscriptFilter) -> bool {
        if (f.from != 0 && e.wall < f.from) || (f.to != 0 && e.wall > f.to) {
            return false;
        }
        if !f.mode.is_empty() && e.mode != f.mode {
            return false;
        }
        if f.freq_hz > 0.0 && (e.freq_hz - f.freq_hz).abs() > 5000.0 {
            return false;
        }
        if !f.aircraft.is_empty() {
            let (a, r) = (norm_flight(&f.aircraft), norm_reg(&f.aircraft));
            let hit = (!e.callsign.is_empty() && e.callsign == a)
                || (!e.reg.is_empty() && e.reg == r)
                || (!e.aircraft.is_empty()
                    && (norm_flight(&e.aircraft) == a || norm_reg(&e.aircraft) == r));
            if !hit {
                return false;
            }
        }
        if !f.airport.is_empty() {
            let ap = f.airport.to_lowercase();
            if !e.channel.to_lowercase().contains(&ap) && !e.text.to_lowercase().contains(&ap) {
                return false;
            }
        }
        f.query.is_empty() || words_match(&all_fields(e), &f.query)
    }
}

/// The text of every field that a search reads.
pub fn all_fields(e: &TranscriptEntry) -> String {
    format!(
        "{} {} {} {} {} {}",
        e.text, e.translation, e.channel, e.callsign, e.reg, e.aircraft
    )
}

/// True when every word of `query` is in `hay` (case ignored).
pub fn words_match(hay: &str, query: &str) -> bool {
    let hay = hay.to_lowercase();
    query
        .split_whitespace()
        .all(|w| hay.contains(&w.to_lowercase()))
}
