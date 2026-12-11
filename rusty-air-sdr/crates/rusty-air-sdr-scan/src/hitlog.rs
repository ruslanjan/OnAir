// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The scan hit log (C++ `scan/hit_log.cpp`): one record per held hit. The
//! file is JSON lines, one hit per line, appended when a hit ends. When the
//! file would pass its size limit it is rotated (`hits.jsonl` ->
//! `hits.1.jsonl` -> ... up to `keep` old files). CSV is for export.
//!
//! The file is written on the caller's thread: use it from a worker thread
//! (the scanner panel uses [`HitWriter`]), never from the engine thread.

use crate::util::{csv_field, csv_split, iso_utc_ms};
use serde::{Deserialize, Serialize};
use std::io::Write;
use std::path::{Path, PathBuf};

/// One held hit.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct HitRecord {
    /// Unix milliseconds when the hit was proven (or opened).
    #[serde(rename = "time_ms")]
    pub at_ms: i64,
    pub freq_hz: f64,
    pub mode: String,
    /// One line: what was decoded or measured.
    pub proof: String,
    pub duration_ms: i64,
    /// Radio number (-1: unknown).
    pub radio: i32,
    /// Level above the floor, dB.
    pub level_db: f64,
    pub tags: Vec<String>,
    /// File name of the audio (empty: not recorded).
    pub recording: String,
}

/// The audio file name of a hit: `hit_20261130-101500_93.900MHz_fm.wav`.
pub fn hit_file_name(at_ms: i64, freq_hz: f64, mode: &str) -> String {
    let c = crate::util::civil_of_ms(at_ms);
    let mut m: String = mode
        .chars()
        .map(|ch| {
            if ch.is_ascii_alphanumeric() {
                ch.to_ascii_lowercase()
            } else {
                '-'
            }
        })
        .collect();
    if m.is_empty() {
        m = "unknown".into();
    }
    format!(
        "hit_{:04}{:02}{:02}-{:02}{:02}{:02}_{:.3}MHz_{m}.wav",
        c.y,
        c.mo,
        c.d,
        c.h,
        c.mi,
        c.s,
        freq_hz / 1e6
    )
}

pub fn to_json_line(h: &HitRecord) -> String {
    let mut h = h.clone();
    if !h.freq_hz.is_finite() {
        h.freq_hz = 0.0;
    }
    if !h.level_db.is_finite() {
        h.level_db = 0.0;
    }
    serde_json::to_string(&h).unwrap_or_default()
}

pub fn from_json_line(line: &str) -> Option<HitRecord> {
    serde_json::from_str(line.trim()).ok()
}

pub const CSV_HEADER: &str =
    "time_utc,time_ms,freq_hz,mode,proof,duration_ms,radio,level_db,tags,recording";

pub fn to_csv_row(h: &HitRecord) -> String {
    let proof = h.proof.replace(['\n', '\r'], " ");
    let tags: Vec<String> = h
        .tags
        .iter()
        .map(|t| t.replace([';', '\n', '\r'], " "))
        .collect();
    format!(
        "{},{},{},{},{},{},{},{},{},{}",
        iso_utc_ms(h.at_ms),
        h.at_ms,
        h.freq_hz,
        csv_field(&h.mode),
        csv_field(&proof),
        h.duration_ms,
        h.radio,
        h.level_db,
        csv_field(&tags.join(";")),
        csv_field(&h.recording)
    )
}

pub fn to_csv(hits: &[HitRecord]) -> String {
    let mut o = format!("{CSV_HEADER}\n");
    for h in hits {
        o += &to_csv_row(h);
        o.push('\n');
    }
    o
}

/// Read text that [`to_csv`] wrote. Rows that do not parse are left out.
pub fn from_csv(text: &str) -> Vec<HitRecord> {
    let mut out = Vec::new();
    for line in text.lines() {
        if line.starts_with("time_utc,") || line.trim().is_empty() {
            continue;
        }
        let c = csv_split(line);
        if c.len() < 10 {
            continue;
        }
        let (Ok(at_ms), Ok(freq_hz), Ok(duration_ms), Ok(radio), Ok(level_db)) = (
            c[1].parse(),
            c[2].parse(),
            c[5].parse(),
            c[6].parse(),
            c[7].parse(),
        ) else {
            continue;
        };
        out.push(HitRecord {
            at_ms,
            freq_hz,
            mode: c[3].clone(),
            proof: c[4].clone(),
            duration_ms,
            radio,
            level_db,
            tags: c[8]
                .split(';')
                .filter(|t| !t.is_empty())
                .map(str::to_owned)
                .collect(),
            recording: c[9].clone(),
        });
    }
    out
}

/// A hit that is being held: the duration is the time from start to finish.
#[derive(Debug, Clone, Default)]
pub struct OpenHit {
    rec: Option<HitRecord>,
}

impl OpenHit {
    pub fn is_open(&self) -> bool {
        self.rec.is_some()
    }
    pub fn start(&mut self, h: HitRecord) {
        let mut h = h;
        h.duration_ms = 0;
        self.rec = Some(h);
    }
    pub fn record_mut(&mut self) -> Option<&mut HitRecord> {
        self.rec.as_mut()
    }
    /// End the hit at `at_ms`; the duration is never negative.
    pub fn finish(&mut self, at_ms: i64) -> Option<HitRecord> {
        let mut h = self.rec.take()?;
        h.duration_ms = (at_ms - h.at_ms).max(0);
        Some(h)
    }
}

/// "hits.jsonl" with n = 2 -> "hits.2.jsonl".
pub fn rotated_name(path: &Path, n: u32) -> PathBuf {
    let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or("hits");
    let name = match path.extension().and_then(|e| e.to_str()) {
        Some(e) => format!("{stem}.{n}.{e}"),
        None => format!("{stem}.{n}"),
    };
    path.with_file_name(name)
}

/// A JSON lines file with rotation.
#[derive(Debug, Clone)]
pub struct HitLogFile {
    pub path: PathBuf,
    /// 0: no rotation.
    pub max_bytes: u64,
    pub keep: u32,
}

impl HitLogFile {
    pub fn new(path: impl Into<PathBuf>) -> HitLogFile {
        HitLogFile {
            path: path.into(),
            max_bytes: 5 * 1024 * 1024,
            keep: 3,
        }
    }

    /// Append one hit; rotate first when the line would pass `max_bytes`.
    pub fn append(&self, h: &HitRecord) -> std::io::Result<()> {
        let line = to_json_line(h) + "\n";
        if let Some(dir) = self.path.parent()
            && !dir.as_os_str().is_empty()
        {
            std::fs::create_dir_all(dir)?;
        }
        let size = std::fs::metadata(&self.path).map(|m| m.len()).unwrap_or(0);
        if self.max_bytes > 0 && size > 0 && size + line.len() as u64 > self.max_bytes {
            self.rotate()?;
        }
        let mut f = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(&self.path)?;
        f.write_all(line.as_bytes())
    }

    fn rotate(&self) -> std::io::Result<()> {
        if self.keep == 0 {
            return std::fs::remove_file(&self.path);
        }
        let _ = std::fs::remove_file(rotated_name(&self.path, self.keep));
        for n in (1..self.keep).rev() {
            let a = rotated_name(&self.path, n);
            if a.exists() {
                std::fs::rename(&a, rotated_name(&self.path, n + 1))?;
            }
        }
        std::fs::rename(&self.path, rotated_name(&self.path, 1))
    }

    /// The rotated files (oldest first), then the current one. Bad lines are
    /// skipped.
    pub fn read_all(&self) -> Vec<HitRecord> {
        let mut out = Vec::new();
        let mut files: Vec<PathBuf> = (1..=self.keep)
            .rev()
            .map(|n| rotated_name(&self.path, n))
            .collect();
        files.push(self.path.clone());
        for p in files {
            if let Ok(t) = std::fs::read_to_string(&p) {
                out.extend(t.lines().filter_map(from_json_line));
            }
        }
        out
    }
}

/// Writes hits on its own thread through a bounded queue (full: dropped and
/// counted).
pub struct HitWriter {
    tx: Option<crossbeam_channel::Sender<HitRecord>>,
    dropped: std::sync::Arc<std::sync::atomic::AtomicU64>,
    errors: std::sync::Arc<std::sync::Mutex<Option<String>>>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl HitWriter {
    pub fn spawn(file: HitLogFile) -> HitWriter {
        let (tx, rx) = crossbeam_channel::bounded::<HitRecord>(1024);
        let errors = std::sync::Arc::new(std::sync::Mutex::new(None));
        let e2 = errors.clone();
        let thread = std::thread::Builder::new()
            .name("rusty-air-sdr-scan-hits".into())
            .spawn(move || {
                for h in rx {
                    if let Err(e) = file.append(&h)
                        && let Ok(mut g) = e2.lock()
                    {
                        *g = Some(format!("{}: {e}", file.path.display()));
                    }
                }
            })
            .ok();
        HitWriter {
            tx: Some(tx),
            dropped: Default::default(),
            errors,
            thread,
        }
    }

    /// Queue a hit; never blocks.
    pub fn write(&self, h: HitRecord) {
        if self.tx.as_ref().is_none_or(|t| t.try_send(h).is_err()) {
            self.dropped
                .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        }
    }

    pub fn dropped(&self) -> u64 {
        self.dropped.load(std::sync::atomic::Ordering::Relaxed)
    }

    /// The last write error.
    pub fn error(&self) -> Option<String> {
        self.errors.lock().ok().and_then(|g| g.clone())
    }
}

impl Drop for HitWriter {
    fn drop(&mut self) {
        self.tx.take();
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rec(i: i64) -> HitRecord {
        HitRecord {
            at_ms: 1_764_497_700_000 + i,
            freq_hz: 93.9e6,
            mode: "fm".into(),
            proof: format!("RDS \"PS\", line\n{i}"),
            duration_ms: 1500,
            radio: 0,
            level_db: 12.5,
            tags: vec!["a".into(), "b;c".into()],
            recording: String::new(),
        }
    }

    #[test]
    fn json_and_csv_round_trip() {
        let h = rec(1);
        let l = to_json_line(&h);
        assert!(l.starts_with("{\"time_ms\":1764497700001,"));
        assert_eq!(from_json_line(&l), Some(h.clone()));
        assert_eq!(from_json_line("{bad"), None);
        let csv = to_csv(&[h.clone(), rec(2)]);
        let back = from_csv(&csv);
        assert_eq!(back.len(), 2);
        assert_eq!(back[0].proof, "RDS \"PS\", line 1");
        assert_eq!(back[0].tags, vec!["a", "b c"]);
        assert_eq!(back[1].at_ms, h.at_ms + 1);
    }

    #[test]
    fn file_name() {
        assert_eq!(
            hit_file_name(1_764_497_700_000, 93.9e6, "FM/W"),
            "hit_20251130-101500_93.900MHz_fm-w.wav"
        );
    }

    #[test]
    fn open_hit_duration() {
        let mut o = OpenHit::default();
        assert!(o.finish(5).is_none());
        o.start(rec(0));
        let h = o.finish(rec(0).at_ms + 2500).unwrap();
        assert_eq!(h.duration_ms, 2500);
        o.start(rec(0));
        assert_eq!(o.finish(0).unwrap().duration_ms, 0);
    }

    #[test]
    fn file_rotates() {
        let dir = std::env::temp_dir().join(format!("rusty-air-sdr-scan-hits-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let f = HitLogFile {
            path: dir.join("hits.jsonl"),
            max_bytes: 600,
            keep: 2,
        };
        for i in 0..20 {
            f.append(&rec(i)).unwrap();
        }
        assert!(rotated_name(&f.path, 1).exists());
        assert!(rotated_name(&f.path, 2).exists());
        assert!(!rotated_name(&f.path, 3).exists());
        let all = f.read_all();
        assert!(!all.is_empty() && all.len() < 20);
        assert_eq!(all.last().unwrap().at_ms, rec(19).at_ms);
        // the writer thread
        let w = HitWriter::spawn(HitLogFile::new(dir.join("w.jsonl")));
        w.write(rec(1));
        drop(w);
        assert_eq!(HitLogFile::new(dir.join("w.jsonl")).read_all().len(), 1);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
