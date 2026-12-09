// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Radio clips (ports of the C++ `audio/clip_ring` and `voice/clip_history`).
//!
//! [`ClipRing`]: a rolling memory of the last seconds of the receiver's
//! audio (mono, 16 bits), so a clip can be made after the interesting thing
//! happened. An engine tap copies each block into a ring that is allocated
//! in advance (no lock, no allocation). A pause of more than a second or a
//! change of rate starts the ring over, so a clip never has a hole.
//!
//! [`ClipHistory`]: the list of WAV clips a mode saved, with retention
//! rules (keep the newest N, delete by age, keep within a size). A pinned
//! clip is never deleted and does not count against a limit.

use onair_audio::recorder::to_stereo;
use onair_audio::wav::{WavWriter, to_i16, wav_info};
use onair_engine::{Tap, TapCtx, TapEvent, TapMask};
use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicI16, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Instant, SystemTime, UNIX_EPOCH};

struct Ring {
    buf: Box<[AtomicI16]>,
    /// Frames written since the ring (re)started.
    w: AtomicU64,
    /// First frame of the contiguous part.
    start: AtomicU64,
    rate: AtomicU32,
}

/// The audio clip ring. Cheap to clone (shared).
#[derive(Clone, Default)]
pub struct ClipRing {
    ring: Arc<Mutex<Option<Arc<Ring>>>>,
    generation: Arc<AtomicU64>,
    seen: Arc<AtomicBool>,
}

impl ClipRing {
    pub fn new() -> ClipRing {
        ClipRing::default()
    }

    /// `seconds` <= 0 switches the ring off and frees it; else it holds that
    /// many seconds at up to 48 kHz (at most 600 s).
    pub fn configure(&self, seconds: f64) {
        let want = if seconds > 0.0 && seconds.is_finite() {
            (seconds.min(600.0) * 48000.0).round() as usize
        } else {
            0
        };
        let mut g = self.ring.lock().unwrap_or_else(|e| e.into_inner());
        if g.as_ref().map_or(0, |r| r.buf.len()) == want {
            return;
        }
        *g = (want > 0).then(|| {
            Arc::new(Ring {
                buf: (0..want).map(|_| AtomicI16::new(0)).collect(),
                w: AtomicU64::new(0),
                start: AtomicU64::new(0),
                rate: AtomicU32::new(0),
            })
        });
        self.generation.fetch_add(1, Ordering::AcqRel);
    }

    fn get(&self) -> Option<Arc<Ring>> {
        self.ring.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }

    pub fn enabled(&self) -> bool {
        self.get().is_some()
    }
    /// A block has been seen since the start.
    pub fn audio_seen(&self) -> bool {
        self.seen.load(Ordering::Relaxed)
    }
    /// Memory held now.
    pub fn bytes(&self) -> usize {
        self.get().map_or(0, |r| r.buf.len() * 2)
    }
    /// The rate of the audio in the ring (0: none yet).
    pub fn rate(&self) -> u32 {
        self.get().map_or(0, |r| r.rate.load(Ordering::Acquire))
    }
    /// Seconds of audio in the ring now.
    pub fn available_seconds(&self) -> f64 {
        let Some(r) = self.get() else { return 0.0 };
        let rate = r.rate.load(Ordering::Acquire);
        if rate == 0 {
            return 0.0;
        }
        let n =
            (r.w.load(Ordering::Acquire) - r.start.load(Ordering::Acquire)).min(r.buf.len() as u64);
        n as f64 / f64::from(rate)
    }

    /// A tap that fills the ring with the receiver's audio.
    pub fn tap(&self) -> Box<dyn Tap> {
        Box::new(ClipTap {
            ring: self.clone(),
            generation: u64::MAX,
            cur: None,
            last: None,
        })
    }

    /// The audio from `back0` to `back1` seconds before now
    /// (`back0 >= back1 >= 0`), mono 16-bit, and its rate. A part overwritten while copying is
    /// dropped. None when there is nothing in that range.
    pub fn snapshot(&self, back0: f64, back1: f64) -> Option<(Vec<i16>, u32)> {
        let r = self.get()?;
        let rate = r.rate.load(Ordering::Acquire);
        if rate == 0 || !(back0 >= back1 && back1 >= 0.0) {
            return None;
        }
        let cap = r.buf.len() as u64;
        let w0 = r.w.load(Ordering::Acquire);
        let have = (w0 - r.start.load(Ordering::Acquire)).min(cap);
        let b0 = (back0 * f64::from(rate)).round() as u64;
        let b1 = (back1 * f64::from(rate)).round() as u64;
        if b1 >= have {
            return None;
        }
        let (from, to) = (w0 - b0.min(have), w0 - b1);
        if to <= from {
            return None;
        }
        let mut out: Vec<i16> = (from..to)
            .map(|i| r.buf[(i % cap) as usize].load(Ordering::Relaxed))
            .collect();
        let w1 = r.w.load(Ordering::Acquire);
        if w1 > w0 && w1 - from > cap {
            let bad = (w1 - from - cap) as usize;
            if bad >= out.len() {
                return None;
            }
            out.drain(..bad);
        }
        (!out.is_empty()).then_some((out, rate))
    }

    /// Writes the last `seconds` to a mono WAV file.
    pub fn save(&self, path: &Path, seconds: f64) -> Result<f64, String> {
        let (pcm, rate) = self
            .snapshot(seconds, 0.0)
            .ok_or("no audio in the clip memory")?;
        let mut w = WavWriter::create(path, rate, 1).map_err(|e| e.to_string())?;
        w.write_i16(&pcm).map_err(|e| e.to_string())?;
        w.finish().map_err(|e| e.to_string())?;
        Ok(pcm.len() as f64 / f64::from(rate))
    }

    fn push(r: &Ring, mono: impl Iterator<Item = f32>, n: u64, rate: u32, restart: bool) {
        let w = r.w.load(Ordering::Relaxed);
        if restart || r.rate.load(Ordering::Relaxed) != rate {
            r.start.store(w, Ordering::Release);
            r.rate.store(rate, Ordering::Release);
        }
        let cap = r.buf.len() as u64;
        for (i, m) in mono.enumerate() {
            r.buf[((w + i as u64) % cap) as usize].store(to_i16(m), Ordering::Relaxed);
        }
        r.w.store(w + n, Ordering::Release);
    }
}

/// The engine side of the clip ring.
pub struct ClipTap {
    ring: ClipRing,
    generation: u64,
    cur: Option<Arc<Ring>>,
    last: Option<Instant>,
}

impl ClipTap {
    /// Adds interleaved stereo audio (tests and other sources).
    pub fn push_stereo(&mut self, st: &[f32], rate: u32) {
        self.ring.seen.store(true, Ordering::Relaxed);
        let g = self.ring.generation.load(Ordering::Acquire);
        if g != self.generation {
            self.generation = g;
            self.cur = self.ring.get();
        }
        let Some(r) = &self.cur else { return };
        if rate == 0 || st.len() < 2 {
            return;
        }
        let now = Instant::now();
        let pause = self
            .last
            .is_some_and(|l| now.duration_since(l).as_secs_f64() > 1.0);
        self.last = Some(now);
        let n = (st.len() / 2) as u64;
        ClipRing::push(
            r,
            st.chunks_exact(2).map(|f| 0.5 * (f[0] + f[1])),
            n,
            rate,
            pause,
        );
    }
}

impl Tap for ClipTap {
    fn name(&self) -> &str {
        "clip memory"
    }
    fn wants(&self) -> TapMask {
        TapMask::AUDIO
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        if let TapEvent::Audio(a) = ev {
            let st = to_stereo(a);
            self.push_stereo(&st, a.rate);
        }
    }
}

/// One saved clip.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Clip {
    pub path: PathBuf,
    pub mode: String,
    /// What the user sees ("TG 91 from 3120123").
    pub label: String,
    /// Unix time the clip began.
    pub wall_start: i64,
    pub seconds: f64,
    pub bytes: u64,
    pub pinned: bool,
}

/// What to keep.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct ClipPolicy {
    /// Keep the newest N (0: no count limit; 1..1000).
    pub keep_last: u32,
    /// Delete older clips (0: off; up to 3650).
    pub max_age_days: u32,
    /// Keep the unpinned clips within this size (0: off; up to 100000).
    pub max_mb: u32,
}

impl Default for ClipPolicy {
    fn default() -> Self {
        ClipPolicy {
            keep_last: 20,
            max_age_days: 0,
            max_mb: 0,
        }
    }
}

impl ClipPolicy {
    pub fn clamped(self) -> ClipPolicy {
        ClipPolicy {
            keep_last: self.keep_last.min(1000),
            max_age_days: self.max_age_days.min(3650),
            max_mb: self.max_mb.min(100_000),
        }
    }
}

/// Which clips the policy deletes (indexes into `clips`). Pure.
pub fn clips_to_delete(clips: &[Clip], pol: ClipPolicy, now: i64) -> Vec<usize> {
    let p = pol.clamped();
    let mut order: Vec<usize> = (0..clips.len()).filter(|&i| !clips[i].pinned).collect();
    order.sort_by(|&a, &b| clips[b].wall_start.cmp(&clips[a].wall_start));
    let cap = u64::from(p.max_mb) * 1024 * 1024;
    let mut sum = 0u64;
    let mut del = Vec::new();
    for (r, &i) in order.iter().enumerate() {
        let c = &clips[i];
        sum += c.bytes;
        let too_many = p.keep_last > 0 && r >= p.keep_last as usize;
        let too_old = p.max_age_days > 0
            && c.wall_start > 0
            && now - c.wall_start > i64::from(p.max_age_days) * 86400;
        let too_big = p.max_mb > 0 && sum > cap;
        if too_many || too_old || too_big {
            del.push(i);
            sum -= c.bytes; // a deleted clip no longer counts
        }
    }
    del
}

/// True when the samples hold sound (peak at least `min_peak`).
pub fn pcm_has_sound(pcm: &[i16], min_peak: i32) -> bool {
    pcm.iter().any(|&s| i32::from(s).abs() >= min_peak)
}

/// The clips of one mode.
#[derive(Debug, Clone, Default)]
pub struct ClipHistory {
    mode: String,
    policy: ClipPolicy,
    clips: Vec<Clip>,
    pins: BTreeSet<PathBuf>,
    removed: BTreeSet<PathBuf>,
}

impl ClipHistory {
    pub fn new(mode: &str) -> ClipHistory {
        ClipHistory {
            mode: mode.into(),
            ..Default::default()
        }
    }
    pub fn mode(&self) -> &str {
        &self.mode
    }
    pub fn set_policy(&mut self, p: ClipPolicy) {
        self.policy = p.clamped();
    }
    pub fn policy(&self) -> ClipPolicy {
        self.policy
    }
    pub fn len(&self) -> usize {
        self.clips.len()
    }
    pub fn is_empty(&self) -> bool {
        self.clips.is_empty()
    }

    /// Adds a clip or updates the one with the same path. A path the user
    /// removed, or that is not a file, is not added.
    pub fn add(&mut self, mut c: Clip) {
        if c.path.as_os_str().is_empty() || self.removed.contains(&c.path) || !c.path.is_file() {
            return;
        }
        if c.mode.is_empty() {
            c.mode.clone_from(&self.mode);
        }
        if c.bytes == 0 {
            c.bytes = std::fs::metadata(&c.path).map(|m| m.len()).unwrap_or(0);
        }
        c.pinned |= self.pins.contains(&c.path);
        if let Some(e) = self.clips.iter_mut().find(|e| e.path == c.path) {
            c.pinned |= e.pinned;
            *e = c;
        } else {
            self.clips.push(c);
        }
    }

    /// Reads every .wav under `dir` (recursive, names starting with `prefix`
    /// when given) that is not listed yet. Returns the number added.
    pub fn scan_folder(&mut self, dir: &Path, prefix: &str) -> usize {
        let mut stack = vec![(dir.to_path_buf(), 0)];
        let mut added = 0;
        while let Some((d, depth)) = stack.pop() {
            let Ok(rd) = std::fs::read_dir(&d) else {
                continue;
            };
            for e in rd.flatten() {
                let p = e.path();
                let Ok(ft) = e.file_type() else { continue };
                if ft.is_dir() && depth < 8 {
                    stack.push((p, depth + 1));
                    continue;
                }
                let name = e.file_name().to_string_lossy().into_owned();
                if !ft.is_file()
                    || !p.extension().is_some_and(|x| x.eq_ignore_ascii_case("wav"))
                    || !name.starts_with(prefix)
                {
                    continue;
                }
                if self.removed.contains(&p) || self.clips.iter().any(|c| c.path == p) {
                    continue;
                }
                let Ok(h) = wav_info(&p) else { continue };
                let secs = h.seconds();
                let mtime = e
                    .metadata()
                    .ok()
                    .and_then(|m| m.modified().ok())
                    .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
                    .map_or(0, |d| d.as_secs() as i64);
                let before = self.clips.len();
                self.add(Clip {
                    label: p
                        .file_stem()
                        .map(|s| s.to_string_lossy().into_owned())
                        .unwrap_or_default(),
                    path: p,
                    seconds: secs,
                    wall_start: if mtime > 0 { mtime - secs as i64 } else { 0 },
                    ..Default::default()
                });
                added += self.clips.len() - before;
            }
        }
        added
    }

    /// Newest first.
    pub fn clips(&self) -> Vec<Clip> {
        let mut v = self.clips.clone();
        v.sort_by_key(|c| std::cmp::Reverse(c.wall_start));
        v
    }

    pub fn set_pinned(&mut self, path: &Path, on: bool) -> bool {
        if on {
            self.pins.insert(path.to_path_buf());
        } else {
            self.pins.remove(path);
        }
        match self.clips.iter_mut().find(|c| c.path == path) {
            Some(c) => {
                c.pinned = on;
                true
            }
            None => false,
        }
    }

    /// Removes the entry, and the file when `delete_file` (never a pinned
    /// one unless `force`).
    pub fn remove(&mut self, path: &Path, delete_file: bool, force: bool) -> bool {
        let Some(i) = self.clips.iter().position(|c| c.path == path) else {
            return false;
        };
        if self.clips[i].pinned && !force {
            return false;
        }
        if delete_file {
            let _ = std::fs::remove_file(path);
            let _ = std::fs::remove_file(path.with_extension("json"));
        }
        self.clips.remove(i);
        self.pins.remove(path);
        self.removed.insert(path.to_path_buf());
        true
    }

    /// Applies the policy: deletes files and entries. Returns the count.
    pub fn prune(&mut self, now: i64) -> usize {
        let paths: Vec<PathBuf> = clips_to_delete(&self.clips, self.policy, now)
            .into_iter()
            .map(|i| self.clips[i].path.clone())
            .collect();
        for p in &paths {
            self.remove(p, true, false);
        }
        paths.len()
    }

    /// Pinned paths, one per line (kept in the settings).
    pub fn save_pins(&self) -> String {
        self.pins
            .iter()
            .map(|p| format!("{}\n", p.display()))
            .collect()
    }

    pub fn load_pins(&mut self, text: &str) {
        for l in text.lines().filter(|l| !l.is_empty()) {
            self.set_pinned(Path::new(l), true);
        }
    }

    pub fn total_bytes(&self) -> u64 {
        self.clips.iter().map(|c| c.bytes).sum()
    }
}

/// Unix seconds now.
pub fn now_unix() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs() as i64)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn clip(i: i64, bytes: u64, pinned: bool) -> Clip {
        Clip {
            path: format!("/x/{i}.wav").into(),
            wall_start: i,
            bytes,
            pinned,
            ..Default::default()
        }
    }

    #[test]
    fn policy() {
        let clips: Vec<Clip> = (1..=10).map(|i| clip(i * 86400, 1 << 20, i == 1)).collect();
        let mut d = clips_to_delete(
            &clips,
            ClipPolicy {
                keep_last: 3,
                ..Default::default()
            },
            0,
        );
        d.sort();
        assert_eq!(d, vec![1, 2, 3, 4, 5, 6]); // the pinned oldest one stays
        let d = clips_to_delete(
            &clips,
            ClipPolicy {
                keep_last: 0,
                max_age_days: 5,
                max_mb: 0,
            },
            11 * 86400,
        );
        assert_eq!(d.len(), 4); // days 2..5 (6 is exactly 5 days old)
        let d = clips_to_delete(
            &clips,
            ClipPolicy {
                keep_last: 0,
                max_age_days: 0,
                max_mb: 2,
            },
            0,
        );
        assert_eq!(d.len(), 7);
        assert_eq!(
            ClipPolicy {
                keep_last: 5000,
                max_age_days: 9999,
                max_mb: 1 << 30
            }
            .clamped(),
            ClipPolicy {
                keep_last: 1000,
                max_age_days: 3650,
                max_mb: 100_000
            }
        );
    }

    #[test]
    fn ring_snapshot_and_save() {
        let r = ClipRing::new();
        let mut tap = r.tap();
        r.configure(1.0); // 48 000 frames
        let blk = onair_core::AudioBlock {
            rate: 8000,
            channels: 1,
            samples: (0..8000).map(|i| (i % 100) as f32 / 1000.0).collect(),
        };
        let mut ctx = TapCtx::default();
        for _ in 0..8 {
            tap.event(&TapEvent::Audio(&blk), &mut ctx);
        }
        assert!(r.audio_seen());
        assert_eq!(r.rate(), 8000);
        assert_eq!(r.available_seconds(), 6.0); // the ring holds 48 000 frames
        let (pcm, rate) = r.snapshot(2.0, 1.0).unwrap();
        assert_eq!((pcm.len(), rate), (8000, 8000));
        assert_eq!(pcm[1], to_i16(0.001));
        assert!(r.snapshot(10.0, 7.0).is_none());
        assert!(r.snapshot(1.0, 2.0).is_none());
        let p = std::env::temp_dir().join(format!("onair-clip-{}/c.wav", std::process::id()));
        assert_eq!(r.save(&p, 3.0).unwrap(), 3.0);
        let mut h = ClipHistory::new("fm");
        assert_eq!(h.scan_folder(p.parent().unwrap(), ""), 1);
        assert_eq!(h.clips()[0].seconds, 3.0);
        assert!(h.set_pinned(&p, true));
        assert!(!h.remove(&p, true, false));
        assert_eq!(h.save_pins().trim(), p.to_string_lossy());
        assert!(h.remove(&p, true, true));
        assert!(!p.exists());
        assert_eq!(h.scan_folder(p.parent().unwrap(), ""), 0);
        std::fs::remove_dir_all(p.parent().unwrap()).ok();
        r.configure(0.0);
        assert!(!r.enabled());
        tap.event(&TapEvent::Audio(&blk), &mut ctx);
        assert!(pcm_has_sound(&pcm, 64));
    }
}
