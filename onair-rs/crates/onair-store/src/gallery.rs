// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The picture gallery (the Images window): the index of the pictures in
//! `<data folder>/images/`, the size limit, the rule that says when a
//! picture of a receiver is finished, thumbnails and the simple picture
//! corrections. Port of the storage part of app/panels/gallery_ui.cpp.
//!
//! This module does not read or write picture files: the app does that on
//! a thread (it has the PNG coder).

use crate::util;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::path::Path;

/// The size limits that the window offers, in MB.
pub const CAPS_MB: [u32; 6] = [100, 250, 500, 1000, 2000, 5000];
/// The most pictures the gallery keeps.
pub const MAX_ITEMS: usize = 2000;
/// The longest side of a thumbnail.
pub const THUMB_SIDE: u32 = 160;
/// A picture must stay the same this long before the gallery keeps it.
pub const SETTLE_MS: i64 = 5000;
const INDEX: &str = "index.json";

/// One picture of the gallery. The files are `<id>.png` and `<id>_t.png`.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Item {
    pub id: String,
    /// The key of the receiver's picture.
    pub key: String,
    /// The mode that made the picture.
    pub source: String,
    pub title: String,
    /// Unix milliseconds.
    pub time_ms: i64,
    pub width: u32,
    pub height: u32,
    /// The size of the files.
    pub bytes: u64,
}

impl Item {
    pub fn file(&self) -> String {
        format!("{}.png", self.id)
    }
    pub fn thumb_file(&self) -> String {
        format!("{}_t.png", self.id)
    }
}

/// The pictures, the newest first, and the size limit.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Index {
    pub cap_mb: u32,
    pub items: Vec<Item>,
}

impl Default for Index {
    fn default() -> Self {
        Index {
            cap_mb: 500,
            items: Vec::new(),
        }
    }
}

impl Index {
    /// Read the index of a folder. A missing or damaged file gives an
    /// empty index.
    pub fn load(dir: &Path) -> Index {
        let mut ix: Index = std::fs::read_to_string(dir.join(INDEX))
            .ok()
            .and_then(|t| serde_json::from_str(&t).ok())
            .unwrap_or_default();
        if !CAPS_MB.contains(&ix.cap_mb) {
            ix.cap_mb = 500;
        }
        ix.items
            .retain(|i| !i.id.is_empty() && util::safe_name(&i.id) == i.id);
        ix
    }

    pub fn save(&self, dir: &Path) -> std::io::Result<()> {
        std::fs::create_dir_all(dir)?;
        let text = serde_json::to_string(self).map_err(std::io::Error::other)?;
        util::write_atomic(&dir.join(INDEX), text.as_bytes())
    }

    pub fn total_bytes(&self) -> u64 {
        self.items.iter().map(|i| i.bytes).sum()
    }

    pub fn find(&self, id: &str) -> Option<&Item> {
        self.items.iter().find(|i| i.id == id)
    }

    /// An id that no picture has: "20261210-083000-sstv", then "-2", "-3".
    pub fn new_id(&self, time_ms: i64, source: &str) -> String {
        let base = format!(
            "{}-{}",
            util::stamp(time_ms),
            util::safe_name(source).replace('.', "_")
        );
        let mut id = base.clone();
        let mut n = 1;
        while self.find(&id).is_some() {
            n += 1;
            id = format!("{base}-{n}");
        }
        id
    }

    /// Add a picture as the newest, or replace the picture with the same id
    /// (a picture that grew) in its place.
    pub fn put(&mut self, item: Item) {
        match self.items.iter_mut().find(|i| i.id == item.id) {
            Some(old) => *old = item,
            None => self.items.insert(0, item),
        }
    }

    pub fn remove(&mut self, id: &str) -> Option<Item> {
        let pos = self.items.iter().position(|i| i.id == id)?;
        Some(self.items.remove(pos))
    }

    /// Drop the oldest pictures while the gallery is larger than the limit
    /// (the newest picture always stays). Returns the pictures to delete.
    pub fn enforce_cap(&mut self) -> Vec<Item> {
        let cap = u64::from(self.cap_mb) * 1024 * 1024;
        let mut total = self.total_bytes();
        let mut out = Vec::new();
        while (total > cap && self.items.len() > 1) || self.items.len() > MAX_ITEMS {
            let Some(it) = self.items.pop() else { break };
            total -= it.bytes;
            out.push(it);
        }
        out
    }
}

/// True for a picture that is a live display (a constellation, a video
/// frame, a sky plot) and not a received picture: the gallery ignores it.
pub fn is_live_key(key: &str) -> bool {
    let k = key.to_lowercase();
    [
        "constellation",
        "video",
        "sky",
        "subtitle",
        "scope",
        "spectrum",
        "eye",
        "evm",
        "waterfall",
        "meter",
    ]
    .iter()
    .any(|w| k.contains(w))
}

/// What to do with a picture of a receiver.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Keep {
    /// A new picture of the gallery.
    New,
    /// The picture with this id changed: write it again.
    Replace(String),
}

#[derive(Debug, Default)]
struct Track {
    version: usize,
    since_ms: i64,
    stored: usize,
    id: Option<String>,
    /// The receiver started another picture after the stored one.
    fresh: bool,
}

/// Decides when a picture of a receiver is finished. A receiver sends a
/// growing picture again and again with one key; the gallery keeps it when
/// it is complete (not "partial") and did not change for [`SETTLE_MS`].
#[derive(Debug, Default)]
pub struct Tracker {
    tracks: HashMap<String, Track>,
}

impl Tracker {
    /// Call for each picture of the snapshot, each frame. `version` is a
    /// number that changes when the picture changes (the address of its
    /// `Arc`).
    pub fn note(&mut self, key: &str, version: usize, partial: bool, now_ms: i64) -> Option<Keep> {
        if is_live_key(key) {
            return None;
        }
        let t = self.tracks.entry(key.to_string()).or_insert_with(|| Track {
            fresh: true,
            ..Track::default()
        });
        if t.version != version {
            (t.version, t.since_ms) = (version, now_ms);
        }
        if partial {
            t.fresh = true;
            return None;
        }
        if t.stored == version || now_ms - t.since_ms < SETTLE_MS {
            return None;
        }
        t.stored = version;
        match (&t.id, t.fresh) {
            (Some(id), false) => Some(Keep::Replace(id.clone())),
            _ => {
                t.fresh = false;
                Some(Keep::New)
            }
        }
    }

    /// The id that the gallery gave to the picture of this key.
    pub fn set_id(&mut self, key: &str, id: &str) {
        if let Some(t) = self.tracks.get_mut(key) {
            t.id = Some(id.to_string());
        }
    }

    /// The receiver changed: the next picture of each key is a new one.
    pub fn reset(&mut self) {
        self.tracks.clear();
    }
}

/// A thumbnail (RGBA) of an RGBA picture: at most [`THUMB_SIDE`] on its
/// longest side, each pixel the mean of some pixels of its area.
pub fn make_thumb(rgba: &[u8], w: u32, h: u32) -> (Vec<u8>, u32, u32) {
    let (w, h) = (w as usize, h as usize);
    if w == 0 || h == 0 || rgba.len() < w * h * 4 {
        return (vec![0, 0, 0, 255], 1, 1);
    }
    let sc = (f64::from(THUMB_SIDE) / w.max(h) as f64).min(1.0);
    let tw = ((w as f64 * sc).round() as usize).max(1);
    let th = ((h as f64 * sc).round() as usize).max(1);
    let mut out = vec![255u8; tw * th * 4];
    for y in 0..th {
        let (y0, y1) = (y * h / th, ((y + 1) * h / th).max(y * h / th + 1).min(h));
        for x in 0..tw {
            let (x0, x1) = (x * w / tw, ((x + 1) * w / tw).max(x * w / tw + 1).min(w));
            let (mut s, mut n) = ([0u32; 3], 0u32);
            for yy in (y0..y1).step_by(((y1 - y0) / 4).max(1)) {
                for xx in (x0..x1).step_by(((x1 - x0) / 4).max(1)) {
                    let p = &rgba[(yy * w + xx) * 4..];
                    for c in 0..3 {
                        s[c] += u32::from(p[c]);
                    }
                    n += 1;
                }
            }
            // the area has one pixel or more, so n is not 0
            for c in 0..3 {
                out[(y * tw + x) * 4 + c] = (s[c] / n.max(1)) as u8;
            }
        }
    }
    (out, tw as u32, th as u32)
}

/// The corrections of the picture viewer.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Enhance {
    /// Stretch the brightness between the `lo_pct` and `hi_pct` percentiles.
    pub stretch: bool,
    pub lo_pct: f32,
    pub hi_pct: f32,
    pub gamma: f32,
    pub invert: bool,
}

impl Default for Enhance {
    fn default() -> Self {
        Enhance {
            stretch: false,
            lo_pct: 1.0,
            hi_pct: 99.0,
            gamma: 1.0,
            invert: false,
        }
    }
}

impl Enhance {
    pub fn is_identity(&self) -> bool {
        !self.stretch && !self.invert && (self.gamma - 1.0).abs() < 1e-3
    }

    /// The table that maps each value of a colour channel.
    pub fn table(&self, rgba: &[u8]) -> [u8; 256] {
        let (mut lo, mut hi) = (0.0f32, 255.0f32);
        if self.stretch {
            let mut hist = [0u64; 256];
            for p in rgba.chunks_exact(4) {
                let luma =
                    (u32::from(p[0]) * 77 + u32::from(p[1]) * 150 + u32::from(p[2]) * 29) >> 8;
                hist[luma as usize] += 1;
            }
            let total: u64 = hist.iter().sum();
            let level = |pct: f32| {
                let want =
                    ((total as f64 * f64::from(pct.clamp(0.0, 100.0)) / 100.0) as u64).max(1);
                let mut acc = 0;
                hist.iter().position(|&n| {
                    acc += n;
                    acc >= want
                })
            };
            lo = level(self.lo_pct).unwrap_or(0) as f32;
            hi = level(self.hi_pct).unwrap_or(255) as f32;
            if hi <= lo {
                (lo, hi) = (0.0, 255.0);
            }
        }
        let gamma = self.gamma.clamp(0.1, 10.0);
        let mut t = [0u8; 256];
        for (v, o) in t.iter_mut().enumerate() {
            let x = ((v as f32 - lo) / (hi - lo))
                .clamp(0.0, 1.0)
                .powf(1.0 / gamma);
            let x = if self.invert { 1.0 - x } else { x };
            *o = (x * 255.0).round() as u8;
        }
        t
    }

    /// Correct an RGBA picture in place (the alpha stays).
    pub fn apply(&self, rgba: &mut [u8]) {
        if self.is_identity() {
            return;
        }
        let t = self.table(rgba);
        for p in rgba.chunks_exact_mut(4) {
            for c in &mut p[..3] {
                *c = t[*c as usize];
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn item(id: &str, mb: u64) -> Item {
        Item {
            id: id.into(),
            key: "k".into(),
            bytes: mb * 1024 * 1024,
            ..Item::default()
        }
    }

    #[test]
    fn index_round_trip_and_cap() {
        let dir = util::TempDir::new("gallery");
        let mut ix = Index::load(dir.path());
        assert_eq!((ix.cap_mb, ix.items.len()), (500, 0));
        ix.cap_mb = 100;
        for (n, mb) in [(1, 40), (2, 40), (3, 40)] {
            ix.put(item(&format!("p{n}"), mb));
        }
        assert_eq!(ix.items[0].id, "p3", "the newest is first");
        ix.put(item("p2", 50)); // a picture that grew keeps its place
        assert_eq!((ix.items[1].id.as_str(), ix.items.len()), ("p2", 3));
        let gone = ix.enforce_cap();
        assert_eq!(
            gone.iter().map(|i| i.id.as_str()).collect::<Vec<_>>(),
            ["p1"]
        );
        ix.save(dir.path()).unwrap();
        assert_eq!(Index::load(dir.path()), ix);
        // one picture larger than the limit stays
        let mut big = Index {
            cap_mb: 100,
            items: vec![item("x", 900)],
        };
        assert!(big.enforce_cap().is_empty());
        assert!(ix.remove("p3").is_some() && ix.remove("p3").is_none());
        std::fs::write(dir.path().join(INDEX), "not json").unwrap();
        assert!(Index::load(dir.path()).items.is_empty());
    }

    #[test]
    fn ids_are_unique_and_safe() {
        let mut ix = Index::default();
        let a = ix.new_id(1_796_860_800_000, "sstv robot/36");
        assert!(
            a.ends_with("-sstv_robot_36") && util::safe_name(&a) == a,
            "{a}"
        );
        ix.put(Item {
            id: a.clone(),
            ..Item::default()
        });
        assert_eq!(
            ix.new_id(1_796_860_800_000, "sstv robot/36"),
            format!("{a}-2")
        );
    }

    #[test]
    fn tracker_keeps_finished_pictures_once() {
        let mut t = Tracker::default();
        // a live display is never kept
        assert_eq!(t.note("constellation", 1, false, 0), None);
        assert_eq!(t.note("constellation", 1, false, 60_000), None);
        // a picture in progress, then complete and stable
        assert_eq!(t.note("sstv-1", 10, true, 0), None);
        assert_eq!(t.note("sstv-1", 11, false, 1000), None, "not stable yet");
        assert_eq!(
            t.note("sstv-1", 11, false, 1000 + SETTLE_MS),
            Some(Keep::New)
        );
        t.set_id("sstv-1", "a");
        assert_eq!(t.note("sstv-1", 11, false, 99_000), None, "kept once");
        // the same picture changes without a new start: written again
        assert_eq!(t.note("sstv-1", 12, false, 100_000), None);
        assert_eq!(
            t.note("sstv-1", 12, false, 100_000 + SETTLE_MS),
            Some(Keep::Replace("a".into()))
        );
        // the receiver starts another picture with the same key
        assert_eq!(t.note("sstv-1", 13, true, 200_000), None);
        assert_eq!(t.note("sstv-1", 14, false, 201_000), None);
        assert_eq!(
            t.note("sstv-1", 14, false, 201_000 + SETTLE_MS),
            Some(Keep::New)
        );
    }

    #[test]
    fn thumbnails_and_corrections() {
        // 320 x 80, left half black and right half white
        let (w, h) = (320u32, 80u32);
        let mut rgba = vec![255u8; (w * h * 4) as usize];
        for y in 0..h {
            for x in 0..w / 2 {
                let i = ((y * w + x) * 4) as usize;
                rgba[i..i + 3].fill(0);
            }
        }
        let (t, tw, th) = make_thumb(&rgba, w, h);
        assert_eq!((tw, th, t.len()), (160, 40, 160 * 40 * 4));
        assert_eq!((t[0], t[(159 * 4) as usize]), (0, 255));
        assert_eq!(make_thumb(&[], 0, 0).1, 1);

        let mut e = Enhance::default();
        assert!(e.is_identity());
        let mut px = vec![100, 100, 100, 255, 200, 200, 200, 255];
        e.apply(&mut px);
        assert_eq!(px[0], 100);
        e.invert = true;
        e.apply(&mut px);
        assert_eq!((px[0], px[3], px[4]), (155, 255, 55));
        let e = Enhance {
            stretch: true,
            lo_pct: 0.0,
            hi_pct: 100.0,
            ..Enhance::default()
        };
        let mut px = vec![100, 100, 100, 255, 200, 200, 200, 255];
        e.apply(&mut px);
        assert_eq!((px[0], px[4]), (0, 255));
    }
}
