// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Scan lists (C++ `scan/scan_lists.cpp`): a list holds single frequencies
//! and ranges. A range is stepped into channels. The scanner gets the flat
//! channel list from [`ScanList::channels`].
//!
//! The memories and band plans of the `store` package are not used yet: a
//! list is typed by the user or read from CSV ([`ScanList::from_csv`]).

use serde::{Deserialize, Serialize};

/// One line of a list: a frequency (`lo_hz == hi_hz == freq_hz`) or a
/// range (`lo_hz < hi_hz`, stepped by `step_hz`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ListItem {
    pub freq_hz: f64,
    pub lo_hz: f64,
    pub hi_hz: f64,
    /// Range step, Hz (0: the list's default step).
    pub step_hz: f64,
    /// Mode id; empty: the mode that is in use.
    pub mode: String,
    pub name: String,
    /// Comma-separated tags.
    pub tags: String,
    /// A priority channel (see [`PriorityClock`]).
    pub priority: bool,
    /// Squelch of this item (dB above the floor); None: the scanner's.
    pub squelch_db: Option<f64>,
}

impl Default for ListItem {
    fn default() -> Self {
        ListItem {
            freq_hz: 0.0,
            lo_hz: 0.0,
            hi_hz: 0.0,
            step_hz: 0.0,
            mode: String::new(),
            name: String::new(),
            tags: String::new(),
            priority: false,
            squelch_db: None,
        }
    }
}

impl ListItem {
    pub fn point(freq_hz: f64, mode: &str, name: &str) -> ListItem {
        ListItem {
            freq_hz,
            lo_hz: freq_hz,
            hi_hz: freq_hz,
            mode: mode.to_owned(),
            name: name.to_owned(),
            ..ListItem::default()
        }
    }

    pub fn range(lo_hz: f64, hi_hz: f64, step_hz: f64, mode: &str, name: &str) -> ListItem {
        ListItem {
            freq_hz: (lo_hz + hi_hz) / 2.0,
            lo_hz,
            hi_hz,
            step_hz,
            mode: mode.to_owned(),
            name: name.to_owned(),
            ..ListItem::default()
        }
    }

    pub fn is_range(&self) -> bool {
        self.hi_hz > self.lo_hz
    }

    /// True when the item can be scanned (finite, positive).
    pub fn is_valid(&self) -> bool {
        let ok = |v: f64| v.is_finite() && v > 0.0;
        if self.is_range() {
            ok(self.lo_hz) && ok(self.hi_hz)
        } else {
            ok(self.freq_hz)
        }
    }
}

/// One channel of the flat scan order.
#[derive(Debug, Clone, PartialEq)]
pub struct Channel {
    pub freq_hz: f64,
    pub mode: String,
    pub name: String,
    pub priority: bool,
    pub squelch_db: Option<f64>,
}

impl Channel {
    /// The lockout key: whole Hz.
    pub fn key(&self) -> i64 {
        self.freq_hz.round() as i64
    }
}

/// Most channels a list gives; the rest is cut (and reported).
pub const MAX_CHANNELS: usize = 100_000;

/// A named list.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ScanList {
    pub name: String,
    pub items: Vec<ListItem>,
    /// Default step of the ranges, Hz.
    pub step_hz: f64,
}

impl Default for ScanList {
    fn default() -> Self {
        ScanList {
            name: "List".into(),
            items: Vec::new(),
            step_hz: 12_500.0,
        }
    }
}

impl ScanList {
    /// The channels in scan order. Points are kept; ranges are stepped from
    /// `lo_hz` to `hi_hz` (both included). A point that is already in the
    /// list (same frequency to 1 Hz, same mode) is not added again. At most
    /// [`MAX_CHANNELS`]; the bool is true when the list was cut.
    pub fn channels(&self) -> (Vec<Channel>, bool) {
        let mut out: Vec<Channel> = Vec::new();
        let mut seen = std::collections::HashSet::new();
        let mut cut = false;
        let mut push = |c: Channel, out: &mut Vec<Channel>| -> bool {
            if out.len() >= MAX_CHANNELS {
                return false;
            }
            if seen.insert((c.key(), c.mode.clone())) {
                out.push(c);
            }
            true
        };
        for it in &self.items {
            if !it.is_valid() {
                continue;
            }
            let mk = |f: f64| Channel {
                freq_hz: f,
                mode: it.mode.clone(),
                name: it.name.clone(),
                priority: it.priority,
                squelch_db: it.squelch_db,
            };
            if it.is_range() {
                let step = if it.step_hz > 0.0 && it.step_hz.is_finite() {
                    it.step_hz
                } else if self.step_hz > 0.0 && self.step_hz.is_finite() {
                    self.step_hz
                } else {
                    12_500.0
                }
                .max(1.0);
                let n = ((it.hi_hz - it.lo_hz) / step + 1e-6).floor() as u64;
                for k in 0..=n {
                    if !push(mk(it.lo_hz + k as f64 * step), &mut out) {
                        cut = true;
                        break;
                    }
                }
            } else if !push(mk(it.freq_hz), &mut out) {
                cut = true;
            }
            if cut {
                break;
            }
        }
        (out, cut)
    }

    /// The items whose tags hold `tag` (empty tag: all).
    pub fn with_tag(&self, tag: &str) -> Vec<ListItem> {
        self.items
            .iter()
            .filter(|i| tag.trim().is_empty() || has_tag(&i.tags, tag))
            .cloned()
            .collect()
    }

    /// CSV: `freq_mhz,mode,name` or `lo_mhz-hi_mhz,mode,name[,step_khz]`.
    /// A header line and `#` comments are skipped. Returns the list and the
    /// count of bad lines.
    pub fn from_csv(name: &str, text: &str) -> (ScanList, usize) {
        let mut l = ScanList {
            name: name.to_owned(),
            ..ScanList::default()
        };
        let mut bad = 0;
        for line in text.lines().take(200_000) {
            let line = line.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let cols: Vec<&str> = line.split(',').map(str::trim).collect();
            let mode = cols.get(1).copied().unwrap_or("").to_owned();
            let nm = cols.get(2).copied().unwrap_or("").to_owned();
            if let Some((a, b)) = cols[0].split_once('-')
                && let (Some(lo), Some(hi)) = (parse_freq(a), parse_freq(b))
                && hi > lo
            {
                let step = cols
                    .get(3)
                    .and_then(|s| s.parse::<f64>().ok())
                    .map(|k| k * 1e3)
                    .unwrap_or(0.0);
                l.items.push(ListItem::range(lo, hi, step, &mode, &nm));
                continue;
            }
            match parse_freq(cols[0]) {
                Some(f) => l.items.push(ListItem::point(f, &mode, &nm)),
                None => bad += 1,
            }
        }
        // a header line is not "bad"
        if bad > 0
            && text
                .lines()
                .next()
                .is_some_and(|h| parse_freq(h.split(',').next().unwrap_or("")).is_none())
        {
            bad -= 1;
        }
        (l, bad)
    }

    /// The CSV text that [`ScanList::from_csv`] reads.
    pub fn to_csv(&self) -> String {
        let mut s = String::from("freq_mhz,mode,name,step_khz\n");
        for it in &self.items {
            let name = it.name.replace([',', '\n', '\r'], " ");
            if it.is_range() {
                s += &format!(
                    "{:.6}-{:.6},{},{},{}\n",
                    it.lo_hz / 1e6,
                    it.hi_hz / 1e6,
                    it.mode,
                    name,
                    it.step_hz / 1e3
                );
            } else {
                s += &format!("{:.6},{},{}\n", it.freq_hz / 1e6, it.mode, name);
            }
        }
        s
    }
}

/// A frequency as text: "162.025" (MHz), "162025 kHz", "162025000 Hz",
/// "1.2 GHz". A bare number under 100 000 is MHz, otherwise Hz.
pub fn parse_freq(text: &str) -> Option<f64> {
    let t = text.trim().to_ascii_lowercase();
    let (num, mul) = if let Some(n) = t.strip_suffix("ghz") {
        (n, 1e9)
    } else if let Some(n) = t.strip_suffix("mhz") {
        (n, 1e6)
    } else if let Some(n) = t.strip_suffix("khz") {
        (n, 1e3)
    } else if let Some(n) = t.strip_suffix("hz") {
        (n, 1.0)
    } else {
        (t.as_str(), 0.0)
    };
    let v: f64 = num.trim().parse().ok()?;
    if !v.is_finite() || v <= 0.0 {
        return None;
    }
    let hz = if mul > 0.0 {
        v * mul
    } else if v < 100_000.0 {
        v * 1e6
    } else {
        v
    };
    (hz <= 1e12).then_some(hz)
}

/// True when the comma-separated `tags` hold `tag` as a whole word (no
/// case, spaces round it ignored).
pub fn has_tag(tags: &str, tag: &str) -> bool {
    let want = tag.trim().to_lowercase();
    !want.is_empty() && tags.split(',').any(|t| t.trim().to_lowercase() == want)
}

/// The priority channel: due once every `every_s` seconds (0: never).
#[derive(Debug, Clone, Copy, Default)]
pub struct PriorityClock {
    every_s: f64,
    last: f64,
}

impl PriorityClock {
    pub fn configure(&mut self, every_s: f64, now: f64) {
        self.every_s = if every_s > 0.0 && every_s.is_finite() {
            every_s
        } else {
            0.0
        };
        self.last = now;
    }
    pub fn due(&self, now: f64) -> bool {
        self.every_s > 0.0 && now - self.last >= self.every_s
    }
    pub fn visited(&mut self, now: f64) {
        self.last = now;
    }
    pub fn every_s(&self) -> f64 {
        self.every_s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ranges_step_and_points_dedupe() {
        let l = ScanList {
            name: "x".into(),
            items: vec![
                ListItem::point(145.5e6, "nfm", "a"),
                ListItem::range(145.5e6, 145.55e6, 12_500.0, "nfm", "r"),
                ListItem::point(145.5e6, "am", "b"),
                ListItem::point(f64::NAN, "", ""),
            ],
            step_hz: 25e3,
        };
        let (ch, cut) = l.channels();
        assert!(!cut);
        let f: Vec<f64> = ch.iter().map(|c| c.freq_hz).collect();
        assert_eq!(
            f,
            vec![
                145.5e6, 145.5125e6, 145.525e6, 145.5375e6, 145.55e6, 145.5e6
            ]
        );
        assert_eq!(ch[5].mode, "am");
    }

    #[test]
    fn huge_range_is_cut() {
        let l = ScanList {
            items: vec![ListItem::range(1e6, 6e9, 1.0, "", "")],
            ..ScanList::default()
        };
        let (ch, cut) = l.channels();
        assert!(cut);
        assert_eq!(ch.len(), MAX_CHANNELS);
    }

    #[test]
    fn freq_text() {
        assert_eq!(parse_freq("162.025"), Some(162.025e6));
        assert_eq!(parse_freq("162025 kHz"), Some(162.025e6));
        assert_eq!(parse_freq("1.2GHz"), Some(1.2e9));
        assert_eq!(parse_freq("162025000"), Some(162.025e6));
        assert_eq!(parse_freq("x"), None);
        assert_eq!(parse_freq("-3"), None);
    }

    #[test]
    fn csv_round_trip() {
        let text = "freq_mhz,mode,name\n# c\n145.500,nfm,Call\n118-118.1,am,Air,25\nbad\n";
        let (l, bad) = ScanList::from_csv("t", text);
        assert_eq!(bad, 1);
        assert_eq!(l.items.len(), 2);
        assert_eq!(l.items[1].step_hz, 25e3);
        let (l2, bad2) = ScanList::from_csv("t", &l.to_csv());
        assert_eq!(bad2, 0);
        assert_eq!(l2.items.len(), 2);
        assert!((l2.items[0].freq_hz - 145.5e6).abs() < 1.0);
        assert!(l2.items[1].is_range());
    }

    #[test]
    fn tags_and_priority_clock() {
        assert!(has_tag("Air, Marine ,fire", "marine"));
        assert!(!has_tag("airport", "air"));
        assert!(!has_tag("a", " "));
        let mut p = PriorityClock::default();
        assert!(!p.due(100.0));
        p.configure(2.0, 10.0);
        assert!(!p.due(11.9));
        assert!(p.due(12.0));
        p.visited(12.0);
        assert!(!p.due(13.0));
    }
}
