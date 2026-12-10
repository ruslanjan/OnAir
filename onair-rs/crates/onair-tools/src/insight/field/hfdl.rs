// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HFDL propagation map (port of `dect2/hfdl/hfdl_prop.h`). Each HFDL
//! ground station sends a squitter once per 32 s frame on each frequency in
//! use (ARINC 635). The squitters that this receiver decodes, against the
//! time it listened to each frequency, give the share of squitters heard
//! per ground station, frequency and UTC hour: a measured propagation map
//! from the user's own antenna. Kept between runs (`save` / `load`, plain
//! text). Pure logic, no clock: times are Unix seconds (UTC).

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

/// One squitter per frame per frequency.
pub const SQUITTER_SEC: f64 = 32.0;

/// A station heard again after a long silence.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HfdlUp {
    pub gs_id: u32,
    pub khz: u32,
    pub t: f64,
    pub silent_sec: f64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct HfdlBest {
    /// 0 when nothing was heard.
    pub khz: u32,
    pub rate: f64,
    pub listen_sec: f64,
}

#[derive(Debug, Clone, Copy, Default)]
struct Cell {
    heard: u32,
    snr_sum: f64,
}

pub struct HfdlPropagation {
    pub up_after_sec: f64,
    /// A rate needs this much listening behind it.
    pub min_listen_sec: f64,
    /// (kHz, hour) -> seconds.
    listen: BTreeMap<(u32, u8), f64>,
    /// (station, kHz, hour).
    cells: BTreeMap<(u32, u32, u8), Cell>,
    last: BTreeMap<u32, f64>,
    /// Station -> Unix hours heard, the last two days.
    recent: BTreeMap<u32, BTreeSet<i64>>,
}

impl Default for HfdlPropagation {
    fn default() -> Self {
        HfdlPropagation {
            up_after_sec: 6.0 * 3600.0,
            min_listen_sec: 600.0,
            listen: BTreeMap::new(),
            cells: BTreeMap::new(),
            last: BTreeMap::new(),
            recent: BTreeMap::new(),
        }
    }
}

impl HfdlPropagation {
    /// The UTC hour (0 - 23) of a time.
    pub fn hour_of(t: f64) -> u8 {
        ((t / 3600.0).floor() as i64).rem_euclid(24) as u8
    }

    /// The receiver listened to these frequencies (kHz) for `dt_sec`, to `t`.
    pub fn listened(&mut self, t: f64, khz: &[u32], dt_sec: f64) {
        if dt_sec <= 0.0 || dt_sec > 3600.0 {
            return;
        }
        let h = Self::hour_of(t);
        for &k in khz {
            *self.listen.entry((k, h)).or_default() += dt_sec;
        }
    }

    /// A squitter (or, with `squitter` false, another ground-to-air burst)
    /// from station `gs_id` on `khz`. Returns the station when it comes up
    /// again after `up_after_sec` of silence.
    pub fn heard(&mut self, t: f64, gs_id: u32, khz: u32, snr_db: f32, squitter: bool) -> Option<HfdlUp> {
        if gs_id == 0 || khz == 0 {
            return None;
        }
        let st = self.last.entry(gs_id).or_default();
        let up = (*st > 0.0 && t - *st >= self.up_after_sec).then_some(HfdlUp { gs_id, khz, t, silent_sec: t - *st });
        if t > *st {
            *st = t;
        }
        let slot = (t / 3600.0).floor() as i64;
        let rh = self.recent.entry(gs_id).or_default();
        rh.insert(slot);
        rh.retain(|s| *s >= slot - 48);
        if squitter {
            let c = self.cells.entry((gs_id, khz, Self::hour_of(t))).or_default();
            c.heard += 1;
            c.snr_sum += f64::from(snr_db);
        }
        up
    }

    /// The share of squitters heard, 0 .. 1. `None` when the frequency was
    /// listened to for less than `min_listen_sec` at that hour.
    pub fn rate(&self, gs_id: u32, khz: u32, hour: u8) -> Option<f64> {
        let l = *self.listen.get(&(khz, hour))?;
        if l < self.min_listen_sec {
            return None;
        }
        let heard = self.cells.get(&(gs_id, khz, hour)).map_or(0, |c| c.heard);
        Some((f64::from(heard) * SQUITTER_SEC / l).min(1.0))
    }

    pub fn mean_snr(&self, gs_id: u32, khz: u32, hour: u8) -> f64 {
        match self.cells.get(&(gs_id, khz, hour)) {
            Some(c) if c.heard > 0 => c.snr_sum / f64::from(c.heard),
            _ => 0.0,
        }
    }

    fn listen_sec(&self, khz: u32, hour: u8) -> f64 {
        self.listen.get(&(khz, hour)).copied().unwrap_or(0.0)
    }

    /// The frequency with the best rate for a station at an hour.
    pub fn best(&self, gs_id: u32, hour: u8) -> HfdlBest {
        let mut b = HfdlBest::default();
        for &(g, khz, h) in self.cells.keys() {
            if g != gs_id || h != hour {
                continue;
            }
            let r = self.rate(g, khz, h).unwrap_or(-1.0);
            if r > b.rate {
                b = HfdlBest { khz, rate: r, listen_sec: self.listen_sec(khz, h) };
            }
        }
        b
    }

    /// The frequency on which the most squitters of all stations are heard
    /// at that hour (the sum of the rates).
    pub fn best_frequency(&self, hour: u8) -> HfdlBest {
        let mut sum: BTreeMap<u32, f64> = BTreeMap::new();
        for &(g, khz, h) in self.cells.keys() {
            if h == hour
                && let Some(r) = self.rate(g, khz, h)
                && r > 0.0
            {
                *sum.entry(khz).or_default() += r;
            }
        }
        let mut b = HfdlBest::default();
        for (k, s) in sum {
            if s > b.rate {
                b = HfdlBest { khz: k, rate: s, listen_sec: self.listen_sec(k, hour) };
            }
        }
        b
    }

    /// The UTC hours at which a station has a rate of `min_rate` or more.
    pub fn hours_heard(&self, gs_id: u32, min_rate: f64) -> Vec<u8> {
        let h: BTreeSet<u8> = self
            .cells
            .keys()
            .filter(|k| k.0 == gs_id && self.rate(k.0, k.1, k.2).is_some_and(|r| r >= min_rate))
            .map(|k| k.2)
            .collect();
        h.into_iter().collect()
    }

    /// Heard in the hour slots of the last 24 h: bit i = i hours ago.
    pub fn last24(&self, gs_id: u32, now: f64) -> u32 {
        let cur = (now / 3600.0).floor() as i64;
        self.recent.get(&gs_id).map_or(0, |set| {
            set.iter().filter(|s| (0..24).contains(&(cur - **s))).fold(0, |m, s| m | 1u32 << (cur - *s))
        })
    }

    pub fn last_heard(&self, gs_id: u32) -> f64 {
        self.last.get(&gs_id).copied().unwrap_or(0.0)
    }

    pub fn stations(&self) -> Vec<u32> {
        self.last.keys().copied().collect()
    }

    pub fn save(&self) -> String {
        let mut o = String::from("hfdlprop 1\n");
        for ((k, h), s) in &self.listen {
            let _ = writeln!(o, "L {k} {h} {s}");
        }
        for ((g, k, h), c) in &self.cells {
            let _ = writeln!(o, "C {g} {k} {h} {} {}", c.heard, c.snr_sum);
        }
        for (g, t) in &self.last {
            let _ = writeln!(o, "T {g} {}", *t as i64);
        }
        o
    }

    /// Read what `save` wrote. False when the text is not that format.
    pub fn load(&mut self, text: &str) -> bool {
        let mut lines = text.lines();
        if !lines.next().is_some_and(|l| l.starts_with("hfdlprop 1")) {
            return false;
        }
        for l in lines.take(200_000) {
            let w: Vec<&str> = l.split_whitespace().collect();
            let n = |i: usize| w.get(i).and_then(|x| x.parse::<f64>().ok()).filter(|x| x.is_finite() && *x >= 0.0);
            match w.first().copied() {
                Some("L") => {
                    if let (Some(f), Some(h), Some(s)) = (n(1), n(2), n(3))
                        && h < 24.0
                    {
                        self.listen.insert((f as u32, h as u8), s);
                    }
                }
                Some("C") => {
                    if let (Some(g), Some(f), Some(h), Some(c)) = (n(1), n(2), n(3), n(4))
                        && h < 24.0
                    {
                        let snr_sum = w.get(5).and_then(|x| x.parse::<f64>().ok()).filter(|x| x.is_finite()).unwrap_or(0.0);
                        self.cells.insert((g as u32, f as u32, h as u8), Cell { heard: c as u32, snr_sum });
                    }
                }
                Some("T") => {
                    if let (Some(g), Some(t)) = (n(1), n(2)) {
                        self.last.insert(g as u32, t);
                    }
                }
                _ => {}
            }
        }
        true
    }
}
