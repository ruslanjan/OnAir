// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Ham radio insights from your own decodes (port of `ham_heard.h`):
//! who hears me, the antenna pattern and busted calls. Inputs are FT8 / FT4 /
//! JS8 style messages ("LY1ABC DL1XYZ -12").

use super::{bearing_deg, distance_km, grid_to_lat_lon};
use std::collections::BTreeMap;

/// The words of a message, upper case; `<LY1ABC/P>` loses its brackets.
pub fn words(msg: &str) -> Vec<String> {
    msg.split_whitespace()
        .map(|t| {
            let t = if t.len() > 2 && t.starts_with('<') && t.ends_with('>') {
                &t[1..t.len() - 1]
            } else {
                t
            };
            t.to_ascii_uppercase()
        })
        .collect()
}

/// "-12", "+05", "R-12": the report in dB and the roger flag.
pub fn parse_report(s: &str) -> Option<(i32, bool)> {
    let (t, roger) = match s.strip_prefix('R') {
        Some(r) if r.starts_with(['-', '+']) => (r, true),
        _ => (s, false),
    };
    if !(2..=3).contains(&t.len())
        || !t.starts_with(['-', '+'])
        || !t[1..].bytes().all(|b| b.is_ascii_digit())
    {
        return None;
    }
    let db: i32 = t.parse().ok()?;
    (-50..=49).contains(&db).then_some((db, roger))
}

/// The structure of an amateur call sign: a prefix with a digit and a
/// suffix of 1 .. 4 letters; "/P" and "DL/" parts are allowed.
pub fn valid_call(input: &str) -> bool {
    let up = input.to_ascii_uppercase();
    let c = up
        .split('/')
        .fold("", |best, p| if p.len() > best.len() { p } else { best });
    let b = c.as_bytes();
    if !(3..=7).contains(&b.len()) || !b.iter().all(u8::is_ascii_alphanumeric) {
        return false;
    }
    let Some(d) = b.iter().rposition(u8::is_ascii_digit) else {
        return false;
    };
    if d == 0 || d > 3 || d + 1 >= b.len() {
        return false;
    }
    b[d + 1..].iter().all(u8::is_ascii_alphabetic)
        && b.len() - d - 1 <= 4
        && b[..d].iter().any(u8::is_ascii_alphabetic)
}

fn is_grid_word(w: &str) -> bool {
    w.len() == 4 && grid_to_lat_lon(w).is_some()
}

/// A station that called or answered you.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct HeardMe {
    pub call: String,
    pub grid: String,
    pub band: String,
    /// Their SNR of you, dB (the report in their message).
    pub their_report: Option<i32>,
    /// Your SNR of them.
    pub my_snr: f32,
    pub distance_km: Option<f64>,
    pub bearing: f64,
    pub last_time: f64,
    pub times: u32,
}

impl HeardMe {
    /// More than 0: they hear you better than you hear them.
    pub fn balance(&self) -> Option<i32> {
        self.their_report.map(|r| r - self.my_snr.round() as i32)
    }
}

/// The stations that call or answer you.
#[derive(Debug, Default)]
pub struct WhoHearsMe {
    call: String,
    home: Option<(f64, f64)>,
    grids: BTreeMap<String, String>,
    heard: BTreeMap<String, HeardMe>,
}

const MAX_GRIDS: usize = 50_000;

impl WhoHearsMe {
    pub fn set_station(&mut self, call: &str, grid: &str) {
        self.call = call.trim().to_ascii_uppercase();
        self.home = grid_to_lat_lon(grid.trim());
    }

    /// Set the home position directly (from the station position).
    pub fn set_home(&mut self, home: Option<(f64, f64)>) {
        if home.is_some() {
            self.home = home;
        }
    }

    pub fn home(&self) -> Option<(f64, f64)> {
        self.home
    }

    /// Every decode of the band (the others teach the locators). True when
    /// it was a station that hears you.
    pub fn add(&mut self, time: f64, band: &str, msg: &str, snr: f32) -> bool {
        let w = words(msg);
        if w.len() >= 3
            && is_grid_word(&w[w.len() - 1])
            && (self.grids.len() < MAX_GRIDS || self.grids.contains_key(&w[w.len() - 2]))
        {
            self.grids
                .insert(w[w.len() - 2].clone(), w[w.len() - 1].clone());
        }
        if self.call.is_empty() || w.len() < 3 || w[0] != self.call || !valid_call(&w[1]) {
            return false;
        }
        let from = &w[1];
        let h = self.heard.entry(format!("{from}|{band}")).or_default();
        h.call = from.clone();
        h.band = band.into();
        h.last_time = time;
        h.times += 1;
        h.my_snr = snr;
        if let Some((db, _)) = parse_report(&w[2]) {
            h.their_report = Some(db);
        }
        if let Some(g) = self.grids.get(from) {
            h.grid = g.clone();
        }
        if let (Some((hl, ho)), Some((la, lo))) = (self.home, grid_to_lat_lon(&h.grid)) {
            h.distance_km = Some(distance_km(hl, ho, la, lo));
            h.bearing = bearing_deg(hl, ho, la, lo);
        }
        true
    }

    /// Newest first.
    pub fn list(&self) -> Vec<HeardMe> {
        let mut v: Vec<_> = self.heard.values().cloned().collect();
        v.sort_by(|a, b| b.last_time.total_cmp(&a.last_time));
        v
    }

    /// The farthest station that heard you, per band.
    pub fn best_per_band(&self) -> BTreeMap<String, HeardMe> {
        let mut m: BTreeMap<String, HeardMe> = BTreeMap::new();
        for r in self.heard.values() {
            let Some(d) = r.distance_km else { continue };
            if m.get(&r.band)
                .is_none_or(|x| x.distance_km.unwrap_or(-1.0) < d)
            {
                m.insert(r.band.clone(), r.clone());
            }
        }
        m
    }

    pub fn grid_of(&self, call: &str) -> Option<&str> {
        self.grids.get(call).map(String::as_str)
    }

    pub fn clear(&mut self) {
        self.heard.clear();
    }
}

/// One 30-degree sector of the antenna pattern.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct PatternSector {
    pub from_deg: u32,
    pub count: usize,
    pub mean_db: f64,
    pub std_err_db: f64,
}

/// SNR against distance, fitted over all located decodes; the rest is
/// averaged per 30-degree sector.
#[derive(Debug, Default)]
pub struct AntennaPattern {
    pts: Vec<(f64, f64, f32)>,
}

impl AntennaPattern {
    pub const SECTORS: usize = 12;

    pub fn add(&mut self, bearing: f64, km: f64, snr: f32) {
        // near stations are ground wave
        if !(50.0..=20000.0).contains(&km) || !snr.is_finite() || !bearing.is_finite() {
            return;
        }
        self.pts.push((bearing, km.log10(), snr));
        if self.pts.len() > 20_000 {
            self.pts.drain(..5000);
        }
    }

    pub fn len(&self) -> usize {
        self.pts.len()
    }

    pub fn is_empty(&self) -> bool {
        self.pts.is_empty()
    }

    /// Fit snr = a + b log10(km); the rest per sector. Sectors with fewer
    /// than `min_count` points have the count only.
    pub fn sectors(&self, min_count: usize) -> Vec<PatternSector> {
        let mut out: Vec<PatternSector> = (0..Self::SECTORS)
            .map(|i| PatternSector {
                from_deg: i as u32 * 30,
                ..Default::default()
            })
            .collect();
        if self.pts.len() < 10 {
            return out;
        }
        let (mut sx, mut sy, mut sxx, mut sxy) = (0.0, 0.0, 0.0, 0.0);
        for &(_, x, y) in &self.pts {
            let y = f64::from(y);
            sx += x;
            sy += y;
            sxx += x * x;
            sxy += x * y;
        }
        let n = self.pts.len() as f64;
        let den = n * sxx - sx * sx;
        let b = if den.abs() < 1e-9 {
            0.0
        } else {
            (n * sxy - sx * sy) / den
        };
        let a = (sy - b * sx) / n;
        let (mut s1, mut s2) = ([0.0; Self::SECTORS], [0.0; Self::SECTORS]);
        for &(brg, x, y) in &self.pts {
            let k = (((brg + 360.0) % 360.0) / 30.0).floor() as usize % Self::SECTORS;
            let r = f64::from(y) - (a + b * x);
            out[k].count += 1;
            s1[k] += r;
            s2[k] += r * r;
        }
        for k in 0..Self::SECTORS {
            let c = out[k].count;
            if c < min_count || c == 0 {
                continue;
            }
            let m = s1[k] / c as f64;
            let var = (s2[k] / c as f64 - m * m).max(0.0);
            out[k].mean_db = m;
            out[k].std_err_db = (var / c as f64).sqrt();
        }
        out
    }

    /// The sector that the antenna favours most.
    pub fn best_sector(&self, min_count: usize) -> Option<usize> {
        let s = self.sectors(min_count);
        (0..Self::SECTORS)
            .filter(|&k| s[k].count >= min_count.max(1))
            .max_by(|&a, &b| s[a].mean_db.total_cmp(&s[b].mean_db))
    }

    pub fn clear(&mut self) {
        self.pts.clear();
    }
}

fn morse_of(c: char) -> &'static str {
    const L: [&str; 26] = [
        ".-", "-...", "-.-.", "-..", ".", "..-.", "--.", "....", "..", ".---", "-.-", ".-..", "--",
        "-.", "---", ".--.", "--.-", ".-.", "...", "-", "..-", "...-", ".--", "-..-", "-.--",
        "--..",
    ];
    const D: [&str; 10] = [
        "-----", ".----", "..---", "...--", "....-", ".....", "-....", "--...", "---..", "----.",
    ];
    let c = c.to_ascii_uppercase();
    match c {
        'A'..='Z' => L[c as usize - 'A' as usize],
        '0'..='9' => D[c as usize - '0' as usize],
        _ => "",
    }
}

pub(crate) fn edit_distance(a: &str, b: &str) -> usize {
    let (a, b) = (a.as_bytes(), b.as_bytes());
    let mut prev: Vec<usize> = (0..=b.len()).collect();
    let mut cur = vec![0; b.len() + 1];
    for i in 1..=a.len() {
        cur[0] = i;
        for j in 1..=b.len() {
            cur[j] = (prev[j] + 1)
                .min(cur[j - 1] + 1)
                .min(prev[j - 1] + usize::from(a[i - 1] != b[j - 1]));
        }
        std::mem::swap(&mut prev, &mut cur);
    }
    prev[b.len()]
}

/// Two calls whose Morse differs by one element (letter gaps kept).
fn one_morse_element(a: &str, b: &str) -> bool {
    let code = |s: &str| {
        s.chars()
            .map(|c| format!("{} ", morse_of(c)))
            .collect::<String>()
    };
    edit_distance(&code(a), &code(b)) == 1
}

/// The verdict on one call sign.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct BustVerdict {
    pub busted: bool,
    /// The call it probably is.
    pub likely: String,
    pub why: String,
}

/// Calls heard once that are one character (or one Morse element) from a
/// call heard often, or that are not valid calls.
#[derive(Debug, Default)]
pub struct BustedCalls {
    counts: BTreeMap<String, u32>,
}

impl BustedCalls {
    pub fn add(&mut self, call: &str) {
        if !call.is_empty() && (self.counts.len() < MAX_GRIDS || self.counts.contains_key(call)) {
            *self.counts.entry(call.to_ascii_uppercase()).or_default() += 1;
        }
    }

    pub fn count(&self, call: &str) -> u32 {
        self.counts
            .get(&call.to_ascii_uppercase())
            .copied()
            .unwrap_or(0)
    }

    /// `cw`: also look for one Morse element.
    pub fn check(&self, input: &str, cw: bool, often: u32) -> BustVerdict {
        let mut v = BustVerdict::default();
        let c = input.to_ascii_uppercase();
        if !valid_call(&c) {
            v.busted = true;
            v.why = "not a valid call sign".into();
        }
        if self.count(&c) > 1 {
            return v;
        }
        let mut best = 0;
        for (k, &n) in &self.counts {
            if n < often || *k == c {
                continue;
            }
            if (edit_distance(k, &c) == 1 || (cw && one_morse_element(k, &c))) && n > best {
                best = n;
                v.likely = k.clone();
            }
        }
        if !v.likely.is_empty() {
            v.busted = true;
            let what = if cw && edit_distance(&v.likely, &c) != 1 {
                "one Morse element from "
            } else {
                "one character from "
            };
            v.why = format!("{what}{} (heard {best} times)", v.likely);
        }
        v
    }

    pub fn calls(&self) -> impl Iterator<Item = (&String, &u32)> {
        self.counts.iter()
    }

    pub fn clear(&mut self) {
        self.counts.clear();
    }
}
