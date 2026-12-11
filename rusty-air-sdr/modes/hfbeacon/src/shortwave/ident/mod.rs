// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! "What is this station" on shortwave (port of core/src/general/sw_ident.cpp and swbc.cpp): an estimate from a
//! schedule file the user gives (EiBi style; none ships), the interval signals the user has taught (a melody that
//! repeats between programmes, found from the self-similarity of its 12-note chroma) and, in the C++, the language
//! from a speech model. Every answer is labelled estimated.

use crate::common::FftPlan;
use rusty_air_sdr_core::Complex32;
use std::collections::VecDeque;

#[derive(Debug, Clone, PartialEq)]
pub struct SchedEntry {
    pub khz: f64,
    /// UTC minutes of the day.
    pub start_min: i32,
    pub end_min: i32,
    /// Bit 0 Monday .. bit 6 Sunday.
    pub days: u8,
    pub station: String,
    pub lang: String,
    pub itu: String,
    pub target: String,
}

impl Default for SchedEntry {
    fn default() -> Self {
        SchedEntry {
            khz: 0.0,
            start_min: 0,
            end_min: 1440,
            days: 0x7F,
            station: String::new(),
            lang: String::new(),
            itu: String::new(),
            target: String::new(),
        }
    }
}

/// EiBi's language letters that the speech model's ISO codes correspond to (the common ones).
pub fn eibi_lang(l: &str) -> String {
    const M: [(&str, &str); 17] = [
        ("A", "ar"),
        ("E", "en"),
        ("F", "fr"),
        ("G", "de"),
        ("I", "it"),
        ("J", "ja"),
        ("K", "ko"),
        ("M", "zh"),
        ("P", "pt"),
        ("R", "ru"),
        ("S", "es"),
        ("T", "th"),
        ("TU", "tr"),
        ("RO", "ro"),
        ("PL", "pl"),
        ("CZ", "cs"),
        ("HN", "hi"),
    ];
    M.iter()
        .find(|m| m.0 == l)
        .map(|m| m.1.to_string())
        .unwrap_or_else(|| l.to_string())
}

/// EiBi days: "" every day, "1245" day numbers (1 Monday), "Mo-Fr" a range, "MoWeFr" names.
pub fn eibi_days(s: &str) -> u8 {
    if s.is_empty() {
        return 0x7F;
    }
    const NAMES: [&str; 7] = ["Mo", "Tu", "We", "Th", "Fr", "Sa", "Su"];
    let b = s.as_bytes();
    if b[0].is_ascii_digit() {
        let mut m = 0u8;
        for &c in b {
            if (b'1'..=b'7').contains(&c) {
                m |= 1 << (c - b'1');
            }
        }
        return if m != 0 { m } else { 0x7F };
    }
    if s.find('-') == Some(2) && s.len() >= 5 {
        let a = NAMES.iter().position(|n| s.get(0..2) == Some(*n));
        let z = NAMES.iter().position(|n| s.get(3..5) == Some(*n));
        if let (Some(a), Some(z)) = (a, z) {
            let mut m = 0u8;
            let mut i = a;
            loop {
                m |= 1 << i;
                if i == z {
                    break;
                }
                i = (i + 1) % 7;
            }
            return m;
        }
    }
    let mut m = 0u8;
    for (i, n) in NAMES.iter().enumerate() {
        if s.contains(n) {
            m |= 1 << i;
        }
    }
    if m != 0 { m } else { 0x7F }
}

/// The leading number of a string as C's strtod would read it (None when there is none).
fn lead_f64(s: &str) -> Option<f64> {
    let t = s.trim_start();
    let end = t
        .char_indices()
        .take_while(|&(i, c)| c.is_ascii_digit() || c == '.' || (i == 0 && (c == '-' || c == '+')))
        .last()
        .map(|(i, c)| i + c.len_utf8())?;
    (1..=end).rev().find_map(|k| t[..k].parse::<f64>().ok())
}

fn lead_i32(s: &str) -> Option<(i32, &str)> {
    let t = s.trim_start();
    let n = t.bytes().take_while(|c| c.is_ascii_digit()).count();
    if n == 0 || n > 6 {
        return None;
    }
    Some((t[..n].parse().ok()?, &t[n..]))
}

/// EiBi's semicolon CSV ("kHz:75;Time(UTC):93;Days:59;ITU:49;Station:201;Lng:49;Target:62;...") to entries; lines
/// that are not entries (the header, blank lines) are skipped.
pub fn parse_eibi(text: &str) -> Vec<SchedEntry> {
    let mut out = Vec::new();
    for line in text.lines() {
        let f: Vec<&str> = line.trim_end_matches('\r').split(';').collect();
        if f.len() < 7 {
            continue;
        }
        let Some(khz) = lead_f64(f[0]) else { continue };
        if khz <= 0.0 || !khz.is_finite() {
            continue;
        }
        let mut e = SchedEntry {
            khz,
            ..Default::default()
        };
        if let Some((a, rest)) = lead_i32(f[1])
            && let Some(rest) = rest.strip_prefix('-')
            && let Some((b, _)) = lead_i32(rest)
        {
            e.start_min = a / 100 * 60 + a % 100;
            e.end_min = b / 100 * 60 + b % 100;
        }
        e.days = eibi_days(f[2]);
        e.itu = f[3].to_string();
        e.station = f[4].to_string();
        e.lang = eibi_lang(f[5]);
        e.target = f[6].to_string();
        out.push(e);
    }
    out
}

/// On the air at `minute` of the UTC day on `day` (0 Monday); a schedule may run past midnight.
pub fn on_air(e: &SchedEntry, minute: i32, day: u32) -> bool {
    if (e.days >> (day & 7)) & 1 == 0 {
        return false;
    }
    if e.end_min > e.start_min {
        minute >= e.start_min && minute < e.end_min
    } else {
        minute >= e.start_min || minute < e.end_min
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Guess {
    pub station: String,
    pub why: String,
    pub score: f32,
}

#[derive(Debug, Clone, Default)]
pub struct IdentInput {
    pub khz: f64,
    pub utc_minute: i32,
    pub weekday_mon0: u32,
    /// ISO 639-1 from a speech model; "" when none (the Rust port has none).
    pub language: String,
    pub language_prob: f32,
    pub interval_signal: bool,
    pub interval_print: Vec<f32>,
}

/// The schedule and the taught interval signals.
#[derive(Debug, Clone, Default)]
pub struct SwIdent {
    sched: Vec<SchedEntry>,
    taught: Vec<(String, Vec<f32>)>,
}

/// At most this many schedule entries are kept (an EiBi file has about 10 000).
pub const MAX_ENTRIES: usize = 200_000;

impl SwIdent {
    pub fn add_schedule(&mut self, e: Vec<SchedEntry>) {
        let room = MAX_ENTRIES.saturating_sub(self.sched.len());
        self.sched.extend(e.into_iter().take(room));
    }
    pub fn clear_schedule(&mut self) {
        self.sched.clear();
    }
    pub fn schedule_size(&self) -> usize {
        self.sched.len()
    }
    pub fn teach_interval(&mut self, name: &str, print: Vec<f32>) {
        if self.taught.len() < 1000 && !print.is_empty() {
            self.taught.push((name.to_string(), print));
        }
    }
    pub fn taught(&self) -> usize {
        self.taught.len()
    }
    /// The schedule entries within 2.5 kHz that are on the air now.
    pub fn on_now<'a>(
        &'a self,
        khz: f64,
        minute: i32,
        day: u32,
    ) -> impl Iterator<Item = &'a SchedEntry> + 'a {
        self.sched
            .iter()
            .filter(move |e| (e.khz - khz).abs() <= 2.5 && on_air(e, minute, day))
    }
    /// Best first; empty when nothing fits.
    pub fn guess(&self, inp: &IdentInput) -> Vec<Guess> {
        let mut out = Vec::new();
        for e in self.on_now(inp.khz, inp.utc_minute, inp.weekday_mon0) {
            let mut g = Guess {
                station: e.station.clone(),
                why: "schedule".into(),
                score: 0.6,
            };
            if !inp.language.is_empty() && !e.lang.is_empty() {
                if e.lang == inp.language {
                    g.score += 0.3 * (inp.language_prob + 0.2).min(1.0);
                    g.why += &format!(", language {}", inp.language);
                } else {
                    g.score -= 0.3;
                }
            }
            out.push(g);
        }
        if inp.interval_signal && !inp.interval_print.is_empty() {
            for (name, print) in &self.taught {
                let m = IntervalDetector::matches(print, &inp.interval_print);
                if m >= 0.75 {
                    out.push(Guess {
                        station: name.clone(),
                        why: "interval signal".into(),
                        score: 0.4 + 0.5 * m,
                    });
                }
            }
        }
        if out.is_empty() && !inp.language.is_empty() {
            out.push(Guess {
                station: format!("broadcast in {}", inp.language),
                why: "language".into(),
                score: 0.2,
            });
        }
        out.sort_by(|a, b| b.score.total_cmp(&a.score));
        out
    }
}

/// A signal that repeats over and over (an interval signal): found from the self-similarity of its 12-note chroma.
pub struct IntervalDetector {
    rate: usize,
    hop: usize,
    n: usize,
    buf: Vec<f32>,
    fill: usize,
    chroma: VecDeque<[f32; 12]>,
    period: f32,
    strength: f32,
    period_frames: usize,
    since: u64,
    fft: FftPlan,
    z: Vec<Complex32>,
}

mod interval_detector;

pub use interval_detector::*;

#[cfg(test)]
mod tests;
