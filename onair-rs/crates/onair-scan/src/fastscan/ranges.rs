// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Frequency ranges as the user types them ("118-137, 156.8" in MHz), C++
//! `fastscan/profile.cpp` (`parseRanges`, `formatRanges`) and `hits.h`.

use serde::{Deserialize, Serialize};

/// A frequency range in Hz (both ends included).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct FreqRange {
    pub lo_hz: f64,
    pub hi_hz: f64,
}

impl FreqRange {
    pub fn new(lo_hz: f64, hi_hz: f64) -> FreqRange {
        FreqRange { lo_hz, hi_hz }
    }
    pub fn contains(&self, hz: f64) -> bool {
        hz >= self.lo_hz && hz <= self.hi_hz
    }
    pub fn width(&self) -> f64 {
        self.hi_hz - self.lo_hz
    }
}

/// True when `hz` is in one of the ranges.
pub fn in_ranges(r: &[FreqRange], hz: f64) -> bool {
    r.iter().any(|x| x.contains(hz))
}

/// The lowest and the highest frequency of the ranges.
pub fn span_of(r: &[FreqRange]) -> Option<FreqRange> {
    let lo = r.iter().map(|x| x.lo_hz).reduce(f64::min)?;
    let hi = r.iter().map(|x| x.hi_hz).reduce(f64::max)?;
    Some(FreqRange::new(lo, hi))
}

fn number(s: &str) -> Option<f64> {
    s.trim().parse::<f64>().ok().filter(|v| v.is_finite())
}

/// "88-108, 121.5, 1090" (MHz) to ranges in Hz. A single number is a range
/// of +-`point_khz` round it. Bad parts, reversed ranges and empty parts
/// are ignored.
pub fn parse_ranges(text: &str, point_khz: f64) -> Vec<FreqRange> {
    let mut out = Vec::new();
    for part in text.split([',', ';', '\n']) {
        let part = part.trim();
        if part.is_empty() {
            continue;
        }
        // a '-' at the start would be a sign
        let dash = part.char_indices().skip(1).find(|&(_, c)| c == '-');
        if let Some((d, _)) = dash {
            let (Some(a), Some(b)) = (number(&part[..d]), number(&part[d + 1..])) else {
                continue;
            };
            if b < a || a <= 0.0 {
                continue;
            }
            out.push(FreqRange::new(a * 1e6, b * 1e6));
        } else if let Some(a) = number(part).filter(|&a| a > 0.0) {
            out.push(FreqRange::new(
                a * 1e6 - point_khz * 1e3,
                a * 1e6 + point_khz * 1e3,
            ));
        }
    }
    out
}

/// Ranges to the text form ("88-108, 118-137", MHz).
pub fn format_ranges(r: &[FreqRange]) -> String {
    r.iter()
        .map(|x| format!("{}-{}", fmt_g(x.lo_hz / 1e6), fmt_g(x.hi_hz / 1e6)))
        .collect::<Vec<_>>()
        .join(", ")
}

/// A number with at most six decimals and no trailing zeros.
pub(crate) fn fmt_g(v: f64) -> String {
    let s = format!("{v:.6}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    s.to_string()
}
