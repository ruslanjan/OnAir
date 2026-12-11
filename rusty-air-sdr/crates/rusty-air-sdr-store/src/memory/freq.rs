// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Memory {
    pub fn new(name: &str, freq_hz: u64, mode: &str) -> Memory {
        Memory {
            name: name.into(),
            freq_hz,
            mode: mode.into(),
            family: -1,
            ..Default::default()
        }
    }
}

impl LoadReport {
    pub fn ok(&self) -> bool {
        self.error.is_none()
    }
}

impl Default for MemoryBank {
    fn default() -> Self {
        MemoryBank {
            v: Vec::new(),
            next_id: 1,
        }
    }
}

pub(super) fn lower(s: &str) -> String {
    s.to_lowercase()
}

/// True when the comma separated `list` holds `word` (case-insensitive).
pub fn has_word(list: &str, word: &str) -> bool {
    let w = lower(word.trim());
    list.split(',').any(|t| {
        let t = t.trim();
        !t.is_empty() && lower(t) == w
    })
}

/// "162.400": MHz with at least 3 decimals, up to 6 when needed.
pub fn freq_mhz_text(hz: u64) -> String {
    let mut s = format!("{}.{:06}", hz / 1_000_000, hz % 1_000_000);
    let dot = s.find('.').unwrap_or(0);
    while s.len() - dot - 1 > 3 && s.ends_with('0') {
        s.pop();
    }
    s
}

/// Read a frequency: "162.4", "162,4", "162.4 MHz", "146520 kHz",
/// "7074000". A bare number below 30000 is MHz, from 30000 up it is Hz.
pub fn parse_freq(text: &str) -> Option<u64> {
    let s: String = text.replace(',', ".");
    let s = s.trim_start_matches([' ', '\t', '"']);
    let end = s
        .char_indices()
        .find(|(i, c)| {
            !(c.is_ascii_digit() || *c == '.' || ((*c == '-' || *c == '+') && *i == 0))
                && !((*c == 'e' || *c == 'E') && *i > 0)
        })
        .map(|(i, _)| i)
        .unwrap_or(s.len());
    let v: f64 = s[..end].parse().ok()?;
    if v.is_nan() || v <= 0.0 || v > 1e13 {
        return None;
    }
    let unit: String = s[end..]
        .chars()
        .filter(|c| !c.is_whitespace() && *c != '"')
        .collect::<String>()
        .to_lowercase();
    let hz = match unit.as_str() {
        "ghz" => v * 1e9,
        "mhz" | "m" => v * 1e6,
        "khz" | "k" => v * 1e3,
        "hz" => v,
        "" => {
            if v < 30_000.0 {
                v * 1e6
            } else {
                v
            }
        }
        _ => return None,
    };
    (1.0..1e13).contains(&hz).then_some((hz + 0.5) as u64)
}
