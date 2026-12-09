// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small text helpers that read numbers as the C library does (the leading
//! number of a text; 0 when there is none).

/// The leading integer of a text ("12abc" -> 12, "x" -> 0).
pub fn atoi(s: &str) -> i64 {
    let t = s.trim_start();
    let b = t.as_bytes();
    let mut end = 0;
    if end < b.len() && (b[end] == b'-' || b[end] == b'+') {
        end += 1;
    }
    while end < b.len() && b[end].is_ascii_digit() {
        end += 1;
    }
    t[..end].parse().unwrap_or(0)
}

/// The leading decimal number of a text ("-12.5e1x" -> -125); 0 when none.
pub fn atof(s: &str) -> f64 {
    let t = s.trim_start();
    let b = t.as_bytes();
    let mut end = 0;
    let mut best = 0;
    if end < b.len() && (b[end] == b'-' || b[end] == b'+') {
        end += 1;
    }
    let mut digits = false;
    while end < b.len() && b[end].is_ascii_digit() {
        end += 1;
        digits = true;
    }
    if end < b.len() && b[end] == b'.' {
        end += 1;
        while end < b.len() && b[end].is_ascii_digit() {
            end += 1;
            digits = true;
        }
    }
    if digits {
        best = end;
        if end < b.len() && (b[end] == b'e' || b[end] == b'E') {
            let mut e = end + 1;
            if e < b.len() && (b[e] == b'-' || b[e] == b'+') {
                e += 1;
            }
            let s0 = e;
            while e < b.len() && b[e].is_ascii_digit() {
                e += 1;
            }
            if e > s0 {
                best = e;
            }
        }
    }
    let v: f64 = t[..best].parse().unwrap_or(0.0);
    if v.is_finite() { v } else { 0.0 }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn numbers() {
        assert_eq!(atoi(" 12ab"), 12);
        assert_eq!(atoi("-3"), -3);
        assert_eq!(atoi("x"), 0);
        assert_eq!(atof("-12.5e1x"), -125.0);
        assert_eq!(atof("7.150"), 7.15);
        assert_eq!(atof(".5"), 0.5);
        assert_eq!(atof("-"), 0.0);
        assert_eq!(atof("1e999"), 0.0);
    }
}
