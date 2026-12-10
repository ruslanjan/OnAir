// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The extensions inside an APRS comment: altitude, PHG, RNG, DFS, course and speed, and the !DAO! extra position digits.

use super::{all_digits, atoi_simple, Info};
use crate::arena::{Arena, Span};

/// Course / speed `DDD/SSS` at the start of a comment (not for weather stations) and `/A=aaaaaa` (feet) anywhere. Returns the comment without
/// the course / speed prefix.
pub(super) fn comment_extras<'a>(o: &mut Info, comment: &'a [u8]) -> &'a [u8] {
    let mut c = comment;
    if c.len() >= 7 && c[3] == b'/' && all_digits(c, 0, 3) && all_digits(c, 4, 3) && o.sym_code != b'_' {
        o.has_course = true;
        o.course_deg = atoi_simple(&c[..3]);
        o.has_speed = true;
        o.speed_knots = f64::from(atoi_simple(&c[4..7]));
        c = &c[7..];
    }
    if let Some(a) = c.windows(3).position(|w| w == b"/A=") {
        if a + 9 <= c.len() {
            let v = &c[a + 3..a + 9];
            let ok = v.iter().enumerate().all(|(i, &ch)| ch.is_ascii_digit() || (i == 0 && ch == b'-'));
            if ok {
                o.has_alt = true;
                o.alt_m = f64::from(atoi_simple(v)) * 0.3048;
            }
        }
    }
    c
}

/// PHG / RNG data extension at the start of the comment (APRS101 ch. 7) and !DAO! precision anywhere in it (WB4APR datum note): the text of the extension
/// goes in front of the comment that remains; the DAO adds its digits to `lat` and `lon`.
pub(super) fn comment_data_ext(o: &mut Info, comment: &[u8], arena: &mut Arena) -> Span {
    let mut before: &[u8] = comment;
    let mut after: &[u8] = &[];
    if let Some(p) = comment.windows(5).position(|w| {
        w[0] == b'!' && w[4] == b'!' && w[1].is_ascii_alphabetic() && w[2..4].iter().all(|b| b.is_ascii_graphic() || *b == b' ')
    }) {
        let (d, a, b) = (comment[p + 1], comment[p + 2], comment[p + 3]);
        if o.has_pos {
            let (da, db) = if d.is_ascii_uppercase() { (dao_upper(a), dao_upper(b)) } else { (dao_lower(a), dao_lower(b)) };
            o.lat += if o.lat < 0.0 { -da } else { da };
            o.lon += if o.lon < 0.0 { -db } else { db };
        }
        before = &comment[..p];
        after = &comment[p + 5..];
    }
    let start = arena.mark();
    let mut head: &[u8] = before;
    if head.len() >= 7 && head[0..3] == *b"PHG" && all_digits(head, 3, 4) {
        let p = u32::from(head[3] - b'0');
        let h = 10u32 << u32::from(head[4] - b'0');
        let g = head[5] - b'0';
        let d = head[6] - b'0';
        arena.put(b"PHG ");
        arena.fixed(0, f64::from(p * p));
        arena.put(b" W, ");
        arena.fixed(0, f64::from(h));
        arena.put(b" ft HAAT, ");
        arena.fixed(0, f64::from(g));
        arena.put(b" dB, ");
        if d == 0 {
            arena.put(b"omni");
        } else {
            arena.put(b"directional to ");
            arena.fixed(0, f64::from(d.min(8)) * 45.0);
        }
        head = &head[7..];
        if !head.is_empty() || !after.is_empty() {
            arena.put(b", ");
        }
    } else if head.len() >= 7 && head[0..3] == *b"RNG" && all_digits(head, 3, 4) {
        arena.put(b"range ");
        arena.fixed(0, f64::from(atoi_simple(&head[3..7])));
        arena.put(b" mi");
        head = &head[7..];
        if !head.is_empty() || !after.is_empty() {
            arena.put(b", ");
        }
    }
    arena.put(head);
    arena.put(after);
    arena.since(start)
}

fn dao_upper(c: u8) -> f64 {
    if c.is_ascii_digit() {
        f64::from(c - b'0') * 0.001 / 60.0
    } else {
        0.0
    }
}

fn dao_lower(c: u8) -> f64 {
    if (33..=123).contains(&c) {
        f64::from(c - 33) * 1.1 * 0.0001 / 60.0
    } else {
        0.0
    }
}
