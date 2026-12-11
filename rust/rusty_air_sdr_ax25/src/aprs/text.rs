// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The summary text of an APRS packet: latitude and longitude text and the one-line position summaries.

use super::Info;
use crate::arena::{Arena, Span};

/// ` [sym]` text of a position: "25.2000N 55.3000E [/>] 12 kn 270 deg 100 m".
pub(super) fn put_pos_text(a: &mut Arena, o: &Info) {
    put_lat(a, o.lat);
    a.byte(b' ');
    put_lon(a, o.lon);
    if o.sym_table != 0 && o.sym_code != 0 {
        a.put(b" [");
        a.byte(o.sym_table);
        a.byte(o.sym_code);
        a.byte(b']');
    }
    if o.has_speed && o.speed_knots >= 0.5 {
        a.byte(b' ');
        a.fixed(0, o.speed_knots);
        a.put(b" kn");
    }
    if o.has_course && o.has_speed && o.speed_knots >= 0.5 {
        a.byte(b' ');
        a.fixed(0, f64::from(o.course_deg));
        a.put(b" deg");
    }
    if o.has_alt {
        a.byte(b' ');
        a.fixed(0, o.alt_m);
        a.put(b" m");
    }
}

/// "%.4f" of |v| followed by the hemisphere letter.
fn put_deg(a: &mut Arena, v: f64, neg: u8, pos: u8) {
    a.fixed(4, f64::from_bits(v.to_bits() & !(1u64 << 63)));
    a.byte(if v < 0.0 { neg } else { pos });
}

/// Latitude as "25.2000N".
pub fn put_lat(a: &mut Arena, v: f64) {
    put_deg(a, v, b'S', b'N');
}

/// Longitude as "55.3000E".
pub fn put_lon(a: &mut Arena, v: f64) {
    put_deg(a, v, b'W', b'E');
}

/// Starts a summary: the text up to the current end becomes `o.summary` with `end_summary`.
pub(super) fn put_name_pos(a: &mut Arena, o: &Info, prefix: &[u8], name: Span) {
    a.put(prefix);
    a.put_span(name);
    a.put(if o.live { b" " } else { b" (killed) " });
    put_pos_text(a, o);
    if o.comment.len > 0 {
        a.byte(b' ');
        a.put_span(o.comment);
    }
}
