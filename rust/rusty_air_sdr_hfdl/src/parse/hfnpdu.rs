// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The HFNPDU of an HFDL data LPDU: performance data, frequency data, the system table and its request, and the position and time fields they share.

use super::{d2, fx, gs_name, id, khz_mask, line, u, Msg};
use rusty_air_sdr_common::text::Str;

fn coord_deg(raw: u32) -> f64 {
    let mut v = (raw & 0xF_FFFF) as i32;
    if v & 0x8_0000 != 0 {
        v -= 0x10_0000;
    }
    v as f64 * 180.0 / 524288.0
}

/// A flight id, latitude, longitude (20-bit two's complement, 180 / 2^19 degrees per step) and UTC time (2 s steps) at `h[2..15]` of a performance / frequency
/// data HFNPDU (`h` has at least 15 octets).
fn read_pos_time(h: &[u8], m: &mut Msg, what: &str) {
    let mut fl = [0u8; 6];
    let mut n = 0;
    for &c in &h[2..8] {
        if (0x20..0x7F).contains(&c) {
            fl[n] = c;
            n += 1;
        }
    }
    let mut a = 0;
    while n > a && fl[n - 1] == b' ' {
        n -= 1;
    }
    while a < n && fl[a] == b' ' {
        a += 1;
    }
    let fl = &fl[a..n];
    let la = h[8] as u32 | (h[9] as u32) << 8 | (h[10] as u32 & 0xF) << 16;
    let lo = (h[10] as u32 & 0xF0) >> 4 | (h[11] as u32) << 4 | (h[12] as u32) << 12;
    let t = (h[13] as i32 | (h[14] as i32) << 8) * 2;
    m.flight.set(fl);
    m.lat = coord_deg(la);
    m.lon = coord_deg(lo);
    m.has_pos = (m.lat.abs() <= 90.0 && m.lon.abs() <= 180.0 && !(la == 0 && lo == 0)) as u8;
    m.pos_kind.set(what.as_bytes());
    m.utc_sec = t;
    let (lat, lon) = (m.lat, m.lon);
    line(m, |w| {
        w.str(what);
        w.str(": flight ");
        if fl.is_empty() {
            w.byte(b'-');
        } else {
            w.bytes(fl);
        }
        w.str(", position ");
        fx(w, 4, lat);
        w.byte(b' ');
        fx(w, 4, lon);
        w.str(", time ");
        d2(w, t / 3600 % 24);
        w.byte(b':');
        d2(w, t % 3600 / 60);
        w.byte(b':');
        d2(w, t % 60);
        w.str(" UTC");
    });
}

/// The HFNPDU at the start of `h` (`base`: its offset in the PDU).
pub(super) fn read_hfnpdu(h: &[u8], base: usize, m: &mut Msg) {
    let n = h.len();
    if n < 2 || h[0] != 0xFF {
        m.summary.write(|w| {
            w.bytes(m.kind.as_bytes());
            w.str(" (");
            w.udec(n as u64);
            w.str(" octets, not an HFNPDU)");
        });
        line(m, |w| {
            w.str("  ");
            w.udec(n as u64);
            w.str(" octets of user data");
        });
        return;
    }
    match h[1] {
        0xFF => {
            m.hfnpdu.set(b"ACARS");
            m.acars = 1;
            m.acars_at = (base + 2) as i32;
            m.acars_len = (n - 2) as i32;
        }
        0xD1 => {
            m.hfnpdu.set(b"Performance data");
            if n < 47 {
                m.summary.set(b"Performance data (short)");
                return;
            }
            read_pos_time(h, m, "Performance data");
            line(m, |w| {
                w.str("  version ");
                id(w, u(h, 15));
                w.str(", flight leg ");
                id(w, u(h, 16));
                w.str(", ground station ");
                gs_name(w, u(h, 17) & 0x7F);
                w.str(", frequency id ");
                id(w, u(h, 18));
            });
            line(m, |w| {
                w.str("  MPDUs received 1800/1200/600/300:");
                for i in 27..31 {
                    w.byte(b' ');
                    id(w, u(h, i));
                }
                w.str(", with errors");
                for i in 31..35 {
                    w.byte(b' ');
                    id(w, u(h, i));
                }
                w.str("; SPDUs received ");
                id(w, u(h, 35) | u(h, 36) << 8);
                w.str(", missed ");
                id(w, u(h, 37));
            });
            let (fl, lat, lon) = (m.flight, m.lat, m.lon);
            m.summary.write(|w| {
                w.str("Performance data ");
                w.bytes(fl.as_bytes());
                w.str("  ");
                fx(w, 3, lat);
                w.byte(b' ');
                fx(w, 3, lon);
            });
        }
        0xD5 => {
            m.hfnpdu.set(b"Frequency data");
            if n < 15 {
                m.summary.set(b"Frequency data (short)");
                return;
            }
            read_pos_time(h, m, "Frequency data");
            let mut cnt = 0;
            let mut p = 15;
            while p + 6 <= n && cnt < 6 {
                let gs = u(h, p) & 0x7F;
                let heard = h[p + 1] as u32 | (h[p + 2] as u32) << 8 | (h[p + 3] as u32 & 0xF) << 16;
                let tuned = (h[p + 3] as u32 & 0xF0) >> 4 | (h[p + 4] as u32) << 4 | (h[p + 5] as u32) << 12;
                line(m, |w| {
                    w.str("  station ");
                    gs_name(w, gs);
                    w.str(": heard on ");
                    khz_mask(w, gs, heard);
                    w.str(" kHz, listening on ");
                    khz_mask(w, gs, tuned);
                    w.str(" kHz");
                });
                p += 6;
                cnt += 1;
            }
            let (fl, lat, lon) = (m.flight, m.lat, m.lon);
            m.summary.write(|w| {
                w.str("Frequency data ");
                w.bytes(fl.as_bytes());
                w.str("  ");
                fx(w, 3, lat);
                w.byte(b' ');
                fx(w, 3, lon);
                w.str(", ");
                id(w, cnt);
                w.str(" station");
                if cnt != 1 {
                    w.byte(b's');
                }
                w.str(" heard");
            });
        }
        0xD0 => {
            m.hfnpdu.set(b"System table");
            if n >= 5 {
                let mut s: Str<96> = Str::default();
                s.write(|w| {
                    w.str("System table part ");
                    id(w, u(h, 2) & 0xF);
                    w.str(" of ");
                    id(w, (u(h, 2) >> 4) + 1);
                    w.str(", version ");
                    id(w, (u(h, 3) >> 4) | u(h, 4) << 4);
                });
                m.summary.set(s.as_bytes());
                line(m, |w| {
                    w.str("  ");
                    w.bytes(s.as_bytes());
                });
            }
        }
        0xD2 => {
            m.hfnpdu.set(b"System table request");
            m.summary.set(b"System table request");
        }
        0xDE => {
            m.hfnpdu.set(b"Delayed echo");
            m.summary.set(b"Delayed echo");
        }
        t => {
            m.hfnpdu.set(b"HFNPDU");
            m.summary.write(|w| {
                w.str("HFNPDU type 0x");
                w.hex(t as u64, 2, true);
                w.str(" (");
                w.udec(n as u64);
                w.str(" octets)");
            });
        }
    }
}
