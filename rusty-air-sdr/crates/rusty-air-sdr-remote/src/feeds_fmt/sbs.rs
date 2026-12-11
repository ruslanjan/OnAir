// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

// ---------------------------------------------------------------- dates

/// (year, month, day, hour, minute, second, millisecond) in UTC.
pub fn utc_parts(wall_ms: i64) -> (i64, u32, u32, u32, u32, u32, u32) {
    let secs = wall_ms.div_euclid(1000);
    let ms = wall_ms.rem_euclid(1000) as u32;
    let days = secs.div_euclid(86400);
    let sod = secs.rem_euclid(86400) as u32;
    // civil from days (H. Hinnant)
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    let y = yoe + era * 400 + i64::from(m <= 2);
    (y, m, d, sod / 3600, sod / 60 % 60, sod % 60, ms)
}

/// The SBS message type of a Mode S message (0: none).
pub fn sbs_type(m: &ModeS) -> u32 {
    match m.df {
        17 | 18 => match m.tc {
            1..=4 => 1,
            5..=8 => 2,
            9..=18 | 20..=22 => 3,
            19 => 4,
            _ => 0,
        },
        4 | 20 => 5,
        5 | 21 => 6,
        0 | 16 => 7,
        11 => 8,
        _ => 0,
    }
}

/// One SBS-1 (BaseStation, port 30003) line with CR LF, or "" when the
/// message has no SBS type. The time is UTC.
pub fn sbs_line(m: &ModeS, wall_ms: i64) -> String {
    let ty = sbs_type(m);
    if ty == 0 || m.icao == 0 {
        return String::new();
    }
    let (y, mo, d, h, mi, s, ms) = utc_parts(wall_ms);
    let when = format!("{y:04}/{mo:02}/{d:02},{h:02}:{mi:02}:{s:02}.{ms:03}");
    let mut f: [String; 12] = Default::default();
    let [call, alt, gs, trk, lat, lon, vr, sq, alert, emerg, spi, gnd] = &mut f;
    if ty == 1
        && let Some(c) = &m.callsign
    {
        *call = c.trim_end_matches([' ', '_', '@']).to_owned();
    }
    if let Some(a) = m.altitude_ft
        && !matches!(ty, 1 | 2 | 4)
    {
        *alt = a.to_string();
    }
    if ty == 2 || ty == 4 {
        if let Some(v) = m.speed_kt {
            *gs = format!("{v:.0}");
        }
        if let Some(t) = m.track_deg {
            *trk = format!("{t:.0}");
        }
    }
    if ty == 4
        && let Some(v) = m.vrate_fpm
    {
        *vr = v.to_string();
    }
    if (ty == 2 || ty == 3)
        && let Some((la, lo)) = m.position
    {
        *lat = format!("{la:.5}");
        *lon = format!("{lo:.5}");
    }
    if ty == 6
        && let Some(q) = m.squawk
    {
        *sq = format!("{q:04}");
    }
    if ty == 5 || ty == 6 {
        *alert = if m.alert { "-1" } else { "0" }.into();
        *spi = if m.spi { "-1" } else { "0" }.into();
        let e = ty == 6 && matches!(m.squawk, Some(7500 | 7600 | 7700));
        *emerg = if e { "-1" } else { "0" }.into();
    }
    *gnd = if m.ground { "-1" } else { "0" }.into();
    let hex = format!(
        "{}{:06X}",
        if m.non_icao { "~" } else { "" },
        m.icao & 0xFF_FFFF
    );
    format!("MSG,{ty},1,1,{hex},1,{when},{when},{}\r\n", f.join(","))
}

/// The Beast signal byte of a level in dBFS.
pub fn beast_signal(level_dbfs: f32) -> u8 {
    let a = 10f64.powf(f64::from(level_dbfs) / 20.0) * 255.0;
    if a.is_finite() {
        a.clamp(0.0, 255.0).round() as u8
    } else {
        0
    }
}

/// One Beast binary frame: 0x1A, '2' (7 bytes) or '3' (14 bytes), a 48-bit
/// 12 MHz time stamp, the signal byte, the message; every 0x1A after the
/// first is doubled.
pub fn beast_frame(bytes: &[u8], ts12: u64, signal: u8) -> Vec<u8> {
    let n = if bytes.len() <= 7 { 7 } else { 14 };
    let mut o = Vec::with_capacity(2 + 2 * (7 + n));
    o.push(0x1A);
    o.push(if n == 7 { b'2' } else { b'3' });
    let mut put = |b: u8| {
        o.push(b);
        if b == 0x1A {
            o.push(0x1A);
        }
    };
    for i in (0..6).rev() {
        put((ts12 >> (8 * i)) as u8);
    }
    put(signal);
    for i in 0..n {
        put(bytes.get(i).copied().unwrap_or(0));
    }
    o
}

// ---------------------------------------------------------------- APRS

/// A KISS data frame on port 0.
pub fn kiss_frame(d: &[u8]) -> Vec<u8> {
    let mut o = Vec::with_capacity(d.len() + 8);
    o.extend_from_slice(&[0xC0, 0x00]);
    for &b in d {
        match b {
            0xC0 => o.extend_from_slice(&[0xDB, 0xDC]),
            0xDB => o.extend_from_slice(&[0xDB, 0xDD]),
            _ => o.push(b),
        }
    }
    o.push(0xC0);
    o
}

/// One AX.25 address field (7 bytes): "N0CALL-9", a `*` marks a repeated digipeater.
fn ax25_addr(call: &str, last: bool, cmd_bit: bool) -> Option<[u8; 7]> {
    let (c, h) = match call.strip_suffix('*') {
        Some(c) => (c, true),
        None => (call, false),
    };
    let (base, ssid) = match c.split_once('-') {
        Some((b, s)) => (b, s.parse::<u8>().ok().filter(|v| *v <= 15)?),
        None => (c, 0),
    };
    if base.is_empty() || base.len() > 6 || !base.bytes().all(|b| b.is_ascii_alphanumeric()) {
        return None;
    }
    let mut a = [b' ' << 1; 7];
    for (i, b) in base.bytes().enumerate() {
        a[i] = b.to_ascii_uppercase() << 1;
    }
    a[6] = 0x60 | (ssid << 1) | u8::from(last);
    if h || cmd_bit {
        a[6] |= 0x80;
    }
    Some(a)
}

/// An AX.25 UI frame (no FCS) of a TNC2 packet: destination, source, path,
/// control 0x03, PID 0xF0, the information field. None for a bad address.
pub fn ax25_ui(from: &str, to: &str, path: &str, info: &[u8]) -> Option<Vec<u8>> {
    let digis: Vec<&str> = path.split(',').filter(|s| !s.is_empty()).collect();
    if digis.len() > 8 {
        return None;
    }
    let mut o = Vec::with_capacity(16 + 7 * digis.len() + 2 + info.len());
    o.extend_from_slice(&ax25_addr(to, false, true)?);
    o.extend_from_slice(&ax25_addr(from, digis.is_empty(), false)?);
    for (i, d) in digis.iter().enumerate() {
        o.extend_from_slice(&ax25_addr(d, i + 1 == digis.len(), false)?);
    }
    o.extend_from_slice(&[0x03, 0xF0]);
    o.extend_from_slice(info);
    Some(o)
}

/// The APRS-IS line of a heard packet (q construct qAR), or "" when it must
/// not be gated (third-party traffic, queries, TCPIP / NOGATE / RFONLY paths,
/// not a UI frame with PID F0, or no call sign set).
pub fn aprs_is_line(
    from: &str,
    to: &str,
    path: &str,
    info: &str,
    my_call: &str,
    ui_f0: bool,
) -> String {
    if !ui_f0 || from.is_empty() || to.is_empty() || my_call.is_empty() {
        return String::new();
    }
    let body = info.split(['\r', '\n']).next().unwrap_or("");
    if body.is_empty() || body.starts_with('}') || body.starts_with('?') {
        return String::new();
    }
    let mut p = String::new();
    if !path.is_empty() {
        for tok in path.split(',') {
            let bare = tok.trim_end_matches('*').to_ascii_uppercase();
            if matches!(bare.as_str(), "TCPIP" | "TCPXX" | "NOGATE" | "RFONLY")
                || bare.starts_with("TCPIP")
                || (bare.len() == 3 && bare.starts_with("QA"))
            {
                return String::new();
            }
            if !tok.is_empty() {
                p.push(',');
                p.push_str(tok);
            }
        }
    }
    format!(
        "{from}>{to}{p},qAR,{}:{body}\r\n",
        my_call.to_ascii_uppercase()
    )
}

/// The APRS-IS login line.
pub fn aprs_is_login(call: &str, pass: &str) -> String {
    format!(
        "user {} pass {pass} vers RustyAirSDR {VERSION}\r\n",
        call.to_ascii_uppercase()
    )
}
