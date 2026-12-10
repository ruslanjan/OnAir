// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// acarsdec's JSON (as acarshub reads it).
pub fn acars_json(m: &Acars, station: &str) -> String {
    let mut o = format!(
        "{{\"timestamp\":{:.3},\"station_id\":{},\"channel\":0,\"freq\":{:.3},\"level\":{:.1},\"error\":{}",
        m.wall_time,
        json_string(station),
        m.freq_hz / 1e6,
        m.level_db,
        m.errors
    );
    let s = |o: &mut String, k: &str, v: &str| *o += &format!(",\"{k}\":{}", json_string(v));
    if let Some(c) = m.mode {
        s(&mut o, "mode", &c.to_string());
    }
    s(&mut o, "label", &m.label);
    if let Some(c) = m.block_id {
        s(&mut o, "block_id", &c.to_string());
    }
    match m.ack {
        None | Some('!') => o += ",\"ack\":false",
        Some(c) => s(&mut o, "ack", &c.to_string()),
    }
    if !m.reg.is_empty() {
        s(&mut o, "tail", &m.reg);
    }
    if m.downlink {
        if !m.flight.is_empty() {
            s(&mut o, "flight", &m.flight);
        }
        if !m.msg_num.is_empty() {
            s(&mut o, "msgno", &m.msg_num);
        }
    }
    if !m.text.is_empty() {
        s(&mut o, "text", &m.text);
    }
    if m.final_block {
        o += ",\"end\":true";
    }
    o += &format!(",\"app\":{{\"name\":\"RustyAirSDR\",\"ver\":\"{VERSION}\"}}}}");
    o
}

fn nmea_line(body: &str) -> String {
    let cs = body.bytes().fold(0u8, |a, b| a ^ b);
    format!("${body}*{cs:02X}\r\n")
}

fn lat_lon_nmea(lat: f64, lon: f64) -> (String, char, String, char) {
    let ns = if lat >= 0.0 { 'N' } else { 'S' };
    let ew = if lon >= 0.0 { 'E' } else { 'W' };
    let (lat, lon) = (lat.abs(), lon.abs());
    let (ld, od) = (lat.trunc(), lon.trunc());
    (
        format!("{:02}{:07.4}", ld as i32, (lat - ld) * 60.0),
        ns,
        format!("{:03}{:07.4}", od as i32, (lon - od) * 60.0),
        ew,
    )
}

fn hms(f: &GnssFix) -> String {
    f.time.map_or(String::new(), |(_, _, _, h, m, s)| {
        format!("{h:02}{m:02}{s:06.3}")
    })
}

/// RMC, or "" without a fix.
pub fn gnss_rmc(f: &GnssFix) -> String {
    if !f.valid {
        return String::new();
    }
    let (la, ns, lo, ew) = lat_lon_nmea(f.lat, f.lon);
    let (kn, cog) = f.velocity.map_or((0.0, 0.0), |(v, c)| (v * 1.943844, c));
    let dmy = f.time.map_or(String::new(), |(y, mo, d, ..)| {
        format!("{d:02}{mo:02}{:02}", if y >= 0 { y % 100 } else { 0 })
    });
    nmea_line(&format!(
        "GPRMC,{},A,{la},{ns},{lo},{ew},{kn:.2},{cog:.2},{dmy},,,A",
        hms(f)
    ))
}

/// GGA, or "" without a fix.
pub fn gnss_gga(f: &GnssFix) -> String {
    if !f.valid {
        return String::new();
    }
    let (la, ns, lo, ew) = lat_lon_nmea(f.lat, f.lon);
    nmea_line(&format!(
        "GPGGA,{},{la},{ns},{lo},{ew},1,{:02},{:.1},{:.1},M,0.0,M,,",
        hms(f),
        f.n_sats.clamp(0, 12),
        if f.hdop > 0.0 { f.hdop } else { 99.9 },
        f.height_m
    ))
}

/// GSA: one sentence, or one per NMEA 4.10 system (with its system ID) when
/// the fix uses more than one. "" without a fix.
pub fn gnss_gsa(f: &GnssFix) -> String {
    if !f.valid {
        return String::new();
    }
    let system = |n: i32| match n {
        ..=64 => 1,
        65..=96 => 2,
        401.. => 4,
        301.. => 3,
        _ => 5,
    };
    let in_sys = |n: i32| {
        if n >= 401 {
            n - 400
        } else if n >= 301 {
            n - 300
        } else {
            n
        }
    };
    let mut ids: [Vec<i32>; 6] = Default::default();
    for &n in f.used_prns.iter().filter(|n| **n > 0) {
        ids[system(n)].push(in_sys(n));
    }
    let groups = ids.iter().filter(|v| !v.is_empty()).count();
    let d = |v: f32| if v > 0.0 { v } else { 99.9 };
    let dops = format!(",{:.1},{:.1},{:.1}", d(f.pdop), d(f.hdop), d(f.vdop));
    let line = |talker: &str, v: &[i32], sys: usize| {
        let mut v = v.to_vec();
        v.sort_unstable();
        let mut b = format!("{talker}GSA,A,3");
        for i in 0..12 {
            b.push(',');
            if let Some(x) = v.get(i) {
                b += &format!("{x:02}");
            }
        }
        b += &dops;
        if sys > 0 {
            b += &format!(",{sys}");
        }
        nmea_line(&b)
    };
    if groups == 0 {
        return line("GP", &[], 0);
    }
    let mut out = String::new();
    for (s, v) in ids.iter().enumerate().skip(1) {
        if !v.is_empty() {
            let talker = if groups == 1 && s == 1 { "GP" } else { "GN" };
            out += &line(talker, v, if groups > 1 { s } else { 0 });
        }
    }
    out
}

/// GSV: the satellites in view, one group per constellation, four a sentence.
pub fn gnss_gsv(f: &GnssFix) -> String {
    if !f.valid {
        return String::new();
    }
    const TALKER: [&str; 5] = ["GP", "GL", "GA", "GB", "GQ"];
    const SIGNAL: [u32; 5] = [1, 1, 7, 1, 1];
    let mut group: [Vec<(i32, &SkySat)>; 5] = Default::default();
    for s in &f.sky {
        let g = match s.sys {
            GPS | SBAS => 0,
            GLONASS => 1,
            GALILEO => 2,
            BEIDOU => 3,
            QZSS => 4,
            _ => continue,
        };
        if s.sys == SBAS && !(120..=151).contains(&s.prn) {
            continue;
        }
        let svid = if s.sys == SBAS { s.prn - 87 } else { s.prn };
        if (1..=99).contains(&svid) {
            group[g].push((svid, s));
        }
    }
    let mut out = String::new();
    for (g, v) in group.iter_mut().enumerate() {
        if v.is_empty() {
            continue;
        }
        v.sort_by_key(|x| x.0);
        let n = v.len();
        let msgs = n.div_ceil(4);
        for m in 0..msgs {
            let mut b = format!("{}GSV,{msgs},{},{n}", TALKER[g], m + 1);
            for &(id, s) in &v[m * 4..n.min(m * 4 + 4)] {
                if s.has_az_el {
                    let el = s.el_deg.clamp(0.0, 90.0).round() as i32;
                    let az = ((s.az_deg % 360.0 + 360.0) % 360.0).round() as i32 % 360;
                    b += &format!(",{id:02},{el},{az}");
                } else {
                    b += &format!(",{id:02},,");
                }
                if s.cn0 > 0.0 {
                    b += &format!(",{}", s.cn0.min(99.0).round() as i32);
                } else {
                    b.push(',');
                }
            }
            b += &format!(",{}", SIGNAL[g]);
            out += &nmea_line(&b);
        }
    }
    out
}

// ---------------------------------------------------------------- JSON lines

pub fn ble_json(mac: &str, name: &str, rssi: f32) -> String {
    format!(
        "{{\"type\":\"ble\",\"mac\":{},\"name\":{},\"rssi\":{rssi:.1}}}",
        json_string(mac),
        json_string(name)
    )
}

/// `extra`: more members, already JSON (without braces), or "".
pub fn lora_json(kind: &str, hex: &str, snr_db: f32, freq_hz: f64, sf: i32, extra: &str) -> String {
    let mut o = format!(
        "{{\"type\":{},\"hex\":{},\"snr\":{snr_db:.1},\"freq\":{freq_hz:.0},\"sf\":{sf}",
        json_string(if kind.is_empty() { "lora" } else { kind }),
        json_string(hex)
    );
    if !extra.is_empty() {
        o.push(',');
        o += extra;
    }
    o.push('}');
    o
}

/// Bytes of a hexadecimal text ("8D4840D6...", spaces and colons allowed).
pub fn from_hex(h: &str) -> Option<Vec<u8>> {
    let digits: Vec<u8> = h
        .bytes()
        .filter(|b| !matches!(b, b' ' | b':' | b'-'))
        .collect();
    if digits.is_empty() || !digits.len().is_multiple_of(2) {
        return None;
    }
    digits
        .chunks(2)
        .map(|c| u8::from_str_radix(std::str::from_utf8(c).ok()?, 16).ok())
        .collect()
}
