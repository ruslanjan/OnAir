// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The data feed formats (C++ `core/src/net/feeds_fmt.cpp`): SBS-1
//! BaseStation, Beast binary, KISS, APRS-IS, acarsdec JSON, GNSS NMEA and the
//! BLE / LoRa JSON lines. References: the dump1090 / readsb `net_io.c`
//! writers (SBS, Beast), the KISS protocol (Chepponis / Karn 1987), the
//! aprs-is.net IGate and q construct pages, acarsdec's JSON output.

use crate::policy::json_string;

pub const VERSION: &str = env!("CARGO_PKG_VERSION");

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

// ---------------------------------------------------------------- ADS-B

/// What an SBS line needs of one Mode S message (from a decode's fields).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ModeS {
    pub df: i32,
    pub tc: i32,
    pub icao: u32,
    pub non_icao: bool,
    pub callsign: Option<String>,
    pub altitude_ft: Option<i64>,
    pub speed_kt: Option<f64>,
    pub track_deg: Option<f64>,
    pub vrate_fpm: Option<i64>,
    pub squawk: Option<u32>,
    pub position: Option<(f64, f64)>,
    pub ground: bool,
    pub alert: bool,
    pub spi: bool,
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
        "user {} pass {pass} vers OnAir {VERSION}\r\n",
        call.to_ascii_uppercase()
    )
}

// ---------------------------------------------------------------- ACARS

/// One ACARS message (the fields of a decode).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Acars {
    pub wall_time: f64,
    pub freq_hz: f64,
    pub level_db: f64,
    pub errors: u32,
    pub mode: Option<char>,
    pub label: String,
    pub block_id: Option<char>,
    pub ack: Option<char>,
    pub reg: String,
    pub downlink: bool,
    pub flight: String,
    pub msg_num: String,
    pub text: String,
    pub final_block: bool,
}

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
    o += &format!(",\"app\":{{\"name\":\"OnAir\",\"ver\":\"{VERSION}\"}}}}");
    o
}

// ---------------------------------------------------------------- GNSS NMEA

/// A satellite in view.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SkySat {
    /// 0 GPS, 1 SBAS, 2 GLONASS, 3 Galileo, 4 BeiDou, 5 QZSS.
    pub sys: u8,
    pub prn: i32,
    pub has_az_el: bool,
    pub el_deg: f32,
    pub az_deg: f32,
    pub cn0: f32,
}

pub const GPS: u8 = 0;
pub const SBAS: u8 = 1;
pub const GLONASS: u8 = 2;
pub const GALILEO: u8 = 3;
pub const BEIDOU: u8 = 4;
pub const QZSS: u8 = 5;

/// A GNSS fix.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct GnssFix {
    pub valid: bool,
    pub lat: f64,
    pub lon: f64,
    pub height_m: f64,
    pub n_sats: i32,
    pub hdop: f32,
    pub pdop: f32,
    pub vdop: f32,
    /// (year, month, day, hour, minute, second) when known.
    pub time: Option<(i32, u32, u32, u32, u32, f64)>,
    /// Speed (m/s) and course (degrees) when known.
    pub velocity: Option<(f64, f64)>,
    /// NMEA numbers of the satellites in the solution.
    pub used_prns: Vec<i32>,
    pub sky: Vec<SkySat>,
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

#[cfg(test)]
mod tests {
    use super::*;

    fn split(l: &str) -> Vec<&str> {
        l.trim_end_matches("\r\n").split(',').collect()
    }

    #[test]
    fn dates() {
        assert_eq!(utc_parts(0), (1970, 1, 1, 0, 0, 0, 0));
        assert_eq!(utc_parts(1_760_000_000_123), (2025, 10, 9, 8, 53, 20, 123));
        assert_eq!(utc_parts(951_782_400_000), (2000, 2, 29, 0, 0, 0, 0));
        assert_eq!(utc_parts(-1), (1969, 12, 31, 23, 59, 59, 999));
    }

    #[test]
    fn sbs() {
        // C++ tests/net/test_feeds.cpp: identification KLM1023, position, velocity
        let id = ModeS {
            df: 17,
            tc: 4,
            icao: 0x4840D6,
            callsign: Some("KLM1023 ".into()),
            ..ModeS::default()
        };
        let l = sbs_line(&id, 1_760_000_000_123);
        assert!(l.ends_with("\r\n"));
        let f = split(&l);
        assert_eq!(f.len(), 22, "{l}");
        assert_eq!((f[0], f[1], f[4], f[10]), ("MSG", "1", "4840D6", "KLM1023"));
        assert!(f[6].len() == 10 && &f[6][4..5] == "/" && f[7].len() == 12 && &f[7][9..] == "123");
        let pos = ModeS {
            df: 17,
            tc: 11,
            icao: 0x40621D,
            altitude_ft: Some(38000),
            position: Some((52.25720, 3.91937)),
            ..ModeS::default()
        };
        let l = sbs_line(&pos, 1_760_000_000_000);
        let f = split(&l);
        assert_eq!(f.len(), 22);
        assert_eq!(
            (f[1], f[4], f[11], f[14], f[15], f[21]),
            ("3", "40621D", "38000", "52.25720", "3.91937", "0")
        );
        let vel = ModeS {
            df: 17,
            tc: 19,
            icao: 0x485020,
            speed_kt: Some(159.2),
            track_deg: Some(182.88),
            vrate_fpm: Some(-832),
            ..ModeS::default()
        };
        let l = sbs_line(&vel, 0);
        let f = split(&l);
        assert_eq!((f[1], f[12], f[13], f[16]), ("4", "159", "183", "-832"));
        let anon = ModeS {
            non_icao: true,
            ..pos.clone()
        };
        assert!(sbs_line(&anon, 0).contains(",~40621D,"));
        let sq = ModeS {
            df: 5,
            squawk: Some(7700),
            icao: 1,
            ..ModeS::default()
        };
        let f2 = sbs_line(&sq, 0);
        let f = split(&f2);
        assert_eq!((f[1], f[17], f[19]), ("6", "7700", "-1"));
        assert!(sbs_line(&ModeS::default(), 0).is_empty());
    }

    #[test]
    fn beast() {
        let b = [
            0x8D, 0x1A, 0x40, 0xD6, 0x20, 0x2C, 0xC3, 0x71, 0xC3, 0x2C, 0xE0, 0x57, 0x60, 0x1A,
        ];
        let o = beast_frame(&b, 0x0000_1A00_0102, 0x1A);
        assert_eq!(o.len(), 2 + 7 + 2 + 16);
        assert_eq!(
            &o[..15],
            &[
                0x1A, b'3', 0, 0, 0x1A, 0x1A, 0, 1, 2, 0x1A, 0x1A, 0x8D, 0x1A, 0x1A, 0x40
            ]
        );
        assert_eq!(&o[o.len() - 2..], &[0x1A, 0x1A]);
        let s = beast_frame(&b[..7], 0, 0x80);
        assert!(s[1] == b'2' && s.len() == 2 + 6 + 1 + 7 + 1);
        assert_eq!(beast_signal(0.0), 255);
        assert_eq!(beast_signal(-6.0206), 128);
        assert_eq!(beast_signal(-200.0), 0);
        assert_eq!(beast_signal(f32::NAN), 0);
    }

    #[test]
    fn aprs() {
        assert_eq!(
            aprs_is_line(
                "N0CALL-9",
                "APRS",
                "WIDE1-1*,WIDE2-1",
                "!4903.50N/07201.75W-Test\r",
                "ly1abc",
                true
            ),
            "N0CALL-9>APRS,WIDE1-1*,WIDE2-1,qAR,LY1ABC:!4903.50N/07201.75W-Test\r\n"
        );
        assert_eq!(
            aprs_is_line("N0CALL", "APRS", "", ">status", "LY1ABC", true),
            "N0CALL>APRS,qAR,LY1ABC:>status\r\n"
        );
        for p in ["NOGATE", "WIDE2-1,RFONLY", "TCPIP*", "WIDE1,qAR"] {
            assert!(
                aprs_is_line("N0CALL", "APRS", p, ">x", "LY1ABC", true).is_empty(),
                "{p}"
            );
        }
        assert!(
            aprs_is_line("N0CALL", "APRS", "", "}W1AW>APRS,TCPIP:>x", "LY1ABC", true).is_empty()
        );
        assert!(aprs_is_line("N0CALL", "APRS", "", ">x", "LY1ABC", false).is_empty());
        assert!(aprs_is_line("N0CALL", "APRS", "", ">x", "", true).is_empty());
        assert!(
            aprs_is_login("ly1abc-10", "12345")
                .starts_with("user LY1ABC-10 pass 12345 vers OnAir ")
        );
        let k = kiss_frame(&[0x01, 0xC0, 0x02, 0xDB, 0x03]);
        assert_eq!(
            k,
            [0xC0, 0x00, 0x01, 0xDB, 0xDC, 0x02, 0xDB, 0xDD, 0x03, 0xC0]
        );
        // the C++ test's frame: APRS <- N0CALL, UI, PID F0, ">hi"
        let f = ax25_ui("N0CALL", "APRS", "", b">hi").unwrap();
        assert_eq!(
            f,
            [
                0x82, 0xA0, 0xA4, 0xA6, 0x40, 0x40, 0xE0, 0x9C, 0x60, 0x86, 0x82, 0x98, 0x98, 0x61,
                0x03, 0xF0, b'>', b'h', b'i'
            ]
        );
        let f = ax25_ui("N0CALL-9", "APRS", "WIDE1-1*,WIDE2-1", b"x").unwrap();
        assert_eq!(f.len(), 7 * 4 + 3);
        assert_eq!(f[13], 0x60 | (9 << 1));
        assert_eq!(f[20], 0x80 | 0x60 | (1 << 1));
        assert_eq!(f[27] & 1, 1);
        assert!(ax25_ui("TOOLONGCALL", "APRS", "", b"").is_none());
    }

    #[test]
    fn acars() {
        let m = Acars {
            wall_time: 1_760_000_000.0,
            freq_hz: 131_550_000.0,
            level_db: -23.4,
            mode: Some('2'),
            reg: "N12345".into(),
            ack: Some('!'),
            label: "H1".into(),
            block_id: Some('4'),
            downlink: true,
            msg_num: "M01A".into(),
            flight: "AB1234".into(),
            text: "a\"b\nc".into(),
            final_block: true,
            ..Acars::default()
        };
        let j = acars_json(&m, "test");
        for k in [
            "\"timestamp\":1760000000.000",
            "\"station_id\":\"test\"",
            "\"freq\":131.550",
            "\"level\":-23.4",
            "\"mode\":\"2\"",
            "\"label\":\"H1\"",
            "\"block_id\":\"4\"",
            "\"ack\":false",
            "\"tail\":\"N12345\"",
            "\"flight\":\"AB1234\"",
            "\"msgno\":\"M01A\"",
            "\"text\":\"a\\\"b\\nc\"",
            "\"end\":true",
        ] {
            assert!(j.contains(k), "{k}: {j}");
        }
        serde_json::from_str::<serde_json::Value>(&j).unwrap();
    }

    #[test]
    fn gnss() {
        let fix = GnssFix {
            valid: true,
            lat: 54.6872,
            lon: 25.2797,
            height_m: 112.0,
            n_sats: 8,
            hdop: 1.2,
            time: Some((2026, 10, 14, 12, 34, 56.0)),
            ..GnssFix::default()
        };
        let rmc = gnss_rmc(&fix);
        assert!(
            rmc.starts_with("$GPRMC,123456.000,A,5441.2320,N,02516.7820,E,")
                && rmc.ends_with("\r\n"),
            "{rmc}"
        );
        assert!(rmc.contains(",141026,"));
        let gga = gnss_gga(&fix);
        assert!(
            gga.starts_with("$GPGGA,") && gga.contains(",08,1.2,112.0,M,"),
            "{gga}"
        );
        // the C++ test vectors
        let mut g = fix.clone();
        g.used_prns = vec![4, 5, 9, 12, 24];
        g.pdop = 2.5;
        g.hdop = 1.3;
        g.vdop = 2.1;
        assert_eq!(
            gnss_gsa(&g),
            "$GPGSA,A,3,04,05,09,12,24,,,,,,,,2.5,1.3,2.1*39\r\n"
        );
        g.used_prns = vec![4, 5, 67, 307];
        assert_eq!(
            gnss_gsa(&g),
            "$GNGSA,A,3,04,05,,,,,,,,,,,2.5,1.3,2.1,1*36\r\n$GNGSA,A,3,67,,,,,,,,,,,,2.5,1.3,2.1,2*35\r\n$GNGSA,A,3,07,,,,,,,,,,,,2.5,1.3,2.1,3*32\r\n"
        );
        let sky = |sys, prn, az, el, azd, cn| SkySat {
            sys,
            prn,
            has_az_el: az,
            el_deg: el,
            az_deg: azd,
            cn0: cn,
        };
        let mut v = fix.clone();
        v.sky = vec![
            sky(GPS, 22, true, 20.2, 90.4, 42.0),
            sky(GPS, 3, true, 45.2, 123.4, 40.0),
            sky(GLONASS, 5, true, 30.0, 100.0, 41.0),
            sky(GPS, 6, false, 0.0, 0.0, 0.0),
            sky(GPS, 13, true, 60.0, 300.0, 35.0),
            sky(GPS, 4, true, 15.0, 270.0, 38.0),
        ];
        assert_eq!(
            gnss_gsv(&v),
            "$GPGSV,2,1,5,03,45,123,40,04,15,270,38,06,,,,13,60,300,35,1*6D\r\n$GPGSV,2,2,5,22,20,90,42,1*5C\r\n$GLGSV,1,1,1,05,30,100,41,1*7B\r\n"
        );
        assert!(gnss_gsv(&GnssFix::default()).is_empty());
    }

    #[test]
    fn json_lines() {
        let b = ble_json("C0:FF:EE:12:34:56", "Lock", -42.5);
        assert!(b.contains("\"type\":\"ble\"") && b.contains("\"rssi\":-42.5"));
        let l = lora_json(
            "meshtastic",
            "01 02 AA",
            9.5,
            869_525_000.0,
            11,
            "\"from\":\"!1a2b3c4d\"",
        );
        let v: serde_json::Value = serde_json::from_str(&l).unwrap();
        assert_eq!(
            (v["type"].as_str(), v["sf"].as_i64()),
            (Some("meshtastic"), Some(11))
        );
        assert_eq!(v["from"], "!1a2b3c4d");
        assert_eq!(from_hex("8d 1A:00"), Some(vec![0x8D, 0x1A, 0x00]));
        assert_eq!(from_hex("abc"), None);
        assert_eq!(from_hex("zz"), None);
    }
}
