// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Iridium short burst data: IDA frames joined into packets, the SBD headers, ACARS messages inside them, and the SafetyCast
//! message layer (IMO MSC.1/Circ.1613/Rev.2). Port of `iridium_sbd.cpp`, `iridium_acars.cpp` and `iridium_safetycast.cpp`.
//!
//! Format knowledge about IDA reassembly and SBD headers as documented by iridium-toolkit (no code copied); not checked against a
//! real recording. SafetyCast: the message layer (C codes, text, NNNN) is from the published manual; that it travels in the
//! payload of SBD packets is INFERRED and unverified on air, as in the C++.

use super::frame::{Frame, FrameType};
use crate::util::{printable7, unhex};

/// One SBD packet put together from IDA fragments.
#[derive(Clone, Debug, Default)]
pub struct IdaPacket {
    pub data: Vec<u8>,
    pub downlink: bool,
    pub time_sec: f64,
    pub freq_hz: f64,
    pub fragments: i32,
    /// False: timed out before its last fragment.
    pub complete: bool,
}

struct Open {
    p: IdaPacket,
    ctr: i32,
    last_t: f64,
    last_f: f64,
}

/// Joins IDA fragments (ida.py): a packet starts with counter 0; the next fragment has counter + 1 (mod 8), the same
/// direction, a frequency within 260 Hz and comes at most 280 ms later; the fragment without "more" ends it. A packet that
/// waits longer than 1 s is given up.
#[derive(Default)]
pub struct IdaAssembler {
    open: Vec<Open>,
}

impl IdaAssembler {
    pub fn reset(&mut self) {
        self.open.clear();
    }
    pub fn feed(&mut self, f: &Frame, downlink: bool, freq_hz: f64, t: f64) -> Vec<IdaPacket> {
        let mut out = Vec::new();
        let mut i = 0;
        while i < self.open.len() {
            if t > self.open[i].last_t + 1.0 {
                let mut o = self.open.remove(i);
                o.p.complete = false;
                out.push(o.p);
            } else {
                i += 1;
            }
        }
        if f.ftype != FrameType::Ida || !f.ok || f.ida_ctr < 0 {
            return out;
        }
        let bytes = unhex(&f.hex);
        for i in 0..self.open.len() {
            let o = &mut self.open[i];
            if (freq_hz - o.last_f).abs() < 260.0
                && t >= o.last_t
                && t <= o.last_t + 0.28
                && (o.ctr + 1) % 8 == f.ida_ctr
                && o.p.downlink == downlink
            {
                if o.p.data.len() < 4096 {
                    o.p.data.extend_from_slice(&bytes);
                }
                o.p.fragments += 1;
                o.ctr = f.ida_ctr;
                o.last_t = t;
                o.last_f = freq_hz;
                if !f.ida_cont {
                    out.push(self.open.remove(i).p);
                }
                return out;
            }
        }
        if f.ida_ctr != 0 {
            return out; // a middle part whose start was missed
        }
        let p = IdaPacket {
            data: bytes,
            downlink,
            time_sec: t,
            freq_hz,
            fragments: 1,
            complete: true,
        };
        if !f.ida_cont {
            out.push(p);
        } else if self.open.len() < 64 {
            self.open.push(Open {
                p,
                ctr: 0,
                last_t: t,
                last_f: freq_hz,
            });
        }
        out
    }
}

/// An ACARS block inside an SBD payload.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SbdAcars {
    pub mode: char,
    /// 7 characters, leading dots kept.
    pub reg: String,
    pub ack: char,
    pub label: String,
    pub block_id: char,
    /// From the aircraft only (uplink frames).
    pub seq: String,
    pub flight: String,
    pub text: String,
    /// Ended with ETB: another block follows.
    pub more: bool,
    /// Block check sequence after the suffix: 0 not present, 1 matches, 2 does not.
    pub crc: i32,
    /// 0 no parity bits in use, 1 odd parity everywhere, 2 some bytes wrong.
    pub parity: i32,
}

#[derive(Clone, Debug, Default)]
pub struct Sbd {
    pub sbd_type: i32,
    pub header: Vec<u8>,
    pub payload: Vec<u8>,
    pub acars: Option<SbdAcars>,
}

fn acars_crc(d: &[u8]) -> u16 {
    onair_acars::crc::crc(d, 0)
}

/// sbd.py: the type bytes, the header that follows (29 bytes after 0x0600; 7 or 5 after 0x76xx depending on its first byte
/// 0x26 / 0x20), then an optional message header 0x10 len count; ACARS when the rest starts with 0x01.
pub fn parse_sbd(pk: &[u8], downlink: bool) -> Option<Sbd> {
    if pk.len() < 3 || !(pk[0] == 0x76 || (pk[0] == 0x06 && pk[1] == 0x00)) {
        return None;
    }
    let t = ((pk[0] as i32) << 8) | pk[1] as i32;
    if ![0x0600, 0x760c, 0x760d, 0x760e, 0x7608, 0x7609, 0x760a].contains(&t) {
        return None;
    }
    let mut p = 2;
    if t == 0x0600 {
        if pk.len() < p + 29 {
            return None;
        }
        p += 29;
    } else if p < pk.len() && pk[p] == 0x26 {
        p += 7;
    } else if p < pk.len() && pk[p] == 0x20 {
        p += 5;
    }
    if pk.len() > p + 3 && pk[p] == 0x10 {
        p += 3;
    }
    if p >= pk.len() {
        return None;
    }
    let mut r = Sbd {
        sbd_type: t,
        header: pk[..p].to_vec(),
        payload: pk[p..].to_vec(),
        acars: None,
    };
    let d = &r.payload;
    if d.len() >= 13 && d[0] == 0x01 {
        let mut a = SbdAcars {
            mode: (d[1] & 0x7f) as char,
            reg: printable7(&d[2..9]),
            ack: (d[9] & 0x7f) as char,
            label: printable7(&d[10..12]),
            block_id: (d[12] & 0x7f) as char,
            ..Default::default()
        };
        let b0 = 13;
        let mut e = d.len();
        let is_suf = |i: usize| {
            let c = d[i] & 0x7f;
            c == 0x03 || c == 0x17
        };
        let crc_good = |suf: usize| {
            if suf + 3 > d.len() {
                return false;
            }
            let mut v = d[1..suf + 3].to_vec();
            if acars_crc(&v) == 0 {
                return true;
            }
            for c in v.iter_mut() {
                *c &= 0x7f;
            }
            let n = v.len();
            v[n - 1] = d[suf + 2];
            v[n - 2] = d[suf + 1];
            acars_crc(&v) == 0
        };
        let mut suf = None;
        for back in [3usize, 4] {
            if d.len() >= b0 + back && is_suf(d.len() - back) && crc_good(d.len() - back) {
                suf = Some(d.len() - back);
                a.crc = 1;
                break;
            }
        }
        if suf.is_none() {
            if e > b0 && is_suf(e - 1) {
                suf = Some(e - 1);
            } else if e >= b0 + 3 && is_suf(e - 3) {
                suf = Some(e - 3);
                a.crc = 2;
            } else if e >= b0 + 4 && is_suf(e - 4) && (d[e - 1] & 0x7f) == 0x7f {
                suf = Some(e - 4);
                a.crc = 2;
            }
        }
        if let Some(s) = suf {
            if (d[s] & 0x7f) == 0x17 {
                a.more = true;
            }
            e = s;
            let any = d[1..=s].iter().any(|&c| c & 0x80 != 0);
            let bad = d[1..=s].iter().any(|&c| c.count_ones() & 1 == 0);
            a.parity = if !any {
                0
            } else if bad {
                2
            } else {
                1
            };
        }
        let mut b = b0;
        if e > b && (d[b] & 0x7f) == 0x02 {
            b += 1;
            if !downlink && e >= b + 10 {
                a.seq = printable7(&d[b..b + 4]);
                a.flight = printable7(&d[b + 4..b + 10]);
                b += 10;
            }
            a.text = printable7(&d[b..e]);
        }
        r.acars = Some(a);
    }
    Some(r)
}

/// Test signal builder: an ACARS block as an SBD packet (type 0x7608 to the aircraft, 0x7609 from it).
pub fn build_sbd_acars(
    reg: &str,
    label: &str,
    block_id: u8,
    text: &str,
    from_aircraft: bool,
    flight: &str,
    crc: bool,
) -> Vec<u8> {
    let par = |c: u8| {
        let c = c & 0x7f;
        if c.count_ones() & 1 == 1 { c } else { c | 0x80 }
    };
    let mut a = vec![0x01u8];
    a.push(par(b'2'));
    let mut r = reg.as_bytes().to_vec();
    r.truncate(7);
    while r.len() < 7 {
        r.insert(0, b'.');
    }
    a.extend(r.iter().map(|&c| par(c)));
    a.push(par(0x15));
    let l = label.as_bytes();
    a.push(par(*l.first().unwrap_or(&b'_')));
    a.push(par(*l.get(1).unwrap_or(&b'_')));
    a.push(par(block_id));
    a.push(par(0x02));
    if from_aircraft {
        let mut s = b"M01A".to_vec();
        let mut f = flight.as_bytes().to_vec();
        f.resize(6, b' ');
        s.extend(f);
        a.extend(s.iter().map(|&c| par(c)));
    }
    a.extend(text.bytes().map(par));
    a.push(par(0x03));
    if crc {
        let c = acars_crc(&a[1..]);
        a.push((c & 0xff) as u8);
        a.push((c >> 8) as u8);
        a.push(0x7f);
    }
    let ty = if from_aircraft { 0x09 } else { 0x08 };
    let mut p = vec![
        0x76,
        ty,
        0x20,
        0,
        0,
        0,
        0,
        0x10,
        a.len().min(255) as u8,
        0x01,
    ];
    p.extend(a);
    p
}

/// The packet cut into IDA payloads of at most 20 bytes.
pub fn split_ida(packet: &[u8]) -> Vec<Vec<u8>> {
    packet.chunks(20).map(|c| c.to_vec()).collect()
}

/// Registration kinds: 0 none, 1 tail number, 2 24-bit ICAO address in hex, 3 other.
pub fn acars_reg(raw: &str) -> (i32, String, u32) {
    let s: String = raw
        .trim_start_matches('.')
        .chars()
        .filter(|c| *c != ' ' && *c != '?' && c.is_ascii_graphic())
        .map(|c| c.to_ascii_uppercase())
        .collect();
    let s = s.trim_end_matches('.').to_string();
    if s.is_empty() {
        return (0, s, 0);
    }
    if s.len() == 6 && s.chars().all(|c| c.is_ascii_hexdigit()) {
        let icao = u32::from_str_radix(&s, 16).unwrap_or(0);
        return (2, s, icao);
    }
    let ok = (2..=7).contains(&s.len()) && s.chars().all(|c| c.is_ascii_alphanumeric() || c == '-');
    (if ok { 1 } else { 3 }, s, 0)
}

// ---------------------------------------------------------------- SafetyCast

#[derive(Clone, Debug, Default, PartialEq)]
pub struct SafetyCast {
    pub c1: i32,
    pub c2: i32,
    pub c3: String,
    pub c4: i32,
    pub priority: String,
    pub service: String,
    /// 0 all ships, 1 NAVAREA / METAREA, 2 coastal area, 3 rectangle, 4 circle.
    pub area_kind: i32,
    pub area: String,
    /// Centre of a circle, south-west corner of a rectangle.
    pub lat: f64,
    pub lon: f64,
    pub radius_nm: i32,
    pub ext_lat: i32,
    pub ext_lon: i32,
    /// The SBD message counter, -1 when the packet had none.
    pub msg_id: i32,
    pub test: bool,
    pub text: String,
}

fn service_name(c2: i32) -> &'static str {
    match c2 {
        0 => "all ships call",
        4 => "warning, rectangular area",
        13 => "coastal warning",
        14 => "distress alert relay",
        24 => "warning, circular area",
        31 => "NAVAREA/METAREA warning",
        34 => "SAR coordination, rectangle",
        44 => "SAR coordination, circle",
        _ => "",
    }
}

fn all_digits(s: &[u8], a: usize, n: usize) -> bool {
    a + n <= s.len() && s[a..a + n].iter().all(|c| c.is_ascii_digit())
}
fn num(s: &[u8], a: usize, n: usize) -> i32 {
    s[a..a + n]
        .iter()
        .fold(0, |v, &c| v * 10 + (c - b'0') as i32)
}
fn lat_lon(s: &[u8]) -> Option<(f64, f64, i32, i32)> {
    if !all_digits(s, 0, 2)
        || !(s[2] == b'N' || s[2] == b'S')
        || !all_digits(s, 3, 3)
        || !(s[6] == b'E' || s[6] == b'W')
    {
        return None;
    }
    let (la, lo) = (num(s, 0, 2), num(s, 3, 3));
    if la > 90 || lo > 180 {
        return None;
    }
    let lat = if s[2] == b'S' { -la } else { la } as f64;
    let lon = if s[6] == b'W' { -lo } else { lo } as f64;
    Some((lat, lon, la, lo))
}

fn parse_address(r: &mut SafetyCast) -> bool {
    let a = r.c3.as_bytes();
    match r.c2 {
        0 => {
            r.area_kind = 0;
            r.area = "all ships".into();
            a.is_empty() || (a.len() <= 2 && all_digits(a, 0, a.len()))
        }
        31 => {
            if a.len() != 2 || !all_digits(a, 0, 2) {
                return false;
            }
            let n = num(a, 0, 2);
            if !(1..=21).contains(&n) {
                return false;
            }
            r.area_kind = 1;
            r.area = format!("NAVAREA/METAREA {n:02}");
            true
        }
        13 => {
            if a.len() != 4 || !all_digits(a, 0, 2) {
                return false;
            }
            let n = num(a, 0, 2);
            if !(1..=21).contains(&n)
                || !a[2].is_ascii_uppercase()
                || (a[3] != b'A' && a[3] != b'L')
            {
                return false;
            }
            r.area_kind = 2;
            r.area = format!("coastal {n:02} {} {}", a[2] as char, a[3] as char);
            true
        }
        4 | 34 => {
            if a.len() != 12 || !all_digits(a, 7, 5) {
                return false;
            }
            let Some((lat, lon, la, lo)) = lat_lon(a) else {
                return false;
            };
            r.lat = lat;
            r.lon = lon;
            r.ext_lat = num(a, 7, 2);
            r.ext_lon = num(a, 9, 3);
            r.area_kind = 3;
            r.area = format!(
                "SW {la:02}{} {lo:03}{} +{}N +{}E",
                a[2] as char, a[6] as char, r.ext_lat, r.ext_lon
            );
            true
        }
        24 | 44 | 14 => {
            if a.len() != 10 || !all_digits(a, 7, 3) {
                return false;
            }
            let Some((lat, lon, la, lo)) = lat_lon(a) else {
                return false;
            };
            r.lat = lat;
            r.lon = lon;
            r.radius_nm = num(a, 7, 3);
            r.area_kind = 4;
            r.area = format!(
                "{la:02}{} {lo:03}{} r{} nm",
                a[2] as char, a[6] as char, r.radius_nm
            );
            true
        }
        _ => false,
    }
}

/// Parses the message layer (header, text, NNNN). Anything that does not satisfy the manual's syntax is rejected.
pub fn parse_safetycast(s: &[u8]) -> Option<SafetyCast> {
    let mut p = 0;
    let mut tok: Vec<String> = Vec::new();
    while tok.len() < 6 {
        while p < s.len() && (s[p] == b' ' || s[p] == b':') {
            p += 1;
        }
        let mut e = p;
        while e < s.len() && !matches!(s[e], b' ' | b':' | b'\r' | b'\n') {
            e += 1;
        }
        if e == p {
            break;
        }
        tok.push(String::from_utf8_lossy(&s[p..e]).into_owned());
        p = e;
    }
    if tok.len() == 5 {
        tok.insert(3, String::new());
    }
    if tok.len() != 6 {
        return None;
    }
    let tb: Vec<&[u8]> = tok.iter().map(|t| t.as_bytes()).collect();
    if tb[0].len() != 1
        || !all_digits(tb[0], 0, 1)
        || tb[1].len() != 1
        || !(b'0'..=b'3').contains(&tb[1][0])
    {
        return None;
    }
    for k in [2, 4, 5] {
        if tb[k].len() != 2 || !all_digits(tb[k], 0, 2) {
            return None;
        }
    }
    let mut r = SafetyCast {
        c1: num(tb[1], 0, 1),
        c2: num(tb[2], 0, 2),
        c3: tok[3].clone(),
        c4: num(tb[4], 0, 2),
        msg_id: -1,
        ..Default::default()
    };
    if service_name(r.c2).is_empty() || num(tb[5], 0, 2) != 0 || !parse_address(&mut r) {
        return None;
    }
    let mut end = s.len();
    while end > p && matches!(s[end - 1], b'\r' | b'\n' | b' ' | 0) {
        end -= 1;
    }
    if end < p + 4 || &s[end - 4..end] != b"NNNN" {
        return None;
    }
    end -= 4;
    let text = &s[p..end];
    if text
        .iter()
        .any(|&c| (c < 0x20 && c != b'\r' && c != b'\n') || c > 0x7e)
    {
        return None;
    }
    let text = String::from_utf8_lossy(text)
        .trim_matches(|c| c == '\r' || c == '\n' || c == ' ')
        .to_string();
    if text.is_empty() {
        return None;
    }
    r.priority = ["routine", "safety", "urgency", "distress"][r.c1 as usize].into();
    r.service = service_name(r.c2).into();
    r.test = text.contains("TEST MESSAGE");
    r.text = text;
    Some(r)
}

/// SafetyCast in the payload of an SBD packet that is not ACARS.
pub fn safetycast_from_sbd(sbd: &Sbd) -> Option<SafetyCast> {
    if sbd.acars.is_some() || sbd.payload.len() < 12 {
        return None;
    }
    let mut r = parse_safetycast(&sbd.payload)?;
    let h = &sbd.header;
    if h.len() >= 3 && h[h.len() - 3] == 0x10 {
        r.msg_id = h[h.len() - 1] as i32;
    }
    Some(r)
}

/// Test signal: the message as an SBD packet (type 0x7608, message header with the counter).
pub fn build_sbd_safetycast(
    c1: i32,
    c2: i32,
    c3: &str,
    c4: i32,
    text: &str,
    msg_id: u8,
    colons: bool,
) -> Vec<u8> {
    let sep = if colons { ':' } else { ' ' };
    let s = format!("0{sep}{c1}{sep}{c2:02}{sep}{c3}{sep}{c4:02}{sep}00\r\n{text}\r\nNNNN");
    let mut p = vec![
        0x76,
        0x08,
        0x20,
        0,
        0,
        0,
        0,
        0x10,
        s.len().min(255) as u8,
        msg_id,
    ];
    p.extend(s.bytes());
    p
}

#[cfg(test)]
mod tests {
    use super::super::frame::{BurstBits, build_ida, decode_burst};
    use super::*;

    fn frames_of(pk: &[u8]) -> Vec<Frame> {
        let parts = split_ida(pk);
        let n = parts.len();
        parts
            .iter()
            .enumerate()
            .map(|(i, p)| {
                decode_burst(&BurstBits {
                    bits: build_ida(p, (i % 8) as i32, i + 1 < n),
                    downlink: true,
                    ..Default::default()
                })
            })
            .collect()
    }

    #[test]
    fn acars_through_ida() {
        let pk = build_sbd_acars(
            "A6-EDA",
            "RA",
            b'A',
            "WX DXB 34C WIND 330/12KT",
            false,
            "",
            true,
        );
        let mut asm = IdaAssembler::default();
        let mut got = Vec::new();
        for (i, f) in frames_of(&pk).iter().enumerate() {
            assert!(f.ok);
            got.extend(asm.feed(f, true, 1.6e9, i as f64 * 0.09));
        }
        assert_eq!(got.len(), 1);
        assert_eq!(got[0].data, pk);
        let s = parse_sbd(&got[0].data, true).unwrap();
        let a = s.acars.unwrap();
        assert_eq!((a.crc, a.parity), (1, 1));
        assert_eq!(a.text, "WX DXB 34C WIND 330/12KT");
        assert_eq!(acars_reg(&a.reg), (1, "A6-EDA".into(), 0));
        // from the aircraft: sequence and flight
        let pk = build_sbd_acars(
            "896411",
            "H1",
            b'2',
            "#M1BPOSN25123E056456,,125000,370",
            true,
            "EK0501",
            false,
        );
        let a = parse_sbd(&pk, false).unwrap().acars.unwrap();
        assert_eq!((a.flight.as_str(), a.crc), ("EK0501", 0));
        assert_eq!(acars_reg(&a.reg).0, 2);
    }

    #[test]
    fn safetycast() {
        let pk = build_sbd_safetycast(
            2,
            24,
            "26S054W070",
            11,
            "SECURITE\r\nDRIFTING CONTAINER IN POSITION 26-10S 054-20W",
            7,
            false,
        );
        let s = parse_sbd(&pk, true).unwrap();
        let m = safetycast_from_sbd(&s).unwrap();
        assert_eq!((m.area_kind, m.radius_nm, m.msg_id), (4, 70, 7));
        assert_eq!((m.lat, m.lon), (-26.0, -54.0));
        assert_eq!(m.priority, "urgency");
        let pk = build_sbd_safetycast(1, 31, "09", 1, "NAVAREA IX 231/26 TEST MESSAGE", 1, true);
        let m = safetycast_from_sbd(&parse_sbd(&pk, true).unwrap()).unwrap();
        assert!(m.test && m.area == "NAVAREA/METAREA 09");
        assert!(parse_safetycast(b"0 1 31 09 01 00\r\nNO END").is_none());
        assert!(parse_safetycast(b"0 1 99 09 01 00\r\nX\r\nNNNN").is_none());
        for len in 0..40 {
            let junk: Vec<u8> = (0..len).map(|i| (i * 37 % 256) as u8).collect();
            let _ = parse_sbd(&junk, true);
            let _ = parse_safetycast(&junk);
        }
    }
}
