// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Project Horus, the protocol layer: CRC16-CCITT, the Golay (23,12) code, the Horus Binary layer 2 frame (unique word, Golay
//! parity block, bit interleaver, additive scrambler), the v1 (22 byte) and v2 (32 byte) packets, the v2 custom fields of the
//! RS41ng default format, the payload ID table and the UKHAS "$$" sentence of Horus RTTY.
//!
//! Written from the horusdemodlib wiki ("2 Modem Details", "4 Packet Format Details", "5 Customising a Horus Binary v2 Packet");
//! the layer 2 constants follow horusdemodlib's horus_l2.c / golay23.c (LGPL-2.1, David Rowe and Tomas Haerdin), see
//! THIRD_PARTY.md. No code was copied.

use std::sync::OnceLock;

/// CRC16-CCITT: polynomial 0x1021, initial value 0xFFFF, no final XOR.
pub fn crc16(p: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &b in p {
        c ^= u16::from(b) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x1021
            } else {
                c << 1
            };
        }
    }
    c
}

const GOLAY_POLY: u32 = 0xC75;

fn syndrome(mut w: u32) -> u32 {
    for x in (0..12).rev() {
        if w & (1 << (11 + x)) != 0 {
            w ^= GOLAY_POLY << x;
        }
    }
    w & 0x7FF
}

fn golay_table() -> &'static [u32; 2048] {
    static T: OnceLock<Box<[u32; 2048]>> = OnceLock::new();
    T.get_or_init(|| {
        let mut t = Box::new([u32::MAX; 2048]);
        t[0] = 0;
        for a in 0..23 {
            t[syndrome(1 << a) as usize] = 1 << a;
            for b in a + 1..23 {
                let e2 = (1 << a) | (1 << b);
                t[syndrome(e2) as usize] = e2;
                for c in b + 1..23 {
                    let e3 = e2 | (1 << c);
                    t[syndrome(e3) as usize] = e3;
                }
            }
        }
        t
    })
}

/// Golay (23,12), systematic: data in bits 22..11, parity in bits 10..0.
pub fn golay_encode(data12: u32) -> u32 {
    let w = (data12 & 0xFFF) << 11;
    w | syndrome(w)
}

/// The 12 data bits of the nearest codeword (up to three errors) and the number of bits corrected.
pub fn golay_decode(w: u32) -> (u32, u32) {
    let mut w = w & 0x7F_FFFF;
    let e = golay_table()[syndrome(w) as usize];
    let mut n = 0;
    if e != u32::MAX {
        w ^= e;
        n = e.count_ones();
    }
    (w >> 11, n)
}

pub const UW: [u8; 2] = [0x24, 0x24];
pub const PREAMBLE: u8 = 0x1B;
pub const V1_BYTES: usize = 22;
pub const V2_BYTES: usize = 32;

/// The whole layer 2 frame for a payload of n bytes, unique word included (45 for v1, 65 for v2).
pub fn frame_bytes(n: usize) -> usize {
    let cw = (8 * n).div_ceil(12);
    (16 + 8 * n + 11 * cw).div_ceil(8)
}

fn is_prime(n: usize) -> bool {
    n >= 2
        && (2..)
            .take_while(|d| d * d <= n)
            .all(|d| !n.is_multiple_of(d))
}

pub fn interleaver_step(nbytes: usize) -> usize {
    match nbytes {
        43 => 337,
        63 => 389,
        _ => {
            let mut b = (nbytes as f64 * 8.0 / 1.62).floor() as usize + 1;
            while !is_prime(b) {
                b += 1;
            }
            b
        }
    }
}

fn bit_lsb(b: &[u8], i: usize) -> u8 {
    (b[i >> 3] >> (i & 7)) & 1
}
fn set_lsb(b: &mut [u8], i: usize, v: u8) {
    if v != 0 {
        b[i >> 3] |= 1 << (i & 7);
    } else {
        b[i >> 3] &= !(1 << (i & 7));
    }
}
fn bit_msb(b: &[u8], i: usize) -> u32 {
    u32::from((b[i >> 3] >> (7 - (i & 7))) & 1)
}

/// Bit i of the region goes to bit (b i) mod nbits (bits counted from the least significant of each byte).
fn interleave(d: &mut [u8], inverse: bool) {
    let nbits = d.len() * 8;
    let b = interleaver_step(d.len());
    let mut out = vec![0u8; d.len()];
    for i in 0..nbits {
        let j = b * i % nbits;
        if inverse {
            set_lsb(&mut out, i, bit_lsb(d, j));
        } else {
            set_lsb(&mut out, j, bit_lsb(d, i));
        }
    }
    d.copy_from_slice(&out);
}

/// Additive scrambler: 15-bit state from 0x4a80, output bit 1 xor bit 0, fed back into bit 14 (its own inverse).
fn scramble(d: &mut [u8]) {
    let mut s: u32 = 0x4a80;
    for i in 0..d.len() * 8 {
        let o = ((s >> 1) ^ s) & 1;
        if o != 0 {
            d[i >> 3] ^= 1 << (i & 7);
        }
        s = (s >> 1) | (o << 14);
    }
}

/// Payload -> frame (unique word, data, Golay parity; interleaved and scrambled after the unique word).
pub fn encode_frame(payload: &[u8]) -> Vec<u8> {
    let n = payload.len();
    let total = frame_bytes(n);
    let cw = (8 * n).div_ceil(12);
    let mut f = vec![0u8; total];
    f[..2].copy_from_slice(&UW);
    f[2..2 + n].copy_from_slice(payload);
    let mut pbit = (2 + n) * 8;
    for c in 0..cw {
        let mut d = 0;
        for k in 0..12 {
            let bi = c * 12 + k;
            d = (d << 1) | if bi < 8 * n { bit_msb(payload, bi) } else { 0 };
        }
        let par = golay_encode(d) & 0x7FF;
        for k in (0..11).rev() {
            if (par >> k) & 1 != 0 {
                f[pbit >> 3] |= 0x80 >> (pbit & 7);
            }
            pbit += 1;
        }
    }
    interleave(&mut f[2..], false);
    scramble(&mut f[2..]);
    f
}

/// The bytes after the unique word -> the n payload bytes and the Golay corrections. None when `body` is too short.
pub fn decode_frame(body: &[u8], n: usize) -> Option<(Vec<u8>, u32)> {
    let nb = frame_bytes(n) - 2;
    if body.len() < nb {
        return None;
    }
    let cw = (8 * n).div_ceil(12);
    let mut d = body[..nb].to_vec();
    scramble(&mut d);
    interleave(&mut d, true);
    let mut out = vec![0u8; n];
    let (mut fixes, mut pbit) = (0, n * 8);
    for c in 0..cw {
        let mut w = 0;
        for k in 0..12 {
            let bi = c * 12 + k;
            w = (w << 1) | if bi < 8 * n { bit_msb(&d, bi) } else { 0 };
        }
        for _ in 0..11 {
            w = (w << 1) | bit_msb(&d, pbit);
            pbit += 1;
        }
        let (dat, fx) = golay_decode(w);
        fixes += fx;
        for k in 0..12 {
            let bi = c * 12 + k;
            if bi < 8 * n && (dat >> (11 - k)) & 1 != 0 {
                out[bi >> 3] |= 0x80 >> (bi & 7);
            }
        }
    }
    Some((out, fixes))
}

/// Payload ID -> callsign ("id, callsign" lines, as horusdemodlib's payload_id_list.txt).
#[derive(Clone, Debug)]
pub struct Tables {
    pub ids: Vec<(i32, String)>,
}

pub const DEFAULT_IDS: &str = "256, 4FSKTEST-V2";

impl Default for Tables {
    fn default() -> Self {
        Tables {
            ids: parse_id_list(DEFAULT_IDS).0,
        }
    }
}

/// The IDs and the count of lines that could not be read ('#' starts a comment).
pub fn parse_id_list(text: &str) -> (Vec<(i32, String)>, usize) {
    let mut out = Vec::new();
    let mut bad = 0;
    for line in text.lines() {
        let line = line.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        let mut it = line.splitn(2, [',', '\t', ' ']);
        let id = it.next().and_then(|s| s.trim().parse::<i32>().ok());
        let call = it
            .next()
            .map(|s| s.trim_matches(|c: char| c == ',' || c.is_whitespace()))
            .unwrap_or("");
        match id {
            Some(id) if (0..=65535).contains(&id) && !call.is_empty() && out.len() < 4096 => {
                out.push((id, call.chars().take(32).collect()))
            }
            _ => bad += 1,
        }
    }
    (out, bad)
}

/// The RS41ng default custom fields of v2 bytes 21..29 (struct "<hhBHxx"): ascent rate / 100, external temperature / 10,
/// humidity, pressure / 10.
pub fn rs41ng_fields(b: &[u8]) -> Vec<(String, String)> {
    if b.len() < 7 {
        return Vec::new();
    }
    let i16le = |i: usize| f64::from(i16::from_le_bytes([b[i], b[i + 1]]));
    let py = |v: f64| {
        if v.fract() == 0.0 {
            format!("{v:.1}")
        } else {
            format!("{v}")
        }
    };
    vec![
        ("ascent_rate".into(), py(i16le(0) / 100.0)),
        ("ext_temperature".into(), py(i16le(2) / 10.0)),
        ("ext_humidity".into(), b[4].to_string()),
        (
            "ext_pressure".into(),
            py(f64::from(u16::from_le_bytes([b[5], b[6]])) / 10.0),
        ),
    ]
}

/// One decoded packet (binary or RTTY).
#[derive(Clone, Debug, PartialEq)]
pub struct Packet {
    /// 1 Horus Binary v1, 2 Horus Binary v2, 0 RTTY sentence.
    pub kind: u8,
    pub payload_id: i32,
    pub callsign: String,
    pub seq: u32,
    pub hour: u32,
    pub minute: u32,
    pub second: u32,
    pub lat: f64,
    pub lon: f64,
    pub alt_m: f64,
    pub speed_kmh: i32,
    pub sats: i32,
    pub temp_c: i32,
    pub batt_v: f64,
    pub custom: Vec<(String, String)>,
    pub sentence: String,
    pub corrected: u32,
    pub baud: u32,
    pub rtty_bits: u32,
    pub snr_db: f32,
}

impl Default for Packet {
    fn default() -> Self {
        Packet {
            kind: 2,
            payload_id: -1,
            callsign: String::new(),
            seq: 0,
            hour: 0,
            minute: 0,
            second: 0,
            lat: 0.0,
            lon: 0.0,
            alt_m: 0.0,
            speed_kmh: -1,
            sats: -1,
            temp_c: -128,
            batt_v: -1.0,
            custom: Vec::new(),
            sentence: String::new(),
            corrected: 0,
            baud: 100,
            rtty_bits: 0,
            snr_db: 0.0,
        }
    }
}

fn le16(p: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([p[i], p[i + 1]])
}
fn lef(p: &[u8], i: usize) -> f32 {
    f32::from_le_bytes([p[i], p[i + 1], p[i + 2], p[i + 3]])
}

/// A v1 / v2 payload with a good CRC -> packet.
pub fn parse_binary(p: &[u8], t: &Tables) -> Option<Packet> {
    let n = p.len();
    if n != V1_BYTES && n != V2_BYTES {
        return None;
    }
    if crc16(&p[..n - 2]) != le16(p, n - 2) {
        return None;
    }
    let v2 = n == V2_BYTES;
    let o = usize::from(v2);
    let mut k = Packet {
        kind: if v2 { 2 } else { 1 },
        ..Packet::default()
    };
    k.payload_id = if v2 {
        i32::from(le16(p, 0))
    } else {
        i32::from(p[0])
    };
    k.seq = u32::from(le16(p, 1 + o));
    k.hour = u32::from(p[3 + o]);
    k.minute = u32::from(p[4 + o]);
    k.second = u32::from(p[5 + o]);
    k.lat = f64::from(lef(p, 6 + o));
    k.lon = f64::from(lef(p, 10 + o));
    if !k.lat.is_finite() || !k.lon.is_finite() {
        k.lat = 0.0;
        k.lon = 0.0;
    }
    k.alt_m = f64::from(le16(p, 14 + o));
    k.speed_kmh = i32::from(p[16 + o]);
    k.sats = i32::from(p[17 + o]);
    k.temp_c = i32::from(p[18 + o] as i8);
    k.batt_v = f64::from(p[19 + o]) * 5.0 / 255.0;
    k.callsign = t
        .ids
        .iter()
        .find(|(id, _)| *id == k.payload_id)
        .map_or_else(|| format!("ID {}", k.payload_id), |(_, c)| c.clone());
    if v2 {
        k.custom = if k.callsign == "4FSKTEST-V2" {
            rs41ng_fields(&p[21..30])
        } else {
            vec![(
                "custom".into(),
                p[21..30].iter().map(|b| format!("{b:02X}")).collect(),
            )]
        };
    }
    k.sentence = build_sentence(&k);
    Some(k)
}

/// A binary payload (v1 or v2) with its CRC.
pub fn build_binary(p: &Packet, version: u8, custom: Option<&[u8; 9]>) -> Vec<u8> {
    let v2 = version == 2;
    let n = if v2 { V2_BYTES } else { V1_BYTES };
    let o = usize::from(v2);
    let mut b = vec![0u8; n];
    if v2 {
        b[..2].copy_from_slice(&(p.payload_id as u16).to_le_bytes());
    } else {
        b[0] = p.payload_id as u8;
    }
    b[1 + o..3 + o].copy_from_slice(&(p.seq as u16).to_le_bytes());
    b[3 + o] = p.hour as u8;
    b[4 + o] = p.minute as u8;
    b[5 + o] = p.second as u8;
    b[6 + o..10 + o].copy_from_slice(&(p.lat as f32).to_le_bytes());
    b[10 + o..14 + o].copy_from_slice(&(p.lon as f32).to_le_bytes());
    b[14 + o..16 + o].copy_from_slice(&(p.alt_m.clamp(0.0, 65535.0).round() as u16).to_le_bytes());
    b[16 + o] = p.speed_kmh.clamp(0, 255) as u8;
    b[17 + o] = p.sats.clamp(0, 255) as u8;
    b[18 + o] = p.temp_c.clamp(-128, 127) as i8 as u8;
    b[19 + o] = (p.batt_v * 255.0 / 5.0).clamp(0.0, 255.0).round() as u8;
    if let (true, Some(c)) = (v2, custom) {
        b[21..30].copy_from_slice(c);
    }
    let c = crc16(&b[..n - 2]);
    b[n - 2..].copy_from_slice(&c.to_le_bytes());
    b
}

/// "$$CALL,seq,HH:MM:SS,lat,lon,alt[,speed,sats,temp,batt][,custom...]*CRC".
pub fn build_sentence(p: &Packet) -> String {
    let mut s = format!(
        "{},{},{:02}:{:02}:{:02},{:.5},{:.5},{}",
        p.callsign,
        p.seq,
        p.hour,
        p.minute,
        p.second,
        p.lat,
        p.lon,
        p.alt_m.round() as i64
    );
    if p.kind != 0 {
        s += &format!(",{},{},{},{:.2}", p.speed_kmh, p.sats, p.temp_c, p.batt_v);
    }
    for (_, v) in &p.custom {
        s.push(',');
        s += v;
    }
    let c = crc16(s.as_bytes());
    format!("$${s}*{c:04X}")
}

/// A UKHAS sentence with a good CRC -> packet.
pub fn parse_sentence(line: &str) -> Option<Packet> {
    let line = line.trim_end_matches(['\n', '\r', ' ']);
    let body0 = line.trim_start_matches('$');
    let star = body0.rfind('*')?;
    if star < 1 || body0.len() < star + 5 {
        return None;
    }
    let body = &body0[..star];
    let crc_txt = body0.get(star + 1..star + 5)?;
    if !crc_txt.chars().all(|c| c.is_ascii_hexdigit())
        || u16::from_str_radix(crc_txt, 16).ok()? != crc16(body.as_bytes())
    {
        return None;
    }
    let f: Vec<&str> = body.split(',').collect();
    if f.len() < 6 || f[0].is_empty() {
        return None;
    }
    let mut k = Packet {
        kind: 0,
        callsign: f[0].chars().take(32).collect(),
        ..Packet::default()
    };
    k.seq = f[1].trim().parse().unwrap_or(0);
    let hms: Vec<u32> = if f[2].contains(':') {
        f[2].split(':')
            .filter_map(|x| x.trim().parse().ok())
            .collect()
    } else if f[2].len() == 6 && f[2].is_ascii() {
        (0..3)
            .filter_map(|i| f[2][i * 2..i * 2 + 2].parse().ok())
            .collect()
    } else {
        Vec::new()
    };
    if hms.len() == 3 {
        (k.hour, k.minute, k.second) = (hms[0], hms[1], hms[2]);
    }
    let num = |s: &str| {
        s.trim()
            .parse::<f64>()
            .ok()
            .filter(|v| v.is_finite())
            .unwrap_or(0.0)
    };
    k.lat = num(f[3]);
    k.lon = num(f[4]);
    k.alt_m = num(f[5]);
    for (i, v) in f.iter().enumerate().skip(6).take(32) {
        k.custom
            .push((format!("field {}", i + 1), (*v).to_string()));
    }
    k.sentence = format!("$${body}*{crc_txt}");
    Some(k)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_golay_and_frames() {
        // the wiki's check value of CRC16-CCITT (0xFFFF): "123456789" -> 0x29B1
        assert_eq!(crc16(b"123456789"), 0x29B1);
        for d in [0u32, 1, 0x5A5, 0xFFF] {
            let w = golay_encode(d);
            assert_eq!(golay_decode(w), (d, 0));
            assert_eq!(golay_decode(w ^ 0b100_0000_0001_0000_0000_0001).0, d);
        }
        assert_eq!(frame_bytes(V1_BYTES), 45);
        assert_eq!(frame_bytes(V2_BYTES), 65);
        let p = Packet {
            payload_id: 256,
            seq: 1234,
            hour: 1,
            minute: 2,
            second: 3,
            lat: -34.5,
            lon: 138.6,
            alt_m: 12345.0,
            speed_kmh: 20,
            sats: 8,
            temp_c: -12,
            batt_v: 3.0,
            ..Packet::default()
        };
        let t = Tables::default();
        for v in [1u8, 2] {
            let mut p = p.clone();
            if v == 1 {
                p.payload_id = 3;
            }
            let b = build_binary(&p, v, Some(&[0xF4, 0x01, 0x85, 0xFF, 45, 0x34, 0x21, 0, 0]));
            let mut f = encode_frame(&b);
            assert_eq!(f[..2], UW);
            // three bit errors
            for i in [40usize, 41, 300] {
                f[i / 8] ^= 1 << (i % 8);
            }
            let (pl, fixes) = decode_frame(&f[2..], b.len()).unwrap();
            assert_eq!(pl, b);
            assert_eq!(fixes, 3);
            let k = parse_binary(&pl, &t).unwrap();
            assert_eq!(k.seq, 1234);
            assert!((k.lat + 34.5).abs() < 1e-5);
            if v == 2 {
                assert_eq!(k.callsign, "4FSKTEST-V2");
                assert_eq!(k.custom[0], ("ascent_rate".to_string(), "5.0".to_string()));
                assert_eq!(
                    k.custom[1],
                    ("ext_temperature".to_string(), "-12.3".to_string())
                );
                assert_eq!(
                    k.custom[3],
                    ("ext_pressure".to_string(), "850.0".to_string())
                );
            } else {
                assert_eq!(k.callsign, "ID 3");
            }
            let s = parse_sentence(&k.sentence).unwrap();
            assert_eq!(s.callsign, k.callsign);
            assert_eq!(s.alt_m, 12345.0);
            let mut bad = pl.clone();
            bad[7] ^= 1;
            assert!(parse_binary(&bad, &t).is_none());
        }
        assert!(parse_sentence("$$X,1,00:00:00,1,2,3*0000").is_none());
        assert!(parse_sentence("").is_none());
        assert!(parse_sentence("$$*ZZZZ").is_none());
        assert!(parse_sentence("$$é,1,2*ab").is_none());
        let (ids, bad) = parse_id_list("# c\n1, A\n2\tB\nx, y\n3 C # z\n");
        assert_eq!(ids, vec![(1, "A".into()), (2, "B".into()), (3, "C".into())]);
        assert_eq!(bad, 1);
    }
}
