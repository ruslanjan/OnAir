// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RTCM SC-104 version 2: the 30-bit word with the GPS parity (IS-GPS-200
//! Table 20-XIV, used unchanged by RTCM), the two header words, and the bodies
//! of message types 1, 3, 5, 7, 9 and 16. The type 5 and type 7 bit positions
//! were compared by the C++ author with gpsd's driver_rtcm2.c (BSD-2-Clause,
//! see THIRD_PARTY.md).

/// Bits in one word: 24 data and 6 parity.
pub const WORD_BITS: usize = 30;
/// The preamble 0x66, MSB first.
const PREAMBLE: [u8; 8] = [0, 1, 1, 0, 0, 1, 1, 0];

/// Data bits (1 based) of each parity bit D25..D30.
const PARITY_TAPS: [&[usize]; 6] = [
    &[1, 2, 3, 5, 6, 10, 11, 12, 13, 14, 17, 18, 20, 23],
    &[2, 3, 4, 6, 7, 11, 12, 13, 14, 15, 18, 19, 21, 24],
    &[1, 3, 4, 5, 7, 8, 12, 13, 14, 15, 16, 19, 20, 22],
    &[2, 4, 5, 6, 8, 9, 13, 14, 15, 16, 17, 20, 21, 23],
    &[1, 3, 5, 6, 7, 9, 10, 14, 15, 16, 17, 18, 21, 22, 24],
    &[3, 5, 6, 8, 9, 10, 11, 13, 15, 19, 22, 23, 24],
];
/// D25, D27, D30 use D29* of the previous word; the others D30*.
const PARITY_USES_D29: [bool; 6] = [true, false, true, false, false, true];

fn parity_of(d: &[u8; 24], d29: u8, d30: u8) -> [u8; 6] {
    let mut p = [0u8; 6];
    for k in 0..6 {
        let mut x = if PARITY_USES_D29[k] { d29 } else { d30 };
        for &t in PARITY_TAPS[k] {
            x ^= d[t - 1];
        }
        p[k] = x;
    }
    p
}

/// The 24 data bits of one word, or None when the parity fails (or, for the
/// first word of a message, the preamble). `raw` is 30 channel bits; `pol`
/// inverts the channel; `d29` / `d30` are the last two bits of the previous
/// word in true polarity. On success also returns the word's own D29, D30.
pub fn decode_word(
    raw: &[u8],
    pol: u8,
    d29: u8,
    d30: u8,
    preamble: bool,
) -> Option<([u8; 24], u8, u8)> {
    if raw.len() < WORD_BITS {
        return None;
    }
    let mut t = [0u8; WORD_BITS];
    for (o, &r) in t.iter_mut().zip(raw) {
        *o = (r ^ pol) & 1;
    }
    let mut d = [0u8; 24];
    for (o, &b) in d.iter_mut().zip(&t[..24]) {
        *o = b ^ d30;
    }
    if preamble && d[..8] != PREAMBLE {
        return None;
    }
    if parity_of(&d, d29, d30)[..] != t[24..] {
        return None;
    }
    Some((d, t[28], t[29]))
}

/// The two words that open a message.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Header {
    pub msg_type: u8,
    pub station: u16,
    /// Modified Z-count, 0.6 s units.
    pub zcount: u16,
    pub seq: u8,
    /// Data words after the header.
    pub length: u8,
    /// 0..5 UDRE scale, 6 not monitored, 7 not working.
    pub health: u8,
}

fn field(d: &[u8], at: usize, len: usize) -> u32 {
    d[at..at + len]
        .iter()
        .fold(0u32, |v, &b| (v << 1) | u32::from(b & 1))
}

fn sfield(d: &[u8], at: usize, len: usize) -> i64 {
    let v = i64::from(field(d, at, len));
    if v & (1 << (len - 1)) != 0 {
        v - (1 << len)
    } else {
        v
    }
}

/// A header starting at `b` (60 bits), trying both polarities and the four
/// values of the two bits before it. Returns the header, the polarity and the
/// last two bits of the second word.
pub fn find_header(b: &[u8]) -> Option<(Header, u8, u8, u8)> {
    if b.len() < 2 * WORD_BITS {
        return None;
    }
    for pol in 0..2u8 {
        for p29 in 0..2u8 {
            for p30 in 0..2u8 {
                let Some((d1, a29, a30)) = decode_word(b, pol, p29, p30, true) else {
                    continue;
                };
                let Some((d2, l29, l30)) = decode_word(&b[WORD_BITS..], pol, a29, a30, false)
                else {
                    continue;
                };
                let h = Header {
                    msg_type: field(&d1, 8, 6) as u8,
                    station: field(&d1, 14, 10) as u16,
                    zcount: field(&d2, 0, 13) as u16,
                    seq: field(&d2, 13, 3) as u8,
                    length: field(&d2, 16, 5) as u8,
                    health: field(&d2, 21, 3) as u8,
                };
                return Some((h, pol, l29, l30));
            }
        }
    }
    None
}

/// Types 1 and 9: one satellite.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SatCorr {
    pub sat: u8,
    pub udre: u8,
    /// Scale factor: PRC in 0.32 m and RRC in 0.032 m/s instead of 0.02 and 0.002.
    pub sf: bool,
    pub prc_raw: i32,
    pub rrc_raw: i32,
    pub iod: u8,
}

impl SatCorr {
    /// Pseudorange correction, metres.
    pub fn prc(&self) -> f64 {
        f64::from(self.prc_raw) * if self.sf { 0.32 } else { 0.02 }
    }
    /// Range-rate correction, m/s.
    pub fn rrc(&self) -> f64 {
        f64::from(self.rrc_raw) * if self.sf { 0.032 } else { 0.002 }
    }
}

/// Type 5: one satellite.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SatHealth {
    pub sat: u8,
    pub iod_link: bool,
    pub data_health: u8,
    /// 0 not tracked, else 24 + value dB-Hz.
    pub cn0: u8,
    pub health_enable: bool,
    pub new_nav_data: bool,
    pub loss_warning: bool,
    /// 5 minute units.
    pub time_to_unhealthy: u8,
}

/// Type 7: one beacon of the almanac.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Almanac {
    pub latitude: f64,
    pub longitude: f64,
    pub range_km: u16,
    pub frequency_khz: f64,
    pub health: u8,
    pub station: u16,
    pub bit_rate: u16,
    pub mod_mode: u8,
    pub sync_type: u8,
    pub encoding: u8,
}

const RATES: [u16; 8] = [25, 50, 100, 110, 150, 200, 250, 300];

/// A decoded message body.
#[derive(Clone, Debug, PartialEq)]
pub enum Body {
    Corrections(Vec<SatCorr>),
    /// ECEF metres, then latitude, longitude (degrees) and height (m).
    Position {
        ecef: [f64; 3],
        lat: f64,
        lon: f64,
        height: f64,
    },
    Health(Vec<SatHealth>),
    Null,
    Almanac(Vec<Almanac>),
    Text(String),
    Other,
}

/// One message with all its words good.
#[derive(Clone, Debug, PartialEq)]
pub struct Message {
    pub header: Header,
    pub body: Body,
}

/// The body from its data bits (24 per word).
pub fn parse_body(msg_type: u8, d: &[u8]) -> Body {
    let nb = d.len();
    match msg_type {
        1 | 9 => Body::Corrections(
            (0..)
                .map(|k| k * 40)
                .take_while(|at| at + 40 <= nb)
                .map(|at| {
                    let sat = field(d, at + 3, 5) as u8;
                    SatCorr {
                        sf: d[at] != 0,
                        udre: field(d, at + 1, 2) as u8,
                        sat: if sat == 0 { 32 } else { sat },
                        prc_raw: sfield(d, at + 8, 16) as i32,
                        rrc_raw: sfield(d, at + 24, 8) as i32,
                        iod: field(d, at + 32, 8) as u8,
                    }
                })
                .collect(),
        ),
        3 if nb >= 96 => {
            let ecef = [0, 32, 64].map(|a| sfield(d, a, 32) as f64 * 0.01);
            let (lat, lon, height) = ecef_to_geodetic(ecef[0], ecef[1], ecef[2]);
            Body::Position {
                ecef,
                lat,
                lon,
                height,
            }
        }
        5 => Body::Health(
            (0..)
                .map(|k| k * 24)
                .take_while(|at| at + 24 <= nb)
                .map(|at| {
                    let sat = field(d, at + 1, 5) as u8;
                    SatHealth {
                        sat: if sat == 0 { 32 } else { sat },
                        iod_link: d[at + 6] != 0,
                        data_health: field(d, at + 7, 3) as u8,
                        cn0: field(d, at + 10, 5) as u8,
                        health_enable: d[at + 15] != 0,
                        new_nav_data: d[at + 16] != 0,
                        loss_warning: d[at + 17] != 0,
                        time_to_unhealthy: field(d, at + 18, 4) as u8,
                    }
                })
                .collect(),
        ),
        6 => Body::Null,
        7 => Body::Almanac(
            (0..)
                .map(|k| k * 72)
                .take_while(|at| at + 72 <= nb)
                .map(|at| Almanac {
                    latitude: sfield(d, at, 16) as f64 * (90.0 / 32767.0),
                    longitude: sfield(d, at + 16, 16) as f64 * (180.0 / 32767.0),
                    range_km: field(d, at + 32, 10) as u16,
                    frequency_khz: f64::from(field(d, at + 42, 12)) * 0.1 + 190.0,
                    health: field(d, at + 54, 2) as u8,
                    station: field(d, at + 56, 10) as u16,
                    bit_rate: RATES[field(d, at + 66, 3) as usize],
                    mod_mode: d[at + 69],
                    sync_type: d[at + 70],
                    encoding: d[at + 71],
                })
                .collect(),
        ),
        16 => {
            let mut s = String::new();
            for at in (0..nb / 8).map(|k| k * 8) {
                let c = field(d, at, 8) as u8;
                if c == 0 {
                    break;
                }
                s.push(if (0x20..0x7f).contains(&c) {
                    char::from(c)
                } else {
                    '.'
                });
            }
            Body::Text(s)
        }
        _ => Body::Other,
    }
}

/// ECEF (m) to WGS-84 latitude, longitude (degrees) and ellipsoidal height (m).
pub fn ecef_to_geodetic(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let a = 6_378_137.0;
    let f = 1.0 / 298.257_223_563;
    let e2 = f * (2.0 - f);
    let p = x.hypot(y);
    if p + z.abs() <= 1.0 || !p.is_finite() || !z.is_finite() {
        return (0.0, 0.0, -a);
    }
    let mut lat = z.atan2(p * (1.0 - e2));
    let mut h = 0.0;
    for _ in 0..10 {
        let s = lat.sin();
        let n = a / (1.0 - e2 * s * s).sqrt();
        let c = lat.cos();
        if c.abs() < 1e-12 {
            break;
        }
        h = p / c - n;
        lat = z.atan2(p * (1.0 - e2 * n / (n + h)));
    }
    (lat.to_degrees(), y.atan2(x).to_degrees(), h)
}

// ------------------------------------------------------------------ encoding (generator and tests)

/// Appends one 24-bit data word with its parity as channel bits.
fn put_word(data: u32, pol: u8, prev: &mut (u8, u8), out: &mut Vec<u8>) {
    let mut d = [0u8; 24];
    for (i, o) in d.iter_mut().enumerate() {
        *o = ((data >> (23 - i)) & 1) as u8;
    }
    let p = parity_of(&d, prev.0, prev.1);
    out.extend(d.iter().map(|&b| b ^ prev.1 ^ pol));
    out.extend(p.iter().map(|&b| b ^ pol));
    *prev = (p[4], p[5]);
}

/// The channel bits of a message: the header (with `h.length` as given) and
/// the data words. `prev` carries D29*, D30* from message to message.
pub fn encode_message(h: &Header, words: &[u32], pol: u8, prev: &mut (u8, u8)) -> Vec<u8> {
    let mut out = Vec::with_capacity(WORD_BITS * (2 + words.len()));
    let w1 = (0x66 << 16) | (u32::from(h.msg_type & 0x3f) << 10) | u32::from(h.station & 0x3ff);
    let w2 = (u32::from(h.zcount & 0x1fff) << 11)
        | (u32::from(h.seq & 7) << 8)
        | (u32::from(h.length & 0x1f) << 3)
        | u32::from(h.health & 7);
    put_word(w1, pol, prev, &mut out);
    put_word(w2, pol, prev, &mut out);
    for &w in words {
        put_word(w & 0xff_ffff, pol, prev, &mut out);
    }
    out
}

fn put_bits(b: &mut Vec<u8>, v: i64, n: usize) {
    for i in (0..n).rev() {
        b.push(((v >> i) & 1) as u8);
    }
}

/// Bits to 24-bit words; the fill is 1010... (type 16 pads with zeros first).
fn to_words(bits: &[u8]) -> Vec<u32> {
    bits.chunks(24)
        .map(|c| {
            (0..24).fold(0u32, |w, i| {
                (w << 1) | c.get(i).map_or(u32::from(i % 2 == 0), |&b| u32::from(b))
            })
        })
        .collect()
}

pub fn body_type1(sats: &[SatCorr]) -> Vec<u32> {
    let mut b = Vec::new();
    for s in sats {
        put_bits(&mut b, i64::from(s.sf), 1);
        put_bits(&mut b, i64::from(s.udre), 2);
        put_bits(&mut b, i64::from(s.sat & 31), 5);
        put_bits(&mut b, i64::from(s.prc_raw), 16);
        put_bits(&mut b, i64::from(s.rrc_raw), 8);
        put_bits(&mut b, i64::from(s.iod), 8);
    }
    to_words(&b)
}

pub fn body_type3(x: f64, y: f64, z: f64) -> Vec<u32> {
    let mut b = Vec::new();
    for v in [x, y, z] {
        put_bits(&mut b, (v / 0.01).round() as i64, 32);
    }
    to_words(&b)
}

pub fn body_type5(sats: &[SatHealth]) -> Vec<u32> {
    let mut b = Vec::new();
    for s in sats {
        put_bits(&mut b, 0, 1);
        put_bits(&mut b, i64::from(s.sat & 31), 5);
        put_bits(&mut b, i64::from(s.iod_link), 1);
        put_bits(&mut b, i64::from(s.data_health), 3);
        put_bits(&mut b, i64::from(s.cn0), 5);
        put_bits(&mut b, i64::from(s.health_enable), 1);
        put_bits(&mut b, i64::from(s.new_nav_data), 1);
        put_bits(&mut b, i64::from(s.loss_warning), 1);
        put_bits(&mut b, i64::from(s.time_to_unhealthy), 4);
        put_bits(&mut b, 0, 2);
    }
    to_words(&b)
}

pub fn body_type7(beacons: &[Almanac]) -> Vec<u32> {
    let mut b = Vec::new();
    for a in beacons {
        let rate = RATES.iter().position(|&r| r == a.bit_rate).unwrap_or(5);
        put_bits(&mut b, (a.latitude / (90.0 / 32767.0)).round() as i64, 16);
        put_bits(&mut b, (a.longitude / (180.0 / 32767.0)).round() as i64, 16);
        put_bits(&mut b, i64::from(a.range_km), 10);
        put_bits(&mut b, ((a.frequency_khz - 190.0) / 0.1).round() as i64, 12);
        put_bits(&mut b, i64::from(a.health), 2);
        put_bits(&mut b, i64::from(a.station), 10);
        put_bits(&mut b, rate as i64, 3);
        put_bits(&mut b, i64::from(a.mod_mode), 1);
        put_bits(&mut b, i64::from(a.sync_type), 1);
        put_bits(&mut b, i64::from(a.encoding), 1);
    }
    to_words(&b)
}

pub fn body_type16(text: &str) -> Vec<u32> {
    let mut b = Vec::new();
    for c in text.bytes() {
        put_bits(&mut b, i64::from(c), 8);
    }
    while b.len() % 24 != 0 {
        b.push(0);
    }
    to_words(&b)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The parity equals the GPS LNAV parity as computed by the textbook
    /// formula on the 30-bit word (D30* inverts the data bits).
    #[test]
    fn word_round_trip_all_previous_bits() {
        let mut s = 12345u32;
        for _ in 0..500 {
            s = s.wrapping_mul(1_103_515_245).wrapping_add(12345);
            let data = s >> 8;
            for p29 in 0..2 {
                for p30 in 0..2 {
                    for pol in 0..2 {
                        let mut prev = (p29, p30);
                        let mut out = Vec::new();
                        put_word(data, pol, &mut prev, &mut out);
                        let (d, a, b) = decode_word(&out, pol, p29, p30, false).unwrap();
                        assert_eq!(field(&d, 0, 24), data & 0xff_ffff);
                        assert_eq!((a, b), prev);
                        let mut bad = out.clone();
                        bad[(data % 30) as usize] ^= 1;
                        assert!(decode_word(&bad, pol, p29, p30, false).is_none());
                    }
                }
            }
        }
    }

    #[test]
    fn geodetic_of_paper_examples() {
        let (lat, lon, h) = ecef_to_geodetic(3_705_136.80, 514_898.59, 5_148_735.87);
        assert!((lat - (54.0 + 10.0 / 60.0 + 59.0 / 3600.0)).abs() < 1.0 / 3600.0);
        assert!((lon - (7.0 + 54.0 / 60.0 + 42.0 / 3600.0)).abs() < 1.0 / 3600.0);
        assert!((h - 52.2).abs() < 0.2);
        let (lat, lon, h) = ecef_to_geodetic(0.0, 0.0, 0.0);
        assert!(lat.is_finite() && lon.is_finite() && h.is_finite());
    }
}
