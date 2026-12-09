// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FLARM air protocol "version 6" (the old, openly documented one: SoftRF / OGN) and the frame around it (port of
//! `core/src/flarm/flarm_proto.cpp`).
//!
//! On air: 868.2 and 868.4 MHz (Europe), 2-FSK +-50 kHz, 100 kchip/s Manchester coded; sync = Manchester(0xF531FAB6) (chips
//! 55 99 A5 A9 55 66 65 96, a data 1 is the chip pair 01); then 24 payload bytes and a CRC-16 (CCITT, 0xFFFF start) of them.
//! Payload word 0 (address, packet type, address type) is clear; words 1 - 5 are XXTEA (6 rounds) encrypted with a key made
//! from the sender's address, the time (64 s steps) and fixed constants. Packet type 0 = V6 position, 2 = the newer protocol
//! (only counted). The constants and the layout follow the open SoftRF (Legacy) and OGN descriptions of the old protocol.

pub const SYNC_WORD: u32 = 0xF531_FAB6;
pub const PAYLOAD_BYTES: usize = 24;
pub const FRAME_BYTES: usize = 26;
pub const CHIP_RATE: f64 = 100_000.0;

const KEY1: [u32; 8] = [
    0xe43276df, 0xdca83759, 0x9802b8ac, 0x4675a56b, 0xfc78ea65, 0x804b90ea, 0xb76542cd, 0x329dfa32,
];
const KEY2: u32 = 0x045d9f3b;
const KEY3: u32 = 0x87b562f4;
const DELTA: u32 = 0x9e3779b9;

pub const ADDR_RANDOM: u8 = 0;
pub const ADDR_ICAO: u8 = 1;
pub const ADDR_FLARM: u8 = 2;
pub const ADDR_ANONYMOUS: u8 = 3;

/// The decrypted V6 position packet.
#[derive(Clone, Debug, PartialEq)]
pub struct V6 {
    pub addr: u32,
    pub typ: u8,
    pub addr_type: u8,
    /// 10 bit signed, units of 0.1 m/s >> smult.
    pub vs_raw: i32,
    pub airborne: bool,
    pub stealth: bool,
    pub no_track: bool,
    pub gps: u32,
    pub aircraft_type: u8,
    /// The position's low bits (units of 128e-7 degrees); needs a reference position.
    pub lat19: u32,
    pub lon20: u32,
    /// Metres above the WGS84 ellipsoid, 13 bits.
    pub alt: u32,
    pub smult: u32,
    /// Four velocity samples, units of 0.25 m/s << smult (north / east).
    pub ns: [i8; 4],
    pub ew: [i8; 4],
}

impl Default for V6 {
    fn default() -> Self {
        V6 {
            addr: 0,
            typ: 0,
            addr_type: ADDR_FLARM,
            vs_raw: 0,
            airborne: true,
            stealth: false,
            no_track: false,
            gps: 323,
            aircraft_type: 1,
            lat19: 0,
            lon20: 0,
            alt: 0,
            smult: 0,
            ns: [0; 4],
            ew: [0; 4],
        }
    }
}

impl V6 {
    /// Stealth, no-track or anonymous: never shown.
    pub fn private(&self) -> bool {
        self.no_track || self.stealth || self.addr_type == ADDR_ANONYMOUS
    }
}

/// CRC-16/CCITT-FALSE.
pub fn crc16(d: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &b in d {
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

/// XXTEA on `v` (encrypt when `enc`), `rounds` (0: the standard 6 + 52 / n).
pub fn btea(v: &mut [u32], enc: bool, key: &[u32; 4], rounds: u32) {
    let n = v.len();
    if n < 2 {
        return;
    }
    let r = if rounds != 0 {
        rounds
    } else {
        6 + 52 / n as u32
    };
    let mx = |z: u32, y: u32, sum: u32, p: usize, e: u32| {
        ((z >> 5 ^ y << 2).wrapping_add(y >> 3 ^ z << 4))
            ^ ((sum ^ y).wrapping_add(key[(p & 3) ^ e as usize] ^ z))
    };
    if enc {
        let mut sum: u32 = 0;
        let mut z = v[n - 1];
        for _ in 0..r {
            sum = sum.wrapping_add(DELTA);
            let e = (sum >> 2) & 3;
            for p in 0..n - 1 {
                let y = v[p + 1];
                v[p] = v[p].wrapping_add(mx(z, y, sum, p, e));
                z = v[p];
            }
            let y = v[0];
            v[n - 1] = v[n - 1].wrapping_add(mx(z, y, sum, n - 1, e));
            z = v[n - 1];
        }
    } else {
        let mut sum = r.wrapping_mul(DELTA);
        let mut y = v[0];
        for _ in 0..r {
            let e = (sum >> 2) & 3;
            for p in (1..n).rev() {
                let z = v[p - 1];
                v[p] = v[p].wrapping_sub(mx(z, y, sum, p, e));
                y = v[p];
            }
            let z = v[n - 1];
            v[0] = v[0].wrapping_sub(mx(z, y, sum, 0, e));
            y = v[0];
            sum = sum.wrapping_sub(DELTA);
        }
    }
}

pub fn obscure(key: u32, seed: u32) -> u32 {
    let m1 = seed.wrapping_mul(key ^ (key >> 16));
    let m2 = seed.wrapping_mul(m1 ^ (m1 >> 16));
    m2 ^ (m2 >> 16)
}

/// The V6 key for unix time `ts` and `addr_shifted` = (addr << 8) & 0xFFFFFF.
pub fn v6_key(ts: u32, addr_shifted: u32) -> [u32; 4] {
    let mut k = [0u32; 4];
    for (i, v) in k.iter_mut().enumerate() {
        let ndx = if (ts >> 23) & 1 != 0 { i + 4 } else { i };
        *v = obscure(KEY1[ndx] ^ ((ts >> 6) ^ addr_shifted), KEY2) ^ KEY3;
    }
    k
}

fn rd32(p: &[u8], i: usize) -> u32 {
    u32::from_le_bytes([p[i], p[i + 1], p[i + 2], p[i + 3]])
}

/// The clear header's packet type: 0 V6, 2 the newer protocol.
pub fn packet_type(p: &[u8]) -> u8 {
    ((rd32(p, 0) >> 24) & 15) as u8
}
pub fn packet_addr(p: &[u8]) -> u32 {
    rd32(p, 0) & 0xFF_FFFF
}

fn parity(b: &[u8]) -> u32 {
    b.iter().map(|x| x.count_ones()).sum::<u32>() & 1
}

/// Encrypts a V6 packet for unix time `ts`.
pub fn encode_v6(p: &V6, ts: u32) -> [u8; PAYLOAD_BYTES] {
    let mut w = [0u32; 6];
    w[0] =
        (p.addr & 0xFF_FFFF) | (u32::from(p.typ & 15) << 24) | (u32::from(p.addr_type & 7) << 28);
    w[1] = (p.vs_raw as u32 & 0x3FF)
        | (u32::from(p.airborne) << 12)
        | (u32::from(p.stealth) << 13)
        | (u32::from(p.no_track) << 14)
        | ((p.gps & 0xFFF) << 16)
        | (u32::from(p.aircraft_type & 15) << 28);
    w[2] = (p.lat19 & 0x7FFFF) | ((p.alt & 0x1FFF) << 19);
    w[3] = (p.lon20 & 0xFFFFF) | ((p.smult & 3) << 30);
    w[4] = u32::from_le_bytes(p.ns.map(|v| v as u8));
    w[5] = u32::from_le_bytes(p.ew.map(|v| v as u8));
    let mut b = [0u8; PAYLOAD_BYTES];
    for i in 0..6 {
        b[4 * i..4 * i + 4].copy_from_slice(&w[i].to_le_bytes());
    }
    if parity(&b) != 0 {
        w[1] |= 1 << 15;
    }
    let key = v6_key(ts, (p.addr << 8) & 0xFF_FFFF);
    let mut e = [w[1], w[2], w[3], w[4], w[5]];
    btea(&mut e, true, &key, 6);
    b[..4].copy_from_slice(&w[0].to_le_bytes());
    for i in 0..5 {
        b[4 + 4 * i..8 + 4 * i].copy_from_slice(&e[i].to_le_bytes());
    }
    b
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DecodeError {
    NotV6,
    BadParity,
}

/// Decrypts a V6 packet for unix time `ts` and checks the parity.
pub fn decode_v6(p: &[u8], ts: u32) -> Result<V6, DecodeError> {
    if p.len() < PAYLOAD_BYTES {
        return Err(DecodeError::NotV6);
    }
    let w0 = rd32(p, 0);
    if (w0 >> 24) & 15 != 0 {
        return Err(DecodeError::NotV6);
    }
    let key = v6_key(ts, (w0 << 8) & 0xFF_FFFF);
    let mut e = [0u32; 5];
    for i in 0..5 {
        e[i] = rd32(p, 4 + 4 * i);
    }
    btea(&mut e, false, &key, 6);
    let mut b = [0u8; PAYLOAD_BYTES];
    b[..4].copy_from_slice(&w0.to_le_bytes());
    for i in 0..5 {
        b[4 + 4 * i..8 + 4 * i].copy_from_slice(&e[i].to_le_bytes());
    }
    if parity(&b) != 0 {
        return Err(DecodeError::BadParity);
    }
    let [w1, w2, w3, w4, w5] = e;
    Ok(V6 {
        addr: w0 & 0xFF_FFFF,
        typ: ((w0 >> 24) & 15) as u8,
        addr_type: ((w0 >> 28) & 7) as u8,
        vs_raw: (((w1 & 0x3FF) << 22) as i32) >> 22,
        airborne: (w1 >> 12) & 1 != 0,
        stealth: (w1 >> 13) & 1 != 0,
        no_track: (w1 >> 14) & 1 != 0,
        gps: (w1 >> 16) & 0xFFF,
        aircraft_type: ((w1 >> 28) & 15) as u8,
        lat19: w2 & 0x7FFFF,
        alt: w2 >> 19,
        lon20: w3 & 0xFFFFF,
        smult: w3 >> 30,
        ns: w4.to_le_bytes().map(|v| v as i8),
        ew: w5.to_le_bytes().map(|v| v as i8),
    })
}

/// Degrees to the 19 / 20 position bits.
pub fn pack_position(lat: f64, lon: f64) -> (u32, u32) {
    let f = |v: f64, mask: u32| {
        let x = (v * 1e7).round() as i32;
        let r = if x & 0x40 != 0 {
            if x < 0 { -1 } else { 1 }
        } else {
            0
        };
        ((x >> 7) + r) as u32 & mask
    };
    (f(lat, 0x7FFFF), f(lon, 0xFFFFF))
}

/// The 19 / 20 position bits to degrees around a reference position.
pub fn unpack_position(lat19: u32, lon20: u32, ref_lat: f64, ref_lon: f64) -> (f64, f64) {
    let rl = ((ref_lat * 1e7).round() as i32) >> 7;
    let ro = ((ref_lon * 1e7).round() as i32) >> 7;
    let mut la = (lat19 as i32).wrapping_sub(rl) & 0x7FFFF;
    if la >= 0x40000 {
        la -= 0x80000;
    }
    let mut lo = (lon20 as i32).wrapping_sub(ro) & 0xFFFFF;
    if lo >= 0x80000 {
        lo -= 0x100000;
    }
    (
        f64::from((la + rl) * 128) / 1e7,
        f64::from((lo + ro) * 128) / 1e7,
    )
}

/// Ground speed (m/s), track (degrees), climb (m/s).
pub fn unpack_velocity(p: &V6) -> (f64, f64, f64) {
    let ns = p.ns.iter().map(|&v| i32::from(v)).sum::<i32>() / 4;
    let ew = p.ew.iter().map(|&v| i32::from(v)).sum::<i32>() / 4;
    let m = f64::from(1u32 << p.smult.min(3));
    let speed = f64::from(ew * ew + ns * ns).sqrt() * m / 4.0;
    let mut track = 0.0;
    if ns != 0 || ew != 0 {
        track = f64::from(ew).atan2(f64::from(ns)).to_degrees();
        if track < 0.0 {
            track += 360.0;
        }
    }
    (speed, track, f64::from(p.vs_raw) * m / 10.0)
}

pub fn pack_velocity(speed: f64, track: f64, climb: f64, p: &mut V6) {
    let s4 = ((speed * 4.0).round() as i32).min(0x3FF);
    p.smult = if s4 & 0x200 != 0 {
        3
    } else if s4 & 0x100 != 0 {
        2
    } else if s4 & 0x080 != 0 {
        1
    } else {
        0
    };
    let sp = f64::from(s4 >> p.smult);
    let a = track.to_radians();
    let (ns, ew) = ((sp * a.cos()) as i32 as i8, (sp * a.sin()) as i32 as i8);
    p.ns = [ns; 4];
    p.ew = [ew; 4];
    p.vs_raw = (((climb * 10.0).round() as i32) >> p.smult).clamp(-512, 511);
}

pub fn aircraft_type_name(t: u8) -> &'static str {
    const N: [&str; 16] = [
        "unknown",
        "glider",
        "tow plane",
        "helicopter",
        "skydiver",
        "drop plane",
        "hang glider",
        "paraglider",
        "powered aircraft",
        "jet",
        "gyrocopter",
        "balloon",
        "airship",
        "UAV",
        "reserved",
        "static object",
    ];
    N[(t & 15) as usize]
}
pub fn addr_type_name(t: u8) -> &'static str {
    ["random", "ICAO", "FLARM", "anonymous"][(t & 3) as usize]
}

/// Manchester: 1 -> 01, 0 -> 10, MSB first, one chip per element.
pub fn manchester(bytes: &[u8]) -> Vec<u8> {
    bytes
        .iter()
        .flat_map(|b| {
            (0..8)
                .rev()
                .flat_map(move |k| if (b >> k) & 1 != 0 { [0, 1] } else { [1, 0] })
        })
        .collect()
}

/// 24 payload bytes to chips (the CRC added), the sync word first when `with_sync`.
pub fn frame_to_chips(payload: &[u8; PAYLOAD_BYTES], with_sync: bool) -> Vec<u8> {
    let mut f = [0u8; FRAME_BYTES];
    f[..PAYLOAD_BYTES].copy_from_slice(payload);
    let c = crc16(payload);
    f[24] = (c >> 8) as u8;
    f[25] = c as u8;
    let mut chips = if with_sync {
        manchester(&SYNC_WORD.to_be_bytes())
    } else {
        Vec::new()
    };
    chips.extend(manchester(&f));
    chips
}

/// Either byte order of the CRC.
pub fn check_crc(f: &[u8; FRAME_BYTES]) -> bool {
    let c = crc16(&f[..PAYLOAD_BYTES]);
    let (h, l) = ((c >> 8) as u8, c as u8);
    (f[24] == h && f[25] == l) || (f[25] == h && f[24] == l)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_answers() {
        let c = manchester(&SYNC_WORD.to_be_bytes());
        let want = [0x55u8, 0x99, 0xA5, 0xA9, 0x55, 0x66, 0x65, 0x96];
        assert_eq!(c.len(), 64);
        for i in 0..64 {
            assert_eq!((want[i >> 3] >> (7 - (i & 7))) & 1, c[i]);
        }
        assert_eq!(crc16(b"123456789"), 0x29B1);
    }

    #[test]
    fn xxtea_round_trip() {
        let (key, key2) = ([1, 2, 3, 4], [1, 2, 3, 5]);
        for rounds in [6, 0] {
            let v = [
                0x11111111u32,
                0x22222222,
                0x33333333,
                0x44444444,
                0x55555555,
            ];
            let mut w = v;
            btea(&mut w, true, &key, rounds);
            assert_ne!(v, w);
            let mut x = w;
            btea(&mut x, false, &key2, rounds);
            assert_ne!(v, x);
            btea(&mut w, false, &key, rounds);
            assert_eq!(v, w);
        }
    }

    #[test]
    fn v6_round_trip() {
        let mut p = V6 {
            addr: 0xDD1234,
            alt: 1450,
            vs_raw: -7,
            ..V6::default()
        };
        (p.lat19, p.lon20) = pack_position(54.7123, 25.2845);
        pack_velocity(27.3, 215.0, 2.1, &mut p);
        let ts = 1_800_000_123u32;
        let mut raw = encode_v6(&p, ts);
        assert_eq!((packet_type(&raw), packet_addr(&raw)), (0, 0xDD1234));
        let q = decode_v6(&raw, ts).unwrap();
        assert_eq!(
            (q.addr, q.alt, q.lat19, q.lon20),
            (p.addr, 1450, p.lat19, p.lon20)
        );
        let (la, lo) = unpack_position(q.lat19, q.lon20, 54.0, 25.0);
        assert!((la - 54.7123).abs() < 2e-5 && (lo - 25.2845).abs() < 2e-5);
        let (sp, tr, cl) = unpack_velocity(&q);
        assert!((sp - 27.3).abs() < 1.0 && (tr - 215.0).abs() < 4.0 && (cl - 2.1).abs() < 0.5);
        let bad = (1..=64u32)
            .filter(|i| decode_v6(&raw, ts + 64 * i).is_err())
            .count();
        assert!((16..=48).contains(&bad), "{bad}");
        let (la, lo) = unpack_position(
            pack_position(-33.9, -70.6).0,
            pack_position(-33.9, -70.6).1,
            -34.5,
            -71.0,
        );
        assert!((la + 33.9).abs() < 2e-5 && (lo + 70.6).abs() < 2e-5);
        raw[3] = (raw[3] & 0xF0) | 2;
        assert_eq!(decode_v6(&raw, ts), Err(DecodeError::NotV6));
    }
}
