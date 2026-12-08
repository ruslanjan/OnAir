// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! VDL Mode 4 link layer and PHY helpers: GFSK 19.2 kbit/s, NRZI, a ramp and a 0101 training sequence, ISO/IEC 13239 framing with the
//! X.25 FCS, burst header fields least significant bit first (ICAO Annex 10 Vol III 6.9.5, ETSI EN 301 842-2, ICAO Doc 9816 for the CPR).
//!
//! The sync burst's fixed field is the C++ app's simplified layout (12 bit CPR latitude, 14 bit longitude, odd / even flag). Two C++ bugs
//! are fixed here: the altitude was written with bits 12 - 15 and read back with bits 8 - 11 (so no altitude survived the round trip); it
//! is now one 12 bit field in 25 ft units. And a position was decoded locally against (0, 0) or (51, 0) whatever the aircraft's
//! whereabouts; the receiver now pairs an even and an odd report for a global decode and decodes locally only near a known position.
//! The C++ global decoder (unused there) had the factors of the zone index swapped; fixed and tested.

pub const BIT_RATE: f64 = 19_200.0;
pub const RAMP_BITS: usize = 16;
pub const SYNC_BITS: usize = 24;
/// First link-layer bit after the nominal burst start.
pub const DATA_START_BIT: usize = 40;
/// 0101... training sequence before the data segment.
pub const SYNC_PATTERN: [u8; SYNC_BITS] = [
    0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1,
];
/// Altitude unit of the sync burst field, ft.
pub const ALT_STEP_FT: i32 = 25;

const LAT_S: f64 = 4096.0;
const LON_S: f64 = 16384.0;

pub fn nrzi_encode(data: &[u8], mut level: u8) -> Vec<u8> {
    data.iter()
        .map(|&b| {
            if b == 0 {
                level ^= 1;
            }
            level
        })
        .collect()
}

pub fn nrzi_decode(line: &[u8]) -> Vec<u8> {
    let mut prev = 1;
    line.iter()
        .map(|&l| {
            let b = (l == prev) as u8;
            prev = l;
            b
        })
        .collect()
}

/// Ramp + sync + NRZI(data).
pub fn burst_line_bits(hdlc: &[u8]) -> Vec<u8> {
    let mut v = vec![1u8; RAMP_BITS];
    v.extend_from_slice(&SYNC_PATTERN);
    v.extend(nrzi_encode(hdlc, 1));
    v
}

fn crc_reg(p: &[u8]) -> u16 {
    let mut c = 0xFFFFu16;
    for &x in p {
        c ^= x as u16;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0x8408
            } else {
                c >> 1
            };
        }
    }
    c
}

pub fn fcs(p: &[u8]) -> u16 {
    !crc_reg(p)
}

pub fn fcs_ok(p: &[u8]) -> bool {
    p.len() >= 2 && crc_reg(p) == 0xF0B8
}

/// Flags, frames least significant bit first, bit stuffing.
pub fn hdlc_bits(frames: &[Vec<u8>]) -> Vec<u8> {
    let mut out = Vec::new();
    let flag = |o: &mut Vec<u8>| (0..8).for_each(|i| o.push((0x7E >> i) & 1));
    flag(&mut out);
    for f in frames {
        let mut ones = 0;
        for &v in f {
            for b in 0..8 {
                let bit = (v >> b) & 1;
                out.push(bit);
                if bit != 0 {
                    ones += 1;
                    if ones == 5 {
                        out.push(0);
                        ones = 0;
                    }
                } else {
                    ones = 0;
                }
            }
        }
        flag(&mut out);
    }
    out
}

/// The frames between flags (at least two octets, a whole number of octets).
pub fn hdlc_frames(bits: &[u8]) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    let mut cur: Vec<u8> = Vec::new();
    let (mut ones, mut sync, mut abort) = (0, false, false);
    for &b in bits {
        if b != 0 {
            ones += 1;
            if ones > 6 {
                abort = true;
                cur.clear();
            } else {
                cur.push(1);
            }
            continue;
        }
        if ones == 5 {
            ones = 0;
            continue;
        }
        if ones == 6 {
            let n = cur.len().saturating_sub(7);
            cur.truncate(n);
            if sync && !abort && cur.len() >= 16 && cur.len().is_multiple_of(8) && out.len() < 16 {
                out.push(
                    cur.chunks(8)
                        .map(|c| {
                            c.iter()
                                .enumerate()
                                .fold(0u8, |v, (i, &x)| v | (x & 1) << i)
                        })
                        .collect(),
                );
            }
            cur.clear();
            abort = false;
            sync = true;
            ones = 0;
            continue;
        }
        cur.push(0);
        ones = 0;
        if cur.len() > 8 * 512 {
            cur.clear();
            sync = false;
        }
    }
    out
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct BurstFields {
    pub autonomous: bool,
    pub rid: u32,
    pub ver: u32,
    /// 27 bit source: the type in bits 24 - 26, the address below.
    pub src: u32,
    pub burst_id: u32,
    pub msg_id: u32,
    /// Octets between the message ID and the CRC.
    pub info: Vec<u8>,
}

impl BurstFields {
    pub fn src_type(&self) -> u32 {
        (self.src >> 24) & 7
    }
}

fn put_lsb(raw: &mut Vec<u8>, v: u32, n: usize) {
    for i in 0..n {
        raw.push(((v >> i) & 1) as u8);
    }
}

fn get_lsb(bits: &[u8], i: &mut usize, n: usize) -> u32 {
    let mut v = 0;
    for k in 0..n {
        if let Some(&b) = bits.get(*i) {
            v |= ((b & 1) as u32) << k;
            *i += 1;
        }
    }
    v
}

/// The frame with its FCS.
pub fn pack_burst(f: &BurstFields) -> Vec<u8> {
    let mut raw = Vec::new();
    put_lsb(&mut raw, (!f.autonomous) as u32, 1);
    put_lsb(&mut raw, f.rid & 1, 1);
    put_lsb(&mut raw, f.ver & 7, 3);
    put_lsb(&mut raw, f.src >> 24, 3);
    put_lsb(&mut raw, f.src & 0xFFFFFF, 24);
    put_lsb(&mut raw, f.burst_id & 0xFF, 8);
    put_lsb(&mut raw, f.msg_id & 0x1F, 5);
    for &o in &f.info {
        put_lsb(&mut raw, o as u32, 8);
    }
    while !raw.len().is_multiple_of(8) {
        raw.push(0);
    }
    let mut frame: Vec<u8> = raw
        .chunks(8)
        .map(|c| {
            c.iter()
                .enumerate()
                .fold(0u8, |v, (i, &x)| v | (x & 1) << i)
        })
        .collect();
    let c = fcs(&frame);
    frame.extend_from_slice(&c.to_le_bytes());
    frame
}

/// A frame without its FCS.
pub fn parse_burst(frame: &[u8]) -> Option<BurstFields> {
    if frame.len() < 6 {
        return None;
    }
    let bits: Vec<u8> = frame
        .iter()
        .flat_map(|&x| (0..8).map(move |b| (x >> b) & 1))
        .collect();
    let mut i = 0;
    let autonomous = get_lsb(&bits, &mut i, 1) == 0;
    let rid = get_lsb(&bits, &mut i, 1);
    let ver = get_lsb(&bits, &mut i, 3);
    let hi = get_lsb(&bits, &mut i, 3);
    let lo = get_lsb(&bits, &mut i, 24);
    let burst_id = get_lsb(&bits, &mut i, 8);
    let msg_id = get_lsb(&bits, &mut i, 5);
    let mut info = Vec::new();
    while i + 8 <= bits.len() {
        info.push(get_lsb(&bits, &mut i, 8) as u8);
    }
    Some(BurstFields {
        autonomous,
        rid,
        ver,
        src: hi << 24 | lo,
        burst_id,
        msg_id,
        info,
    })
}

fn modp(x: f64, y: f64) -> f64 {
    x.rem_euclid(y)
}

fn nl(lat: f64) -> i32 {
    onair_adsb::cpr::nl(lat).max(1)
}

pub fn cpr_encode(lat: f64, lon: f64, odd: bool) -> (u32, u32) {
    let i = odd as i32 as f64;
    let dlat = 360.0 / (15.0 - i);
    let yz = (LAT_S * modp(lat, dlat) / dlat + 0.5).floor();
    let rlat = dlat * (yz / LAT_S + (lat / dlat).floor());
    let dlon = 360.0 / (nl(rlat) - i as i32).max(1) as f64;
    let xz = (LON_S * modp(lon, dlon) / dlon + 0.5).floor();
    (modp(yz, LAT_S) as u32, modp(xz, LON_S) as u32)
}

/// Decoding near a reference (good within half a zone, about 12 degrees of latitude).
pub fn cpr_decode_local(
    lat_c: u32,
    lon_c: u32,
    odd: bool,
    ref_lat: f64,
    ref_lon: f64,
) -> Option<(f64, f64)> {
    let i = odd as i32 as f64;
    let dlat = 360.0 / (15.0 - i);
    let lc = lat_c as f64 / LAT_S;
    let j = (ref_lat / dlat).floor() + (0.5 + modp(ref_lat, dlat) / dlat - lc).floor();
    let rlat = dlat * (j + lc);
    if !(-90.0..=90.0).contains(&rlat) {
        return None;
    }
    let dlon = 360.0 / (nl(rlat) - i as i32).max(1) as f64;
    let xc = lon_c as f64 / LON_S;
    let m = (ref_lon / dlon).floor() + (0.5 + modp(ref_lon, dlon) / dlon - xc).floor();
    let mut rlon = dlon * (m + xc);
    if rlon >= 180.0 {
        rlon -= 360.0;
    }
    if rlon < -180.0 {
        rlon += 360.0;
    }
    Some((rlat, rlon))
}

/// Decoding of an even and an odd report of one place (no reference needed).
pub fn cpr_decode_global(
    lat_e: u32,
    lon_e: u32,
    lat_o: u32,
    lon_o: u32,
    odd_latest: bool,
) -> Option<(f64, f64)> {
    let (le, lo) = (lat_e as f64 / LAT_S, lat_o as f64 / LAT_S);
    // the zone index: (even zones - 1) x even - (even zones) x odd (the C++ had the two factors swapped)
    let j = (14.0 * le - 15.0 * lo + 0.5).floor();
    let mut ve = 360.0 / 15.0 * (modp(j, 15.0) + le);
    let mut vo = 360.0 / 14.0 * (modp(j, 14.0) + lo);
    if ve >= 270.0 {
        ve -= 360.0;
    }
    if vo >= 270.0 {
        vo -= 360.0;
    }
    if !(-90.0..=90.0).contains(&ve) || !(-90.0..=90.0).contains(&vo) || nl(ve) != nl(vo) {
        return None;
    }
    let rlat = if odd_latest { vo } else { ve };
    let n = nl(rlat);
    let ni = (n - odd_latest as i32).max(1);
    let m =
        ((lon_e as f64 / LON_S) * (n - 1) as f64 - (lon_o as f64 / LON_S) * n as f64 + 0.5).floor();
    let c = if odd_latest { lon_o } else { lon_e } as f64 / LON_S;
    let mut rlon = 360.0 / ni as f64 * (modp(m, ni as f64) + c);
    if rlon >= 180.0 {
        rlon -= 360.0;
    }
    Some((rlat, rlon))
}

/// The sync burst's fixed field.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SyncInfo {
    pub lat_c: u32,
    pub lon_c: u32,
    pub odd: bool,
    pub alt_ft: Option<i32>,
}

pub fn sync_burst_info(
    lat: f64,
    lon: f64,
    alt_ft: Option<i32>,
    odd: bool,
    src_type: u32,
) -> Vec<u8> {
    let (la, lo) = cpr_encode(lat, lon, odd);
    // 12 bits of 25 ft from -1000 ft; all ones: no altitude
    let alt = alt_ft
        .map(|a| (((a + 1000) / ALT_STEP_FT).clamp(0, 0xFFE)) as u32)
        .unwrap_or(0xFFF);
    let mut info = vec![0u8; 14];
    info[0] = ((src_type & 7) << 5) as u8;
    info[1] = 0x10 | if odd { 0x08 } else { 0 };
    info[2] = la as u8;
    info[3] = ((la >> 8) & 0x0F) as u8 | (((alt >> 8) & 0x0F) << 4) as u8;
    info[4] = alt as u8;
    info[5] = lo as u8;
    info[6] = ((lo >> 8) & 0x3F) as u8;
    info[7] = ((lo >> 14) & 3) as u8 | 0x30;
    info
}

pub fn parse_sync_info(info: &[u8]) -> Option<SyncInfo> {
    if info.len() < 8 {
        return None;
    }
    let lat_c = info[2] as u32 | ((info[3] & 0x0F) as u32) << 8;
    let lon_c = info[5] as u32 | ((info[6] & 0x3F) as u32) << 8 | ((info[7] & 3) as u32) << 14;
    let alt = ((info[3] >> 4) as u32) << 8 | info[4] as u32;
    Some(SyncInfo {
        lat_c,
        lon_c,
        odd: info[1] & 0x08 != 0,
        alt_ft: (alt != 0xFFF).then(|| alt as i32 * ALT_STEP_FT - 1000),
    })
}

/// DLS user data: a two octet stub header and the text.
pub fn dls_user_info(text: &str) -> Vec<u8> {
    let mut info = vec![0u8; 2.max(2 + text.len().min(30))];
    info[0] = 0x10;
    info[1] = text.len().min(30) as u8;
    info[2..].copy_from_slice(&text.as_bytes()[..text.len().min(30)]);
    info
}

pub fn addr_type_name(t: u32) -> &'static str {
    match t {
        0 => "unknown",
        1 => "aircraft",
        4 => "ground (ADM)",
        5 => "ground (DEL)",
        7 => "all stations",
        _ => "reserved",
    }
}

pub fn msg_id_name(id: u32) -> &'static str {
    match id {
        1 => "SYNC",
        3 => "DLS",
        7 => "UCTRL",
        8 => "GEN_REQ",
        9 => "GEN_CONF",
        _ => "VSS",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn burst_round_trip_through_the_line() {
        let f = BurstFields {
            autonomous: true,
            src: 1 << 24 | 0x4CA2B1,
            burst_id: 1,
            msg_id: 1,
            info: sync_burst_info(51.42, -0.48, Some(35000), true, 1),
            ..BurstFields::default()
        };
        let frame = pack_burst(&f);
        assert!(fcs_ok(&frame));
        let line = burst_line_bits(&hdlc_bits(std::slice::from_ref(&frame)));
        let data = nrzi_decode(&line[DATA_START_BIT..]);
        let fr = hdlc_frames(&data);
        assert_eq!(fr, vec![frame.clone()]);
        let p = parse_burst(&fr[0][..fr[0].len() - 2]).unwrap();
        assert_eq!(p.src_type(), 1);
        assert_eq!(p.src & 0xFFFFFF, 0x4CA2B1);
        assert_eq!((p.msg_id, p.burst_id), (1, 1));
        let s = parse_sync_info(&p.info).unwrap();
        assert_eq!(s.alt_ft, Some(35000));
        assert!(s.odd);
    }

    #[test]
    fn cpr_global_and_local() {
        for &(la, lo) in &[(51.42, -0.48), (-33.9, 151.2), (64.1, -21.9), (0.3, 179.9)] {
            let (le, oe) = cpr_encode(la, lo, false);
            let (lo_, oo) = cpr_encode(la, lo, true);
            let (a, b) = cpr_decode_global(le, oe, lo_, oo, true).unwrap();
            assert!(
                (a - la).abs() < 0.01 && (b - lo).abs() < 0.02,
                "{la} {lo}: {a} {b}"
            );
            let (a, b) = cpr_decode_local(lo_, oo, true, la + 2.0, lo - 3.0).unwrap();
            assert!(
                (a - la).abs() < 0.01 && (b - lo).abs() < 0.02,
                "{la} {lo}: {a} {b}"
            );
        }
        // the C++ decoder's fixed reference (0, 0) puts a London position in the wrong zone
        let (c1, c2) = cpr_encode(51.42, -0.48, false);
        let (a, _) = cpr_decode_local(c1, c2, false, 0.0, 0.0).unwrap();
        assert!((a - 51.42).abs() > 1.0);
    }
}
