// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! EUROCONTROL ASTERIX surveillance data: the data block framing and the data items of categories 021 (ADS-B target reports, edition 2.x
//! UAP), 048 (monoradar target reports) and 062 (system track data), written from the public category descriptions.
//!
//! Only what a track table and a map need is read out of each record; every other item is skipped by its length, and when an item is met
//! whose length is not known the rest of the record is left alone (`Target::partial`). Also: classic pcap captures (UDP payloads), the
//! polar / Cartesian to WGS-84 conversion, and the encoder the demo traffic and the tests use.

use std::f64::consts::PI;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Target {
    pub cat: u8,
    /// Data source identifier (item 010).
    pub sac: i32,
    pub sic: i32,
    /// Time of day (UTC, seconds since midnight).
    pub tod_s: Option<f64>,
    pub track_no: Option<u32>,
    pub address: Option<u32>,
    pub callsign: String,
    /// Mode 3/A code as four octal digits written as decimal.
    pub squawk: Option<u32>,
    pub squawk_invalid: bool,
    pub lat_lon: Option<(f64, f64)>,
    /// CAT 048 measured position: range (NM) and azimuth from north (degrees).
    pub polar: Option<(f64, f64)>,
    /// Cartesian position (m) from the system or radar origin.
    pub xy: Option<(f64, f64)>,
    pub flight_level: Option<f64>,
    pub alt_ft: Option<f64>,
    pub gs_kt: Option<f64>,
    pub track_deg: Option<f64>,
    pub vrate_fpm: Option<f64>,
    pub tas_kt: Option<f64>,
    pub on_ground: bool,
    /// "SSR + PSR", "Mode S roll-call", "ADS-B", "track", ...
    pub kind: String,
    pub dep: String,
    pub dst: String,
    pub partial: bool,
    /// The data items present, e.g. "010 140 020 040".
    pub items: String,
}

#[derive(Clone, Debug, Default)]
pub struct BlockStats {
    pub blocks: u64,
    pub records: u64,
    pub bad_blocks: u64,
    pub partial_records: u64,
    pub other_category: u64,
}

#[derive(Clone, Copy)]
enum K {
    None,
    Fixed(usize),
    Var,
    Var3,
    Rep(usize),
    Compound(&'static [i32]),
    Explicit,
}

/// Compound subfields: > 0 fixed length, 0 extendable, < 0 repetitive (a count octet and that many units of -len octets).
const S048_130: &[i32] = &[1, 1, 1, 1, 1, 1, 1];
const S062_380: &[i32] = &[
    3, 6, 2, 2, 2, 2, 2, 0, -15, 2, 2, 7, 2, 2, 2, 2, 2, 2, 1, 8, 1, 6, 2, 1, -8, 2, 2, 2,
];
const S062_290: &[i32] = &[1, 1, 1, 1, 2, 1, 1, 1, 1, 1];
const S062_295: &[i32] = &[1; 31];
const S062_390: &[i32] = &[2, 7, 4, 1, 4, 1, 4, 4, 3, 2, 2, -4, 6, 1, 7, 7, 2, 7];
const S062_110: &[i32] = &[1, 4, 6, 2, 2, 1, 1];
const S062_500: &[i32] = &[4, 2, 4, 1, 1, 2, 2, 1];
const S062_340: &[i32] = &[2, 4, 2, 4, 2, 1];
const S021_110: &[i32] = &[0, -15];
const S021_220: &[i32] = &[2, 2, 2, 1];
const S021_295: &[i32] = &[1; 34];

use K::*;

/// FRN -> item (index 0 is FRN 1).
const U048: &[(&str, K)] = &[
    ("010", Fixed(2)),
    ("140", Fixed(3)),
    ("020", Var),
    ("040", Fixed(4)),
    ("070", Fixed(2)),
    ("090", Fixed(2)),
    ("130", Compound(S048_130)),
    ("220", Fixed(3)),
    ("240", Fixed(6)),
    ("250", Rep(8)),
    ("161", Fixed(2)),
    ("042", Fixed(4)),
    ("200", Fixed(4)),
    ("170", Var),
    ("210", Fixed(4)),
    ("030", Var),
    ("080", Fixed(2)),
    ("100", Fixed(4)),
    ("110", Fixed(2)),
    ("120", None),
    ("230", Fixed(2)),
    ("260", Fixed(7)),
    ("055", Fixed(1)),
    ("050", Fixed(2)),
    ("065", Fixed(1)),
    ("060", Fixed(2)),
    ("SP", Explicit),
    ("RE", Explicit),
];
const U021: &[(&str, K)] = &[
    ("010", Fixed(2)),
    ("040", Var),
    ("161", Fixed(2)),
    ("015", Fixed(1)),
    ("071", Fixed(3)),
    ("130", Fixed(6)),
    ("131", Fixed(8)),
    ("072", Fixed(3)),
    ("150", Fixed(2)),
    ("151", Fixed(2)),
    ("080", Fixed(3)),
    ("073", Fixed(3)),
    ("074", Fixed(4)),
    ("075", Fixed(3)),
    ("076", Fixed(4)),
    ("140", Fixed(2)),
    ("090", Var),
    ("210", Fixed(1)),
    ("070", Fixed(2)),
    ("230", Fixed(2)),
    ("145", Fixed(2)),
    ("152", Fixed(2)),
    ("200", Fixed(1)),
    ("155", Fixed(2)),
    ("157", Fixed(2)),
    ("160", Fixed(4)),
    ("165", Fixed(2)),
    ("077", Fixed(3)),
    ("170", Fixed(6)),
    ("020", Fixed(1)),
    ("220", Compound(S021_220)),
    ("146", Fixed(2)),
    ("148", Fixed(2)),
    ("110", Compound(S021_110)),
    ("016", Fixed(1)),
    ("008", Fixed(1)),
    ("271", Var),
    ("132", Fixed(1)),
    ("250", Rep(8)),
    ("260", Fixed(7)),
    ("400", Fixed(1)),
    ("295", Compound(S021_295)),
    ("", None),
    ("", None),
    ("", None),
    ("", None),
    ("", None),
    ("RE", Explicit),
    ("SP", Explicit),
];
const U062: &[(&str, K)] = &[
    ("010", Fixed(2)),
    ("", None),
    ("015", Fixed(1)),
    ("070", Fixed(3)),
    ("105", Fixed(8)),
    ("100", Fixed(6)),
    ("185", Fixed(4)),
    ("210", Fixed(2)),
    ("060", Fixed(2)),
    ("245", Fixed(7)),
    ("380", Compound(S062_380)),
    ("040", Fixed(2)),
    ("080", Var),
    ("290", Compound(S062_290)),
    ("200", Fixed(1)),
    ("295", Compound(S062_295)),
    ("136", Fixed(2)),
    ("130", Fixed(2)),
    ("135", Fixed(2)),
    ("220", Fixed(2)),
    ("390", Compound(S062_390)),
    ("270", Var),
    ("300", Fixed(1)),
    ("110", Compound(S062_110)),
    ("120", Fixed(2)),
    ("510", Var3),
    ("500", Compound(S062_500)),
    ("340", Compound(S062_340)),
    ("", None),
    ("", None),
    ("", None),
    ("", None),
    ("", None),
    ("RE", Explicit),
    ("SP", Explicit),
];

fn be(d: &[u8]) -> u32 {
    d.iter().fold(0u32, |v, &b| (v << 8) | b as u32)
}

fn sbe(d: &[u8]) -> i32 {
    let v = be(d);
    let bits = 8 * d.len() as u32;
    if bits < 32 && v & (1 << (bits - 1)) != 0 {
        (v | (!0u32 << bits)) as i32
    } else {
        v as i32
    }
}

/// A 14 / 15 bit two's complement field.
fn signed_bits(v: u32, bits: u32) -> i32 {
    let v = v & ((1 << bits) - 1);
    if v & (1 << (bits - 1)) != 0 {
        v as i32 - (1 << bits)
    } else {
        v as i32
    }
}

/// One compound item: the present subfields (index -> bytes) and the bytes used, or None when it does not fit.
fn read_compound<'a>(d: &'a [u8], subs: &[i32]) -> Option<(Vec<Option<&'a [u8]>>, usize)> {
    let mut p = 0;
    let mut prim = Vec::new();
    loop {
        let b = *d.get(p)?;
        p += 1;
        prim.push(b);
        if b & 1 == 0 {
            break;
        }
        if prim.len() > 8 {
            return Option::None;
        }
    }
    let mut got = vec![Option::None; subs.len()];
    for (j, &pb) in prim.iter().enumerate() {
        for k in 0..7 {
            if pb & (0x80 >> k) == 0 {
                continue;
            }
            let idx = j * 7 + k;
            // a subfield this decoder does not know the length of
            let code = *subs.get(idx)?;
            let rest = d.get(p..)?;
            let n = if code > 0 {
                code as usize
            } else if code == 0 {
                let m = rest.iter().position(|b| b & 1 == 0)?;
                m + 1
            } else {
                1 + *rest.first()? as usize * (-code) as usize
            };
            if rest.len() < n {
                return Option::None;
            }
            got[idx] = Some(&rest[..n]);
            p += n;
        }
    }
    Some((got, p))
}

/// The length of one item at the start of `d`.
fn item_len(d: &[u8], k: K) -> Option<usize> {
    match k {
        Fixed(n) => (d.len() >= n).then_some(n),
        Var => {
            let m = d.iter().take(17).position(|b| b & 1 == 0)?;
            Some(m + 1)
        }
        Var3 => {
            let mut n = 0;
            loop {
                if d.len() < n + 3 || n > 48 {
                    return Option::None;
                }
                if d[n + 2] & 1 == 0 {
                    return Some(n + 3);
                }
                n += 3;
            }
        }
        Rep(u) => {
            let n = 1 + *d.first()? as usize * u;
            (d.len() >= n).then_some(n)
        }
        Explicit => {
            let n = *d.first()? as usize;
            (n >= 1 && d.len() >= n).then_some(n)
        }
        Compound(s) => read_compound(d, s).map(|(_, n)| n),
        None => Option::None,
    }
}

/// The ICAO 6 bit character set of the aircraft identification items.
pub fn icao6(d: &[u8], n_chars: usize) -> String {
    let bytes = (n_chars * 6).div_ceil(8);
    let mut s = String::new();
    for i in 0..n_chars {
        let bit = i * 6;
        let hi = *d.get(bit / 8).unwrap_or(&0) as u32;
        let lo = if bit / 8 + 1 < bytes {
            *d.get(bit / 8 + 1).unwrap_or(&0) as u32
        } else {
            0
        };
        let v = ((hi << 8 | lo) >> (16 - 6 - (bit % 8))) & 0x3F;
        s.push(match v {
            1..=26 => (b'A' + v as u8 - 1) as char,
            48..=57 => (b'0' + v as u8 - 48) as char,
            32 => ' ',
            _ => '?',
        });
    }
    s.trim_end().to_string()
}

fn wrap360(x: f64) -> f64 {
    x.rem_euclid(360.0)
}

fn octal_digits(v12: u32) -> u32 {
    ((v12 >> 9) & 7) * 1000 + ((v12 >> 6) & 7) * 100 + ((v12 >> 3) & 7) * 10 + (v12 & 7)
}

fn item048(t: &mut Target, id: &str, d: &[u8]) {
    match id {
        "010" => (t.sac, t.sic) = (d[0] as i32, d[1] as i32),
        "140" => t.tod_s = Some(be(&d[..3]) as f64 / 128.0),
        "020" => {
            const TYP: [&str; 8] = [
                "no detection",
                "PSR",
                "SSR",
                "SSR + PSR",
                "Mode S all-call",
                "Mode S roll-call",
                "Mode S all-call + PSR",
                "Mode S roll-call + PSR",
            ];
            t.kind = TYP[((d[0] >> 5) & 7) as usize].to_string();
            if d[0] & 0x10 != 0 {
                t.kind += " (simulated)";
            }
        }
        "040" => {
            t.polar = Some((
                be(&d[..2]) as f64 / 256.0,
                be(&d[2..4]) as f64 * 360.0 / 65536.0,
            ))
        }
        "070" => {
            t.squawk_invalid = d[0] & 0xC0 != 0;
            t.squawk = Some(octal_digits(be(&d[..2]) & 0xFFF));
        }
        "090" => t.flight_level = Some(signed_bits(be(&d[..2]), 14) as f64 * 0.25),
        "220" => t.address = Some(be(&d[..3])),
        "240" => t.callsign = icao6(d, 8),
        "161" => t.track_no = Some(be(&d[..2]) & 0xFFF),
        "042" => {
            t.xy = Some((
                sbe(&d[..2]) as f64 / 128.0 * 1852.0,
                sbe(&d[2..4]) as f64 / 128.0 * 1852.0,
            ))
        }
        "200" => {
            t.gs_kt = Some(be(&d[..2]) as f64 * 3600.0 / 16384.0);
            t.track_deg = Some(be(&d[2..4]) as f64 * 360.0 / 65536.0);
        }
        "110" if t.alt_ft.is_none() => t.alt_ft = Some(signed_bits(be(&d[..2]), 14) as f64 * 25.0),
        _ => {}
    }
}

fn item021(t: &mut Target, id: &str, d: &[u8]) {
    match id {
        "010" => (t.sac, t.sic) = (d[0] as i32, d[1] as i32),
        "040" => {
            const ATP: [&str; 8] = [
                "ADS-B (24 bit address)",
                "ADS-B (duplicate address)",
                "ADS-B (surface vehicle)",
                "ADS-B (anonymous)",
                "ADS-B",
                "ADS-B",
                "ADS-B",
                "ADS-B",
            ];
            t.kind = ATP[((d[0] >> 5) & 7) as usize].to_string();
            if d.len() >= 2 && d[1] & 0x80 != 0 {
                t.kind += ", differential correction";
            }
            if d.len() >= 2 && d[1] & 0x40 != 0 {
                t.on_ground = true;
            }
        }
        "161" => t.track_no = Some(be(&d[..2]) & 0xFFF),
        "130" => {
            t.lat_lon = Some((
                sbe(&d[..3]) as f64 * 180.0 / 8388608.0,
                sbe(&d[3..6]) as f64 * 180.0 / 8388608.0,
            ))
        }
        "131" => {
            t.lat_lon = Some((
                sbe(&d[..4]) as f64 * 180.0 / 1073741824.0,
                sbe(&d[4..8]) as f64 * 180.0 / 1073741824.0,
            ))
        }
        "080" => t.address = Some(be(&d[..3])),
        "073" | "071" if t.tod_s.is_none() => t.tod_s = Some(be(&d[..3]) as f64 / 128.0),
        "140" => t.alt_ft = Some(sbe(&d[..2]) as f64 * 6.25),
        "145" => t.flight_level = Some(sbe(&d[..2]) as f64 * 0.25),
        "151" => t.tas_kt = Some((be(&d[..2]) & 0x7FFF) as f64),
        "155" => t.vrate_fpm = Some(signed_bits(be(&d[..2]), 15) as f64 * 6.25),
        "157" if t.vrate_fpm.is_none() => {
            t.vrate_fpm = Some(signed_bits(be(&d[..2]), 15) as f64 * 6.25)
        }
        "160" => {
            t.gs_kt = Some((be(&d[..2]) & 0x7FFF) as f64 * 3600.0 / 16384.0);
            t.track_deg = Some(be(&d[2..4]) as f64 * 360.0 / 65536.0);
        }
        "170" => t.callsign = icao6(d, 8),
        "070" => t.squawk = Some(octal_digits(be(&d[..2]) & 0xFFF)),
        _ => {}
    }
}

fn item062(t: &mut Target, id: &str, d: &[u8], k: K) {
    match id {
        "010" => (t.sac, t.sic) = (d[0] as i32, d[1] as i32),
        "070" => t.tod_s = Some(be(&d[..3]) as f64 / 128.0),
        "105" => {
            t.lat_lon = Some((
                sbe(&d[..4]) as f64 * 180.0 / 33554432.0,
                sbe(&d[4..8]) as f64 * 180.0 / 33554432.0,
            ))
        }
        "100" => t.xy = Some((sbe(&d[..3]) as f64 * 0.5, sbe(&d[3..6]) as f64 * 0.5)),
        "185" => {
            let (vx, vy) = (sbe(&d[..2]) as f64 * 0.25, sbe(&d[2..4]) as f64 * 0.25);
            t.gs_kt = Some(vx.hypot(vy) / 0.514444);
            t.track_deg = Some(wrap360(vx.atan2(vy) * 180.0 / PI));
        }
        "060" => {
            t.squawk_invalid = d[0] & 0xC0 != 0;
            t.squawk = Some(octal_digits(be(&d[..2]) & 0xFFF));
        }
        "245" => t.callsign = icao6(&d[1..], 8),
        "040" => t.track_no = Some(be(&d[..2])),
        "136" => t.flight_level = Some(sbe(&d[..2]) as f64 * 0.25),
        "130" => t.alt_ft = Some(sbe(&d[..2]) as f64 * 6.25),
        "135" if t.alt_ft.is_none() => t.alt_ft = Some(signed_bits(be(&d[..2]), 15) as f64 * 25.0),
        "220" => t.vrate_fpm = Some(sbe(&d[..2]) as f64 * 6.25),
        "080" => {
            t.kind = if d[0] & 0x80 != 0 {
                "track (monosensor)"
            } else {
                "track"
            }
            .to_string();
            if d[0] & 0x40 != 0 {
                t.kind += ", SPI";
            }
        }
        "380" => {
            if let Compound(s) = k
                && let Some((got, _)) = read_compound(d, s)
            {
                if let Some(a) = got[0] {
                    t.address = Some(be(&a[..3]));
                }
                if let Some(c) = got[1] {
                    t.callsign = icao6(c, 8);
                }
                if let Some(v) = got[4] {
                    t.tas_kt = Some(be(&v[..2]) as f64);
                }
                if let Some(g) = got[17]
                    && t.gs_kt.is_none()
                {
                    t.gs_kt = Some(sbe(&g[..2]) as f64 * 3600.0 / 16384.0);
                }
            }
        }
        "390" => {
            if let Compound(s) = k
                && let Some((got, _)) = read_compound(d, s)
            {
                let ascii = |p: &[u8]| {
                    p.iter()
                        .filter(|&&c| c > 32 && c < 127)
                        .map(|&c| c as char)
                        .collect::<String>()
                };
                if let Some(c) = got[1]
                    && t.callsign.is_empty()
                {
                    t.callsign = ascii(c);
                }
                if let Some(x) = got[6] {
                    t.dep = ascii(x);
                }
                if let Some(x) = got[7] {
                    t.dst = ascii(x);
                }
            }
        }
        _ => {}
    }
}

/// One record: FSPEC, then the items in the order of the UAP. Returns the record and the bytes used, None when the FSPEC is cut.
fn decode_record(cat: u8, d: &[u8]) -> Option<(Target, usize)> {
    let tab = match cat {
        48 => U048,
        21 => U021,
        _ => U062,
    };
    let mut p = 0;
    let mut frns = Vec::new();
    let mut base = 0;
    loop {
        let b = *d.get(p)?;
        p += 1;
        for k in 0..7 {
            if b & (0x80 >> k) != 0 {
                frns.push(base + k + 1);
            }
        }
        base += 7;
        if b & 1 == 0 {
            break;
        }
        if base > 7 * 8 {
            return Option::None;
        }
    }
    let mut t = Target {
        cat,
        sac: -1,
        sic: -1,
        ..Target::default()
    };
    for frn in frns {
        let Some(&(id, k)) = tab.get(frn - 1) else {
            t.partial = true;
            break;
        };
        let Some(n) = item_len(&d[p..], k) else {
            // unknown length or cut: leave the rest of the record
            t.partial = true;
            break;
        };
        let it = &d[p..p + n];
        p += n;
        if !t.items.is_empty() {
            t.items.push(' ');
        }
        t.items += id;
        match cat {
            48 => item048(&mut t, id, it),
            21 => item021(&mut t, id, it),
            _ => item062(&mut t, id, it, k),
        }
    }
    Some((t, p))
}

/// Splits a buffer holding whole data blocks into blocks and decodes the records of categories 021, 048 and 062. Returns the bytes
/// consumed (a block with a bad length stops the walk).
pub fn decode_blocks(d: &[u8], out: &mut Vec<Target>, st: &mut BlockStats) -> usize {
    let mut pos = 0;
    while d.len() - pos >= 3 {
        let cat = d[pos];
        let len = (d[pos + 1] as usize) << 8 | d[pos + 2] as usize;
        if len < 3 || len > d.len() - pos {
            st.bad_blocks += 1;
            return pos;
        }
        st.blocks += 1;
        if matches!(cat, 21 | 48 | 62) {
            let mut r = &d[pos + 3..pos + len];
            while !r.is_empty() {
                let Some((t, used)) = decode_record(cat, r) else {
                    st.bad_blocks += 1;
                    break;
                };
                st.records += 1;
                if t.partial {
                    // the record's own end is not known: the rest of the block goes with it
                    st.partial_records += 1;
                    r = &[];
                } else {
                    r = &r[used.max(1).min(r.len())..];
                }
                out.push(t);
            }
        } else {
            st.other_category += 1;
        }
        pos += len;
    }
    pos
}

pub fn category_name(cat: u8) -> &'static str {
    match cat {
        21 => "CAT 021 ADS-B target reports",
        48 => "CAT 048 monoradar target reports",
        62 => "CAT 062 system track data",
        _ => "other category",
    }
}

pub fn squawk_text(s: Option<u32>) -> String {
    s.map(|s| format!("{s:04}"))
        .unwrap_or_else(|| "----".into())
}

// ------------------------------------------------------------------ encoding (the demo traffic and the tests)

fn put(v: &mut Vec<u8>, x: u32, n: usize) {
    for i in (0..n).rev() {
        v.push((x >> (8 * i)) as u8);
    }
}

fn put6(v: &mut Vec<u8>, s: &str, n_chars: usize) {
    let b = s.as_bytes();
    let mut acc = 0u64;
    for i in 0..n_chars {
        let c = match b.get(i) {
            Some(&ch @ b'A'..=b'Z') => (ch - b'A' + 1) as u64,
            Some(&ch @ b'0'..=b'9') => (ch - b'0' + 48) as u64,
            _ => 32,
        };
        acc = (acc << 6) | c;
    }
    let bytes = (n_chars * 6).div_ceil(8);
    for i in (0..bytes).rev() {
        v.push((acc >> (8 * i)) as u8);
    }
}

fn octal_field(sq: u32) -> u32 {
    ((sq / 1000) % 8) << 9 | ((sq / 100) % 10 % 8) << 6 | ((sq / 10) % 10 % 8) << 3 | (sq % 10 % 8)
}

fn fspec(frns: &[usize]) -> Vec<u8> {
    let top = frns.iter().copied().max().unwrap_or(0);
    let mut v = vec![0u8; top.div_ceil(7).max(1)];
    for &f in frns {
        v[(f - 1) / 7] |= 0x80 >> ((f - 1) % 7);
    }
    let n = v.len();
    for x in v.iter_mut().take(n - 1) {
        *x |= 1;
    }
    v
}

fn r(x: f64) -> u32 {
    x.round() as i64 as u32
}

/// A record of category 021 (edition 2.x), 048 or 062 from the fields that are set.
pub fn encode_record(t: &Target) -> Vec<u8> {
    let mut items: Vec<(usize, Vec<u8>)> = Vec::new();
    let mut add = |f: usize, b: Vec<u8>| items.push((f, b));
    let sid = ((t.sac & 255) as u32) << 8 | (t.sic & 255) as u32;
    let mut b = Vec::new();
    match t.cat {
        48 => {
            put(&mut b, sid, 2);
            add(1, std::mem::take(&mut b));
            if let Some(tod) = t.tod_s {
                put(&mut b, r(tod * 128.0), 3);
                add(2, std::mem::take(&mut b));
            }
            let typ: u8 = if t.kind.starts_with("Mode S roll-call + PSR") {
                7
            } else if t.kind == "SSR" {
                2
            } else if t.kind == "PSR" {
                1
            } else if t.kind.starts_with("Mode S roll-call") {
                5
            } else {
                3
            };
            add(3, vec![typ << 5]);
            if let Some((rho, th)) = t.polar {
                put(&mut b, r(rho * 256.0) & 0xFFFF, 2);
                put(&mut b, r(th * 65536.0 / 360.0) & 0xFFFF, 2);
                add(4, std::mem::take(&mut b));
            }
            if let Some(s) = t.squawk {
                put(&mut b, octal_field(s), 2);
                add(5, std::mem::take(&mut b));
            }
            if let Some(fl) = t.flight_level {
                put(&mut b, r(fl * 4.0) & 0x3FFF, 2);
                add(6, std::mem::take(&mut b));
            }
            if let Some(a) = t.address {
                put(&mut b, a, 3);
                add(8, std::mem::take(&mut b));
            }
            if !t.callsign.is_empty() {
                put6(&mut b, &t.callsign, 8);
                add(9, std::mem::take(&mut b));
            }
            if let Some(n) = t.track_no {
                put(&mut b, n & 0xFFF, 2);
                add(11, std::mem::take(&mut b));
            }
            if let Some((x, y)) = t.xy {
                put(&mut b, r(x / 1852.0 * 128.0) & 0xFFFF, 2);
                put(&mut b, r(y / 1852.0 * 128.0) & 0xFFFF, 2);
                add(12, std::mem::take(&mut b));
            }
            if let (Some(gs), Some(tr)) = (t.gs_kt, t.track_deg) {
                put(&mut b, r(gs / 3600.0 * 16384.0) & 0xFFFF, 2);
                put(&mut b, r(tr * 65536.0 / 360.0) & 0xFFFF, 2);
                add(13, std::mem::take(&mut b));
            }
        }
        21 => {
            put(&mut b, sid, 2);
            add(1, std::mem::take(&mut b));
            add(2, vec![0]);
            if let Some(n) = t.track_no {
                put(&mut b, n & 0xFFF, 2);
                add(3, std::mem::take(&mut b));
            }
            if let Some((la, lo)) = t.lat_lon {
                put(&mut b, r(la * 1073741824.0 / 180.0), 4);
                put(&mut b, r(lo * 1073741824.0 / 180.0), 4);
                add(7, std::mem::take(&mut b));
            }
            if let Some(a) = t.address {
                put(&mut b, a, 3);
                add(11, std::mem::take(&mut b));
            }
            if let Some(tod) = t.tod_s {
                put(&mut b, r(tod * 128.0), 3);
                add(12, std::mem::take(&mut b));
            }
            if let Some(a) = t.alt_ft {
                put(&mut b, r(a / 6.25) & 0xFFFF, 2);
                add(16, std::mem::take(&mut b));
            }
            if let Some(s) = t.squawk {
                put(&mut b, octal_field(s), 2);
                add(19, std::mem::take(&mut b));
            }
            if let Some(fl) = t.flight_level {
                put(&mut b, r(fl * 4.0) & 0xFFFF, 2);
                add(21, std::mem::take(&mut b));
            }
            if let Some(v) = t.vrate_fpm {
                put(&mut b, r(v / 6.25) & 0x7FFF, 2);
                add(24, std::mem::take(&mut b));
            }
            if let (Some(gs), Some(tr)) = (t.gs_kt, t.track_deg) {
                put(&mut b, r(gs / 3600.0 * 16384.0) & 0x7FFF, 2);
                put(&mut b, r(tr * 65536.0 / 360.0) & 0xFFFF, 2);
                add(26, std::mem::take(&mut b));
            }
            if !t.callsign.is_empty() {
                put6(&mut b, &t.callsign, 8);
                add(29, std::mem::take(&mut b));
            }
        }
        _ => {
            put(&mut b, sid, 2);
            add(1, std::mem::take(&mut b));
            if let Some(tod) = t.tod_s {
                put(&mut b, r(tod * 128.0), 3);
                add(4, std::mem::take(&mut b));
            }
            if let Some((la, lo)) = t.lat_lon {
                put(&mut b, r(la * 33554432.0 / 180.0), 4);
                put(&mut b, r(lo * 33554432.0 / 180.0), 4);
                add(5, std::mem::take(&mut b));
            }
            if let Some((x, y)) = t.xy {
                put(&mut b, r(x / 0.5) & 0xFFFFFF, 3);
                put(&mut b, r(y / 0.5) & 0xFFFFFF, 3);
                add(6, std::mem::take(&mut b));
            }
            if let (Some(gs), Some(tr)) = (t.gs_kt, t.track_deg) {
                let (v, a) = (gs * 0.514444, tr * PI / 180.0);
                put(&mut b, r(v * a.sin() / 0.25) & 0xFFFF, 2);
                put(&mut b, r(v * a.cos() / 0.25) & 0xFFFF, 2);
                add(7, std::mem::take(&mut b));
            }
            if let Some(s) = t.squawk {
                put(&mut b, octal_field(s), 2);
                add(9, std::mem::take(&mut b));
            }
            if !t.callsign.is_empty() {
                b.push(0);
                put6(&mut b, &t.callsign, 8);
                add(10, std::mem::take(&mut b));
            }
            if let Some(a) = t.address {
                // 380 with ADR (subfield 1) only
                b.push(0x80);
                put(&mut b, a, 3);
                add(11, std::mem::take(&mut b));
            }
            if let Some(n) = t.track_no {
                put(&mut b, n & 0xFFFF, 2);
                add(12, std::mem::take(&mut b));
            }
            add(13, vec![0]);
            if let Some(fl) = t.flight_level {
                put(&mut b, r(fl * 4.0) & 0xFFFF, 2);
                add(17, std::mem::take(&mut b));
            }
            if let Some(a) = t.alt_ft {
                put(&mut b, r(a / 6.25) & 0xFFFF, 2);
                add(18, std::mem::take(&mut b));
            }
            if let Some(v) = t.vrate_fpm {
                put(&mut b, r(v / 6.25) & 0xFFFF, 2);
                add(20, std::mem::take(&mut b));
            }
        }
    }
    let frns: Vec<usize> = items.iter().map(|i| i.0).collect();
    let mut rec = fspec(&frns);
    for (_, b) in items {
        rec.extend_from_slice(&b);
    }
    rec
}

pub fn wrap_block(cat: u8, records: &[Vec<u8>]) -> Vec<u8> {
    let n = 3 + records.iter().map(|r| r.len()).sum::<usize>();
    let mut b = vec![cat, (n >> 8) as u8, n as u8];
    for r in records {
        b.extend_from_slice(r);
    }
    b
}

// ------------------------------------------------------------------ geometry

const EARTH_R: f64 = 6371008.8;

/// A slant range (NM) and azimuth from the origin, with the altitude taken out, to WGS-84.
pub fn polar_to_lat_lon(
    lat0: f64,
    lon0: f64,
    rho_nm: f64,
    theta_deg: f64,
    alt_ft: f64,
) -> (f64, f64) {
    let slant = rho_nm * 1852.0;
    let h = alt_ft * 0.3048;
    let ground = (slant * slant - h * h).max(0.0).sqrt();
    let d = ground / EARTH_R;
    let th = theta_deg.to_radians();
    let p1 = lat0.to_radians();
    let p2 = (p1.sin() * d.cos() + p1.cos() * d.sin() * th.cos())
        .clamp(-1.0, 1.0)
        .asin();
    let l2 =
        lon0.to_radians() + (th.sin() * d.sin() * p1.cos()).atan2(d.cos() - p1.sin() * p2.sin());
    let lon = (l2.to_degrees() + 180.0).rem_euclid(360.0) - 180.0;
    (p2.to_degrees(), lon)
}

pub fn xy_to_lat_lon(lat0: f64, lon0: f64, x: f64, y: f64) -> (f64, f64) {
    polar_to_lat_lon(
        lat0,
        lon0,
        x.hypot(y) / 1852.0,
        x.atan2(y).to_degrees(),
        0.0,
    )
}

// ------------------------------------------------------------------ pcap

/// The UDP payloads of a classic pcap capture (Ethernet, Linux cooked, raw IP).
pub fn pcap_payloads(f: &[u8]) -> Result<Vec<Vec<u8>>, String> {
    if f.len() < 24 {
        return Err("too short for a capture file".into());
    }
    let m = u32::from_le_bytes([f[0], f[1], f[2], f[3]]);
    let little = match m {
        0xA1B2C3D4 | 0xA1B23C4D => true,
        0xD4C3B2A1 | 0x4D3CB2A1 => false,
        0x0A0D0D0A => {
            return Err(
                "this is a pcapng file: save it as classic pcap (Wireshark: File > Save As)".into(),
            );
        }
        _ => return Err("not a pcap file".into()),
    };
    let u32at = |o: usize| {
        let b = [f[o], f[o + 1], f[o + 2], f[o + 3]];
        if little {
            u32::from_le_bytes(b)
        } else {
            u32::from_be_bytes(b)
        }
    };
    let link = u32at(20);
    let mut out = Vec::new();
    let mut pos = 24;
    while pos + 16 <= f.len() {
        let incl = u32at(pos + 8) as usize;
        pos += 16;
        if incl > f.len() - pos {
            break;
        }
        let p = &f[pos..pos + incl];
        pos += incl;
        let n = p.len();
        let off = match link {
            1 => {
                if n < 14 {
                    continue;
                }
                let mut typ = (p[12] as u16) << 8 | p[13] as u16;
                let mut off = 14;
                while typ == 0x8100 && n >= off + 4 {
                    typ = (p[off + 2] as u16) << 8 | p[off + 3] as u16;
                    off += 4;
                }
                if typ != 0x0800 {
                    continue;
                }
                off
            }
            113 => {
                if n < 16 || ((p[14] as u16) << 8 | p[15] as u16) != 0x0800 {
                    continue;
                }
                16
            }
            101 | 228 => 0,
            _ => return Err(format!("unsupported link layer {link}")),
        };
        if n < off + 20 || p[off] >> 4 != 4 {
            continue;
        }
        let ihl = (p[off] & 15) as usize * 4;
        if ihl < 20 || n < off + ihl + 8 || p[off + 9] != 17 {
            continue;
        }
        if ((p[off + 6] as usize & 0x3F) << 8 | p[off + 7] as usize) != 0 {
            continue; // a fragment
        }
        let u = off + ihl;
        let ulen = (p[u + 4] as usize) << 8 | p[u + 5] as usize;
        if ulen < 8 {
            continue;
        }
        let plen = (ulen - 8).min(n - u - 8);
        out.push(p[u + 8..u + 8 + plen].to_vec());
    }
    Ok(out)
}

#[cfg(test)]
pub mod tests {
    use super::*;

    pub fn sample(cat: u8) -> Target {
        let mut t = Target {
            cat,
            sac: 25,
            sic: 3,
            tod_s: Some(43210.5),
            track_no: Some(1234),
            address: Some(0x4CA7B1),
            callsign: "RYR58NK".into(),
            squawk: Some(4521),
            flight_level: Some(240.0),
            gs_kt: Some(250.0),
            track_deg: Some(90.0),
            ..Target::default()
        };
        match cat {
            48 => {
                t.polar = Some((45.5, 100.25));
                t.kind = "Mode S roll-call + PSR".into();
            }
            _ => {
                t.lat_lon = Some((54.5, 25.25));
                t.vrate_fpm = Some(-800.0);
                t.alt_ft = Some(24100.0);
            }
        }
        t
    }

    #[test]
    fn records_round_trip() {
        for cat in [21u8, 48, 62] {
            let t = sample(cat);
            let block = wrap_block(cat, &[encode_record(&t), encode_record(&t)]);
            let mut out = Vec::new();
            let mut st = BlockStats::default();
            assert_eq!(decode_blocks(&block, &mut out, &mut st), block.len());
            assert_eq!(out.len(), 2, "cat {cat}");
            let r = &out[0];
            assert!(!r.partial, "cat {cat}: {}", r.items);
            assert_eq!(
                (r.sac, r.sic, r.address, r.squawk),
                (25, 3, Some(0x4CA7B1), Some(4521)),
                "cat {cat}"
            );
            assert_eq!(r.callsign, "RYR58NK");
            assert_eq!(r.flight_level, Some(240.0));
            assert!((r.tod_s.unwrap() - 43210.5).abs() < 0.01);
            assert!(
                (r.gs_kt.unwrap() - 250.0).abs() < 0.5,
                "cat {cat}: {:?}",
                r.gs_kt
            );
            assert!((r.track_deg.unwrap() - 90.0).abs() < 0.1);
            if cat == 48 {
                let (rho, th) = r.polar.unwrap();
                assert!((rho - 45.5).abs() < 0.01 && (th - 100.25).abs() < 0.01);
                assert_eq!(r.kind, "Mode S roll-call + PSR");
            } else {
                let (la, lo) = r.lat_lon.unwrap();
                assert!((la - 54.5).abs() < 1e-5 && (lo - 25.25).abs() < 1e-5);
                assert_eq!(r.vrate_fpm, Some(-800.0));
            }
        }
    }

    #[test]
    fn unknown_items_and_bad_blocks() {
        // CAT 048 with FRN 20 (item 120, length not known): the record stops there
        let mut rec = vec![0x81, 0x01, 0x04, 0x19, 0x03];
        rec.extend_from_slice(&[1, 2, 3, 4]);
        let block = wrap_block(48, &[rec]);
        let mut out = Vec::new();
        let mut st = BlockStats::default();
        decode_blocks(&block, &mut out, &mut st);
        assert_eq!(out.len(), 1);
        assert!(out[0].partial);
        assert_eq!(st.partial_records, 1);
        // a length beyond the buffer stops the walk; other categories are counted
        let mut st = BlockStats::default();
        let mut v = wrap_block(34, &[vec![1, 2, 3]]);
        v.extend_from_slice(&[48, 0xFF, 0xFF, 1]);
        assert_eq!(decode_blocks(&v, &mut out, &mut st), 6);
        assert_eq!((st.other_category, st.bad_blocks), (1, 1));
    }

    #[test]
    fn polar_conversion() {
        let (la, lo) = polar_to_lat_lon(54.0, 25.0, 60.0, 0.0, 0.0);
        assert!((la - 55.0).abs() < 0.01 && (lo - 25.0).abs() < 1e-9);
        let (la, lo) = xy_to_lat_lon(0.0, 0.0, 1852.0 * 60.0, 0.0);
        assert!(la.abs() < 1e-9 && (lo - 1.0).abs() < 0.01);
    }

    #[test]
    fn pcap_ethernet_udp() {
        let payload = wrap_block(21, &[encode_record(&sample(21))]);
        let mut pkt = vec![0u8; 14];
        pkt[12] = 0x08;
        let mut ip = vec![
            0x45, 0, 0, 0, 0, 0, 0x40, 0, 64, 17, 0, 0, 10, 0, 0, 1, 239, 1, 1, 1,
        ];
        let ulen = 8 + payload.len();
        ip.extend_from_slice(&[0x1F, 0x90, 0x1F, 0x90, (ulen >> 8) as u8, ulen as u8, 0, 0]);
        pkt.extend_from_slice(&ip);
        pkt.extend_from_slice(&payload);
        let mut f = vec![0xD4, 0xC3, 0xB2, 0xA1, 2, 0, 4, 0];
        f.extend_from_slice(&[0; 8]);
        f.extend_from_slice(&65535u32.to_le_bytes());
        f.extend_from_slice(&1u32.to_le_bytes());
        f.extend_from_slice(&[0; 8]);
        f.extend_from_slice(&(pkt.len() as u32).to_le_bytes());
        f.extend_from_slice(&(pkt.len() as u32).to_le_bytes());
        f.extend_from_slice(&pkt);
        let p = pcap_payloads(&f).unwrap();
        assert_eq!(p, vec![payload]);
        assert!(pcap_payloads(&[0x0A, 0x0D, 0x0D, 0x0A]).is_err());
    }
}
