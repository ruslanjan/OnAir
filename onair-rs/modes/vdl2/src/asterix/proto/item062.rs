// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// EUROCONTROL ASTERIX surveillance data: the data block framing and the data items of categories 021 (ADS-B target reports, edition 2.x
// UAP), 048 (monoradar target reports) and 062 (system track data), written from the public category descriptions.

use super::*;

pub(super) fn be(d: &[u8]) -> u32 {
    d.iter().fold(0u32, |v, &b| (v << 8) | b as u32)
}

pub(super) fn sbe(d: &[u8]) -> i32 {
    let v = be(d);
    let bits = 8 * d.len() as u32;
    if bits < 32 && v & (1 << (bits - 1)) != 0 {
        (v | (!0u32 << bits)) as i32
    } else {
        v as i32
    }
}

/// A 14 / 15 bit two's complement field.
pub(super) fn signed_bits(v: u32, bits: u32) -> i32 {
    let v = v & ((1 << bits) - 1);
    if v & (1 << (bits - 1)) != 0 {
        v as i32 - (1 << bits)
    } else {
        v as i32
    }
}

/// One compound item: the present subfields (index -> bytes) and the bytes used, or None when it does not fit.
pub(super) fn read_compound<'a>(
    d: &'a [u8],
    subs: &[i32],
) -> Option<(Vec<Option<&'a [u8]>>, usize)> {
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
pub(super) fn item_len(d: &[u8], k: K) -> Option<usize> {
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

pub(super) fn wrap360(x: f64) -> f64 {
    x.rem_euclid(360.0)
}

pub(super) fn octal_digits(v12: u32) -> u32 {
    ((v12 >> 9) & 7) * 1000 + ((v12 >> 6) & 7) * 100 + ((v12 >> 3) & 7) * 10 + (v12 & 7)
}

pub(super) fn item048(t: &mut Target, id: &str, d: &[u8]) {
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

pub(super) fn item021(t: &mut Target, id: &str, d: &[u8]) {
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

pub(super) fn item062(t: &mut Target, id: &str, d: &[u8], k: K) {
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
pub(super) fn decode_record(cat: u8, d: &[u8]) -> Option<(Target, usize)> {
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
