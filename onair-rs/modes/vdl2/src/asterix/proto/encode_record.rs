// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// EUROCONTROL ASTERIX surveillance data: the data block framing and the data items of categories 021 (ADS-B target reports, edition 2.x
// UAP), 048 (monoradar target reports) and 062 (system track data), written from the public category descriptions.

use super::*;

pub fn squawk_text(s: Option<u32>) -> String {
    s.map(|s| format!("{s:04}"))
        .unwrap_or_else(|| "----".into())
}

// ------------------------------------------------------------------ encoding (the demo traffic and the tests)

pub(super) fn put(v: &mut Vec<u8>, x: u32, n: usize) {
    for i in (0..n).rev() {
        v.push((x >> (8 * i)) as u8);
    }
}

pub(super) fn put6(v: &mut Vec<u8>, s: &str, n_chars: usize) {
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

pub(super) fn octal_field(sq: u32) -> u32 {
    ((sq / 1000) % 8) << 9 | ((sq / 100) % 10 % 8) << 6 | ((sq / 10) % 10 % 8) << 3 | (sq % 10 % 8)
}

pub(super) fn fspec(frns: &[usize]) -> Vec<u8> {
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

pub(super) fn r(x: f64) -> u32 {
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
