// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Motorola LRRP position reports over IPv4 / UDP (port of core/src/dmr/dmr_lrrp.cpp): the document id, its length and the
//! tokens request-id (0x22), circle-2d (0x51), point-2d (0x66), speed (0x6C), direction (0x56), result (0x37), info-time (0x34).

/// A decoded report.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Location {
    pub fix: Option<(f64, f64)>,
    pub radius_m: Option<f64>,
    pub speed_ms: Option<f64>,
    pub heading_deg: Option<f64>,
    pub result: Option<u32>,
}

fn be16(p: &[u8]) -> usize {
    (usize::from(p[0]) << 8) | usize::from(p[1])
}
fn be32(p: &[u8]) -> u32 {
    u32::from_be_bytes([p[0], p[1], p[2], p[3]])
}

fn uintvar(d: &[u8], p: &mut usize, end: usize) -> Option<u32> {
    let mut out = 0u32;
    for _ in 0..5 {
        if *p >= end {
            return None;
        }
        let b = d[*p];
        *p += 1;
        out = (out << 7) | u32::from(b & 0x7F);
        if b & 0x80 == 0 {
            return Some(out);
        }
    }
    None
}

fn ufloatvar(d: &[u8], p: &mut usize, end: usize) -> Option<f64> {
    let i = uintvar(d, p, end)?;
    let f0 = *p;
    let f = uintvar(d, p, end)?;
    let scale = 128f64.powi((*p - f0) as i32);
    Some(f64::from(i) + f64::from(f) / scale)
}

fn parse_doc(d: &[u8], start: usize, end: usize, strict: bool) -> Option<Location> {
    let mut p = start;
    let _doc = uintvar(d, &mut p, end)?;
    let len = uintvar(d, &mut p, end)? as usize;
    let mut de = p.checked_add(len)?;
    if de > end {
        if strict {
            return None;
        }
        de = end;
    }
    let mut out = Location::default();
    while p < de {
        let Some(tok) = uintvar(d, &mut p, de) else {
            break;
        };
        match tok {
            0x22 => {
                let Some(n) = uintvar(d, &mut p, de) else {
                    break;
                };
                if p + n as usize > de {
                    break;
                }
                p += n as usize;
            }
            0x51 | 0x66 => {
                if p + 8 > de {
                    break;
                }
                let la = be32(&d[p..]) as i32;
                let lo = be32(&d[p + 4..]);
                p += 8;
                let lat = f64::from(la) * 90.0 / 2_147_483_648.0;
                let mut lon = f64::from(lo) * 360.0 / 4_294_967_296.0;
                if lon > 180.0 {
                    lon -= 360.0;
                }
                out.fix = Some((lat, lon));
                if tok == 0x51 {
                    let Some(r) = ufloatvar(d, &mut p, de) else {
                        break;
                    };
                    out.radius_m = Some(r);
                }
            }
            0x6C => {
                let Some(s) = ufloatvar(d, &mut p, de) else {
                    break;
                };
                out.speed_ms = Some(s);
            }
            0x56 => {
                if p >= de {
                    break;
                }
                out.heading_deg = Some(f64::from(d[p]) * 2.0);
                p += 1;
            }
            0x37 => {
                let Some(c) = uintvar(d, &mut p, de) else {
                    break;
                };
                out.result = Some(c);
            }
            0x34 => {
                if p + 5 > de {
                    break;
                }
                p += 5;
            }
            _ => {
                if strict {
                    return None;
                }
                break;
            }
        }
    }
    if strict && p != de {
        return None;
    }
    if out.fix.is_some() || out.result.is_some() {
        Some(out)
    } else {
        None
    }
}

/// An LRRP report in an IPv4 / UDP packet.
pub fn parse(data: &[u8]) -> Option<Location> {
    if data.len() < 28 || data[0] >> 4 != 4 || data[9] != 17 {
        return None;
    }
    let ihl = usize::from(data[0] & 15) * 4;
    if ihl < 20 || ihl + 8 > data.len() {
        return None;
    }
    let total = be16(&data[2..]);
    if total < ihl + 8 || total > data.len() {
        return None;
    }
    let udp = be16(&data[ihl + 4..]);
    if udp < 8 || ihl + udp > total {
        return None;
    }
    parse_doc(data, ihl + 8, ihl + udp, false)
}

fn put_uintvar(v: &mut Vec<u8>, mut x: u32) {
    let mut t = vec![(x & 0x7F) as u8];
    x >>= 7;
    while x != 0 {
        t.push((x & 0x7F) as u8 | 0x80);
        x >>= 7;
    }
    v.extend(t.iter().rev());
}

/// A Triggered-Location-Report with a fix, in IPv4 / UDP (ports 4001), as the C++ encoder builds it.
pub fn encode(lat: f64, lon: f64, radius_m: f64, request_id: u16) -> Vec<u8> {
    let mut tok = vec![0x22];
    put_uintvar(&mut tok, 2);
    tok.extend_from_slice(&request_id.to_be_bytes());
    tok.push(0x51);
    let lat = lat.clamp(-90.0, 90.0);
    let mut lon = lon;
    while lon >= 180.0 {
        lon -= 360.0;
    }
    while lon < -180.0 {
        lon += 360.0;
    }
    tok.extend_from_slice(&((lat * 2_147_483_648.0 / 90.0).round() as i64 as i32).to_be_bytes());
    let lu = if lon < 0.0 { lon + 360.0 } else { lon };
    tok.extend_from_slice(&((lu * 4_294_967_296.0 / 360.0).round() as i64 as u32).to_be_bytes());
    let r = radius_m.max(0.0);
    put_uintvar(&mut tok, r as u32);
    put_uintvar(&mut tok, (((r - r.floor()) * 128.0 + 0.5) as u32) & 0x7F);
    let mut doc = Vec::new();
    put_uintvar(&mut doc, 0x0D);
    put_uintvar(&mut doc, tok.len() as u32);
    doc.extend(tok);
    let total = 28 + doc.len();
    let mut p = vec![
        0x45,
        0,
        (total >> 8) as u8,
        total as u8,
        0,
        0,
        0,
        0,
        64,
        17,
        0,
        0,
        10,
        0,
        0,
        1,
        10,
        0,
        0,
        2,
    ];
    let mut sum: u32 = (0..20)
        .step_by(2)
        .map(|i| (u32::from(p[i]) << 8) | u32::from(p[i + 1]))
        .sum();
    while sum >> 16 != 0 {
        sum = (sum & 0xFFFF) + (sum >> 16);
    }
    let hc = !(sum as u16);
    p[10] = (hc >> 8) as u8;
    p[11] = hc as u8;
    let ul = 8 + doc.len();
    p.extend_from_slice(&[0x0F, 0xA1, 0x0F, 0xA1, (ul >> 8) as u8, ul as u8, 0, 0]);
    p.extend(doc);
    p
}

#[cfg(test)]
mod tests {
    #[test]
    fn round_trip() {
        let p = super::encode(54.6872, 25.2797, 5.0, 1);
        let l = super::parse(&p).unwrap();
        let (la, lo) = l.fix.unwrap();
        assert!((la - 54.6872).abs() < 1e-6 && (lo - 25.2797).abs() < 1e-6);
        assert_eq!(l.radius_m, Some(5.0));
        let p = super::encode(-33.9, -70.6, 0.0, 9);
        let (la, lo) = super::parse(&p).unwrap().fix.unwrap();
        assert!((la + 33.9).abs() < 1e-6 && (lo + 70.6).abs() < 1e-6);
        for n in 0..p.len() {
            let _ = super::parse(&p[..n]);
        }
    }
}
