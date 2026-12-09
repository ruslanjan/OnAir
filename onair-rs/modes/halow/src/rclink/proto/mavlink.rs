// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Packet layers of the radio-control and mesh links (no radio): Reticulum over RNode LoRa, ExpressLRS OTA frames, MAVLink v1 / v2
// inside SiK radio packets (plain and Golay coded), FrSky D8 / D16, FlySky AFHDS / AFHDS 2A and Futaba S-FHSS. Receive only.
// Port of core/src/rclink/rc_proto.cpp. Sources (formats read, re-implemented): RNS Packet.py / Identity.py, RNode_Firmware,
// ExpressLRS OTA.h / OTA.cpp, mavlink.io, SiK radio firmware, DIY-Multiprotocol-TX-Module (FrSky, FlySky, Futaba layouts).

use super::*;

// ---------------------------------------------------------------- MAVLink

pub(super) fn mav_row(id: u32) -> Option<&'static (u32, u8, &'static str)> {
    MAV.binary_search_by_key(&id, |r| r.0).ok().map(|i| &MAV[i])
}

pub fn mav_crc_extra(id: u32) -> Option<u8> {
    mav_row(id).map(|r| r.1)
}

pub fn mav_x25(p: &[u8], mut crc: u16) -> u16 {
    for &b in p {
        let mut t = b ^ (crc & 0xFF) as u8;
        t ^= t << 4;
        crc = (crc >> 8) ^ (u16::from(t) << 8) ^ (u16::from(t) << 3) ^ u16::from(t >> 4);
    }
    crc
}

pub(super) fn le32(p: &[u8]) -> i32 {
    i32::from_le_bytes([p[0], p[1], p[2], p[3]])
}

pub(super) fn le16(p: &[u8]) -> i16 {
    i16::from_le_bytes([p[0], p[1]])
}

pub(super) fn lef(p: &[u8]) -> f32 {
    f32::from_le_bytes([p[0], p[1], p[2], p[3]])
}

pub(super) fn mav_describe(id: u32, pl: &[u8], d: &mut Decoded) {
    let need = match id {
        0 => 9,
        1 => 31,
        24 => 30,
        30 | 33 => 28,
        74 => 20,
        253 => 51,
        _ => 0,
    };
    let mut p = pl.to_vec();
    if p.len() < need {
        p.resize(need, 0);
    }
    d.detail = match id {
        0 => format!(
            "type {}, autopilot {}, base mode 0x{:02X}, status {}, armed {}",
            p[4],
            p[5],
            p[6],
            p[7],
            p[6] >> 7 & 1
        ),
        1 => {
            let v = f64::from(le16(&p[14..]) as u16) / 1000.0;
            d.volt = Some(v);
            format!("battery {v:.2} V, {} %", p[30] as i8)
        }
        24 => {
            let (lat, lon, alt) = (
                le32(&p[8..]) as f64 * 1e-7,
                le32(&p[12..]) as f64 * 1e-7,
                le32(&p[16..]) as f64 * 1e-3,
            );
            if p[28] >= 2 && lat != 0.0 {
                d.pos = Some((lat, lon, alt));
            }
            format!(
                "fix {}, {} sats, {lat:.6} {lon:.6}, {alt:.0} m",
                p[28], p[29]
            )
        }
        30 => format!(
            "roll {:.1}, pitch {:.1}, yaw {:.1} deg",
            lef(&p[4..]).to_degrees(),
            lef(&p[8..]).to_degrees(),
            lef(&p[12..]).to_degrees()
        ),
        33 => {
            let (lat, lon) = (le32(&p[4..]) as f64 * 1e-7, le32(&p[8..]) as f64 * 1e-7);
            let (alt, rel) = (le32(&p[12..]) as f64 * 1e-3, le32(&p[16..]) as f64 * 1e-3);
            if lat != 0.0 || lon != 0.0 {
                d.pos = Some((lat, lon, alt));
            }
            d.rel_alt = Some(rel);
            format!("{lat:.6} {lon:.6}, {alt:.1} m ({rel:.1} m above home)")
        }
        74 => format!(
            "airspeed {:.1}, ground {:.1} m/s, alt {:.1} m, heading {}",
            lef(&p),
            lef(&p[4..]),
            lef(&p[8..]),
            le16(&p[16..])
        ),
        253 => {
            let s: String = p[1..51]
                .iter()
                .take_while(|&&c| c != 0)
                .map(|&c| {
                    if (32..127).contains(&c) {
                        c as char
                    } else {
                        '?'
                    }
                })
                .collect();
            format!("\"{s}\"")
        }
        _ => format!("{} bytes", pl.len()),
    };
}

/// The MAVLink v1 / v2 frames in a byte stream; also the bytes consumed (keep the rest for the next packet).
pub fn mavlink_scan(p: &[u8]) -> (Vec<Decoded>, usize) {
    let mut out = Vec::new();
    let n = p.len();
    let (mut i, mut keep) = (0, n);
    while i < n {
        if p[i] != 0xFE && p[i] != 0xFD {
            i += 1;
            continue;
        }
        let v2 = p[i] == 0xFD;
        let hdr = if v2 { 10 } else { 6 };
        if i + hdr > n {
            keep = i;
            break;
        }
        let len = p[i + 1] as usize;
        let sign = v2 && p[i + 2] & 1 != 0;
        let total = hdr + len + 2 + if sign { 13 } else { 0 };
        if i + total > n {
            keep = i;
            break;
        }
        let id = if v2 {
            u32::from(p[i + 7]) | u32::from(p[i + 8]) << 8 | u32::from(p[i + 9]) << 16
        } else {
            u32::from(p[i + 5])
        };
        let good = mav_crc_extra(id).is_some_and(|e| {
            let c = mav_x25(&[e], mav_x25(&p[i + 1..i + hdr + len], 0xFFFF));
            c == u16::from(p[i + hdr + len]) | u16::from(p[i + hdr + len + 1]) << 8
        });
        if !good {
            i += 1;
            continue;
        }
        let mut d = Decoded::new(SIK);
        d.ok = true;
        let (sys, comp) = if v2 {
            (p[i + 5], p[i + 6])
        } else {
            (p[i + 3], p[i + 4])
        };
        d.id = format!("sys {sys} / {comp}");
        d.kind = mav_row(id).map(|r| r.2).unwrap_or("?").into();
        mav_describe(id, &p[i + hdr..i + hdr + len], &mut d);
        if sign {
            d.detail += ", signed";
        }
        out.push(d);
        i += total;
    }
    (out, keep)
}

pub fn mavlink_frame(version: u8, id: u32, seq: u8, sys: u8, comp: u8, payload: &[u8]) -> Vec<u8> {
    let mut f = if version == 2 {
        vec![
            0xFD,
            payload.len() as u8,
            0,
            0,
            seq,
            sys,
            comp,
            id as u8,
            (id >> 8) as u8,
            (id >> 16) as u8,
        ]
    } else {
        vec![0xFE, payload.len() as u8, seq, sys, comp, id as u8]
    };
    f.extend_from_slice(payload);
    let c = mav_x25(&[mav_crc_extra(id).unwrap_or(0)], mav_x25(&f[1..], 0xFFFF));
    f.extend_from_slice(&c.to_le_bytes());
    f
}

// ---------------------------------------------------------------- SiK

/// SiK crc.c: CRC-CCITT, the message byte shifted into the low end, init 0.
pub fn sik_crc16(p: &[u8]) -> u16 {
    let mut c = 0u16;
    for &b in p {
        let mut t = c & 0xFF00;
        for _ in 0..8 {
            t = if t & 0x8000 != 0 {
                (t << 1) ^ 0x1021
            } else {
                t << 1
            };
        }
        c = ((c << 8) | u16::from(b)) ^ t;
    }
    c
}

pub(super) fn crc16_ibm_msb(p: &[u8], mut c: u16) -> u16 {
    for &b in p {
        c ^= u16::from(b) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x8005
            } else {
                c << 1
            };
        }
    }
    c
}

pub(super) fn golay_check(v: u32) -> u32 {
    let mut val = v << 11;
    for i in (11..=22).rev() {
        if val >> i & 1 != 0 {
            val ^= 0xC75 << (i - 11);
        }
    }
    val
}

pub(super) fn golay_fix(v: u32, check: u32, count: &mut u32) -> u32 {
    if golay_check(v) == check {
        return v;
    }
    let word = v << 11 | check;
    let ok = |w: u32| golay_check(w >> 11) == (w & 0x7FF);
    for a in 0..23 {
        let w = word ^ 1 << a;
        if ok(w) {
            *count += 1;
            return w >> 11;
        }
    }
    for a in 0..23 {
        for b in a + 1..23 {
            let w = word ^ 1 << a ^ 1 << b;
            if ok(w) {
                *count += 1;
                return w >> 11;
            }
        }
    }
    for a in 0..23 {
        for b in a + 1..23 {
            for c in b + 1..23 {
                let w = word ^ 1 << a ^ 1 << b ^ 1 << c;
                if ok(w) {
                    *count += 1;
                    return w >> 11;
                }
            }
        }
    }
    v
}

pub(super) fn golay3to6(g3: &[u8]) -> [u8; 6] {
    let mut g6 = [0u8; 6];
    let v = u32::from(g3[0]) | (u32::from(g3[1]) & 0x0F) << 8;
    let s = golay_check(v);
    g6[0] = s as u8;
    g6[1] = ((g3[0] & 0x1F) << 3) | (s >> 8) as u8;
    g6[2] = ((g3[0] & 0xE0) >> 5) | ((g3[1] & 0x0F) << 3);
    let v = u32::from(g3[2]) | (u32::from(g3[1]) & 0xF0) << 4;
    let s = golay_check(v);
    g6[3] = s as u8;
    g6[4] = ((g3[2] & 0x1F) << 3) | (s >> 8) as u8;
    g6[5] = ((g3[2] & 0xE0) >> 5) | ((g3[1] & 0xF0) >> 1);
    g6
}

pub(super) fn golay6to3(g6: &[u8], corrected: &mut u32) -> [u8; 3] {
    let mut g3 = [0u8; 3];
    let v = u32::from(g6[2] & 0x7F) << 5 | u32::from(g6[1] & 0xF8) >> 3;
    let chk = u32::from(g6[0]) | (u32::from(g6[1]) & 7) << 8;
    let v = golay_fix(v, chk, corrected);
    g3[0] = v as u8;
    g3[1] = (v >> 8) as u8;
    let v = u32::from(g6[5] & 0x7F) << 5 | u32::from(g6[4] & 0xF8) >> 3;
    let chk = u32::from(g6[3]) | (u32::from(g6[4]) & 7) << 8;
    let v = golay_fix(v, chk, corrected);
    g3[1] |= ((v >> 4) & 0xF0) as u8;
    g3[2] = v as u8;
    g3
}

pub fn sik_golay_encode(p: &[u8]) -> Vec<u8> {
    p.chunks_exact(3).flat_map(golay3to6).collect()
}

pub fn sik_golay_decode(p: &[u8], corrected: &mut u32) -> Vec<u8> {
    p.chunks_exact(6)
        .flat_map(|c| golay6to3(c, corrected))
        .collect()
}

#[derive(Clone, Debug, Default)]
pub struct SikPacket {
    pub golay: bool,
    pub net_id: u16,
    pub data: Vec<u8>,
    pub window: u16,
    pub command: bool,
    pub bonus: bool,
    pub resend: bool,
    pub corrected: u32,
}

pub(super) fn sik_trailer(mut s: SikPacket) -> Option<SikPacket> {
    if s.data.len() < 2 {
        return None;
    }
    let n = s.data.len();
    let t = u16::from(s.data[n - 2]) | u16::from(s.data[n - 1]) << 8;
    s.window = t & 0x1FFF;
    s.command = t >> 13 & 1 != 0;
    s.bonus = t >> 14 & 1 != 0;
    s.resend = t >> 15 & 1 != 0;
    s.data.truncate(n - 2);
    Some(s)
}

/// `b` = the bytes after the sync word.
pub fn sik_parse(b: &[u8]) -> Option<SikPacket> {
    let n = b.len();
    if n >= 5 {
        let len = b[2] as usize;
        if (2..=252).contains(&len) && n >= 3 + len + 2 {
            let c = crc16_ibm_msb(&b[..3 + len], 0xFFFF);
            if c == u16::from(b[3 + len]) << 8 | u16::from(b[4 + len]) {
                return sik_trailer(SikPacket {
                    net_id: u16::from(b[0]) << 8 | u16::from(b[1]),
                    data: b[3..3 + len].to_vec(),
                    ..SikPacket::default()
                });
            }
        }
    }
    if n >= 13 {
        let hw = b[0] as usize;
        if hw >= 12 && hw.is_multiple_of(6) && n > hw {
            let mut cor = 0;
            let h = sik_golay_decode(&b[1..13], &mut cor);
            let len = h[2] as usize;
            if (2..=252).contains(&len) {
                let coded = len.div_ceil(3) * 6;
                if 12 + coded <= hw {
                    let mut dec = sik_golay_decode(&b[13..13 + coded], &mut cor);
                    dec.truncate(len);
                    if u16::from(h[3]) | u16::from(h[4]) << 8 == sik_crc16(&dec) {
                        return sik_trailer(SikPacket {
                            golay: true,
                            net_id: u16::from(h[0]) | u16::from(h[1]) << 8,
                            data: dec,
                            corrected: cor,
                            ..SikPacket::default()
                        });
                    }
                }
            }
        }
    }
    None
}

pub fn sik_build(net_id: u16, data: &[u8], window: u16, golay: bool) -> Vec<u8> {
    let mut d = data.to_vec();
    d.push(window as u8);
    d.push((window >> 8 & 0x1F) as u8);
    if !golay {
        let mut out = vec![(net_id >> 8) as u8, net_id as u8, d.len() as u8];
        out.extend_from_slice(&d);
        let c = crc16_ibm_msb(&out, 0xFFFF);
        out.extend_from_slice(&c.to_be_bytes());
        return out;
    }
    let a = sik_golay_encode(&[net_id as u8, (net_id >> 8) as u8, d.len() as u8]);
    let c = sik_crc16(&d);
    let b = sik_golay_encode(&[c as u8, (c >> 8) as u8, d.len() as u8]);
    let mut padded = d.clone();
    while !padded.len().is_multiple_of(3) {
        padded.push(0);
    }
    let e = sik_golay_encode(&padded);
    let mut out = vec![(a.len() + b.len() + e.len()) as u8];
    out.extend(a);
    out.extend(b);
    out.extend(e);
    out
}
