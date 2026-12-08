// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Packet layers of the radio-control and mesh links (no radio): Reticulum over RNode LoRa, ExpressLRS OTA frames, MAVLink v1 / v2
//! inside SiK radio packets (plain and Golay coded), FrSky D8 / D16, FlySky AFHDS / AFHDS 2A and Futaba S-FHSS. Receive only.
//! Port of core/src/rclink/rc_proto.cpp. Sources (formats read, re-implemented): RNS Packet.py / Identity.py, RNode_Firmware,
//! ExpressLRS OTA.h / OTA.cpp, mavlink.io, SiK radio firmware, DIY-Multiprotocol-TX-Module (FrSky, FlySky, Futaba layouts).

use super::mav_table::MAV;
use crate::util::hex_compact;
use onair_mode_mesh::crypto::{ed25519_public, ed25519_sign, ed25519_verify, sha256};

pub const RETICULUM: u32 = 1;
pub const ELRS: u32 = 2;
pub const SIK: u32 = 4;
pub const FRSKY: u32 = 8;
pub const FLYSKY: u32 = 16;
pub const SFHSS: u32 = 32;
pub const DSM: u32 = 64;

pub fn proto_name(p: u32) -> &'static str {
    match p {
        RETICULUM => "Reticulum",
        ELRS => "ExpressLRS",
        SIK => "MAVLink / SiK",
        FRSKY => "FrSky",
        FLYSKY => "FlySky",
        SFHSS => "Futaba S-FHSS",
        DSM => "Spektrum DSM",
        _ => "?",
    }
}

/// One decoded frame.
#[derive(Clone, Debug, Default)]
pub struct Decoded {
    pub ok: bool,
    pub proto: u32,
    pub id: String,
    pub kind: String,
    pub detail: String,
    pub encrypted: bool,
    /// lat, lon, alt m
    pub pos: Option<(f64, f64, f64)>,
    pub volt: Option<f64>,
    pub rel_alt: Option<f64>,
}

impl Decoded {
    fn new(proto: u32) -> Self {
        Decoded {
            proto,
            ..Decoded::default()
        }
    }
}

// ---------------------------------------------------------------- Reticulum

#[derive(Clone, Debug, Default)]
pub struct RnodeReassembly {
    seq: Option<u8>,
    first: Vec<u8>,
}

/// One RNode LoRa payload: strips the header byte and joins a two-part split. None: only the first half so far.
pub fn rnode_unframe(p: &[u8], st: &mut RnodeReassembly) -> Option<Vec<u8>> {
    if p.len() < 2 {
        return None;
    }
    let seq = p[0] >> 4;
    if p[0] & 1 != 0 {
        if st.seq == Some(seq) && !st.first.is_empty() {
            let mut v = std::mem::take(&mut st.first);
            v.extend_from_slice(&p[1..]);
            st.seq = None;
            return Some(v);
        }
        st.seq = Some(seq);
        st.first = p[1..].to_vec();
        return None;
    }
    st.seq = None;
    st.first.clear();
    Some(p[1..].to_vec())
}

pub fn reticulum_parse(p: &[u8]) -> Decoded {
    let mut d = Decoded::new(RETICULUM);
    let n = p.len();
    if n < 19 {
        return d;
    }
    let (flags, hops) = (p[0], p[1]);
    let hdr = flags >> 6 & 1;
    let ctx_flag = flags >> 5 & 1;
    let transport = flags >> 4 & 1;
    let dst_type = (flags >> 2 & 3) as usize;
    let pkt_type = (flags & 3) as usize;
    if flags & 0x80 != 0 || hops >= 128 {
        return d;
    }
    let addr = if hdr != 0 { 32 } else { 16 };
    if n < 2 + addr + 2 {
        return d;
    }
    let dest = &p[2 + if hdr != 0 { 16 } else { 0 }..][..16];
    let context = p[2 + addr];
    let data = &p[2 + addr + 1..];
    let dn = data.len();
    d.ok = true;
    d.id = hex_compact(dest);
    d.kind = ["DATA", "ANNOUNCE", "LINKREQUEST", "PROOF"][pkt_type].into();
    d.detail = format!(
        "{}, {hops} hops, {dn} bytes",
        ["single", "group", "plain", "link"][dst_type]
    );
    if hdr != 0 && transport != 0 {
        d.detail += &format!(", via {}", &hex_compact(&p[2..18])[..8]);
    }
    if pkt_type == 0 && dst_type != 2 {
        d.encrypted = true;
    }
    if pkt_type == 1 {
        let ratchet = if ctx_flag != 0 { 32 } else { 0 };
        let fixed = 64 + 10 + 10 + ratchet + 64;
        if dn < fixed {
            d.ok = false;
            return d;
        }
        let publ = &data[..64];
        let name_hash = &data[64..74];
        let random = &data[74..84];
        let rat = &data[84..84 + ratchet];
        let sig = &data[84 + ratchet..fixed];
        let app = &data[fixed..];
        let mut signed = dest.to_vec();
        for s in [publ, name_hash, random, rat, app] {
            signed.extend_from_slice(s);
        }
        if !ed25519_verify(&publ[32..], &signed, sig) {
            d.ok = false;
            return d;
        }
        let identity = sha256(publ);
        let mut material = name_hash.to_vec();
        material.extend_from_slice(&identity[..16]);
        if sha256(&material)[..16] != *dest {
            d.ok = false;
            return d;
        }
        d.detail = format!(
            "identity {}, {hops} hops, signature good",
            hex_compact(&identity[..8])
        );
        let text: String = app
            .iter()
            .take(40)
            .filter(|&&c| (32..127).contains(&c))
            .map(|&c| c as char)
            .collect();
        if text.len() >= 3 {
            d.detail += &format!(", \"{text}\"");
        }
    } else if context != 0 {
        d.detail += &format!(", context 0x{context:02X}");
    }
    d
}

/// An announce packet (tests and the test signal).
pub fn reticulum_announce(
    seed: &[u8; 32],
    x25519: &[u8; 32],
    full_name: &str,
    random: &[u8; 10],
    app: &[u8],
    hops: u8,
) -> Vec<u8> {
    let ed = ed25519_public(seed);
    let mut publ = x25519.to_vec();
    publ.extend_from_slice(&ed);
    let identity = sha256(&publ);
    let name_hash = sha256(full_name.as_bytes());
    let mut material = name_hash[..10].to_vec();
    material.extend_from_slice(&identity[..16]);
    let dest = sha256(&material);
    let mut sd = dest[..16].to_vec();
    sd.extend_from_slice(&publ);
    sd.extend_from_slice(&name_hash[..10]);
    sd.extend_from_slice(random);
    sd.extend_from_slice(app);
    let sig = ed25519_sign(seed, &sd);
    let mut out = vec![0x01, hops];
    out.extend_from_slice(&dest[..16]);
    out.push(0);
    out.extend_from_slice(&publ);
    out.extend_from_slice(&name_hash[..10]);
    out.extend_from_slice(random);
    out.extend_from_slice(&sig);
    out.extend_from_slice(app);
    out
}

// ---------------------------------------------------------------- ExpressLRS

pub const ELRS_OTA_VERSION: u16 = 4;
pub const ELRS_CRC14_POLY: u16 = 0x2E57;
pub const ELRS_CRC16_POLY: u16 = 0x3D65;

fn md5(msg: &[u8]) -> [u8; 16] {
    const K: [u32; 64] = [
        0xd76aa478, 0xe8c7b756, 0x242070db, 0xc1bdceee, 0xf57c0faf, 0x4787c62a, 0xa8304613,
        0xfd469501, 0x698098d8, 0x8b44f7af, 0xffff5bb1, 0x895cd7be, 0x6b901122, 0xfd987193,
        0xa679438e, 0x49b40821, 0xf61e2562, 0xc040b340, 0x265e5a51, 0xe9b6c7aa, 0xd62f105d,
        0x02441453, 0xd8a1e681, 0xe7d3fbc8, 0x21e1cde6, 0xc33707d6, 0xf4d50d87, 0x455a14ed,
        0xa9e3e905, 0xfcefa3f8, 0x676f02d9, 0x8d2a4c8a, 0xfffa3942, 0x8771f681, 0x6d9d6122,
        0xfde5380c, 0xa4beea44, 0x4bdecfa9, 0xf6bb4b60, 0xbebfbc70, 0x289b7ec6, 0xeaa127fa,
        0xd4ef3085, 0x04881d05, 0xd9d4d039, 0xe6db99e5, 0x1fa27cf8, 0xc4ac5665, 0xf4292244,
        0x432aff97, 0xab9423a7, 0xfc93a039, 0x655b59c3, 0x8f0ccc92, 0xffeff47d, 0x85845dd1,
        0x6fa87e4f, 0xfe2ce6e0, 0xa3014314, 0x4e0811a1, 0xf7537e82, 0xbd3af235, 0x2ad7d2bb,
        0xeb86d391,
    ];
    const S: [u32; 16] = [7, 12, 17, 22, 5, 9, 14, 20, 4, 11, 16, 23, 6, 10, 15, 21];
    let mut m = msg.to_vec();
    m.push(0x80);
    while m.len() % 64 != 56 {
        m.push(0);
    }
    m.extend_from_slice(&((msg.len() as u64) * 8).to_le_bytes());
    let mut h = [0x67452301u32, 0xefcdab89, 0x98badcfe, 0x10325476];
    for blk in m.chunks(64) {
        let w: Vec<u32> = blk
            .chunks(4)
            .map(|c| u32::from_le_bytes([c[0], c[1], c[2], c[3]]))
            .collect();
        let (mut a, mut b, mut c, mut d) = (h[0], h[1], h[2], h[3]);
        for i in 0..64 {
            let (f, g) = match i / 16 {
                0 => ((b & c) | (!b & d), i),
                1 => ((d & b) | (!d & c), (5 * i + 1) % 16),
                2 => (b ^ c ^ d, (3 * i + 5) % 16),
                _ => (c ^ (b | !d), (7 * i) % 16),
            };
            let t = d;
            d = c;
            c = b;
            let x = a.wrapping_add(f).wrapping_add(K[i]).wrapping_add(w[g]);
            b = b.wrapping_add(x.rotate_left(S[(i / 16) * 4 + i % 4]));
            a = t;
        }
        h[0] = h[0].wrapping_add(a);
        h[1] = h[1].wrapping_add(b);
        h[2] = h[2].wrapping_add(c);
        h[3] = h[3].wrapping_add(d);
    }
    let mut o = [0u8; 16];
    for i in 0..4 {
        o[i * 4..i * 4 + 4].copy_from_slice(&h[i].to_le_bytes());
    }
    o
}

/// The UID of a binding phrase: MD5 of `-DMY_BINDING_PHRASE="phrase"`, first six bytes.
pub fn elrs_uid_from_phrase(phrase: &str) -> [u8; 6] {
    let d = md5(format!("-DMY_BINDING_PHRASE=\"{phrase}\"").as_bytes());
    let mut u = [0u8; 6];
    u.copy_from_slice(&d[..6]);
    u
}

pub fn elrs_crc(bits: u32, poly: u16, p: &[u8], init: u16) -> u16 {
    let mask = (1u32 << bits) - 1;
    let high = 1u32 << (bits - 1);
    let mut c = u32::from(init);
    for &b in p {
        let mut t = (((c >> (bits - 8)) ^ u32::from(b)) & 0xFF) << (bits - 8);
        for _ in 0..8 {
            t = (t << 1) ^ if t & high != 0 { u32::from(poly) } else { 0 };
        }
        c = (c << 8) ^ t;
    }
    (c & mask) as u16
}

pub fn elrs_crc_init(uid4: u8, uid5: u8) -> u16 {
    (u16::from(uid4) << 8 | u16::from(uid5)) ^ (ELRS_OTA_VERSION << 8)
}

fn elrs_crc_ok(p: &[u8], init: u16) -> bool {
    if p.len() == 8 {
        let mut m = [0u8; 7];
        m.copy_from_slice(&p[..7]);
        m[0] &= 3;
        let c = u16::from(p[0] >> 2) << 8 | u16::from(p[7]);
        return elrs_crc(14, ELRS_CRC14_POLY, &m, init) == c;
    }
    let c = u16::from(p[11]) | u16::from(p[12]) << 8;
    elrs_crc(16, ELRS_CRC16_POLY, &p[..11], init) == c
}

#[derive(Clone, Debug, Default)]
pub struct ElrsLink {
    pub known: bool,
    pub phrase: bool,
    pub uid4: u8,
    pub uid5: u8,
    pub uid: [u8; 6],
}

/// An 8 or 13 byte OTA frame. SYNC frames check themselves; others need a known link (any of the 256 nonces).
pub fn elrs_parse(p: &[u8], link: &mut ElrsLink) -> Decoded {
    let mut d = Decoded::new(ELRS);
    let n = p.len();
    if n != 8 && n != 13 {
        return d;
    }
    let ty = p[0] & 3;
    if ty == 2 {
        let s = &p[1..];
        let (u4, u5) = (s[4], s[5]);
        if !elrs_crc_ok(p, elrs_crc_init(u4, u5)) {
            return d;
        }
        if !(link.phrase && (link.uid[4] != u4 || link.uid[5] != u5)) {
            link.known = true;
            link.uid4 = u4;
            link.uid5 = u5;
        }
        d.ok = true;
        d.id = format!("{u4:02X}{u5:02X}");
        d.kind = "SYNC".into();
        d.detail = format!("hop {}, nonce {}, rate index {}", s[0], s[1], s[2]);
        return d;
    }
    if !link.known {
        return d;
    }
    let init = elrs_crc_init(link.uid4, link.uid5);
    let Some(nonce) = (0..256u16).find(|&k| elrs_crc_ok(p, init ^ k)) else {
        return d;
    };
    d.ok = true;
    d.id = format!("{:02X}{:02X}", link.uid4, link.uid5);
    d.kind = if ty == 1 { "DATA" } else { "RC or link stats" }.into();
    d.detail = format!("{n} bytes, nonce {nonce}");
    d.encrypted = !link.phrase;
    if link.phrase && ty == 0 {
        let raw = &p[1..];
        let mut ch = [0u32; 4];
        let (mut acc, mut have, mut idx) = (0u32, 0, 0);
        for &b in raw.iter().take(5) {
            acc |= u32::from(b) << have;
            have += 8;
            while have >= 10 && idx < 4 {
                ch[idx] = acc & 1023;
                idx += 1;
                acc >>= 10;
                have -= 10;
            }
        }
        let armed = if n == 8 { p[6] >> 7 & 1 } else { p[0] >> 7 & 1 };
        d.detail = format!(
            "ch1-4 {} {} {} {}, armed {armed}",
            ch[0], ch[1], ch[2], ch[3]
        );
    }
    d
}

// ---------------------------------------------------------------- MAVLink

fn mav_row(id: u32) -> Option<&'static (u32, u8, &'static str)> {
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

fn le32(p: &[u8]) -> i32 {
    i32::from_le_bytes([p[0], p[1], p[2], p[3]])
}
fn le16(p: &[u8]) -> i16 {
    i16::from_le_bytes([p[0], p[1]])
}
fn lef(p: &[u8]) -> f32 {
    f32::from_le_bytes([p[0], p[1], p[2], p[3]])
}

fn mav_describe(id: u32, pl: &[u8], d: &mut Decoded) {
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

fn crc16_ibm_msb(p: &[u8], mut c: u16) -> u16 {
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

fn golay_check(v: u32) -> u32 {
    let mut val = v << 11;
    for i in (11..=22).rev() {
        if val >> i & 1 != 0 {
            val ^= 0xC75 << (i - 11);
        }
    }
    val
}

fn golay_fix(v: u32, check: u32, count: &mut u32) -> u32 {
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

fn golay3to6(g3: &[u8]) -> [u8; 6] {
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

fn golay6to3(g6: &[u8], corrected: &mut u32) -> [u8; 3] {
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

fn sik_trailer(mut s: SikPacket) -> Option<SikPacket> {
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

// ---------------------------------------------------------------- FrSky

pub fn cc2500_crc(p: &[u8]) -> u16 {
    crc16_ibm_msb(p, 0xFFFF)
}

pub fn frsky_x_crc(p: &[u8], mut c: u16) -> u16 {
    const SHORT: [u16; 16] = [
        0x0000, 0x1189, 0x2312, 0x329B, 0x4624, 0x57AD, 0x6536, 0x74BF, 0x8C48, 0x9DC1, 0xAF5A,
        0xBED3, 0xCA6C, 0xDBE5, 0xE97E, 0xF8F7,
    ];
    for &b in p {
        let v = (c >> 8) as u8 ^ b;
        c = (c << 8) ^ (SHORT[(v & 15) as usize] ^ 0x1081u16.wrapping_mul(u16::from(v >> 4)));
    }
    c
}

pub fn frsky_d8_parse(p: &[u8]) -> Decoded {
    let mut d = Decoded::new(FRSKY);
    if p.len() < 20
        || p[0] != 0x11
        || cc2500_crc(&p[..18]) != u16::from(p[18]) << 8 | u16::from(p[19])
    {
        return d;
    }
    d.ok = true;
    if p[1] == 3 && p[2] == 1 {
        d.id = format!("{:02X}{:02X}", p[3], p[4]);
        d.kind = "D8 bind".into();
        d.detail = format!("hop table index {}", p[5]);
        return d;
    }
    d.id = format!("{:02X}{:02X}", p[1], p[2]);
    d.kind = "D8 channels".into();
    let mut c = [0u16; 8];
    for i in 0..4 {
        c[i] = u16::from(p[6 + i]) | u16::from((p[10 + (i >> 1)] >> (4 * (i & 1))) & 15) << 8;
    }
    for i in 4..8 {
        c[i] = u16::from(p[8 + i]) | u16::from((p[16 + ((i - 4) >> 1)] >> (4 * (i & 1))) & 15) << 8;
    }
    d.detail = c
        .iter()
        .map(|v| v.to_string())
        .collect::<Vec<_>>()
        .join(" ");
    d
}

pub fn frsky_x_parse(p: &[u8]) -> Decoded {
    let mut d = Decoded::new(FRSKY);
    if p.len() < 8 {
        return d;
    }
    let len = p[0] as usize;
    if !(8..=34).contains(&len) || p.len() < len + 1 {
        return d;
    }
    if frsky_x_crc(&p[3..len - 1], 0) != u16::from(p[len - 1]) << 8 | u16::from(p[len]) {
        return d;
    }
    d.ok = true;
    d.id = format!("{:02X}{:02X}", p[1], p[2]);
    d.kind = if p[6] == 3 { "D16 bind" } else { "D16 frame" }.into();
    d.detail = format!(
        "{len} bytes, hop index {}, chanskip {}",
        p[4] & 0x3F,
        u16::from(p[4] >> 6) | u16::from(p[5]) << 2
    );
    d
}

pub fn frsky_d8_build(tx_id: u16, counter: u8, ch: &[u16; 8]) -> Vec<u8> {
    let mut p = vec![0u8; 18];
    p[0] = 0x11;
    p[1] = (tx_id >> 8) as u8;
    p[2] = tx_id as u8;
    p[3] = counter;
    p[5] = 1;
    for i in 0..4 {
        p[6 + i] = ch[i] as u8;
        p[10 + (i >> 1)] |= (((ch[i] >> 8) & 15) << (4 * (i & 1))) as u8;
    }
    for i in 4..8 {
        p[8 + i] = ch[i] as u8;
        p[16 + ((i - 4) >> 1)] |= (((ch[i] >> 8) & 15) << (4 * (i & 1))) as u8;
    }
    let c = cc2500_crc(&p);
    p.extend_from_slice(&c.to_be_bytes());
    p
}

pub fn frsky_x_build(tx_id: u16, hop_idx: u8, body: &[u8]) -> Vec<u8> {
    let len = 6 + body.len() + 2;
    let mut p = vec![len as u8, (tx_id >> 8) as u8, tx_id as u8, 1, hop_idx, 0, 0];
    p.extend_from_slice(body);
    let c = frsky_x_crc(&p[3..len - 1], 0);
    p.extend_from_slice(&c.to_be_bytes());
    p
}

// ---------------------------------------------------------------- FlySky

pub fn flysky_parse(p: &[u8]) -> Decoded {
    let mut d = Decoded::new(FLYSKY);
    let n = p.len();
    if n >= 21 && (p[0] == 0x55 || p[0] == 0xAA) {
        let c: Vec<u16> = (0..8)
            .map(|i| u16::from(p[5 + 2 * i]) | u16::from(p[6 + 2 * i]) << 8)
            .collect();
        if p[0] == 0x55 && c.iter().any(|&v| !(900..=2200).contains(&v)) {
            return d;
        }
        d.ok = true;
        d.id = format!("{:02X}{:02X}{:02X}{:02X}", p[4], p[3], p[2], p[1]);
        d.kind = if p[0] == 0x55 {
            "AFHDS channels"
        } else {
            "AFHDS bind"
        }
        .into();
        if p[0] == 0x55 {
            d.detail = c
                .iter()
                .map(|v| v.to_string())
                .collect::<Vec<_>>()
                .join(" ");
        }
        return d;
    }
    if n >= 38 && [0x58, 0x56, 0xBB, 0xBC, 0xAA, 0xAC].contains(&p[0]) {
        if p[0] == 0x58 {
            let c: Vec<u16> = (0..14)
                .map(|i| u16::from(p[9 + 2 * i]) | u16::from(p[10 + 2 * i] & 15) << 8)
                .collect();
            if c.iter().any(|&v| !(800..=2300).contains(&v)) {
                return d;
            }
            d.detail = format!(
                "{} ...",
                c[..8]
                    .iter()
                    .map(|v| v.to_string())
                    .collect::<Vec<_>>()
                    .join(" ")
            );
        }
        d.ok = true;
        d.id = format!("{:02X}{:02X}{:02X}{:02X}", p[1], p[2], p[3], p[4]);
        d.kind = match p[0] {
            0x58 => "AFHDS 2A channels",
            0x56 => "AFHDS 2A failsafe",
            0xBB | 0xBC => "AFHDS 2A bind",
            _ => "AFHDS 2A telemetry",
        }
        .into();
    }
    d
}

pub fn flysky_build(tx_id: u32, ch: &[u16; 8]) -> Vec<u8> {
    let mut p = vec![0u8; 21];
    p[0] = 0x55;
    p[1..5].copy_from_slice(&tx_id.to_le_bytes());
    for i in 0..8 {
        p[5 + 2 * i..7 + 2 * i].copy_from_slice(&ch[i].to_le_bytes());
    }
    p
}

pub fn afhds2a_build(tx_id: u32, rx_id: u32, ch: &[u16; 14]) -> Vec<u8> {
    let mut p = vec![0xFFu8; 38];
    p[0] = 0x58;
    p[1..5].copy_from_slice(&tx_id.to_be_bytes());
    p[5..9].copy_from_slice(&rx_id.to_be_bytes());
    for i in 0..14 {
        p[9 + 2 * i] = ch[i] as u8;
        p[10 + 2 * i] = (ch[i] >> 8 & 15) as u8;
    }
    p
}

// ---------------------------------------------------------------- Futaba S-FHSS

pub fn sfhss_crc(p: &[u8]) -> u16 {
    let mut c = 0xFFFFu16;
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

pub fn sfhss_next_channel(mut ch: i32, code: i32) -> i32 {
    ch += code + 2;
    if ch > 29 {
        if ch < 31 {
            ch += code + 2;
        }
        ch -= 31;
    }
    ch
}

pub fn sfhss_build(tx_id: u16, rf_ch: u8, code: u8, command: u8, ch: &[u16; 4]) -> Vec<u8> {
    let mut p = vec![0u8; 13];
    p[0] = 0x81;
    p[1] = (tx_id >> 8) as u8;
    p[2] = tx_id as u8;
    p[5] = (rf_ch << 3) | ((ch[0] >> 9) & 7) as u8;
    p[6] = (ch[0] >> 1) as u8;
    p[7] = ((ch[0] << 7) as u8) | ((ch[1] >> 5) & 0x7F) as u8;
    p[8] = ((ch[1] << 3) as u8) | ((ch[2] >> 9) & 7) as u8;
    p[9] = (ch[2] >> 1) as u8;
    p[10] = ((ch[2] << 7) as u8) | ((ch[3] >> 5) & 0x7F) as u8;
    p[11] = ((ch[3] << 3) as u8) | ((code >> 2) & 7);
    p[12] = (code << 6) | (command & 0x3F);
    let c = sfhss_crc(&p);
    p.extend_from_slice(&c.to_be_bytes());
    p
}

pub fn sfhss_parse(p: &[u8]) -> Decoded {
    let mut d = Decoded::new(SFHSS);
    if p.len() < 15 || !(0x80..=0x82).contains(&p[0]) {
        return d;
    }
    let got = u16::from(p[13]) << 8 | u16::from(p[14]);
    let crc = if sfhss_crc(&p[..13]) == got {
        "CRC-16 CCITT"
    } else if cc2500_crc(&p[..13]) == got {
        "CC2500 CRC"
    } else {
        return d;
    };
    let rf_ch = p[5] >> 3;
    let code = ((p[11] & 7) << 2) | (p[12] >> 6);
    let cmd = p[12] & 0x3F;
    if rf_ch > 29 || code > 27 {
        return d;
    }
    let c = [
        (u16::from(p[5] & 7) << 9) | (u16::from(p[6]) << 1) | u16::from(p[7] >> 7),
        (u16::from(p[7] & 0x7F) << 5) | u16::from(p[8] >> 3),
        (u16::from(p[8] & 7) << 9) | (u16::from(p[9]) << 1) | u16::from(p[10] >> 7),
        (u16::from(p[10] & 0x7F) << 5) | u16::from(p[11] >> 3),
    ];
    let failsafe = cmd & 4 != 0;
    if !failsafe && c.iter().any(|&v| !(900..=2150).contains(&v)) {
        return d;
    }
    d.ok = true;
    d.id = format!("{:02X}{:02X}", p[1], p[2]);
    d.kind = if failsafe {
        "S-FHSS failsafe"
    } else {
        "S-FHSS channels"
    }
    .into();
    let base = if cmd & 8 != 0 { 5 } else { 1 };
    d.detail = format!(
        "CH{base}-{}: {} {} {} {}, hop channel {rf_ch}, hop code {code}, packet {}, {crc}",
        base + 3,
        c[0],
        c[1],
        c[2],
        c[3],
        (cmd & 1) + 1
    );
    d
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn packets_round_trip() {
        // MD5 known answer
        assert_eq!(
            hex_compact(&md5(b"abc")),
            "900150983cd24fb0d6963f7d28e17f72"
        );
        let mut pos = vec![0u8; 28];
        pos[4..8].copy_from_slice(&546_872_000i32.to_le_bytes());
        pos[8..12].copy_from_slice(&252_797_000i32.to_le_bytes());
        for v in [1, 2] {
            let f = mavlink_frame(v, 33, 1, 1, 1, &pos);
            let (d, used) = mavlink_scan(&f);
            assert_eq!(used, f.len());
            assert_eq!(d.len(), 1);
            assert_eq!(d[0].kind, "GLOBAL_POSITION_INT");
            assert!((d[0].pos.unwrap().0 - 54.6872).abs() < 1e-6);
        }
        for golay in [false, true] {
            let s = sik_build(25, b"hello mavlink", 300, golay);
            let p = sik_parse(&s).unwrap();
            assert_eq!(
                (p.net_id, p.window, p.golay, &p.data[..]),
                (25, 300, golay, &b"hello mavlink"[..])
            );
            if golay {
                let mut e = s.clone();
                e[3] ^= 0x10;
                e[20] ^= 0x01;
                assert_eq!(sik_parse(&e).unwrap().data, b"hello mavlink");
            }
        }
        let d8 = frsky_d8_parse(&frsky_d8_build(
            0x4321,
            9,
            &[1500, 1600, 1700, 1800, 2000, 2200, 2400, 2600],
        ));
        assert_eq!(
            (d8.ok, d8.id.as_str(), d8.detail.as_str()),
            (true, "4321", "1500 1600 1700 1800 2000 2200 2400 2600")
        );
        assert!(frsky_x_parse(&frsky_x_build(0xBEEF, 3, &[0x11; 20])).ok);
        assert!(flysky_parse(&flysky_build(0x11223344, &[1500; 8])).ok);
        assert_eq!(
            flysky_parse(&afhds2a_build(0xAABBCCDD, 1, &[1500; 14])).kind,
            "AFHDS 2A channels"
        );
        let s = sfhss_parse(&sfhss_build(0xBC11, 7, 11, 3, &[1520, 1020, 2020, 1777]));
        assert!(
            s.detail
                .starts_with("CH1-4: 1520 1020 2020 1777, hop channel 7, hop code 11, packet 2"),
            "{}",
            s.detail
        );
        let p = sfhss_build(0x1234, 5, 7, 2, &[1520, 1020, 2020, 1777]);
        for i in 0..13 * 8 {
            let mut q = p.clone();
            q[i / 8] ^= 1 << (i % 8);
            assert!(!sfhss_parse(&q).ok);
        }
        let (seed, x, rnd) = ([7u8; 32], [150u8; 32], [3u8; 10]);
        let a = reticulum_announce(&seed, &x, "nomadnetwork.node", &rnd, b"Node A", 1);
        let r = reticulum_parse(&a);
        assert!(
            r.ok && r.kind == "ANNOUNCE"
                && r.detail.contains("signature good")
                && r.detail.contains("Node A"),
            "{r:?}"
        );
        let mut bad = a.clone();
        bad[50] ^= 1;
        assert!(!reticulum_parse(&bad).ok);
        // ExpressLRS SYNC then an RC frame with nonce 9
        let uid = elrs_uid_from_phrase("onair test");
        let mut link = ElrsLink::default();
        let mut sync = [2u8, 5, 42, 3, 0, uid[4], uid[5], 0];
        let c = elrs_crc(
            14,
            ELRS_CRC14_POLY,
            &sync[..7],
            elrs_crc_init(uid[4], uid[5]),
        );
        sync[0] |= ((c >> 8) << 2) as u8;
        sync[7] = c as u8;
        assert_eq!(elrs_parse(&sync, &mut link).kind, "SYNC");
        let mut rc = [0u8, 0xAB, 0xCD, 0x12, 0x34, 0x56, 0x80, 0];
        let c = elrs_crc(
            14,
            ELRS_CRC14_POLY,
            &rc[..7],
            elrs_crc_init(uid[4], uid[5]) ^ 9,
        );
        rc[0] |= ((c >> 8) << 2) as u8;
        rc[7] = c as u8;
        let d = elrs_parse(&rc, &mut link);
        assert!(d.ok && d.detail.contains("nonce 9"), "{d:?}");
    }
}
