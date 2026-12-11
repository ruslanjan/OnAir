// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Bluetooth LE advertising: the link-layer pieces of the advertising physical channel (Core spec vol 6 part B) and the advertising data
//! structures (Core Specification Supplement part A), as scanner apps show them. Receive side only: a CONNECT_IND is shown as a
//! connection request and never followed. Port of core/src/ble/ble_proto.cpp.

use crate::util::hex;

mod ad;
mod build;
mod names;

pub use ad::*;
pub use build::*;
pub use names::*;

pub const ADV_ACCESS: u32 = 0x8E89_BED6;
pub const ADV_CRC_INIT: u32 = 0x55_5555;
pub const DEV_HZ: f64 = 250e3;
pub const MAX_PDU: usize = 2 + 255;

pub const ADV_IND: i32 = 0;
pub const ADV_DIRECT_IND: i32 = 1;
pub const ADV_NONCONN_IND: i32 = 2;
pub const SCAN_REQ: i32 = 3;
pub const SCAN_RSP: i32 = 4;
pub const CONNECT_IND: i32 = 5;
pub const ADV_SCAN_IND: i32 = 6;
pub const ADV_EXT_IND: i32 = 7;

/// RF channel index 0..39 -> MHz.
pub fn channel_mhz(ch: i32) -> f64 {
    match ch {
        37 => 2402.0,
        38 => 2426.0,
        39 => 2480.0,
        0..=10 => 2404.0 + 2.0 * ch as f64,
        11..=36 => 2428.0 + 2.0 * (ch - 11) as f64,
        _ => 0.0,
    }
}

/// 37, 38 or 39 when `mhz` is within 0.1 MHz of one, else 0.
pub fn adv_channel_of(mhz: f64) -> i32 {
    (37..=39)
        .find(|&c| (mhz - channel_mhz(c)).abs() < 0.1)
        .unwrap_or(0)
}

/// CRC-24 of the bytes as sent (LSB first): the value's low byte is the first CRC byte on the air.
pub fn crc24(d: &[u8], init: u32) -> u32 {
    let mut s = 0u32;
    for i in 0..24 {
        if init >> i & 1 != 0 {
            s |= 1 << (23 - i);
        }
    }
    for &b in d {
        let mut c = b;
        for _ in 0..8 {
            let nb = (s ^ u32::from(c)) & 1;
            c >>= 1;
            s >>= 1;
            if nb != 0 {
                s |= 1 << 23;
                s ^= 0x5A_6000;
            }
        }
    }
    s
}

/// Data whitening for the RF channel index (0..39): the same call whitens and dewhitens.
pub fn whiten(d: &mut [u8], channel: i32) {
    let mut w = (channel as u8).reverse_bits() | 2;
    for v in d.iter_mut() {
        for k in 0..8 {
            if w & 0x80 != 0 {
                w ^= 0x11;
                *v ^= 1 << k;
            }
            w <<= 1;
        }
    }
}

pub fn pdu_type_name(t: i32) -> &'static str {
    const N: [&str; 8] = [
        "ADV_IND",
        "ADV_DIRECT_IND",
        "ADV_NONCONN_IND",
        "SCAN_REQ",
        "SCAN_RSP",
        "CONNECT_IND",
        "ADV_SCAN_IND",
        "ADV_EXT_IND",
    ];
    N.get(t as usize).copied().unwrap_or("reserved")
}

pub fn apple_type_name(t: u8) -> Option<&'static str> {
    Some(match t {
        0x02 => "iBeacon",
        0x05 => "AirDrop",
        0x07 => "AirPods / Beats",
        0x09 => "AirPlay target",
        0x0C => "Handoff",
        0x0F => "Nearby Action",
        0x10 => "Nearby Info",
        0x12 => "Find My",
        _ => return None,
    })
}

/// 0 public, 1 random static, 2 resolvable private, 3 non-resolvable private, 4 random (reserved type).
pub fn addr_kind(random: bool, a: &[u8; 6]) -> i32 {
    if !random {
        return 0;
    }
    match a[5] >> 6 {
        3 => 1,
        1 => 2,
        0 => 3,
        _ => 4,
    }
}

pub fn addr_kind_name(k: i32) -> &'static str {
    const N: [&str; 5] = [
        "public",
        "random static",
        "resolvable private",
        "non-resolvable private",
        "random",
    ];
    N.get(k as usize).copied().unwrap_or("?")
}

/// "C0:FF:EE:12:34:56" (most significant byte first, as apps show it).
pub fn addr_text(a: &[u8; 6]) -> String {
    format!(
        "{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
        a[5], a[4], a[3], a[2], a[1], a[0]
    )
}

fn uuid128(d: &[u8]) -> String {
    let b: Vec<u8> = d[..16].iter().rev().copied().collect();
    uuid_be(&b)
}

fn uuid_be(d: &[u8]) -> String {
    format!(
        "{}-{}-{}-{}-{}",
        hex(&d[0..4]),
        hex(&d[4..6]),
        hex(&d[6..8]),
        hex(&d[8..10]),
        hex(&d[10..16])
    )
}

fn svc16(u: i32) -> String {
    match uuid16_name(u) {
        Some(n) => format!("{n} (0x{u:04X})"),
        None => format!("0x{u:04X}"),
    }
}

/// Scheme byte + encoded URL -> text.
pub fn eddystone_url(d: &[u8]) -> String {
    const SCHEME: [&str; 4] = ["http://www.", "https://www.", "http://", "https://"];
    const EXP: [&str; 14] = [
        ".com/", ".org/", ".edu/", ".net/", ".info/", ".biz/", ".gov/", ".com", ".org", ".edu",
        ".net", ".info", ".biz", ".gov",
    ];
    let Some(&s0) = d.first() else {
        return String::new();
    };
    let mut s = String::from(SCHEME.get(s0 as usize).copied().unwrap_or("?"));
    for &c in &d[1..] {
        if (c as usize) < EXP.len() {
            s += EXP[c as usize];
        } else if c > 0x20 && c < 0x7F {
            s.push(c as char);
        } else {
            s.push('?');
        }
    }
    s
}

/// One advertising channel PDU, decoded.
#[derive(Clone, Debug)]
pub struct Adv {
    pub typ: i32,
    pub ch_sel: bool,
    pub tx_random: bool,
    pub rx_random: bool,
    pub len: usize,
    pub has_adv: bool,
    pub has_peer: bool,
    pub adv: [u8; 6],
    pub peer: [u8; 6],
    pub data: Vec<u8>,
    pub name: String,
    pub name_complete: bool,
    pub flags: i32,
    pub tx_power: i32,
    pub appearance: i32,
    pub services: Vec<String>,
    pub company: i32,
    pub mfr: Vec<u8>,
    pub vendor: String,
    pub beacon: String,
    pub beacon_decoded: bool,
    pub conn_aa: u32,
    pub conn_interval: i32,
    pub adv_mode: i32,
    pub aux_channel: i32,
    pub aux_phy: i32,
    pub adi_sid: i32,
    pub adi_did: i32,
    pub summary: String,
}

impl Default for Adv {
    fn default() -> Self {
        Adv {
            typ: -1,
            ch_sel: false,
            tx_random: false,
            rx_random: false,
            len: 0,
            has_adv: false,
            has_peer: false,
            adv: [0; 6],
            peer: [0; 6],
            data: Vec::new(),
            name: String::new(),
            name_complete: false,
            flags: -1,
            tx_power: 127,
            appearance: -1,
            services: Vec::new(),
            company: -1,
            mfr: Vec::new(),
            vendor: String::new(),
            beacon: String::new(),
            beacon_decoded: false,
            conn_aa: 0,
            conn_interval: 0,
            adv_mode: -1,
            aux_channel: -1,
            aux_phy: -1,
            adi_sid: -1,
            adi_did: -1,
            summary: String::new(),
        }
    }
}

fn put6(q: &[u8]) -> [u8; 6] {
    let mut a = [0u8; 6];
    a.copy_from_slice(&q[..6]);
    a
}

/// One advertising-channel PDU (header + payload). None when malformed.
pub fn parse_pdu(p: &[u8]) -> Option<Adv> {
    if p.len() < 2 {
        return None;
    }
    let mut o = Adv {
        typ: (p[0] & 0x0F) as i32,
        ch_sel: p[0] >> 5 & 1 != 0,
        tx_random: p[0] >> 6 & 1 != 0,
        rx_random: p[0] >> 7 & 1 != 0,
        len: p[1] as usize,
        ..Adv::default()
    };
    if o.len + 2 > p.len() {
        return None;
    }
    let q = &p[2..2 + o.len];
    let l = o.len;
    match o.typ {
        ADV_IND | ADV_NONCONN_IND | ADV_SCAN_IND | SCAN_RSP => {
            if !(6..=37).contains(&l) {
                return None;
            }
            o.adv = put6(q);
            o.has_adv = true;
            o.data = q[6..].to_vec();
            let d = o.data.clone();
            parse_ad(&d, &mut o);
        }
        ADV_DIRECT_IND => {
            if l != 12 {
                return None;
            }
            o.adv = put6(q);
            o.peer = put6(&q[6..]);
            o.has_adv = true;
            o.has_peer = true;
        }
        SCAN_REQ => {
            if l != 12 {
                return None;
            }
            o.peer = put6(q);
            o.adv = put6(&q[6..]);
            o.has_adv = true;
            o.has_peer = true;
        }
        CONNECT_IND => {
            if l != 34 {
                return None;
            }
            o.peer = put6(q);
            o.adv = put6(&q[6..]);
            o.has_adv = true;
            o.has_peer = true;
            o.conn_aa = crate::util::le32(&q[12..]);
            o.conn_interval = q[22] as i32 | (q[23] as i32) << 8;
        }
        ADV_EXT_IND => {
            if l < 1 {
                return None;
            }
            let hl = (q[0] & 0x3F) as usize;
            o.adv_mode = (q[0] >> 6) as i32;
            if hl + 1 > l {
                return None;
            }
            if hl > 0 {
                let fl = q[1];
                let mut k = 2;
                let end = 1 + hl;
                let room = |k: usize, m: usize| k + m <= end;
                if fl & 0x01 != 0 {
                    if !room(k, 6) {
                        return None;
                    }
                    o.adv = put6(&q[k..]);
                    o.has_adv = true;
                    k += 6;
                }
                if fl & 0x02 != 0 {
                    if !room(k, 6) {
                        return None;
                    }
                    o.peer = put6(&q[k..]);
                    o.has_peer = true;
                    k += 6;
                }
                if fl & 0x04 != 0 {
                    if !room(k, 1) {
                        return None;
                    }
                    k += 1;
                }
                if fl & 0x08 != 0 {
                    if !room(k, 2) {
                        return None;
                    }
                    let adi = q[k] as i32 | (q[k + 1] as i32) << 8;
                    o.adi_did = adi & 0x0FFF;
                    o.adi_sid = adi >> 12;
                    k += 2;
                }
                if fl & 0x10 != 0 {
                    if !room(k, 3) {
                        return None;
                    }
                    o.aux_channel = (q[k] & 0x3F) as i32;
                    o.aux_phy = ((q[k + 2] >> 5) & 7) as i32;
                    k += 3;
                }
                if fl & 0x20 != 0 {
                    if !room(k, 18) {
                        return None;
                    }
                    k += 18;
                }
                if fl & 0x40 != 0 {
                    if !room(k, 1) {
                        return None;
                    }
                    o.tx_power = q[k] as i8 as i32;
                }
            }
            o.data = q[1 + hl..].to_vec();
            let d = o.data.clone();
            parse_ad(&d, &mut o);
        }
        _ => return None,
    }
    let mut s = String::new();
    match o.typ {
        SCAN_REQ => s = format!("scan request from {}", addr_text(&o.peer)),
        CONNECT_IND => {
            s = format!(
                "connection request from {} (not followed)",
                addr_text(&o.peer)
            )
        }
        ADV_DIRECT_IND => s = format!("directed to {}", addr_text(&o.peer)),
        ADV_EXT_IND => {
            const PHY: [&str; 8] = ["1M", "2M", "Coded", "?", "?", "?", "?", "?"];
            s = "extended".into();
            if o.aux_channel >= 0 {
                s += &format!(
                    ", data on channel {} ({} PHY, not followed)",
                    o.aux_channel,
                    PHY[(o.aux_phy & 7) as usize]
                );
            }
            if o.adi_sid >= 0 {
                s += &format!(", set {}", o.adi_sid);
            }
        }
        _ => {}
    }
    let mut add = |x: &str| {
        if x.is_empty() {
            return;
        }
        if !s.is_empty() {
            s += ", ";
        }
        s += x;
    };
    if !o.name.is_empty() {
        add(&format!("\"{}\"", o.name));
    }
    add(&o.vendor.clone());
    add(&o.beacon.clone());
    if o.tx_power != 127 {
        add(&format!("tx {} dBm", o.tx_power));
    }
    for sv in o.services.iter().take(3) {
        add(sv);
    }
    o.summary = s;
    Some(o)
}

#[cfg(test)]
mod tests;
