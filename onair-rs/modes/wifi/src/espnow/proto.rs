// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ESP-NOW (Espressif's connectionless protocol of the ESP8266 / ESP32 chips): the frame layer, port of espnow_proto.cpp. An ESP-NOW packet
//! is an 802.11 vendor-specific action frame (management subtype 13, or 14 action no-ack): the 24-byte MAC header, category 127, OUI
//! 18:FE:34, 4 random bytes, then vendor elements (ID 221: OUI, type 4, version byte (bits 3 - 0 the version, bit 4 "more data" in v2),
//! body of up to 250 bytes). v2 joins the bodies of all elements (up to 1470 bytes). A frame with the Protected bit is CCMP-encrypted with
//! the peer's local master key: it is shown as encrypted (packet number and key ID only) and never decrypted here.

use crate::wifi::proto::{append_fcs, mac_text};

pub const CATEGORY_VENDOR: u8 = 127;
pub const ELEMENT_VENDOR: u8 = 221;
pub const TYPE_ESPNOW: u8 = 4;
pub const ESPRESSIF_OUI: u32 = 0x18FE34;
pub const MAX_BODY_V1: usize = 250;
pub const MAX_BODY_V2: usize = 1470;

#[derive(Clone, Debug, Default)]
pub struct Frame {
    pub espnow: bool,
    pub protected: bool,
    pub broadcast: bool,
    pub truncated: bool,
    pub da: [u8; 6],
    pub sa: [u8; 6],
    pub a3: [u8; 6],
    pub seq: u16,
    pub random: u32,
    pub pn: u64,
    pub key_id: u8,
    /// of the first ESP-NOW element; -1 none
    pub version: i32,
    pub more_data: bool,
    pub elem_oui: u32,
    pub elements: u32,
    pub body: Vec<u8>,
}

fn oui3(p: &[u8]) -> u32 {
    (p[0] as u32) << 16 | (p[1] as u32) << 8 | p[2] as u32
}

fn parse_body(b: &[u8], f: &mut Frame) {
    let n = b.len();
    if n < 8 || b[0] != CATEGORY_VENDOR || oui3(&b[1..]) != ESPRESSIF_OUI {
        return;
    }
    f.random = u32::from_be_bytes([b[4], b[5], b[6], b[7]]);
    let mut i = 8;
    while i + 2 <= n {
        let (id, len) = (b[i], b[i + 1] as usize);
        if i + 2 + len > n {
            f.truncated = true;
            break;
        }
        if id == ELEMENT_VENDOR && len >= 5 && b[i + 5] == TYPE_ESPNOW {
            if f.elements == 0 {
                f.version = (b[i + 6] & 0x0F) as i32;
                f.elem_oui = oui3(&b[i + 2..]);
            }
            f.more_data = b[i + 6] >> 4 & 1 != 0;
            if f.body.len() + len - 5 <= MAX_BODY_V2 + MAX_BODY_V1 {
                f.body.extend_from_slice(&b[i + 7..i + 2 + len]);
            }
            f.elements += 1;
        }
        i += 2 + len;
    }
    f.espnow = f.elements > 0;
}

/// `p`: the MPDU without FCS. None: not an action frame (or too short to be one).
pub fn parse(p: &[u8]) -> Option<Frame> {
    let n = p.len();
    if n < 24 {
        return None;
    }
    let (typ, sub) = (p[0] >> 2 & 3, p[0] >> 4);
    if typ != 0 || (sub != 13 && sub != 14) {
        return None;
    }
    let mut f = Frame {
        version: -1,
        elem_oui: ESPRESSIF_OUI,
        ..Default::default()
    };
    f.da.copy_from_slice(&p[4..10]);
    f.sa.copy_from_slice(&p[10..16]);
    f.a3.copy_from_slice(&p[16..22]);
    f.broadcast = f.da == [0xFF; 6];
    f.seq = (p[22] as u16 | (p[23] as u16) << 8) >> 4;
    f.protected = p[1] & 0x40 != 0;
    if !f.protected {
        parse_body(&p[24..], &mut f);
    } else if n >= 24 + 8 + 8 {
        f.pn = p[24] as u64
            | (p[25] as u64) << 8
            | (p[28] as u64) << 16
            | (p[29] as u64) << 24
            | (p[30] as u64) << 32
            | (p[31] as u64) << 40;
        f.key_id = p[27] >> 6;
    }
    Some(f)
}

/// One ESP-NOW frame for the test signal.
#[derive(Clone, Debug)]
pub struct Build {
    pub sa: [u8; 6],
    pub da: [u8; 6],
    pub seq: u16,
    pub random: u32,
    pub version: u8,
    pub body: Vec<u8>,
    /// send as a protected frame: CCMP header and MIC around stand-in ciphertext (this crate has no cipher; nothing is decrypted)
    pub protected: bool,
    pub pn: u64,
}

impl Default for Build {
    fn default() -> Self {
        Build {
            sa: [0x24, 0x6F, 0x28, 0x11, 0x22, 0x33],
            da: [0xFF; 6],
            seq: 0,
            random: 0x5A17C0DE,
            version: 1,
            body: Vec::new(),
            protected: false,
            pn: 1,
        }
    }
}

/// The frame with its FCS; a body over 250 bytes is split into elements of at most 250 (v2).
pub fn make_frame(b: &Build) -> Vec<u8> {
    let mut f = vec![0xD0, 0x00, 0x00, 0x00];
    f.extend_from_slice(&b.da);
    f.extend_from_slice(&b.sa);
    f.extend_from_slice(&[0xFF; 6]);
    f.extend_from_slice(&(b.seq << 4).to_le_bytes());
    let mut body = vec![CATEGORY_VENDOR, 0x18, 0xFE, 0x34];
    body.extend_from_slice(&b.random.to_be_bytes());
    let mut at = 0;
    loop {
        let k = MAX_BODY_V1.min(b.body.len() - at);
        let more = at + k < b.body.len();
        body.extend_from_slice(&[ELEMENT_VENDOR, (5 + k) as u8, 0x18, 0xFE, 0x34, TYPE_ESPNOW]);
        body.push((b.version & 0x0F) | if more { 0x10 } else { 0 });
        body.extend_from_slice(&b.body[at..at + k]);
        at += k;
        if at >= b.body.len() {
            break;
        }
    }
    if b.protected {
        f[1] |= 0x40;
        let pn = b.pn;
        f.extend_from_slice(&[
            pn as u8,
            (pn >> 8) as u8,
            0,
            0x20,
            (pn >> 16) as u8,
            (pn >> 24) as u8,
            (pn >> 32) as u8,
            (pn >> 40) as u8,
        ]);
        // stand-in ciphertext and MIC: a keyed scramble of the body, not CCMP
        let mut x = (pn as u32) ^ 0x9E37_79B9;
        for &v in body.iter().chain([0u8; 8].iter()) {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            f.push(v ^ x as u8);
        }
    } else {
        f.extend_from_slice(&body);
    }
    append_fcs(&mut f);
    f
}

const ESPRESSIF_OUIS: &[u32] = &[
    0x083AF2, 0x0C8B95, 0x0CB815, 0x0CDC7E, 0x10521C, 0x18FE34, 0x240AC4, 0x244CAB, 0x246F28,
    0x24A160, 0x24B2DE, 0x24D7EB, 0x24DCC3, 0x2C3AE8, 0x2CF432, 0x308398, 0x30AEA4, 0x30C6F7,
    0x34865D, 0x34945B, 0x348518, 0x34AB95, 0x34B472, 0x3C6105, 0x3C71BF, 0x40225D, 0x404CCA,
    0x409151, 0x40F520, 0x441793, 0x483FDA, 0x485519, 0x48E729, 0x4C11AE, 0x4C7525, 0x4CEBD6,
    0x500291, 0x543204, 0x5443B2, 0x588C81, 0x5CCF7F, 0x600194, 0x6055F9, 0x64B708, 0x64E833,
    0x68B6B3, 0x68C63A, 0x70039F, 0x70041D, 0x70B8F6, 0x744DBD, 0x782184, 0x78E36D, 0x7C2C67,
    0x7C9EBD, 0x7CDFA1, 0x807D3A, 0x840D8E, 0x84CCA8, 0x84F3EB, 0x84F703, 0x8813BF, 0x8C4B14,
    0x8CAAB5, 0x8CCE4E, 0x9097D5, 0x943CC6, 0x94B555, 0x94B97E, 0x98CDAC, 0x98F4AB, 0x9C9C1F,
    0xA020A6, 0xA0764E, 0xA0B765, 0xA4CF12, 0xA4E57C, 0xA842E3, 0xAC0BFB, 0xAC67B2, 0xACD074,
    0xB0A732, 0xB0B21C, 0xB48A0A, 0xB4E62D, 0xB8D61A, 0xBCDDC2, 0xBCFF4D, 0xC049EF, 0xC44F33,
    0xC45BBE, 0xC4D8D5, 0xC4DD57, 0xC82B96, 0xC8C9A3, 0xC8F09E, 0xCC50E3, 0xCC7B5C, 0xCCDBA7,
    0xD48AFC, 0xD4D4DA, 0xD4F98D, 0xD8132A, 0xD8A01D, 0xD8BC38, 0xD8BFC0, 0xD8F15B, 0xDC4F22,
    0xDC5475, 0xDCDA0C, 0xE05A1B, 0xE09806, 0xE465B8, 0xE831CD, 0xE868E7, 0xE89F6D, 0xE8DB84,
    0xEC6260, 0xEC94CB, 0xECDA3B, 0xECFABC, 0xF008D1, 0xF09E9E, 0xF4CFA2, 0xF412FA, 0xFCB467,
    0xFCE8C0, 0xFCF5C4,
];

/// The address's OUI is one of Espressif's (best-effort list of the IEEE registry).
pub fn espressif_oui(mac: &[u8; 6]) -> bool {
    let o = oui3(mac);
    ESPRESSIF_OUIS.contains(&o)
}

/// The bytes as text, '.' for what does not print.
pub fn printable(p: &[u8], max: usize) -> String {
    let m = p.len().min(max);
    let mut s: String = p[..m]
        .iter()
        .map(|&c| {
            if (0x20..0x7F).contains(&c) {
                c as char
            } else {
                '.'
            }
        })
        .collect();
    if m < p.len() {
        s += "...";
    }
    s
}

/// At least 3 bytes and 80 % printable.
pub fn mostly_text(p: &[u8]) -> bool {
    p.len() >= 3
        && p.iter()
            .filter(|&&c| (0x20..0x7F).contains(&c) || matches!(c, b'\n' | b'\r' | b'\t' | 0))
            .count()
            * 5
            >= p.len() * 4
}

/// One line for the message log.
pub fn summary(f: &Frame) -> String {
    let to = if f.broadcast {
        "broadcast".to_string()
    } else {
        mac_text(&f.da)
    };
    if f.protected {
        return format!("encrypted (CCMP, PN {}) to {to}", f.pn);
    }
    if !f.espnow {
        return format!("action frame, not ESP-NOW, to {to}");
    }
    let mut s = format!(
        "v{}, {} bytes to {to}{}{}",
        f.version,
        f.body.len(),
        if f.elements > 1 {
            ", several elements"
        } else {
            ""
        },
        if f.more_data { ", more data" } else { "" }
    );
    if !f.body.is_empty() && mostly_text(&f.body) {
        s += &format!(": \"{}\"", printable(&f.body, 60));
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wifi::proto::fcs_ok;

    #[test]
    fn build_and_parse() {
        let b = Build {
            body: b"temp=21.5C".to_vec(),
            seq: 100,
            ..Default::default()
        };
        let f = make_frame(&b);
        assert!(fcs_ok(&f));
        let p = parse(&f[..f.len() - 4]).unwrap();
        assert!(
            p.espnow
                && p.broadcast
                && p.seq == 100
                && p.version == 1
                && p.body == b"temp=21.5C"
                && p.random == 0x5A17C0DE
        );
        assert_eq!(summary(&p), "v1, 10 bytes to broadcast: \"temp=21.5C\"");
        let big = Build {
            version: 2,
            body: (0..600).map(|i| b'A' + (i % 26) as u8).collect(),
            ..Default::default()
        };
        let f = make_frame(&big);
        let p = parse(&f[..f.len() - 4]).unwrap();
        assert!(p.elements == 3 && p.body == big.body && p.version == 2 && !p.more_data);
        let e = Build {
            protected: true,
            pn: 0x1234,
            body: b"secret".to_vec(),
            da: [0x84, 0xCC, 0xA8, 0x44, 0x55, 0x66],
            ..Default::default()
        };
        let f = make_frame(&e);
        let p = parse(&f[..f.len() - 4]).unwrap();
        assert!(p.protected && !p.espnow && p.pn == 0x1234 && p.body.is_empty());
        assert_eq!(
            summary(&p),
            "encrypted (CCMP, PN 4660) to 84:CC:A8:44:55:66"
        );
        assert!(espressif_oui(&[0x24, 0x6F, 0x28, 0, 0, 0]) && !espressif_oui(&[0, 0, 0, 0, 0, 0]));
        assert!(parse(&[0u8; 23]).is_none());
        for n in 0..f.len() {
            let _ = parse(&f[..n]);
        }
    }
}
