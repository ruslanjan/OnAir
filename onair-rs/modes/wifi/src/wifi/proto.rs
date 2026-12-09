// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wi-Fi (IEEE 802.11) DSSS PHY pieces (clause 15 / 16: scrambler, PLCP header, CRCs) and the management frames access points announce
//! themselves with: beacons, probe responses and FILS discovery (9.3.3, 9.6.7.36). Other frames are only classified. Port of
//! wifi_proto.cpp and wifi_mk.cpp (the builders feed the test signal; nothing is transmitted).

use super::chan::block_centre_channel;
use super::elems::{Elems, Neighbor, combine, fmt_short_ssid, parse_elements, parse_fils};
use crate::util::crc32;

mod build;

pub use build::*;

pub const SFD: u16 = 0xF3A0;
pub const SFD_SHORT: u16 = 0x05CF;
pub const SIGNAL_1M: u8 = 0x0A;
pub const SIGNAL_2M: u8 = 0x14;
pub const SYNC_BITS: usize = 128;
pub const SYNC_SHORT_BITS: usize = 56;
pub const MAX_MPDU: usize = 2346;
pub const BARKER: [f32; 11] = [1., -1., 1., 1., -1., 1., 1., 1., -1., -1., -1.];

pub const OPEN: i32 = 0;
pub const WEP: i32 = 1;
pub const WPA: i32 = 2;
pub const WPA_WPA2: i32 = 3;
pub const WPA2: i32 = 4;
pub const WPA2_WPA3: i32 = 5;
pub const WPA3: i32 = 6;
pub const OWE: i32 = 7;

pub fn security_name(s: i32, ent: bool) -> &'static str {
    match (s, ent) {
        (OPEN, _) => "Open",
        (WEP, _) => "WEP",
        (WPA, false) => "WPA",
        (WPA, true) => "WPA-Enterprise",
        (WPA_WPA2, false) => "WPA/WPA2",
        (WPA_WPA2, true) => "WPA/WPA2-Enterprise",
        (WPA2, false) => "WPA2",
        (WPA2, true) => "WPA2-Enterprise",
        (WPA2_WPA3, false) => "WPA2/WPA3",
        (WPA2_WPA3, true) => "WPA2/WPA3-Enterprise",
        (WPA3, false) => "WPA3",
        (WPA3, true) => "WPA3-Enterprise",
        (OWE, _) => "OWE (Enhanced Open)",
        _ => "?",
    }
}

/// PLCP header CRC-16 (x^16 + x^12 + x^5 + 1) over bits in transmit order, preset ones, inverted.
pub fn crc16_bits(bits: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &b in bits {
        let fb = (c >> 15) as u8 ^ (b & 1);
        c <<= 1;
        if fb != 0 {
            c ^= 0x1021;
        }
    }
    !c
}

pub fn append_fcs(f: &mut Vec<u8>) {
    let c = crc32(f);
    f.extend_from_slice(&c.to_le_bytes());
}

/// True when the last four bytes are the CRC-32 of the rest.
pub fn fcs_ok(f: &[u8]) -> bool {
    f.len() >= 5 && crc32(&f[..f.len() - 4]).to_le_bytes() == f[f.len() - 4..]
}

/// The bits a DSSS PPDU carries (scrambled, transmit order); bits from `qpsk_from` on go two to a DQPSK symbol.
pub struct DsssPpdu {
    pub bits: Vec<u8>,
    pub qpsk_from: usize,
}

/// Long preamble: SYNC, SFD and header at 1 Mbit/s, MPDU at the rate. Short (2 Mbit/s): 56 zeros and the short SFD at 1 Mbit/s, the rest at 2.
pub fn dsss_ppdu(mpdu: &[u8], rate_mbps: i32, short: bool, seed: u8) -> DsssPpdu {
    let two = rate_mbps == 2 || short;
    let mut d: Vec<u8> = Vec::with_capacity(SYNC_BITS + 64 + mpdu.len() * 8);
    if short {
        d.extend(std::iter::repeat_n(0, SYNC_SHORT_BITS));
        d.extend((0..16).map(|k| (SFD_SHORT >> k & 1) as u8));
    } else {
        d.extend(std::iter::repeat_n(1, SYNC_BITS));
        d.extend((0..16).map(|k| (SFD >> k & 1) as u8));
    }
    let len_us = (mpdu.len() * if two { 4 } else { 8 }) as u16;
    let hdr = [
        if two { SIGNAL_2M } else { SIGNAL_1M },
        0x04,
        len_us as u8,
        (len_us >> 8) as u8,
    ];
    let hb: Vec<u8> = (0..32).map(|i| hdr[i / 8] >> (i % 8) & 1).collect();
    let crc = crc16_bits(&hb);
    let hdr_at = d.len();
    d.extend_from_slice(&hb);
    d.extend((0..16).rev().map(|k| (crc >> k & 1) as u8));
    let mut qpsk_from = if !two {
        usize::MAX
    } else if short {
        hdr_at
    } else {
        d.len()
    };
    for &b in mpdu {
        d.extend((0..8).map(|k| b >> k & 1));
    }
    qpsk_from = qpsk_from.min(d.len());
    let mut s = seed & 0x7F;
    for b in d.iter_mut() {
        let o = *b ^ (s >> 3 & 1) ^ (s >> 6 & 1);
        s = ((s << 1) | o) & 0x7F;
        *b = o;
    }
    DsssPpdu { bits: d, qpsk_from }
}

pub fn frame_type_name(t: i32, sub: i32) -> &'static str {
    const M: [&str; 16] = [
        "assoc req",
        "assoc resp",
        "reassoc req",
        "reassoc resp",
        "probe req",
        "probe resp",
        "timing adv",
        "mgmt 7",
        "beacon",
        "ATIM",
        "disassoc",
        "auth",
        "deauth",
        "action",
        "action no ack",
        "mgmt 15",
    ];
    match t {
        0 => M.get(sub as usize).copied().unwrap_or("mgmt"),
        1 => "control",
        2 => "data",
        _ => "extension",
    }
}

/// "1 2 5.5 11 6 9 12 18 24 36 48 54"
pub fn rates_text(r: &[u8]) -> String {
    r.iter()
        .map(|&x| x & 0x7F)
        .filter(|&v| v != 0x7F && v != 0)
        .map(|v| {
            if v % 2 == 1 {
                format!("{:.1}", v as f32 / 2.0)
            } else {
                format!("{}", v / 2)
            }
        })
        .collect::<Vec<_>>()
        .join(" ")
}

/// What a frame says (FCS excluded, checked by the caller).
#[derive(Clone, Debug, Default)]
pub struct Frame {
    pub typ: i32,
    pub subtype: i32,
    pub beacon: bool,
    pub probe_resp: bool,
    pub addr1: [u8; 6],
    pub addr2: [u8; 6],
    pub bssid: [u8; 6],
    pub ssid: String,
    pub hidden: bool,
    pub channel: i32,
    pub interval: i32,
    pub cap: u16,
    pub tsf: u64,
    pub rates: Vec<u8>,
    pub security: i32,
    pub enterprise: bool,
    pub ciphers: String,
    pub summary: String,
    pub el: Elems,
    pub fils: bool,
    pub unsolicited: bool,
    pub short_ssid: u32,
}

#[derive(Default)]
struct Akm {
    psk: bool,
    sae: bool,
    ent: bool,
    owe: bool,
    suite_b: bool,
}

fn suites(e: &[u8], wpa: bool, a: &mut Akm, ciph: &mut String) {
    let oui = if wpa { MS_OUI } else { RSN_OUI };
    let n = e.len();
    let mut i = 6;
    if n < i + 2 {
        return;
    }
    let np = e[i] as u32 | (e[i + 1] as u32) << 8;
    i += 2;
    let mut k = 0;
    while k < np && i + 4 <= n {
        if e[i..i + 3] == oui {
            let c = match e[i + 3] {
                2 => Some("TKIP"),
                4 => Some("CCMP"),
                8 => Some("GCMP"),
                9 => Some("GCMP-256"),
                10 => Some("CCMP-256"),
                _ => None,
            };
            if let Some(c) = c
                && !ciph.split('+').any(|x| x == c)
            {
                if !ciph.is_empty() {
                    ciph.push('+');
                }
                ciph.push_str(c);
            }
        }
        k += 1;
        i += 4;
    }
    if n < i + 2 {
        return;
    }
    let na = e[i] as u32 | (e[i + 1] as u32) << 8;
    i += 2;
    let mut k = 0;
    while k < na && i + 4 <= n {
        if e[i..i + 3] == oui {
            match e[i + 3] {
                1 | 3 | 5 => a.ent = true,
                2 | 4 | 6 => a.psk = true,
                8 | 9 | 24 | 25 => a.sae = true,
                11 | 12 => {
                    a.ent = true;
                    a.suite_b = true;
                }
                18 => a.owe = true,
                _ => {}
            }
        }
        k += 1;
        i += 4;
    }
}

fn mac(p: &[u8]) -> [u8; 6] {
    let mut a = [0u8; 6];
    a.copy_from_slice(&p[..6]);
    a
}

/// Parses a frame (without FCS). band: 0 / 1 / 2 or -1. None: too short to say anything.
pub fn parse_frame(p: &[u8], band: i32) -> Option<Frame> {
    let n = p.len();
    if n < 10 || p[0] & 3 != 0 {
        return None;
    }
    let mut f = Frame {
        typ: (p[0] >> 2 & 3) as i32,
        subtype: (p[0] >> 4) as i32,
        addr1: mac(&p[4..]),
        ..Default::default()
    };
    if n >= 16 {
        f.addr2 = mac(&p[10..]);
    }
    if n >= 22 {
        f.bssid = mac(&p[16..]);
    }
    f.beacon = f.typ == 0 && f.subtype == 8;
    f.probe_resp = f.typ == 0 && f.subtype == 5;
    if f.typ == 0
        && f.subtype == 13
        && n >= 28
        && let Some(fi) = parse_fils(&p[24..])
    {
        f.fils = true;
        f.hidden = fi.ssid.is_empty();
        f.interval = fi.interval;
        f.tsf = fi.tsf;
        f.short_ssid = fi.short_ssid;
        f.bssid = f.addr2;
        f.summary = if fi.ssid.is_empty() {
            format!(
                "FILS discovery (short SSID {}), {} TU",
                fmt_short_ssid(fi.short_ssid),
                fi.interval
            )
        } else {
            format!("FILS discovery \"{}\", {} TU", fi.ssid, fi.interval)
        };
        f.ssid = fi.ssid;
        return Some(f);
    }
    if !f.beacon && !f.probe_resp {
        f.summary = frame_type_name(f.typ, f.subtype).into();
        return Some(f);
    }
    f.unsolicited = f.probe_resp && f.addr1 == [0xFF; 6];
    let mut i = 24 + if p[1] & 0x80 != 0 { 4 } else { 0 };
    if n < i + 12 {
        return None;
    }
    f.tsf = u64::from_le_bytes(p[i..i + 8].try_into().ok()?);
    f.interval = p[i + 8] as i32 | (p[i + 9] as i32) << 8;
    f.cap = p[i + 10] as u16 | (p[i + 11] as u16) << 8;
    i += 12;
    parse_elements(&p[i..], &mut f.el);
    combine(&mut f.el, band);
    let (mut rsn, mut wpa_ie, mut have_ssid) = (false, false, false);
    let (mut a, mut w) = (Akm::default(), Akm::default());
    while i + 2 <= n {
        let id = p[i];
        let len = p[i + 1] as usize;
        if i + 2 + len > n {
            break;
        }
        let e = &p[i + 2..i + 2 + len];
        match id {
            0 if !have_ssid => {
                have_ssid = true;
                f.hidden = e.iter().all(|&c| c == 0);
                if !f.hidden {
                    f.ssid = String::from_utf8(e.to_vec()).unwrap_or_else(|_| {
                        e.iter()
                            .map(|&c| {
                                if (0x20..0x7F).contains(&c) {
                                    c as char
                                } else {
                                    '.'
                                }
                            })
                            .collect()
                    });
                    f.ssid = f
                        .ssid
                        .chars()
                        .map(|c| if c.is_control() { '.' } else { c })
                        .collect();
                }
            }
            1 | 50 => f.rates.extend_from_slice(e),
            3 if len >= 1 => f.channel = e[0] as i32,
            48 => {
                rsn = true;
                suites(e, false, &mut a, &mut f.ciphers);
            }
            221 if len >= 4 && e[..3] == MS_OUI && e[3] == 1 => {
                wpa_ie = true;
                suites(&e[4..], true, &mut w, &mut f.ciphers);
            }
            _ => {}
        }
        i += 2 + len;
    }
    if rsn {
        f.enterprise = a.ent && !a.psk && !a.sae;
        f.security = if a.owe && !a.psk && !a.sae && !a.ent {
            OWE
        } else if a.sae || a.suite_b {
            if a.psk || (a.ent && !a.suite_b) {
                WPA2_WPA3
            } else {
                WPA3
            }
        } else if wpa_ie {
            WPA_WPA2
        } else {
            WPA2
        };
        if a.suite_b {
            f.enterprise = true;
        }
    } else if wpa_ie {
        f.security = WPA;
        f.enterprise = w.ent && !w.psk;
    } else {
        f.security = if f.cap & 0x0010 != 0 { WEP } else { OPEN };
    }
    if f.channel == 0 {
        f.channel = f.el.primary;
    }
    f.summary = format!(
        "{} {}, ch {}, {}, {} TU",
        if f.beacon { "beacon" } else { "probe resp" },
        if f.hidden {
            "(hidden)".to_string()
        } else {
            format!("\"{}\"", f.ssid)
        },
        f.channel,
        security_name(f.security, f.enterprise),
        f.interval
    );
    Some(f)
}
