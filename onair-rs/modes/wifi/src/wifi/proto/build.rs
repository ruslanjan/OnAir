// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-Fi (IEEE 802.11) DSSS PHY pieces (clause 15 / 16: scrambler, PLCP header, CRCs) and the management frames access points announce
// themselves with: beacons, probe responses and FILS discovery (9.3.3, 9.6.7.36). Other frames are only classified. Port of
// wifi_proto.cpp and wifi_mk.cpp (the builders feed the test signal; nothing is transmitted).

use super::*;

/// An access point's announcement, for the test signal.
#[derive(Clone, Debug)]
pub struct ApSpec {
    pub bssid: [u8; 6],
    pub ssid: String,
    pub hidden: bool,
    pub channel: i32,
    pub interval: i32,
    pub security: i32,
    pub enterprise: bool,
    pub g_rates: bool,
    pub tsf: u64,
    pub seq: u16,
    pub band: i32,
    pub ht: bool,
    pub vht: bool,
    pub he: bool,
    pub eht: bool,
    pub width: i32,
    pub streams: i32,
    pub bss_color: i32,
    pub twt: bool,
    pub country: String,
    pub power_constraint: i32,
    pub mdid: i32,
    pub he6_reg: i32,
    pub he6_dup: bool,
    pub rnr: Vec<Neighbor>,
}

impl Default for ApSpec {
    fn default() -> Self {
        ApSpec {
            bssid: [0; 6],
            ssid: String::new(),
            hidden: false,
            channel: 6,
            interval: 100,
            security: WPA2,
            enterprise: false,
            g_rates: true,
            tsf: 0,
            seq: 0,
            band: 0,
            ht: false,
            vht: false,
            he: false,
            eht: false,
            width: 20,
            streams: 2,
            bss_color: -1,
            twt: false,
            country: String::new(),
            power_constraint: -1,
            mdid: -1,
            he6_reg: 1,
            he6_dup: false,
            rnr: Vec::new(),
        }
    }
}

pub(super) fn put16(v: &mut Vec<u8>, x: u32) {
    v.push(x as u8);
    v.push((x >> 8) as u8);
}

pub(super) fn element(f: &mut Vec<u8>, id: u8, body: &[u8]) {
    f.push(id);
    f.push(body.len() as u8);
    f.extend_from_slice(body);
}

pub(super) fn ext(f: &mut Vec<u8>, ext_id: u8, body: &[u8]) {
    let mut b = vec![ext_id];
    b.extend_from_slice(body);
    element(f, 255, &b);
}

pub(super) fn width_code(w: i32) -> u8 {
    match w {
        320.. => 4,
        160.. => 3,
        80.. => 2,
        40.. => 1,
        _ => 0,
    }
}

pub(super) fn mcs_map_for(streams: i32, v: u32) -> u32 {
    (0..8).fold(0, |m, n| m | if n < streams { v } else { 3 } << (2 * n))
}

/// Country, power constraint, mobility domain, HT / VHT / HE / EHT elements and the RNR.
pub fn append_modern_elements(f: &mut Vec<u8>, s: &ApSpec) {
    let primary = s.channel;
    let centre = if s.width > 20 {
        block_centre_channel(s.band, primary, s.width)
    } else {
        0
    };
    if !s.country.is_empty() {
        let mut e = vec![b' '; 3];
        for (i, c) in s.country.bytes().take(3).enumerate() {
            e[i] = c;
        }
        e.extend_from_slice(&[primary as u8, 1, 20]);
        element(f, 7, &e);
    }
    if s.power_constraint >= 0 {
        element(f, 32, &[s.power_constraint as u8]);
    }
    if s.mdid >= 0 {
        element(f, 54, &[s.mdid as u8, (s.mdid >> 8) as u8, 0x01]);
    }
    if s.ht {
        let mut e = Vec::new();
        put16(
            &mut e,
            if s.width >= 40 { 0x0002 } else { 0 }
                | 0x0020
                | if s.width >= 40 { 0x0040 } else { 0 },
        );
        e.push(0x17);
        for k in 0..16 {
            e.push(if k < 4 && k < s.streams { 0xFF } else { 0 });
        }
        e.extend_from_slice(&[0; 7]);
        element(f, 45, &e);
        let off = if s.width >= 40 {
            if centre > primary { 1 } else { 3 }
        } else {
            0
        };
        let mut o = vec![
            primary as u8,
            (off | if s.width >= 40 { 4 } else { 0 }) as u8,
        ];
        o.extend_from_slice(&[0; 20]);
        element(f, 61, &o);
    }
    if s.vht && s.band != 2 {
        let mut e = Vec::new();
        let ci: u32 = (if s.width >= 160 { 1 } else { 0 }) << 2 | 1 << 5;
        put16(&mut e, ci & 0xFFFF);
        put16(&mut e, ci >> 16);
        for v in [mcs_map_for(s.streams, 2), 0, mcs_map_for(s.streams, 2), 0] {
            put16(&mut e, v);
        }
        element(f, 191, &e);
        let c80 = if s.width >= 160 {
            block_centre_channel(s.band, primary, 80)
        } else {
            centre
        };
        let mut o = vec![
            (s.width >= 80) as u8,
            if s.width >= 80 { c80 as u8 } else { 0 },
            if s.width >= 160 { centre as u8 } else { 0 },
        ];
        put16(&mut o, mcs_map_for(s.streams, 2));
        element(f, 192, &o);
    }
    if s.he {
        let mut e = vec![0u8; 6];
        if s.twt {
            e[0] |= 0x04;
        }
        let mut phy = [0u8; 11];
        if s.band == 0 {
            if s.width >= 40 {
                phy[0] |= 0x02;
            }
        } else {
            if s.width >= 80 {
                phy[0] |= 0x04;
            }
            if s.width >= 160 {
                phy[0] |= 0x08;
            }
        }
        e.extend_from_slice(&phy);
        put16(&mut e, mcs_map_for(s.streams, 2));
        put16(&mut e, mcs_map_for(s.streams, 2));
        ext(f, 35, &e);
        let par: u32 = if s.band == 2 { 1 << 17 } else { 0 };
        let mut o = vec![par as u8, (par >> 8) as u8, (par >> 16) as u8];
        o.push(if s.bss_color >= 0 {
            (s.bss_color & 0x3F) as u8
        } else {
            0x80
        });
        put16(&mut o, 0xFFFC);
        if s.band == 2 {
            let c0 = if s.width >= 160 {
                block_centre_channel(s.band, primary, 80)
            } else if s.width > 20 {
                centre
            } else {
                0
            };
            o.push(primary as u8);
            o.push(
                width_code(s.width.min(160))
                    | if s.he6_dup { 4 } else { 0 }
                    | ((s.he6_reg & 7) as u8) << 3,
            );
            o.push(if s.width > 20 { c0 } else { primary } as u8);
            o.push(if s.width >= 160 { centre as u8 } else { 0 });
            o.push(0);
        }
        ext(f, 36, &o);
    }
    if s.eht {
        ext(f, 108, &[0; 15]);
        let mut o = vec![0x01, 0, 0, 0, 0, width_code(s.width)];
        o.push(if s.width > 20 {
            if s.width >= 160 {
                block_centre_channel(s.band, primary, if s.width >= 320 { 160 } else { 80 })
            } else {
                centre
            }
        } else {
            primary
        } as u8);
        o.push(if s.width >= 160 { centre as u8 } else { 0 });
        ext(f, 106, &o);
    }
    if !s.rnr.is_empty() {
        let mut e = Vec::new();
        for n in &s.rnr {
            put16(&mut e, 12 << 8);
            e.push(n.op_class as u8);
            e.push(n.channel as u8);
            e.push(0xFF);
            e.extend_from_slice(&n.bssid.unwrap_or([0; 6]));
            e.extend_from_slice(&n.short_ssid.unwrap_or(0).to_le_bytes());
            e.push(
                (if n.same_ssid { 2 } else { 0 })
                    | (if n.member_of_ess { 16 } else { 0 })
                    | (if n.unsolicited_probe { 32 } else { 0 })
                    | (if n.co_located { 64 } else { 0 }),
            );
        }
        element(f, 201, &e);
    }
}

/// A Public Action FILS Discovery frame, FCS appended.
pub fn make_fils_discovery(s: &ApSpec) -> Vec<u8> {
    let mut f = vec![0xD0, 0x00, 0, 0];
    f.extend_from_slice(&[0xFF; 6]);
    f.extend_from_slice(&s.bssid);
    f.extend_from_slice(&s.bssid);
    put16(&mut f, ((s.seq & 0xFFF) as u32) << 4);
    f.extend_from_slice(&[4, 34]);
    put16(&mut f, ((s.ssid.len().max(1) - 1) & 0x1F) as u32);
    f.extend_from_slice(&s.tsf.to_le_bytes());
    put16(&mut f, s.interval as u32);
    f.extend_from_slice(s.ssid.as_bytes());
    if s.ssid.is_empty() {
        f.push(0);
    }
    append_fcs(&mut f);
    f
}

pub(super) const RSN_OUI: [u8; 3] = [0x00, 0x0F, 0xAC];

pub(super) const MS_OUI: [u8; 3] = [0x00, 0x50, 0xF2];

/// A beacon (or a probe response to `client`, broadcast when None), FCS appended.
pub fn make_beacon(s: &ApSpec, probe: bool, client: Option<&[u8; 6]>) -> Vec<u8> {
    let mut f = vec![if probe { 0x50 } else { 0x80 }, 0, 0, 0];
    f.extend_from_slice(match (probe, client) {
        (true, Some(c)) => c,
        _ => &[0xFF; 6],
    });
    f.extend_from_slice(&s.bssid);
    f.extend_from_slice(&s.bssid);
    put16(&mut f, ((s.seq & 0xFFF) as u32) << 4);
    f.extend_from_slice(&s.tsf.to_le_bytes());
    put16(&mut f, s.interval as u32);
    let mut cap = 0x0001 | 0x0020 | 0x0400;
    if s.security != OPEN && s.security != OWE {
        cap |= 0x0010;
    }
    put16(&mut f, cap);
    f.push(0);
    if s.hidden && !probe {
        f.push(0);
    } else {
        f.push(s.ssid.len() as u8);
        f.extend_from_slice(s.ssid.as_bytes());
    }
    let tim = [5u8, 4, 0, 1, 0, 0];
    if s.band != 0 {
        element(&mut f, 1, &[0x8C, 0x12, 0x98, 0x24, 0xB0, 0x48, 0x60, 0x6C]);
        if !probe {
            f.extend_from_slice(&tim);
        }
    } else {
        let mut r = vec![0x82, 0x84, 0x8B, 0x96];
        if s.g_rates {
            r.extend_from_slice(&[0x0C, 0x12, 0x18, 0x24]);
        }
        element(&mut f, 1, &r);
        element(&mut f, 3, &[s.channel as u8]);
        if !probe {
            f.extend_from_slice(&tim);
        }
        if s.g_rates {
            element(&mut f, 50, &[0x30, 0x48, 0x60, 0x6C]);
        }
    }
    let rsn = |f: &mut Vec<u8>, akms: &[u8], mfp: bool| {
        let mut e = Vec::new();
        put16(&mut e, 1);
        e.extend_from_slice(&RSN_OUI);
        e.push(4);
        put16(&mut e, 1);
        e.extend_from_slice(&RSN_OUI);
        e.push(4);
        put16(&mut e, akms.len() as u32);
        for &a in akms {
            e.extend_from_slice(&RSN_OUI);
            e.push(a);
        }
        put16(
            &mut e,
            if mfp {
                0x0080 | if akms.len() == 1 { 0x0040 } else { 0 }
            } else {
                0
            },
        );
        element(f, 48, &e);
    };
    let wpa = |f: &mut Vec<u8>| {
        let mut e = MS_OUI.to_vec();
        e.push(1);
        put16(&mut e, 1);
        e.extend_from_slice(&MS_OUI);
        e.push(2);
        put16(&mut e, 1);
        e.extend_from_slice(&MS_OUI);
        e.push(2);
        put16(&mut e, 1);
        e.extend_from_slice(&MS_OUI);
        e.push(if s.enterprise { 1 } else { 2 });
        element(f, 221, &e);
    };
    let base = if s.enterprise { 1 } else { 2 };
    match s.security {
        WPA => wpa(&mut f),
        WPA_WPA2 => {
            rsn(&mut f, &[base], false);
            wpa(&mut f);
        }
        WPA2 => rsn(&mut f, &[base], false),
        WPA2_WPA3 => rsn(&mut f, &[base, if s.enterprise { 5 } else { 8 }], true),
        WPA3 => rsn(&mut f, &[if s.enterprise { 12 } else { 8 }], true),
        OWE => rsn(&mut f, &[18], true),
        _ => {}
    }
    append_modern_elements(&mut f, s);
    append_fcs(&mut f);
    f
}

/// A protected data frame from the AP to `sta`, FCS appended (payload pseudo-random).
pub fn make_data_frame(bssid: &[u8; 6], sta: &[u8; 6], payload: usize) -> Vec<u8> {
    let mut f = vec![0x08, 0x42];
    put16(&mut f, 44);
    f.extend_from_slice(sta);
    f.extend_from_slice(bssid);
    f.extend_from_slice(bssid);
    put16(&mut f, 0x120);
    let mut x: u32 = 0x12345678;
    for _ in 0..payload {
        x = x.wrapping_mul(1664525).wrapping_add(1013904223);
        f.push((x >> 24) as u8);
    }
    append_fcs(&mut f);
    f
}

pub fn mac_text(a: &[u8; 6]) -> String {
    format!(
        "{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
        a[0], a[1], a[2], a[3], a[4], a[5]
    )
}
