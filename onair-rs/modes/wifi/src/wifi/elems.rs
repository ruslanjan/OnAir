// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Information elements that say what an access point can do: HT / VHT / HE / EHT capabilities and operation, the 6 GHz operation
//! information, the Reduced Neighbor Report, RSN key management, country, power constraint and mobility domain (IEEE 802.11-2020 9.4.2,
//! 802.11ax-2021 9.4.2.248 - 249, 802.11be-2024 9.4.2.312 - 313). Bounds-checked: a truncated element is skipped. Port of wifi_elems.cpp.

use super::chan::operating_class_band;
use crate::util::crc32;

/// One entry of a Reduced Neighbor Report (9.4.2.170.2).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Neighbor {
    pub op_class: i32,
    pub channel: i32,
    pub band: i32,
    pub bssid: Option<[u8; 6]>,
    pub short_ssid: Option<u32>,
    pub params: i32,
    pub same_ssid: bool,
    pub co_located: bool,
    pub unsolicited_probe: bool,
    pub member_of_ess: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Elems {
    pub ht: bool,
    pub ht40: bool,
    pub ht_sgi: bool,
    pub ht_op: bool,
    pub ht_streams: i32,
    pub ht_primary: i32,
    pub ht_sec_offset: i32,
    pub ht_op_wide: bool,
    pub vht: bool,
    pub vht_op: bool,
    pub vht_sgi80: bool,
    pub vht_su_bfer: bool,
    pub vht_mu_bfer: bool,
    pub vht_width_set: i32,
    pub vht_streams: i32,
    pub vht_max_mcs: i32,
    pub vht_op_width: i32,
    pub vht_c0: i32,
    pub vht_c1: i32,
    pub he: bool,
    pub he_op: bool,
    pub he_twt_req: bool,
    pub he_twt_resp: bool,
    pub he_twt_required: bool,
    pub bss_color_disabled: bool,
    pub he_width_bits: i32,
    pub he_streams: i32,
    pub he_max_mcs: i32,
    pub bss_color: i32,
    pub he6: bool,
    pub he6_primary: i32,
    pub he6_width: i32,
    pub he6_c0: i32,
    pub he6_c1: i32,
    pub he6_reg: i32,
    pub he6_dup: bool,
    pub eht: bool,
    pub eht_op: bool,
    pub eht_width: i32,
    pub eht_c0: i32,
    pub eht_c1: i32,
    pub country: String,
    pub power_constraint: i32,
    pub mobility: bool,
    pub mdid: i32,
    pub rsn_version: i32,
    pub akms: String,
    /// 0 none, 1 capable, 2 required
    pub pmf: i32,
    pub rnr: Vec<Neighbor>,
    pub primary: i32,
    pub width_mhz: i32,
    pub centre_channel: i32,
    pub standard: String,
}

impl Default for Elems {
    fn default() -> Self {
        Elems {
            ht: false,
            ht40: false,
            ht_sgi: false,
            ht_op: false,
            ht_streams: 0,
            ht_primary: 0,
            ht_sec_offset: 0,
            ht_op_wide: false,
            vht: false,
            vht_op: false,
            vht_sgi80: false,
            vht_su_bfer: false,
            vht_mu_bfer: false,
            vht_width_set: 0,
            vht_streams: 0,
            vht_max_mcs: 0,
            vht_op_width: 0,
            vht_c0: 0,
            vht_c1: 0,
            he: false,
            he_op: false,
            he_twt_req: false,
            he_twt_resp: false,
            he_twt_required: false,
            bss_color_disabled: false,
            he_width_bits: 0,
            he_streams: 0,
            he_max_mcs: 0,
            bss_color: -1,
            he6: false,
            he6_primary: 0,
            he6_width: 0,
            he6_c0: 0,
            he6_c1: 0,
            he6_reg: -1,
            he6_dup: false,
            eht: false,
            eht_op: false,
            eht_width: 0,
            eht_c0: 0,
            eht_c1: 0,
            country: String::new(),
            power_constraint: -1,
            mobility: false,
            mdid: 0,
            rsn_version: 0,
            akms: String::new(),
            pmf: 0,
            rnr: Vec::new(),
            primary: 0,
            width_mhz: 20,
            centre_channel: 0,
            standard: String::new(),
        }
    }
}

fn le16(p: &[u8]) -> u32 {
    p[0] as u32 | (p[1] as u32) << 8
}

fn le32(p: &[u8]) -> u32 {
    u32::from_le_bytes([p[0], p[1], p[2], p[3]])
}

/// 2 bits per spatial stream: the streams in use and the highest MCS they name.
fn mcs_map(map: u32, he: bool) -> (i32, i32) {
    let (mut streams, mut max) = (0, 0);
    for n in 0..8 {
        let v = map >> (2 * n) & 3;
        if v == 3 {
            continue;
        }
        streams = n + 1;
        let m = match (he, v) {
            (true, 0) | (false, 0) => 7,
            (true, 1) => 9,
            (true, _) => 11,
            (false, 1) => 8,
            (false, _) => 9,
        };
        max = max.max(m);
    }
    (streams, max)
}

pub fn akm_name(t: u8) -> Option<&'static str> {
    Some(match t {
        1 => "802.1X",
        2 => "PSK",
        3 => "FT-802.1X",
        4 => "FT-PSK",
        5 => "802.1X-SHA256",
        6 => "PSK-SHA256",
        8 => "SAE",
        9 => "FT-SAE",
        11 => "Suite-B",
        12 => "Suite-B-192",
        18 => "OWE",
        24 => "SAE-EXT",
        25 => "FT-SAE-EXT",
        _ => return None,
    })
}

fn parse_rsn(e: &[u8], o: &mut Elems) {
    let n = e.len();
    if n < 2 {
        return;
    }
    o.rsn_version = le16(e) as i32;
    let mut i = 6;
    if n < i + 2 {
        return;
    }
    let np = le16(&e[i..]) as usize;
    i += 2 + 4 * np;
    if n < i + 2 {
        return;
    }
    let na = le16(&e[i..]);
    i += 2;
    let mut k = 0;
    while k < na && i + 4 <= n {
        if e[i..i + 3] == [0x00, 0x0F, 0xAC] {
            let nm = akm_name(e[i + 3])
                .map(str::to_string)
                .unwrap_or_else(|| format!("AKM{}", e[i + 3]));
            if !o.akms.contains(&nm) {
                if !o.akms.is_empty() {
                    o.akms += ", ";
                }
                o.akms += &nm;
            }
        }
        k += 1;
        i += 4;
    }
    if n >= i + 2 {
        let cap = le16(&e[i..]);
        o.pmf = if cap & 0x40 != 0 {
            2
        } else if cap & 0x80 != 0 {
            1
        } else {
            0
        };
    }
}

fn parse_rnr(e: &[u8], o: &mut Elems) {
    let n = e.len();
    let mut i = 0;
    while i + 4 <= n {
        let hdr = le16(&e[i..]);
        let count = (hdr >> 4 & 0xF) as usize + 1;
        let len = (hdr >> 8) as usize;
        let (oc, ch) = (e[i + 2] as i32, e[i + 3] as i32);
        i += 4;
        if len < 1 || i + count * len > n {
            return;
        }
        for _ in 0..count {
            let t = &e[i..i + len];
            let mut nb = Neighbor {
                op_class: oc,
                channel: ch,
                band: operating_class_band(oc),
                params: -1,
                ..Default::default()
            };
            let has_b = matches!(len, 7 | 8 | 11 | 12 | 13 | 16);
            let has_s = matches!(len, 5 | 6 | 11 | 12 | 13 | 16);
            let has_p = matches!(len, 2 | 6 | 8 | 12 | 13 | 16);
            let mut k = 1;
            if has_b {
                let mut b = [0u8; 6];
                b.copy_from_slice(&t[k..k + 6]);
                nb.bssid = Some(b);
                k += 6;
            }
            if has_s {
                nb.short_ssid = Some(le32(&t[k..]));
                k += 4;
            }
            if has_p {
                let p = t[k];
                nb.params = p as i32;
                nb.same_ssid = p >> 1 & 1 != 0;
                nb.member_of_ess = p >> 4 & 1 != 0;
                nb.unsolicited_probe = p >> 5 & 1 != 0;
                nb.co_located = p >> 6 & 1 != 0;
            }
            if (has_b || has_s) && o.rnr.len() < 32 {
                o.rnr.push(nb);
            }
            i += len;
        }
    }
}

fn parse_ext(e: &[u8], o: &mut Elems) {
    let n = e.len();
    if n < 1 {
        return;
    }
    match e[0] {
        35 => {
            if n < 1 + 6 + 11 + 4 {
                return;
            }
            o.he = true;
            o.he_twt_req = e[1] >> 1 & 1 != 0;
            o.he_twt_resp = e[1] >> 2 & 1 != 0;
            o.he_width_bits = (e[7] >> 1 & 0x7F) as i32;
            (o.he_streams, o.he_max_mcs) = mcs_map(le16(&e[18..]), true);
        }
        36 => {
            if n < 1 + 3 + 1 + 2 {
                return;
            }
            let par = e[1] as u32 | (e[2] as u32) << 8 | (e[3] as u32) << 16;
            o.he_op = true;
            o.he_twt_required = par >> 3 & 1 != 0;
            o.bss_color = (e[4] & 0x3F) as i32;
            o.bss_color_disabled = e[4] >> 7 & 1 != 0;
            let mut k = 7;
            if par >> 14 & 1 != 0 {
                k += 3;
            }
            if par >> 15 & 1 != 0 {
                k += 1;
            }
            if par >> 17 & 1 != 0 && n >= k + 5 {
                o.he6 = true;
                o.he6_primary = e[k] as i32;
                o.he6_width = [20, 40, 80, 160][(e[k + 1] & 3) as usize];
                o.he6_dup = e[k + 1] >> 2 & 1 != 0;
                o.he6_reg = (e[k + 1] >> 3 & 7) as i32;
                o.he6_c0 = e[k + 2] as i32;
                o.he6_c1 = e[k + 3] as i32;
            }
        }
        106 => {
            if n < 1 + 1 + 4 {
                return;
            }
            o.eht_op = true;
            if e[1] & 1 != 0 && n >= 1 + 1 + 4 + 3 {
                let c = (e[6] & 7) as usize;
                o.eht_width = [20, 40, 80, 160, 320].get(c).copied().unwrap_or(20);
                o.eht_c0 = e[7] as i32;
                o.eht_c1 = e[8] as i32;
            }
        }
        108 => o.eht = true,
        _ => {}
    }
}

/// Parses an element list; returns the number of elements read.
pub fn parse_elements(p: &[u8], o: &mut Elems) -> usize {
    let n = p.len();
    let mut cnt = 0;
    let mut i = 0;
    while i + 2 <= n {
        let id = p[i];
        let len = p[i + 1] as usize;
        if i + 2 + len > n {
            break;
        }
        let e = &p[i + 2..i + 2 + len];
        cnt += 1;
        match id {
            7 if len >= 3 => {
                o.country = e[..3]
                    .iter()
                    .map(|&c| {
                        if (0x20..0x7F).contains(&c) {
                            c as char
                        } else {
                            '?'
                        }
                    })
                    .collect();
            }
            32 if len >= 1 => o.power_constraint = e[0] as i32,
            45 if len >= 26 => {
                o.ht = true;
                let ci = le16(e);
                o.ht40 = ci >> 1 & 1 != 0;
                o.ht_sgi = ci >> 5 & 1 != 0 || ci >> 6 & 1 != 0;
                o.ht_streams = (0..4)
                    .filter(|&k| e[3 + k] != 0)
                    .map(|k| k as i32 + 1)
                    .max()
                    .unwrap_or(0);
            }
            61 if len >= 2 => {
                o.ht_op = true;
                o.ht_primary = e[0] as i32;
                o.ht_sec_offset = (e[1] & 3) as i32;
                o.ht_op_wide = e[1] >> 2 & 1 != 0;
            }
            191 if len >= 12 => {
                o.vht = true;
                let ci = le32(e);
                o.vht_width_set = (ci >> 2 & 3) as i32;
                o.vht_sgi80 = ci >> 5 & 1 != 0;
                o.vht_su_bfer = ci >> 11 & 1 != 0;
                o.vht_mu_bfer = ci >> 19 & 1 != 0;
                (o.vht_streams, o.vht_max_mcs) = mcs_map(le16(&e[4..]), false);
            }
            192 if len >= 3 => {
                o.vht_op = true;
                o.vht_op_width = e[0] as i32;
                o.vht_c0 = e[1] as i32;
                o.vht_c1 = e[2] as i32;
            }
            201 => parse_rnr(e, o),
            54 if len >= 3 => {
                o.mobility = true;
                o.mdid = le16(e) as i32;
            }
            48 => parse_rsn(e, o),
            255 => parse_ext(e, o),
            _ => {}
        }
        i += 2 + len;
    }
    cnt
}

fn rate_x10(nsd: i32, bits: f64, tsym: f64) -> i32 {
    (nsd as f64 * bits * 10.0 / tsym).round() as i32
}

fn nsd_ht_vht(w: i32) -> i32 {
    match w {
        160.. => 468,
        80.. => 234,
        40.. => 108,
        _ => 52,
    }
}

pub fn ht_rate_x10(w: i32, sgi: bool) -> i32 {
    rate_x10(
        if w >= 40 { 108 } else { 52 },
        5.0,
        if sgi { 3.6 } else { 4.0 },
    )
}

pub fn vht_rate_x10(w: i32, sgi: bool, mcs: i32) -> i32 {
    let b = if mcs >= 9 {
        8.0 * 5.0 / 6.0
    } else if mcs == 8 {
        6.0
    } else {
        5.0
    };
    rate_x10(nsd_ht_vht(w), b, if sgi { 3.6 } else { 4.0 })
}

pub fn he_rate_x10(w: i32, mcs: i32) -> i32 {
    let nsd = match w {
        160.. => 1960,
        80.. => 980,
        40.. => 468,
        _ => 234,
    };
    let b = if mcs >= 11 {
        10.0 * 5.0 / 6.0
    } else if mcs >= 9 {
        8.0 * 5.0 / 6.0
    } else {
        5.0
    };
    rate_x10(nsd, b, 13.6)
}

pub fn short_ssid(s: &str) -> u32 {
    crc32(s.as_bytes())
}

pub fn fmt_short_ssid(s: u32) -> String {
    format!("{s:08X}")
}

/// Primary, width, centre channel and the standard once all elements are in; band 0 / 1 / 2 or -1.
pub fn combine(e: &mut Elems, band: i32) {
    e.primary = if e.he6 && e.he6_primary != 0 {
        e.he6_primary
    } else if e.ht_op {
        e.ht_primary
    } else {
        0
    };
    let (mut w, mut c) = (20, 0);
    if e.ht_op && e.ht_op_wide && e.ht_sec_offset != 0 {
        w = 40;
    }
    if e.vht_op {
        match e.vht_op_width {
            1 => {
                w = if e.vht_c1 != 0 && (e.vht_c1 - e.vht_c0).abs() == 8 {
                    160
                } else {
                    80
                };
                c = e.vht_c0;
                if w == 160 {
                    c = if e.vht_c1 != 0 { e.vht_c1 } else { e.vht_c0 };
                }
            }
            2 => {
                w = 160;
                c = e.vht_c0;
            }
            3 => {
                w = 80;
                c = e.vht_c0;
            }
            _ => {}
        }
    }
    if e.he6 {
        w = e.he6_width;
        c = if w == 160 && e.he6_c1 != 0 {
            e.he6_c1
        } else {
            e.he6_c0
        };
    }
    if e.eht_op && e.eht_width != 0 {
        w = e.eht_width;
        c = if w >= 160 && e.eht_c1 != 0 {
            e.eht_c1
        } else {
            e.eht_c0
        };
    }
    e.width_mhz = w;
    e.centre_channel = c;
    let mut s: Vec<&str> = Vec::new();
    match band {
        1 => s.push("a"),
        0 => s.push("g"),
        _ => {}
    }
    if e.ht {
        s.push("n");
    }
    if e.vht && band != 0 {
        s.push("ac");
    }
    if e.he {
        s.push("ax");
    }
    if e.eht {
        s.push("be");
    }
    e.standard = s.join("/");
}

/// Plain words: "Wi-Fi 6 (HE) 2x2, up to 80 MHz wide, up to 1201 Mbit/s, TWT, BSS color 5".
pub fn caps_text(e: &Elems) -> String {
    let (mut max_w, mut ss, mut mbps10) = (20, 0, 0);
    let mut generation = "";
    if e.eht {
        generation = "Wi-Fi 7 (EHT)";
        max_w = max_w.max(e.width_mhz);
    } else if e.he {
        generation = "Wi-Fi 6 (HE)";
        let wb = e.he_width_bits;
        max_w = if wb & 0xC != 0 {
            160
        } else if wb & 2 != 0 {
            80
        } else if wb & 1 != 0 {
            40
        } else {
            20
        };
        ss = e.he_streams;
        mbps10 = ss * he_rate_x10(max_w, e.he_max_mcs);
    } else if e.vht {
        generation = "Wi-Fi 5 (VHT)";
        max_w = if e.vht_width_set != 0 { 160 } else { 80 };
        ss = e.vht_streams;
        mbps10 = ss * vht_rate_x10(max_w, true, e.vht_max_mcs);
    } else if e.ht {
        generation = "Wi-Fi 4 (HT)";
        max_w = if e.ht40 { 40 } else { 20 };
        ss = e.ht_streams;
        mbps10 = ss * ht_rate_x10(max_w, e.ht_sgi);
    }
    let mut s = generation.to_string();
    if ss != 0 {
        s += &format!(" {ss}x{ss}");
    }
    if !generation.is_empty() {
        s += &format!(", up to {max_w} MHz wide");
    }
    if mbps10 != 0 {
        s += &format!(", up to {} Mbit/s", mbps10 / 10);
    }
    if e.he && (e.he_twt_req || e.he_twt_resp) {
        s += ", TWT";
    }
    if e.bss_color >= 0 {
        s += &format!(
            ", BSS color {}{}",
            e.bss_color,
            if e.bss_color_disabled {
                " (disabled)"
            } else {
                ""
            }
        );
    }
    s
}

/// A FILS Discovery frame body (9.6.7.36).
#[derive(Clone, Debug, Default)]
pub struct FilsInfo {
    pub ssid: String,
    pub short_ssid: u32,
    pub interval: i32,
    pub tsf: u64,
    pub control: u16,
}

/// body: after the 24-byte MAC header (category first).
pub fn parse_fils(p: &[u8]) -> Option<FilsInfo> {
    let n = p.len();
    if n < 14 || p[0] != 4 || p[1] != 34 {
        return None;
    }
    let mut f = FilsInfo {
        control: le16(&p[2..]) as u16,
        ..Default::default()
    };
    f.tsf = u64::from_le_bytes(p[4..12].try_into().ok()?);
    f.interval = le16(&p[12..]) as i32;
    let i = 14;
    let ssid_len = (f.control & 0x1F) as usize + 1;
    if f.control >> 6 & 1 != 0 {
        if n < i + 4 {
            return None;
        }
        f.short_ssid = le32(&p[i..]);
    } else {
        if n < i + ssid_len {
            return None;
        }
        f.ssid = p[i..i + ssid_len]
            .iter()
            .map(|&c| {
                if (0x20..0x7F).contains(&c) {
                    c as char
                } else {
                    '.'
                }
            })
            .collect();
        f.short_ssid = short_ssid(&f.ssid);
    }
    Some(f)
}
