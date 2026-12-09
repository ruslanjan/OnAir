// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wi-Fi HaLow MAC frames and channel plans: the S1G beacon, management beacon, probe request / response and data frames, the FCS,
//! the information elements a monitor lists (SSID, RSN security for information only, S1G Operation and Capabilities, TIM, Country,
//! power constraint, rates, RAW, TWT, vendor specific) and the regional S1G channel plans with operating classes.
//! Port of core/src/halow/halow_mac.cpp and halow_chan.cpp (element layouts and class numbers marked unverified there).

mod build;
mod regions;

pub use build::*;
pub use regions::*;

pub const OPEN: u8 = 0;
pub const WPA2_PSK: u8 = 1;
pub const WPA3_SAE: u8 = 2;
pub const OWE: u8 = 3;
pub const WPA2_ENT: u8 = 4;
pub const RSN_OTHER: u8 = 5;
pub const SECURED: u8 = 6;

pub fn security_name(s: u8) -> &'static str {
    [
        "Open",
        "WPA2-PSK",
        "WPA3-SAE",
        "OWE",
        "WPA2-Enterprise",
        "RSN",
        "Secured",
    ]
    .get(s as usize)
    .copied()
    .unwrap_or("?")
}

/// IEEE 802.3 / 802.11 CRC-32.
pub fn crc32(p: &[u8]) -> u32 {
    let mut c = 0xFFFF_FFFFu32;
    for &b in p {
        c ^= u32::from(b);
        for _ in 0..8 {
            c = if c & 1 != 0 {
                c >> 1 ^ 0xEDB8_8320
            } else {
                c >> 1
            };
        }
    }
    !c
}

pub fn append_fcs(f: &mut Vec<u8>) {
    let c = crc32(f);
    f.extend_from_slice(&c.to_le_bytes());
}

/// `p` includes the 4 byte FCS.
pub fn fcs_ok(p: &[u8]) -> bool {
    let n = p.len();
    n >= 6 && crc32(&p[..n - 4]).to_le_bytes() == p[n - 4..]
}

pub fn mac_text(a: &[u8; 6]) -> String {
    a.iter()
        .map(|b| format!("{b:02X}"))
        .collect::<Vec<_>>()
        .join(":")
}

/// A parsed frame.
#[derive(Clone, Debug, Default)]
pub struct Frame {
    pub ftype: u8,
    pub subtype: u8,
    pub s1g_beacon: bool,
    pub probe_resp: bool,
    pub mgmt_beacon: bool,
    pub probe_req: bool,
    pub short_beacon: bool,
    pub bssid: [u8; 6],
    pub sa: [u8; 6],
    pub da: [u8; 6],
    pub has_addrs: bool,
    pub ssid: Option<String>,
    pub comp_ssid: Option<u32>,
    pub bw_ind: Option<u8>,
    pub sec_bit: bool,
    pub security: u8,
    pub has_rsn: bool,
    pub has_op: bool,
    pub op_class: u8,
    pub primary: u8,
    pub ccf: u8,
    pub op_width_mhz: u32,
    pub primary_width_mhz: u32,
    pub basic_mcs_one_ss: Option<u8>,
    pub long_preamble: Option<bool>,
    pub interval_tu: u16,
    pub timestamp: u32,
    pub country: Option<String>,
    pub dtim_period: Option<u8>,
    pub has_raw: bool,
    pub has_twt: bool,
    pub tx_power_dbm: Option<u8>,
    pub rates_mbps: Vec<f32>,
    pub vendor_ies: Vec<String>,
    pub protected: bool,
    pub qos: bool,
    pub summary: String,
}

fn text(b: &[u8]) -> String {
    b.iter()
        .map(|&c| {
            if (0x20..0x7F).contains(&c) {
                c as char
            } else {
                '.'
            }
        })
        .collect()
}

fn parse_ies(p: &[u8], f: &mut Frame) {
    let mut i = 0;
    let mut akm_best = OPEN;
    while i + 2 <= p.len() {
        let (id, len) = (p[i], p[i + 1] as usize);
        if i + 2 + len > p.len() {
            break;
        }
        let b = &p[i + 2..i + 2 + len];
        match id {
            0 => f.ssid = Some(text(b)),
            1 | 50 => f.rates_mbps.extend(
                b.iter()
                    .filter(|&&r| r & 0x7F != 0)
                    .map(|&r| (r & 0x7F) as f32 * 0.5),
            ),
            5 if len >= 3 => f.dtim_period = Some(b[1]),
            7 if len >= 2 => f.country = Some(text(&b[..2])),
            32 if len >= 1 => f.tx_power_dbm = Some(b[0]),
            221 if len >= 3 => {
                let o = format!("{:02X}:{:02X}:{:02X}", b[0], b[1], b[2]);
                if !f.vendor_ies.contains(&o) && f.vendor_ies.len() < 8 {
                    f.vendor_ies.push(o);
                }
            }
            180 => f.has_raw = true,
            216 => f.has_twt = true,
            217 if len >= 1 => f.long_preamble = Some(b[0] & 1 != 0),
            213 if len >= 4 => f.interval_tu = u16::from(b[2]) | u16::from(b[3]) << 8,
            232 if len >= 4 => {
                f.has_op = true;
                let code = b[0] >> 1 & 0xF;
                f.op_width_mhz = match code {
                    15.. => 16,
                    7.. => 8,
                    3.. => 4,
                    1.. => 2,
                    _ => 1,
                };
                f.primary_width_mhz = if b[0] & 1 != 0 { 1 } else { 2 };
                (f.op_class, f.primary, f.ccf) = (b[1], b[2], b[3]);
                if len >= 5 {
                    f.basic_mcs_one_ss = Some(b[4] & 3);
                }
            }
            48 if len >= 8 => {
                f.has_rsn = true;
                let u16_at = |at: usize| {
                    if at + 2 <= len {
                        usize::from(b[at]) | usize::from(b[at + 1]) << 8
                    } else {
                        0
                    }
                };
                let mut o = 6;
                let pc = u16_at(o);
                o += 2 + 4 * pc;
                let ac = u16_at(o);
                o += 2;
                let mut best = RSN_OTHER;
                const RANK: [u8; 7] = [0, 3, 5, 2, 4, 1, 0];
                for _ in 0..ac {
                    if o + 4 > len {
                        break;
                    }
                    if b[o..o + 3] == [0x00, 0x0F, 0xAC] {
                        let k = match b[o + 3] {
                            8 | 9 | 24 => WPA3_SAE,
                            18 => OWE,
                            2 | 4 | 6 => WPA2_PSK,
                            1 | 3 | 5 | 11 | 12 => WPA2_ENT,
                            _ => RSN_OTHER,
                        };
                        if best == RSN_OTHER || RANK[k as usize] > RANK[best as usize] {
                            best = k;
                        }
                    }
                    o += 4;
                }
                akm_best = best;
            }
            _ => {}
        }
        i += 2 + len;
    }
    f.security = if f.has_rsn {
        akm_best
    } else if f.sec_bit {
        SECURED
    } else {
        OPEN
    };
}

fn six(p: &[u8]) -> [u8; 6] {
    let mut a = [0u8; 6];
    a.copy_from_slice(&p[..6]);
    a
}

fn ssid_text(s: &Option<String>) -> String {
    match s {
        Some(s) if s.is_empty() => "(hidden)".into(),
        Some(s) => s.clone(),
        None => String::new(),
    }
}

/// Reads a frame without its FCS; None when too short.
pub fn parse_frame(p: &[u8]) -> Option<Frame> {
    if p.len() < 2 {
        return None;
    }
    let n = p.len();
    let mut f = Frame {
        ftype: p[0] >> 2 & 3,
        subtype: p[0] >> 4,
        ..Frame::default()
    };
    if f.ftype == 3 && f.subtype == 1 {
        if n < 15 {
            return None;
        }
        f.s1g_beacon = true;
        f.sec_bit = p[1] >> 6 & 1 != 0;
        f.bw_ind = Some(p[1] >> 3 & 7);
        f.bssid = six(&p[4..]);
        f.sa = f.bssid;
        f.has_addrs = true;
        f.timestamp = u32::from_le_bytes([p[10], p[11], p[12], p[13]]);
        let mut o = 15;
        if p[1] & 1 != 0 {
            o += 3;
        }
        if p[1] & 2 != 0 {
            if o + 4 > n {
                return None;
            }
            f.comp_ssid = Some(u32::from_le_bytes([p[o], p[o + 1], p[o + 2], p[o + 3]]));
            o += 4;
        }
        if p[1] & 4 != 0 {
            o += 1;
        }
        if o > n {
            return None;
        }
        f.short_beacon = o == n;
        parse_ies(&p[o..], &mut f);
        f.summary = if f.short_beacon {
            "S1G short beacon".into()
        } else if f.ssid.is_some() {
            format!("S1G beacon {}", ssid_text(&f.ssid))
        } else {
            "S1G beacon".into()
        };
        return Some(f);
    }
    if f.ftype == 0 && (f.subtype == 5 || f.subtype == 8) {
        if n < 36 {
            return None;
        }
        f.probe_resp = f.subtype == 5;
        f.mgmt_beacon = f.subtype == 8;
        f.da = six(&p[4..]);
        f.sa = six(&p[10..]);
        f.bssid = six(&p[16..]);
        f.has_addrs = true;
        f.timestamp = u32::from_le_bytes([p[24], p[25], p[26], p[27]]);
        f.interval_tu = u16::from_le_bytes([p[32], p[33]]);
        f.sec_bit = u16::from_le_bytes([p[34], p[35]]) & 0x10 != 0;
        parse_ies(&p[36..], &mut f);
        f.summary = if f.probe_resp {
            "probe response"
        } else {
            "beacon"
        }
        .into();
        if f.ssid.is_some() {
            f.summary = format!("{} {}", f.summary, ssid_text(&f.ssid));
        }
        return Some(f);
    }
    const MG: [&str; 16] = [
        "assoc req",
        "assoc resp",
        "reassoc req",
        "reassoc resp",
        "probe req",
        "probe resp",
        "timing adv",
        "",
        "beacon",
        "ATIM",
        "disassoc",
        "auth",
        "deauth",
        "action",
        "action no-ack",
        "",
    ];
    f.summary = match f.ftype {
        0 => {
            if n >= 24 {
                f.da = six(&p[4..]);
                f.sa = six(&p[10..]);
                f.bssid = six(&p[16..]);
                f.has_addrs = true;
            }
            let name = MG[f.subtype as usize];
            let mut s = if name.is_empty() {
                "management".to_string()
            } else {
                name.to_string()
            };
            if f.subtype == 4 && n >= 24 {
                f.probe_req = true;
                parse_ies(&p[24..], &mut f);
                if let Some(x) = &f.ssid {
                    s = format!("probe req {}", if x.is_empty() { "(any)" } else { x });
                }
            } else if (f.subtype == 10 || f.subtype == 12) && n >= 26 {
                s = format!("{name}, reason {}", u16::from_le_bytes([p[24], p[25]]));
            }
            s
        }
        1 => [
            "control 0",
            "control 1",
            "control 2",
            "control 3",
            "control 4",
            "control 5",
            "control 6",
            "control wrapper",
            "block ack req",
            "block ack",
            "PS-Poll",
            "RTS",
            "CTS",
            "ACK",
            "CF-End",
            "CF-End+Ack",
        ][f.subtype as usize]
            .to_string(),
        2 => {
            let to_ds = p[1] & 1 != 0;
            let from_ds = p[1] & 2 != 0;
            f.protected = p[1] & 0x40 != 0;
            f.qos = f.subtype & 8 != 0;
            if n >= 22 {
                let (a1, a2, a3) = (six(&p[4..]), six(&p[10..]), six(&p[16..]));
                match (to_ds, from_ds) {
                    (false, false) => (f.da, f.sa, f.bssid) = (a1, a2, a3),
                    (true, false) => (f.bssid, f.sa, f.da) = (a1, a2, a3),
                    (false, true) => (f.da, f.bssid, f.sa) = (a1, a2, a3),
                    (true, true) => (f.bssid, f.da) = (a1, a3),
                }
                f.has_addrs = true;
            }
            format!(
                "{}{}{}",
                if f.qos { "QoS data" } else { "data" },
                if f.protected { " (protected)" } else { "" },
                if f.subtype & 4 != 0 { " null" } else { "" }
            )
        }
        _ => format!("S1G extension {}", f.subtype),
    };
    Some(f)
}

#[cfg(test)]
mod tests;
