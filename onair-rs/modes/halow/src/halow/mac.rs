// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wi-Fi HaLow MAC frames and channel plans: the S1G beacon, management beacon, probe request / response and data frames, the FCS,
//! the information elements a monitor lists (SSID, RSN security for information only, S1G Operation and Capabilities, TIM, Country,
//! power constraint, rates, RAW, TWT, vendor specific) and the regional S1G channel plans with operating classes.
//! Port of core/src/halow/halow_mac.cpp and halow_chan.cpp (element layouts and class numbers marked unverified there).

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

/// A network for the test signal.
#[derive(Clone, Debug)]
pub struct BssSpec {
    pub bssid: [u8; 6],
    pub ssid: String,
    pub full_ssid: bool,
    pub compressed_ssid: bool,
    pub bw_ind: u8,
    pub security: u8,
    pub op_class: u8,
    pub primary: u8,
    pub ccf: u8,
    pub op_width_mhz: u32,
    pub primary_width_mhz: u32,
    pub interval_tu: u16,
    pub timestamp: u32,
    pub change_seq: u8,
    pub ano: bool,
    pub country: String,
    pub tim: bool,
    pub dtim_period: u8,
    pub raw: bool,
    pub twt: bool,
    pub tx_power_dbm: Option<u8>,
    pub long_preamble: bool,
    pub max_mcs_one_ss: u8,
    pub vendor_oui: [u8; 3],
    pub rates: bool,
}

impl Default for BssSpec {
    fn default() -> Self {
        BssSpec {
            bssid: [0; 6],
            ssid: String::new(),
            full_ssid: true,
            compressed_ssid: true,
            bw_ind: 0,
            security: WPA2_PSK,
            op_class: 6,
            primary: 1,
            ccf: 1,
            op_width_mhz: 1,
            primary_width_mhz: 1,
            interval_tu: 100,
            timestamp: 0,
            change_seq: 0,
            ano: false,
            country: String::new(),
            tim: false,
            dtim_period: 1,
            raw: false,
            twt: false,
            tx_power_dbm: None,
            long_preamble: true,
            max_mcs_one_ss: 2,
            vendor_oui: [0; 3],
            rates: false,
        }
    }
}

fn add_ie(v: &mut Vec<u8>, id: u8, body: &[u8]) {
    v.push(id);
    v.push(body.len() as u8);
    v.extend_from_slice(body);
}

fn width_code(mhz: u32) -> u8 {
    match mhz {
        16.. => 15,
        8.. => 7,
        4.. => 3,
        2.. => 1,
        _ => 0,
    }
}

fn add_body_ies(v: &mut Vec<u8>, b: &BssSpec, with_ssid: bool, with_compat: bool) {
    if with_ssid {
        add_ie(v, 0, b.ssid.as_bytes());
    }
    if b.rates {
        add_ie(v, 1, &[0x8C, 0x12, 0x98, 0x24, 0xB0, 0x48, 0x60, 0x6C]);
    }
    if with_compat {
        let mut c = vec![1, 0];
        c.extend_from_slice(&b.interval_tu.to_le_bytes());
        c.extend_from_slice(&[0; 4]);
        add_ie(v, 213, &c);
    }
    if b.tim {
        add_ie(v, 5, &[0, b.dtim_period, 0, 0]);
    }
    if !b.country.is_empty() {
        let mut c: Vec<u8> = b.country.bytes().take(2).collect();
        c.resize(2, b' ');
        c.extend_from_slice(&[b' ', 1, 26, 30]);
        add_ie(v, 7, &c);
    }
    if let Some(p) = b.tx_power_dbm {
        add_ie(v, 32, &[p]);
    }
    if b.security != OPEN && b.security != SECURED {
        let akm = match b.security {
            WPA3_SAE => 8,
            OWE => 18,
            WPA2_ENT => 1,
            _ => 2,
        };
        let r = [
            1, 0, 0x00, 0x0F, 0xAC, 0x04, 1, 0, 0x00, 0x0F, 0xAC, 0x04, 1, 0, 0x00, 0x0F, 0xAC,
            akm, 0xC0, 0x00,
        ];
        add_ie(v, 48, &r);
    }
    if b.vendor_oui != [0; 3] {
        add_ie(
            v,
            221,
            &[b.vendor_oui[0], b.vendor_oui[1], b.vendor_oui[2], 1, 0],
        );
    }
    if b.raw {
        add_ie(v, 180, &[1, 0, 0, 0, 0x10, 0]);
    }
    if b.twt {
        add_ie(v, 216, &[0; 10]);
    }
    let mut cap = [0u8; 15];
    cap[0] = 0x2A | u8::from(b.long_preamble);
    add_ie(v, 217, &cap);
    let mut op = vec![
        width_code(b.op_width_mhz) << 1 | u8::from(b.primary_width_mhz == 1 || b.op_width_mhz == 1),
        b.op_class,
        b.primary,
        b.ccf,
    ];
    op.extend_from_slice(&(0xFFFCu16 | u16::from(b.max_mcs_one_ss & 3)).to_le_bytes());
    add_ie(v, 232, &op);
}

fn beacon_flags(b: &BssSpec) -> u8 {
    (if b.compressed_ssid { 2 } else { 0 })
        | (if b.ano { 4 } else { 0 })
        | (b.bw_ind & 7) << 3
        | (if b.security != OPEN { 0x40 } else { 0 })
}

/// S1G beacon (extension frame, subtype 1), FCS appended.
pub fn make_s1g_beacon(b: &BssSpec) -> Vec<u8> {
    let mut f = vec![0x1C, beacon_flags(b), 0, 0];
    f.extend_from_slice(&b.bssid);
    f.extend_from_slice(&b.timestamp.to_le_bytes());
    f.push(b.change_seq);
    if b.compressed_ssid {
        f.extend_from_slice(&crc32(b.ssid.as_bytes()).to_le_bytes());
    }
    if b.ano {
        f.push(0);
    }
    add_body_ies(&mut f, b, b.full_ssid, true);
    append_fcs(&mut f);
    f
}

fn mgmt_body(b: &BssSpec, subtype: u8, da: Option<&[u8; 6]>) -> Vec<u8> {
    let mut f = vec![subtype << 4, 0, 0, 0];
    f.extend_from_slice(da.unwrap_or(&[0xFF; 6]));
    f.extend_from_slice(&b.bssid);
    f.extend_from_slice(&b.bssid);
    f.extend_from_slice(&[0, 0]);
    f.extend_from_slice(&b.timestamp.to_le_bytes());
    f.extend_from_slice(&[0; 4]);
    f.extend_from_slice(&b.interval_tu.to_le_bytes());
    f.extend_from_slice(&(if b.security != OPEN { 0x11u16 } else { 1 }).to_le_bytes());
    add_body_ies(&mut f, b, true, false);
    append_fcs(&mut f);
    f
}

pub fn make_mgmt_beacon(b: &BssSpec) -> Vec<u8> {
    mgmt_body(b, 8, None)
}
pub fn make_probe_response(b: &BssSpec, client: &[u8; 6]) -> Vec<u8> {
    mgmt_body(b, 5, Some(client))
}

pub fn make_data_frame(bssid: &[u8; 6], sta: &[u8; 6], payload: usize) -> Vec<u8> {
    let mut f = vec![0x08, 0x01, 0, 0];
    f.extend_from_slice(bssid);
    f.extend_from_slice(sta);
    f.extend_from_slice(bssid);
    f.extend_from_slice(&[0, 0]);
    f.extend((0..payload).map(|i| (i * 29 + 11) as u8));
    append_fcs(&mut f);
    f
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

// ---------------------------------------------------------------- channel plans

pub struct RegionInfo {
    pub code: &'static str,
    pub name: &'static str,
    pub start_mhz: f64,
    pub bands: &'static [(f64, f64)],
    pub widths: &'static [u32],
}

pub const REGIONS: &[RegionInfo] = &[
    RegionInfo {
        code: "US",
        name: "United States / Canada",
        start_mhz: 902.0,
        bands: &[(902.0, 928.0)],
        widths: &[1, 2, 4, 8, 16],
    },
    RegionInfo {
        code: "EU",
        name: "Europe (ETSI)",
        start_mhz: 863.0,
        bands: &[(863.0, 868.0)],
        widths: &[1, 2],
    },
    RegionInfo {
        code: "JP",
        name: "Japan",
        start_mhz: 916.5,
        bands: &[(916.5, 927.5)],
        widths: &[1, 2, 4],
    },
    RegionInfo {
        code: "KR",
        name: "South Korea",
        start_mhz: 917.5,
        bands: &[(917.5, 923.5)],
        widths: &[1, 2, 4],
    },
    RegionInfo {
        code: "SG",
        name: "Singapore",
        start_mhz: 863.0,
        bands: &[(866.0, 869.0), (920.0, 925.0)],
        widths: &[1, 2, 4],
    },
    RegionInfo {
        code: "AU",
        name: "Australia",
        start_mhz: 902.0,
        bands: &[(915.0, 928.0)],
        widths: &[1, 2, 4, 8],
    },
    RegionInfo {
        code: "NZ",
        name: "New Zealand",
        start_mhz: 902.0,
        bands: &[(915.0, 928.0)],
        widths: &[1, 2, 4, 8],
    },
    RegionInfo {
        code: "CN",
        name: "China",
        start_mhz: 755.0,
        bands: &[(755.0, 779.0), (779.0, 787.0)],
        widths: &[1, 2, 4],
    },
    RegionInfo {
        code: "IN",
        name: "India",
        start_mhz: 863.0,
        bands: &[(865.0, 867.0)],
        widths: &[1, 2],
    },
    RegionInfo {
        code: "TW",
        name: "Taiwan",
        start_mhz: 902.0,
        bands: &[(920.0, 928.0)],
        widths: &[1, 2, 4, 8],
    },
];

/// Operating class per region and width (unverified beyond US 1 - 5 and EU 6 - 7, as in the C++).
pub fn operating_class(region: usize, width_mhz: u32) -> u8 {
    const CLS: [[u8; 5]; 10] = [
        [1, 2, 3, 4, 5],
        [6, 7, 0, 0, 0],
        [8, 9, 10, 0, 0],
        [11, 12, 13, 0, 0],
        [14, 15, 16, 0, 0],
        [17, 18, 19, 20, 0],
        [17, 18, 19, 20, 0],
        [21, 22, 23, 0, 0],
        [24, 25, 0, 0, 0],
        [26, 27, 28, 29, 0],
    ];
    let wi = match width_mhz {
        1 => 0,
        2 => 1,
        4 => 2,
        8 => 3,
        16 => 4,
        _ => return 0,
    };
    CLS.get(region).map(|r| r[wi]).unwrap_or(0)
}

fn class_start(c: u8) -> f64 {
    match c {
        1..=5 => 902.0,
        6 | 7 => 863.0,
        8..=10 => 916.5,
        11..=13 => 917.5,
        14..=16 => 863.0,
        17..=20 => 902.0,
        21..=23 => 755.0,
        24 | 25 => 863.0,
        26..=29 => 902.0,
        _ => 0.0,
    }
}

/// Centre frequency of an S1G channel from its operating class and number; None when the class is unknown.
pub fn chan_mhz(op_class: u8, ccf: u8) -> Option<f64> {
    let s = class_start(op_class);
    (ccf > 0 && s > 0.0).then(|| s + 0.5 * f64::from(ccf))
}

/// The channels (number, centre MHz) of one width in a region.
pub fn region_channels(region: usize, width_mhz: u32) -> Vec<(u32, f64)> {
    let Some(r) = REGIONS.get(region) else {
        return Vec::new();
    };
    if !r.widths.contains(&width_mhz) {
        return Vec::new();
    }
    let wm = f64::from(width_mhz);
    let mut v = Vec::new();
    for &(lo, hi) in r.bands {
        let origin = if r.start_mhz == 902.0 && width_mhz >= 4 {
            904.0
        } else {
            lo
        };
        let mut c = origin + wm / 2.0 + ((lo - origin) / wm - 1e-9).ceil() * wm;
        while c + wm / 2.0 <= hi + 1e-6 {
            let ccf = ((c - r.start_mhz) * 2.0).round() as i64;
            if ccf > 0 && ccf < 256 {
                v.push((ccf as u32, r.start_mhz + 0.5 * ccf as f64));
            }
            c += wm;
        }
    }
    v
}

/// The first region whose band holds the frequency.
pub fn region_of(mhz: f64) -> Option<usize> {
    REGIONS.iter().position(|r| {
        r.bands
            .iter()
            .any(|&(lo, hi)| mhz >= lo - 1e-6 && mhz <= hi + 1e-6)
    })
}

/// The nearest channel of that width within 1 MHz.
pub fn nearest_channel(region: usize, mhz: f64, width_mhz: u32) -> Option<(u32, f64)> {
    region_channels(region, width_mhz)
        .into_iter()
        .filter(|c| (c.1 - mhz).abs() < 1.0)
        .min_by(|a, b| (a.1 - mhz).abs().total_cmp(&(b.1 - mhz).abs()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frames_and_plans() {
        let b = BssSpec {
            bssid: [0x24, 0x0A, 0xC4, 0x12, 0x34, 0x56],
            ssid: "HaLow-Home".into(),
            security: WPA3_SAE,
            op_class: 6,
            primary: 3,
            ccf: 3,
            country: "DE".into(),
            tim: true,
            dtim_period: 3,
            vendor_oui: [0x0C, 0xBF, 0x74],
            ..BssSpec::default()
        };
        let f = make_s1g_beacon(&b);
        assert!(fcs_ok(&f));
        let p = parse_frame(&f[..f.len() - 4]).unwrap();
        assert!(p.s1g_beacon);
        assert_eq!(p.ssid.as_deref(), Some("HaLow-Home"));
        assert_eq!(p.comp_ssid, Some(crc32(b"HaLow-Home")));
        assert_eq!(p.security, WPA3_SAE);
        assert_eq!(chan_mhz(p.op_class, p.ccf), Some(864.5));
        assert_eq!(p.country.as_deref(), Some("DE"));
        assert_eq!(p.dtim_period, Some(3));
        assert_eq!(p.vendor_ies, ["0C:BF:74"]);
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        let us4: Vec<u32> = region_channels(0, 4).iter().map(|c| c.0).collect();
        assert_eq!(us4, [8, 16, 24, 32, 40, 48]);
        assert_eq!(region_of(864.0), Some(1));
        assert_eq!(nearest_channel(1, 863.6, 1).map(|c| c.0), Some(1));
        for n in 0..40 {
            let _ = parse_frame(&f[..n]);
        }
    }
}
