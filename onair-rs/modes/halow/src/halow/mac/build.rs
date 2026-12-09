// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-Fi HaLow MAC frames and channel plans: the S1G beacon, management beacon, probe request / response and data frames, the FCS,
// the information elements a monitor lists (SSID, RSN security for information only, S1G Operation and Capabilities, TIM, Country,
// power constraint, rates, RAW, TWT, vendor specific) and the regional S1G channel plans with operating classes.
// Port of core/src/halow/halow_mac.cpp and halow_chan.cpp (element layouts and class numbers marked unverified there).

use super::*;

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

pub(super) fn add_ie(v: &mut Vec<u8>, id: u8, body: &[u8]) {
    v.push(id);
    v.push(body.len() as u8);
    v.extend_from_slice(body);
}

pub(super) fn width_code(mhz: u32) -> u8 {
    match mhz {
        16.. => 15,
        8.. => 7,
        4.. => 3,
        2.. => 1,
        _ => 0,
    }
}

pub(super) fn add_body_ies(v: &mut Vec<u8>, b: &BssSpec, with_ssid: bool, with_compat: bool) {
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

pub(super) fn beacon_flags(b: &BssSpec) -> u8 {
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

pub(super) fn mgmt_body(b: &BssSpec, subtype: u8, da: Option<&[u8; 6]>) -> Vec<u8> {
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
