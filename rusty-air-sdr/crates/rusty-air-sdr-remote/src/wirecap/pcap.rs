// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn le16(o: &mut Vec<u8>, v: u32) {
    o.extend_from_slice(&(v as u16).to_le_bytes());
}

fn le32(o: &mut Vec<u8>, v: u32) {
    o.extend_from_slice(&v.to_le_bytes());
}

fn be16(o: &mut Vec<u8>, v: u32) {
    o.extend_from_slice(&(v as u16).to_be_bytes());
}

fn pad4(o: &mut Vec<u8>) {
    while !o.len().is_multiple_of(4) {
        o.push(0);
    }
}

fn option(o: &mut Vec<u8>, code: u16, v: &str) {
    le16(o, u32::from(code));
    le16(o, v.len() as u32);
    o.extend_from_slice(v.as_bytes());
    pad4(o);
}

fn block(kind: u32, mut body: Vec<u8>) -> Vec<u8> {
    pad4(&mut body);
    let total = body.len() as u32 + 12;
    let mut o = Vec::with_capacity(total as usize);
    le32(&mut o, kind);
    le32(&mut o, total);
    o.extend_from_slice(&body);
    le32(&mut o, total);
    o
}

/// The classic pcap file header (microseconds).
pub fn pcap_file_header(linktype: u32, snaplen: u32) -> Vec<u8> {
    let mut o = Vec::with_capacity(24);
    le32(&mut o, 0xA1B2_C3D4);
    le16(&mut o, 2);
    le16(&mut o, 4);
    le32(&mut o, 0);
    le32(&mut o, 0);
    le32(&mut o, snaplen);
    le32(&mut o, linktype);
    o
}

/// One classic pcap record; `t` in microseconds since 1970.
pub fn pcap_record(o: &mut Vec<u8>, t: i64, p: &[u8]) {
    le32(o, (t / 1_000_000) as u32);
    le32(o, (t % 1_000_000) as u32);
    le32(o, p.len() as u32);
    le32(o, p.len() as u32);
    o.extend_from_slice(p);
}

/// The pcapng section header block.
pub fn pcapng_section_header(application: &str) -> Vec<u8> {
    let mut b = Vec::new();
    le32(&mut b, 0x1A2B_3C4D);
    le16(&mut b, 1);
    le16(&mut b, 0);
    le32(&mut b, 0xFFFF_FFFF);
    le32(&mut b, 0xFFFF_FFFF);
    option(&mut b, 4, application);
    le32(&mut b, 0);
    block(0x0A0D_0D0A, b)
}

/// A pcapng interface description block (microsecond time stamps).
pub fn pcapng_interface(linktype: u32, name: &str, description: &str, snaplen: u32) -> Vec<u8> {
    let mut b = Vec::new();
    le16(&mut b, linktype);
    le16(&mut b, 0);
    le32(&mut b, snaplen);
    option(&mut b, 2, name);
    option(&mut b, 3, description);
    le32(&mut b, 0);
    block(1, b)
}

/// A pcapng enhanced packet block; `t` in microseconds since 1970.
pub fn pcapng_packet(iface: u32, t: i64, p: &[u8]) -> Vec<u8> {
    let mut b = Vec::with_capacity(p.len() + 24);
    le32(&mut b, iface);
    le32(&mut b, ((t as u64) >> 32) as u32);
    le32(&mut b, t as u32);
    le32(&mut b, p.len() as u32);
    le32(&mut b, p.len() as u32);
    b.extend_from_slice(p);
    block(6, b)
}

/// A payload in IPv4 + UDP (127.0.0.1 to 127.0.0.1; a placeholder header,
/// the packet never went over a network).
pub fn udp_in_ipv4(dst_port: u16, p: &[u8], src_port: u16) -> Vec<u8> {
    let total = 28 + p.len();
    let mut o = Vec::with_capacity(total);
    o.extend_from_slice(&[0x45, 0]);
    be16(&mut o, total.min(65535) as u32);
    be16(&mut o, 0);
    be16(&mut o, 0x4000);
    o.extend_from_slice(&[64, 17, 0, 0]);
    o.extend_from_slice(&[127, 0, 0, 1, 127, 0, 0, 1]);
    let mut s: u32 = (0..20)
        .step_by(2)
        .map(|i| u32::from(o[i]) << 8 | u32::from(o[i + 1]))
        .sum();
    while s >> 16 != 0 {
        s = (s & 0xFFFF) + (s >> 16);
    }
    let c = !(s as u16);
    o[10] = (c >> 8) as u8;
    o[11] = c as u8;
    be16(&mut o, u32::from(src_port));
    be16(&mut o, u32::from(dst_port));
    be16(&mut o, (p.len() + 8).min(65535) as u32);
    be16(&mut o, 0);
    o.extend_from_slice(p);
    o
}

/// GSMTAP version 2 header and payload.
#[allow(clippy::too_many_arguments)]
pub fn gsmtap(
    kind: u8,
    sub: u8,
    p: &[u8],
    arfcn: u16,
    timeslot: u8,
    fnum: u32,
    signal_dbm: i8,
    snr_db: i8,
) -> Vec<u8> {
    let mut o = vec![2, 4, kind, timeslot];
    be16(&mut o, u32::from(arfcn));
    o.extend_from_slice(&[signal_dbm as u8, snr_db as u8]);
    o.extend_from_slice(&fnum.to_be_bytes());
    o.extend_from_slice(&[sub, 0, 0, 0]);
    o.extend_from_slice(p);
    o
}

/// A radiotap header (flags, optional channel and dBm signal) and an 802.11 frame.
pub fn radiotap_80211(f: &[u8], freq_mhz: u32, dbm: f32) -> Vec<u8> {
    let has_freq = freq_mhz > 0;
    let has_dbm = dbm > -127.5 && dbm < 0.0;
    let mut present = 1u32 << 1;
    let mut body = vec![0u8];
    if has_freq {
        present |= 1 << 3;
        body.push(0);
        le16(&mut body, freq_mhz);
        le16(&mut body, if freq_mhz < 3000 { 0x0080 } else { 0x0100 });
    }
    if has_dbm {
        present |= 1 << 5;
        body.push(dbm.round() as i8 as u8);
    }
    let mut o = vec![0, 0];
    le16(&mut o, 8 + body.len() as u32);
    le32(&mut o, present);
    o.extend_from_slice(&body);
    o.extend_from_slice(f);
    o
}

/// The LoRaTap version 0 header and the PHY payload.
pub fn lora_tap(phy: &[u8], freq_hz: f64, bw_hz: f64, sf: i32, snr_db: f32, sync: u8) -> Vec<u8> {
    let mut o = vec![0, 0];
    be16(&mut o, 15);
    let f = if freq_hz > 0.0 && freq_hz < 4.3e9 {
        freq_hz.round() as u32
    } else {
        0
    };
    o.extend_from_slice(&f.to_be_bytes());
    o.push((bw_hz / 125_000.0).round().clamp(0.0, 255.0) as u8);
    o.push(sf.clamp(0, 255) as u8);
    o.extend_from_slice(&[255, 255, 255]);
    o.push((snr_db * 4.0).round().clamp(-128.0, 127.0) as i8 as u8);
    o.push(sync);
    o.extend_from_slice(phy);
    o
}

/// A Z-Wave MPDU under USER1: one byte for the rate (0: 9.6, 1: 40, 2: 100 kbit/s).
pub fn zwave_user(mpdu: &[u8], rate: i32) -> Vec<u8> {
    let mut o = vec![if (1..=3).contains(&rate) {
        (rate - 1) as u8
    } else {
        0
    }];
    o.extend_from_slice(mpdu);
    o
}

// ---------------------------------------------------------------- packets of decodes

/// The link type of a mode (a mode that is not listed uses USER2 when its
/// decodes carry raw bytes).
pub fn link_type(mode: &str) -> u32 {
    match mode {
        "ais" => LINK_RAW,
        "adsb" => LINK_USER0,
        "zwave" => LINK_USER1,
        "zigbee" | "thread" => LINK_154_FCS,
        "wisun" => LINK_154_NOFCS,
        "lorawan" => LINK_LORATAP,
        "aprs" => LINK_AX25,
        "wi_fi_networks" | "halow" => LINK_80211_RADIOTAP,
        _ => LINK_USER2,
    }
}

/// The packets of one decode, for its mode's link type.
pub fn packets_of(e: &Event) -> Vec<Vec<u8>> {
    let num = |k: &str| e.field(k).and_then(|v| v.trim().parse::<f64>().ok());
    match e.mode_id.as_str() {
        "ais" => e
            .fields
            .iter()
            .filter(|(k, v)| k == "nmea" && v.starts_with('!'))
            .map(|(_, v)| udp_in_ipv4(10110, format!("{v}\r\n").as_bytes(), 10110))
            .collect(),
        "adsb" => raw_bytes(e, RAW_KEYS)
            .filter(|b| b.len() == 7 || b.len() == 14)
            .into_iter()
            .collect(),
        "zwave" => raw_bytes(e, RAW_KEYS)
            .map(|b| zwave_user(&b, num("rate_index").map_or(0, |r| r as i32)))
            .into_iter()
            .collect(),
        "lorawan" => raw_bytes(e, RAW_KEYS)
            .map(|b| {
                lora_tap(
                    &b,
                    e.freq_hz,
                    num("bw_hz").unwrap_or(125_000.0),
                    num("sf").map_or(0, |v| v as i32),
                    num("snr_db").unwrap_or(0.0) as f32,
                    0x34,
                )
            })
            .into_iter()
            .collect(),
        "aprs" => aprs_of(e)
            .filter(|a| a.4)
            .and_then(|(f, t, p, i, _)| ax25_ui(&f, &t, &p, i.as_bytes()))
            .into_iter()
            .collect(),
        "wi_fi_networks" | "halow" => raw_bytes(e, RAW_KEYS)
            .map(|b| radiotap_80211(&b, (e.freq_hz / 1e6).round() as u32, 0.0))
            .into_iter()
            .collect(),
        _ => RAW_KEYS
            .iter()
            .filter_map(|k| e.field(k))
            .find_map(from_hex)
            .into_iter()
            .collect(),
    }
}
