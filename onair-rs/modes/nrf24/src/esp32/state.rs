// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! What the ESP32 radio heard: the lists made from the frames of the
//! device (port of the receive part of `core/src/esp32/esp32_radio.cpp`).
//! WiFi is observation only: networks, clients, signal and channel load.

use super::wire;
use crate::proto::{self, Frame as EsbFrame};
use std::collections::VecDeque;

pub const MAX_FRAMES: usize = 500;
pub const MAX_LIST: usize = 300;
pub const MAX_LOG: usize = 100;

#[derive(Debug, Clone, Default, PartialEq)]
pub struct DeviceInfo {
    pub connected: bool,
    pub proto_version: u8,
    pub fw_major: u8,
    pub fw_minor: u8,
    pub chip: u8,
    /// Bits: 1 nRF24, 2 BLE, 4 802.15.4, 8 WiFi, 16 CC1101.
    pub radios: u8,
    pub name: String,
}

impl DeviceInfo {
    pub fn chip_name(&self) -> &'static str {
        match self.chip {
            1 => "ESP32",
            2 => "ESP32-S3",
            3 => "ESP32-C3",
            4 => "ESP32-C6",
            5 => "ESP32-H2",
            6 => "ESP32-S2",
            255 => "simulator",
            _ => "unknown chip",
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct NrfFrame {
    /// Unix seconds.
    pub time: f64,
    pub rate_kbps: u32,
    pub address: String,
    pub pid: u8,
    pub no_ack: bool,
    pub crc_bits: u32,
    pub payload_hex: String,
    pub text: String,
    pub repeats: u32,
    /// false: a CRC-8 frame from the promiscuous sniffer, seen once.
    pub confirmed: bool,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct BleAdv {
    pub addr: String,
    pub rssi: i8,
    pub pdu_type: u8,
    pub channel: u8,
    pub data_hex: String,
    pub name: String,
    pub count: u64,
    pub last_seen: f64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct WifiAp {
    pub bssid: String,
    pub ssid: String,
    pub vendor: &'static str,
    pub channel: u8,
    pub rssi: i8,
    /// Wire code: 0 open .. 7 enterprise, 255 unknown.
    pub auth: u8,
    pub count: u64,
    pub last_seen: f64,
    pub clients: u32,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct WifiClient {
    pub mac: String,
    pub vendor: &'static str,
    /// Empty: probing only.
    pub bssid: String,
    pub rssi: i8,
    pub count: u64,
    pub last_seen: f64,
    /// SSIDs that it asked for (at most 8).
    pub probed: Vec<String>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Cc1101Packet {
    pub time: f64,
    pub freq_khz: u32,
    pub rssi: i8,
    pub lqi: u8,
    pub crc_ok: bool,
    pub raw: bool,
    /// Hex of the bytes, or the pulse widths (us) of a raw capture.
    pub hex: String,
    pub text: String,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Ieee154Frame {
    pub time: f64,
    pub rssi: i8,
    pub channel: u8,
    pub hex: String,
}

/// Everything heard; the window reads a copy.
#[derive(Debug, Clone, Default)]
pub struct State {
    pub info: DeviceInfo,
    /// Newest first.
    pub nrf: VecDeque<NrfFrame>,
    /// Promiscuous bursts that gave no frame.
    pub nrf_unexplained: u64,
    pub ble: Vec<BleAdv>,
    pub ieee: VecDeque<Ieee154Frame>,
    /// Strongest first.
    pub aps: Vec<WifiAp>,
    pub clients: Vec<WifiClient>,
    pub beacons: u64,
    pub probes: u64,
    pub deauths: u64,
    pub data_frames: u64,
    pub cc1101: VecDeque<Cc1101Packet>,
    pub dev_uptime_ms: u32,
    pub dev_frames: u32,
    pub dev_dropped: u32,
    pub host_bad: u32,
    /// The result of the last transmit: 0 sent, 1 no acknowledge, 2 error.
    pub tx_result: Option<u8>,
    pub log: VecDeque<String>,
}

pub fn mac_str(m: &[u8]) -> String {
    m.iter()
        .map(|b| format!("{b:02X}"))
        .collect::<Vec<_>>()
        .join(":")
}

pub fn auth_name(c: u8) -> &'static str {
    [
        "open",
        "WEP",
        "WPA",
        "WPA2",
        "WPA/WPA2",
        "WPA3",
        "WPA2/WPA3",
        "enterprise",
    ]
    .get(usize::from(c))
    .copied()
    .unwrap_or("?")
}

/// A few well-known IEEE OUI assignments (far from complete); "private
/// address" for a locally administered (randomised) address.
pub fn vendor_of(mac: &str) -> &'static str {
    if u8::from_str_radix(mac.get(..2).unwrap_or(""), 16).is_ok_and(|a| a & 2 != 0) {
        return "private address";
    }
    const T: [(&str, &str); 16] = [
        ("00:03:93", "Apple"),
        ("00:00:0C", "Cisco"),
        ("00:02:B3", "Intel"),
        ("00:00:F0", "Samsung"),
        ("00:09:5B", "Netgear"),
        ("00:05:5D", "D-Link"),
        ("00:06:25", "Linksys"),
        ("00:E0:FC", "Huawei"),
        ("24:0A:C4", "Espressif"),
        ("30:AE:A4", "Espressif"),
        ("B8:27:EB", "Raspberry Pi"),
        ("DC:A6:32", "Raspberry Pi"),
        ("14:CC:20", "TP-Link"),
        ("00:27:22", "Ubiquiti"),
        ("00:50:F2", "Microsoft"),
        ("00:06:5B", "Dell"),
    ];
    T.iter().find(|o| mac.starts_with(o.0)).map_or("", |o| o.1)
}

fn ble_name(d: &[u8]) -> String {
    let mut i = 0;
    while i + 1 < d.len() {
        let l = usize::from(d[i]);
        if l == 0 || i + 1 + l > d.len() {
            break;
        }
        if d[i + 1] == 8 || d[i + 1] == 9 {
            return proto::printable(&d[i + 2..i + 1 + l]);
        }
        i += 1 + l;
    }
    String::new()
}

fn u32le(p: &[u8]) -> u32 {
    u32::from_le_bytes([p[0], p[1], p[2], p[3]])
}

impl State {
    pub fn note(&mut self, t: String) {
        self.log.push_back(t);
        if self.log.len() > MAX_LOG {
            self.log.pop_front();
        }
    }

    /// One frame from the device (not a reply).
    pub fn on_frame(&mut self, kind: u8, p: &[u8], now: f64) {
        match kind {
            wire::RX_NRF24 => self.rx_nrf(p, now),
            wire::RX_BLE => self.rx_ble(p, now),
            wire::RX_IEEE802154 if p.len() >= 7 && p.len() >= 7 + usize::from(p[6]) => {
                self.ieee.push_front(Ieee154Frame {
                    time: now,
                    rssi: p[4] as i8,
                    channel: p[5],
                    hex: proto::hex(&p[7..7 + usize::from(p[6])]),
                });
                self.ieee.truncate(MAX_LIST);
            }
            wire::RX_WIFI => self.rx_wifi(p, now),
            wire::RX_CC1101 => self.rx_cc(p, now),
            wire::TX_DONE if p.len() >= 2 => self.tx_result = Some(p[1]),
            wire::LOG => self.note(proto::printable(&p[..p.len().min(200)])),
            wire::STATS if p.len() >= 12 => {
                (self.dev_uptime_ms, self.dev_frames, self.dev_dropped) =
                    (u32le(p), u32le(&p[4..]), u32le(&p[8..]))
            }
            _ => {}
        }
    }

    fn add_nrf(&mut self, f: &EsbFrame, rate_kbps: u32, confirmed: bool, now: f64) {
        let o = NrfFrame {
            time: now,
            rate_kbps,
            address: proto::hex(&f.address),
            pid: f.pid,
            no_ack: f.no_ack,
            crc_bits: f.crc_bits,
            payload_hex: proto::hex(&f.payload),
            text: proto::printable(&f.payload),
            repeats: 0,
            confirmed,
        };
        if let Some(top) = self.nrf.front_mut()
            && top.address == o.address
            && top.payload_hex == o.payload_hex
            && top.pid == o.pid
        {
            top.repeats += 1;
            return;
        }
        self.nrf.push_front(o);
        self.nrf.truncate(MAX_FRAMES);
    }

    fn rx_nrf(&mut self, p: &[u8], now: f64) {
        if p.len() < 12 {
            return;
        }
        let raw = p[4] & 1 != 0;
        let rate = match p[5] {
            0 => 250,
            2 => 2000,
            _ => 1000,
        };
        let (alen, len) = (usize::from(p[7]), usize::from(p[11]));
        if p.len() < 12 + alen + len {
            return;
        }
        let (a, d) = (&p[12..12 + alen], &p[12 + alen..12 + alen + len]);
        if !raw {
            let f = EsbFrame {
                address: a.to_vec(),
                pid: p[8],
                no_ack: p[9] != 0,
                crc_bits: u32::from(p[10]),
                payload: d.to_vec(),
                start_bit: 0,
            };
            return self.add_nrf(&f, rate, true, now);
        }
        // Promiscuous: the chip matched 0xAA55 and gave the bytes after it; put
        // an alternating lead in front and let the sniffer find the frame.
        let lead: u8 = if d.first().is_some_and(|x| x & 0x80 != 0) {
            0xAA
        } else {
            0x55
        };
        let bits: Vec<u8> = std::iter::once(lead)
            .chain(d.iter().copied())
            .flat_map(|b| (0..8).rev().map(move |i| (b >> i) & 1))
            .collect();
        let found = proto::sniff(&bits);
        if found.is_empty() {
            self.nrf_unexplained += 1;
        }
        for c in found {
            self.add_nrf(&c.frame, rate, !c.weak, now);
        }
    }

    fn rx_ble(&mut self, p: &[u8], now: f64) {
        if p.len() < 14 || p.len() < 14 + usize::from(p[13]) {
            return;
        }
        let d = &p[14..14 + usize::from(p[13])];
        let mut a = BleAdv {
            addr: mac_str(&p[7..13]),
            rssi: p[4] as i8,
            channel: p[5],
            pdu_type: p[6],
            data_hex: proto::hex(d),
            name: ble_name(d),
            count: 1,
            last_seen: now,
        };
        if let Some(b) = self.ble.iter_mut().find(|b| b.addr == a.addr) {
            a.count = b.count + 1;
            if a.name.is_empty() {
                a.name = std::mem::take(&mut b.name);
            }
            *b = a;
            return;
        }
        self.ble.insert(0, a);
        self.ble.truncate(MAX_LIST);
    }

    fn rx_wifi(&mut self, p: &[u8], now: f64) {
        if p.len() < 23 || p.len() < 23 + usize::from(p[22]) {
            return;
        }
        let (rssi, ch, kind) = (p[4] as i8, p[5], p[6]);
        let (mac, bssid) = (mac_str(&p[7..13]), mac_str(&p[13..19]));
        let (reason, auth) = (u16::from_le_bytes([p[19], p[20]]), p[21]);
        let ssid = proto::printable(&p[23..23 + usize::from(p[22])]);
        match kind {
            0 | 2 => {
                if kind == 0 {
                    self.beacons += 1;
                } else {
                    self.probes += 1;
                }
                let i = match self.aps.iter().position(|a| a.bssid == bssid) {
                    Some(i) => i,
                    None if self.aps.len() < MAX_LIST => {
                        self.aps.push(WifiAp {
                            vendor: vendor_of(&bssid),
                            bssid: bssid.clone(),
                            auth: 255,
                            ..WifiAp::default()
                        });
                        self.aps.len() - 1
                    }
                    None => return,
                };
                let a = &mut self.aps[i];
                if !ssid.is_empty() {
                    a.ssid = ssid;
                }
                (a.channel, a.rssi, a.count, a.last_seen) = (ch, rssi, a.count + 1, now);
                if auth != 255 {
                    a.auth = auth;
                }
                self.aps.sort_by_key(|a| std::cmp::Reverse(a.rssi));
            }
            1 | 5 => {
                if kind == 1 {
                    self.probes += 1;
                } else {
                    self.data_frames += 1;
                }
                let i = match self.clients.iter().position(|c| c.mac == mac) {
                    Some(i) => i,
                    None => {
                        self.clients.insert(
                            0,
                            WifiClient {
                                vendor: vendor_of(&mac),
                                mac,
                                ..WifiClient::default()
                            },
                        );
                        self.clients.truncate(MAX_FRAMES);
                        0
                    }
                };
                let new_link = kind == 5 && self.clients[i].bssid.is_empty();
                let c = &mut self.clients[i];
                (c.rssi, c.count, c.last_seen) = (rssi, c.count + 1, now);
                if kind == 5 {
                    c.bssid = bssid.clone();
                }
                if kind == 1 && !ssid.is_empty() && c.probed.len() < 8 && !c.probed.contains(&ssid)
                {
                    c.probed.push(ssid);
                }
                if new_link && let Some(a) = self.aps.iter_mut().find(|a| a.bssid == bssid) {
                    a.clients += 1;
                }
            }
            3 | 4 => {
                self.deauths += 1;
                let what = if kind == 3 {
                    "deauthentication"
                } else {
                    "disassociation"
                };
                self.note(format!("{what} from {mac} (reason {reason}, channel {ch})"));
            }
            _ => {}
        }
    }

    fn rx_cc(&mut self, p: &[u8], now: f64) {
        if p.len() < 12 {
            return;
        }
        let (len, raw) = (usize::from(p[11]), p[4] & 2 != 0);
        let bytes = if raw { len * 2 } else { len };
        if p.len() < 12 + bytes {
            return;
        }
        let d = &p[12..12 + bytes];
        let (hex, text) = if raw {
            (
                d.chunks_exact(2)
                    .map(|w| u16::from_le_bytes([w[0], w[1]]).to_string())
                    .collect::<Vec<_>>()
                    .join(" "),
                String::new(),
            )
        } else {
            (proto::hex(d), proto::printable(d))
        };
        self.dev_uptime_ms = u32le(p);
        self.cc1101.push_front(Cc1101Packet {
            time: now,
            freq_khz: u32le(&p[7..]),
            rssi: p[5] as i8,
            lqi: p[6],
            crc_ok: p[4] & 1 != 0,
            raw,
            hex,
            text,
        });
        self.cc1101.truncate(MAX_FRAMES);
    }
}
