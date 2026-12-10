// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the ESP32 radio against a simulated board (in memory; nothing
//! is sent on the air).

use super::wire::{self, Parser, encode};
use super::*;
use crate::proto::{self, Frame as EsbFrame};
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// A simulated board: answers the requests, as the firmware does.
#[derive(Default)]
struct Board {
    parser: Parser,
    out: VecDeque<u8>,
    armed: bool,
    sent: Vec<Vec<u8>>,
    proto: u8,
}

impl Board {
    fn push(&mut self, kind: u8, seq: u8, p: &[u8]) {
        self.out.extend(encode(kind, seq, p).unwrap());
    }
}

#[derive(Clone, Default)]
struct Sim(Arc<Mutex<Board>>);

impl Port for Sim {
    fn write(&mut self, data: &[u8]) -> std::io::Result<()> {
        let mut b = self.0.lock().unwrap();
        for f in b.parser.feed(data) {
            match f.kind {
                wire::HELLO => {
                    let v = if b.proto == 0 { 1 } else { b.proto };
                    b.push(
                        wire::HELLO_ACK,
                        f.seq,
                        &[v, 1, 2, 255, 0x1F, 4, b'S', b'I', b'M', b'U'],
                    );
                }
                wire::TX_ENABLE => {
                    b.armed = f.payload == [1];
                    b.push(wire::ACK, f.seq, &[f.kind, 0]);
                }
                wire::TX if !b.armed => b.push(wire::ACK, f.seq, &[f.kind, 4]),
                wire::TX => {
                    b.sent.push(f.payload.clone());
                    b.push(wire::ACK, f.seq, &[f.kind, 0]);
                    b.push(wire::TX_DONE, 0, &[1, 0]);
                }
                wire::CONFIG if f.payload.first() == Some(&wire::RADIO_IEEE802154) => {
                    b.push(wire::ACK, f.seq, &[f.kind, 1])
                }
                _ => b.push(wire::ACK, f.seq, &[f.kind, 0]),
            }
        }
        Ok(())
    }
    fn read(&mut self, buf: &mut [u8], _t: Duration) -> std::io::Result<usize> {
        let mut b = self.0.lock().unwrap();
        let n = buf.len().min(b.out.len()).min(7);
        for x in buf.iter_mut().take(n) {
            *x = b.out.pop_front().unwrap();
        }
        Ok(n)
    }
}

#[test]
fn the_parser_resynchronises() {
    let a = encode(wire::LOG, 0, b"hello").unwrap();
    let mut junk = vec![0x00, wire::SYNC, 0xFF, 0xFF, 0x12];
    junk.extend(&a[..4]);
    junk.extend(&a);
    let mut bad = a.clone();
    bad[6] ^= 1;
    junk.extend(&bad);
    junk.extend(&a);
    let mut p = Parser::default();
    let got = p.feed(&junk);
    assert_eq!(got.len(), 2);
    assert_eq!(got[0].payload, b"hello");
    assert!(p.bad >= 2);
    assert!(encode(1, 1, &[0; wire::MAX_PAYLOAD + 1]).is_none());
    assert_eq!(
        wire::crc16(b"123456789"),
        0x29B1,
        "CRC-16/CCITT-FALSE check value"
    );
}

#[test]
fn connect_configure_and_transmit_only_when_armed() {
    let sim = Sim::default();
    let mut r = Radio::new();
    r.connect(Box::new(sim.clone()), "sim").unwrap();
    let s = r.snapshot();
    assert!(s.info.connected);
    assert_eq!(
        (s.info.name.as_str(), s.info.chip_name(), s.info.fw_minor),
        ("SIMU", "simulator", 2)
    );
    r.configure_nrf24(&Nrf24Params::default()).unwrap();
    r.configure_ble(&BleParams::default()).unwrap();
    r.configure_wifi(&WifiParams::default()).unwrap();
    assert_eq!(
        r.configure_ieee802154(15, true).unwrap_err(),
        "not supported by this board"
    );
    r.start(wire::RADIO_NRF24).unwrap();
    assert_eq!(
        r.send_nrf24(b"hi", false).unwrap_err(),
        "transmit is not enabled (press Arm)"
    );
    assert!(sim.0.lock().unwrap().sent.is_empty());
    r.set_tx_enable(true).unwrap();
    r.send_nrf24(b"hi", true).unwrap();
    assert_eq!(
        sim.0.lock().unwrap().sent,
        vec![vec![wire::RADIO_NRF24, 1, 2, b'h', b'i']]
    );
    assert!(r.send_nrf24(&[0; 33], false).is_err());
    for _ in 0..100 {
        if r.snapshot().tx_result.is_some() {
            break;
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(r.snapshot().tx_result, Some(0));
    r.disconnect();
    assert!(!r.connected());
    assert_eq!(r.start(1).unwrap_err(), "not connected");
    // A board with another protocol version is refused.
    let old = Sim::default();
    old.0.lock().unwrap().proto = 9;
    assert!(
        r.connect(Box::new(old), "old")
            .unwrap_err()
            .contains("protocol version 9")
    );
}

#[test]
fn the_config_bytes_follow_the_wire() {
    let p = Nrf24Params {
        channel: 76,
        rate_kbps: 250,
        crc_bits: 8,
        promiscuous: true,
        ..Default::default()
    };
    assert_eq!(
        p.bytes(),
        vec![
            1, 76, 0, 5, 0xE7, 0xE7, 0xE7, 0xE7, 0xE7, 1, 1, 0, 3, 0, 3, 1
        ]
    );
    assert_eq!(p.bytes().len(), 16);
}

#[test]
fn received_frames_fill_the_lists() {
    let mut s = State::default();
    // nRF24, decoded by the chip.
    let mut f = vec![0, 0, 0, 0, 0, 1, 76, 3, 2, 0, 16, 2];
    f.extend([0xAB, 0xCD, 0xEF, b'o', b'k']);
    s.on_frame(wire::RX_NRF24, &f, 1.0);
    s.on_frame(wire::RX_NRF24, &f, 2.0);
    assert_eq!(s.nrf.len(), 1);
    assert_eq!(
        (
            s.nrf[0].address.as_str(),
            s.nrf[0].text.as_str(),
            s.nrf[0].repeats,
            s.nrf[0].rate_kbps
        ),
        ("ABCDEF", "ok", 1, 1000)
    );
    // Promiscuous: the bytes after the preamble go through the sniffer.
    let e = EsbFrame {
        address: vec![0x12, 0x34, 0x56, 0x78, 0x9A],
        pid: 1,
        no_ack: false,
        payload: b"raw".to_vec(),
        crc_bits: 16,
        start_bit: 0,
    };
    let bits = proto::encode(&e);
    let bytes: Vec<u8> = bits[8..]
        .chunks(8)
        .map(|c| c.iter().fold(0u8, |v, &b| v << 1 | b) << (8 - c.len()))
        .collect();
    let mut raw = vec![0, 0, 0, 0, 1, 2, 76, 0, 0, 0, 0, bytes.len() as u8];
    raw.extend(&bytes);
    s.on_frame(wire::RX_NRF24, &raw, 3.0);
    assert_eq!(
        (
            s.nrf[0].address.as_str(),
            s.nrf[0].text.as_str(),
            s.nrf[0].rate_kbps
        ),
        ("123456789A", "raw", 2000)
    );
    s.on_frame(
        wire::RX_NRF24,
        &[0, 0, 0, 0, 1, 1, 76, 0, 0, 0, 0, 3, 1, 2, 3],
        3.0,
    );
    assert_eq!(s.nrf_unexplained, 1);
    // BLE with a name.
    let mut b = vec![0, 0, 0, 0, (-60i8) as u8, 37, 0, 0xC0, 1, 2, 3, 4, 5];
    let ad = [2, 1, 6, 5, 9, b'T', b'a', b'g', b'1'];
    b.push(ad.len() as u8);
    b.extend(ad);
    s.on_frame(wire::RX_BLE, &b, 4.0);
    s.on_frame(wire::RX_BLE, &b, 5.0);
    assert_eq!(
        (
            s.ble.len(),
            s.ble[0].name.as_str(),
            s.ble[0].count,
            s.ble[0].rssi
        ),
        (1, "Tag1", 2, -60)
    );
    // WiFi: a beacon, a probe and data from a client, a deauthentication.
    let wifi = |kind: u8, mac: [u8; 6], bssid: [u8; 6], ssid: &[u8], rssi: i8| {
        let mut v = vec![0, 0, 0, 0, rssi as u8, 6, kind];
        v.extend(mac);
        v.extend(bssid);
        v.extend([7, 0, 3, ssid.len() as u8]);
        v.extend(ssid);
        v
    };
    let ap = [0x24, 0x0A, 0xC4, 1, 2, 3];
    let phone = [0x02, 0x11, 0x22, 0x33, 0x44, 0x55];
    s.on_frame(wire::RX_WIFI, &wifi(0, ap, ap, b"Home", -40), 6.0);
    s.on_frame(wire::RX_WIFI, &wifi(1, phone, [0xFF; 6], b"Cafe", -70), 6.0);
    s.on_frame(wire::RX_WIFI, &wifi(5, phone, ap, b"", -70), 6.0);
    s.on_frame(wire::RX_WIFI, &wifi(3, ap, ap, b"", -40), 6.0);
    assert_eq!(
        (
            s.aps[0].ssid.as_str(),
            s.aps[0].vendor,
            auth_name(s.aps[0].auth),
            s.aps[0].clients
        ),
        ("Home", "Espressif", "WPA2", 1)
    );
    assert_eq!(
        (s.clients[0].vendor, s.clients[0].probed.clone()),
        ("private address", vec!["Cafe".to_string()])
    );
    assert_eq!(
        (s.beacons, s.probes, s.data_frames, s.deauths),
        (1, 1, 1, 1)
    );
    assert!(
        s.log
            .back()
            .unwrap()
            .starts_with("deauthentication from 24:0A:C4")
    );
    // CC1101: a packet and a raw capture.
    let mut c = vec![1, 0, 0, 0, 1, (-50i8) as u8, 40];
    c.extend(433_920u32.to_le_bytes());
    c.extend([2, b'O', b'K']);
    s.on_frame(wire::RX_CC1101, &c, 7.0);
    let mut cr = vec![1, 0, 0, 0, 2, (-50i8) as u8, 40];
    cr.extend(433_920u32.to_le_bytes());
    cr.extend([2, 0xF4, 0x01, 0xE8, 0x03]);
    s.on_frame(wire::RX_CC1101, &cr, 7.0);
    assert_eq!(
        (
            s.cc1101[1].text.as_str(),
            s.cc1101[1].crc_ok,
            s.cc1101[1].freq_khz
        ),
        ("OK", true, 433_920)
    );
    assert_eq!(
        (s.cc1101[0].hex.as_str(), s.cc1101[0].raw),
        ("500 1000", true)
    );
    // Stats, log, short and broken frames.
    let mut st = Vec::new();
    for x in [1000u32, 20, 3] {
        st.extend(x.to_le_bytes());
    }
    s.on_frame(wire::STATS, &st, 8.0);
    assert_eq!(
        (s.dev_uptime_ms, s.dev_frames, s.dev_dropped),
        (1000, 20, 3)
    );
    for k in [
        wire::RX_NRF24,
        wire::RX_BLE,
        wire::RX_WIFI,
        wire::RX_CC1101,
        wire::RX_IEEE802154,
        wire::STATS,
    ] {
        s.on_frame(k, &[1, 2, 3], 9.0);
        s.on_frame(k, &[], 9.0);
    }
    assert_eq!(vendor_of("B8:27:EB:00:00:01"), "Raspberry Pi");
    assert_eq!(mac_str(&[0, 1, 0xAB]), "00:01:AB");
}
