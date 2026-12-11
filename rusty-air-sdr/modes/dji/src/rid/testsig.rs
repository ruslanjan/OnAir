// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Drone Remote ID test signal (port of `core/src/rid/rid_gen.cpp`). Nothing is transmitted: the samples only exist in memory.
//!
//! Drone 1 on BLE channel 38 (random static address C6:12:34:56:78:9A): Basic ID serial "1581F5FKD229400B" and session ID,
//! multirotor, airborne at 54.6872 N 25.2797 E, 120 m height, 8.5 m/s heading 90, operator at 54.6860 N 25.2770 E, operator
//! ID "LTUabcd1234efgh", Self-ID text, one authentication page; and a BLE beacon without Remote ID.
//! Drone 2 on Wi-Fi channel 6 (source 60:60:1F:AA:BB:CC, SSID "RID-DJI-2", 802.11b 1 Mbit/s beacons): a message pack with
//! Basic ID (CAA "FIN87astrdge12k8"), aeroplane, location, system and operator ID; and a Wi-Fi beacon without Remote ID.
//! Both carriers sit where the receiver's plan expects them for a radio at 2432 MHz.

use super::ble;
use super::dsss;
use super::proto::{self, Message};
use super::rx::{DEFAULT_CENTRE, plan};
use super::{ID, RATE};
use crate::util::{Rng, mix};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};

fn msg(typ: u8) -> Message {
    Message {
        typ,
        version: 2,
        ..Message::default()
    }
}

pub fn drone1() -> Vec<Message> {
    let mut v = vec![Message {
        id_type: 1,
        ua_type: 2,
        id: "1581F5FKD229400B".into(),
        ..msg(proto::BASIC_ID)
    }];
    v.push(Message {
        id_type: 4,
        ua_type: 2,
        id: "SESSION-7F3A".into(),
        ..msg(proto::BASIC_ID)
    });
    v.push(Message {
        status: 2,
        pos_valid: true,
        lat: 54.6872,
        lon: 25.2797,
        alt_baro: 230.5,
        alt_geo: 245.0,
        height: 120.0,
        speed: 8.5,
        vspeed: Some(1.5),
        direction: 90.0,
        horiz_acc: 10,
        vert_acc: 4,
        baro_acc: 3,
        speed_acc: 3,
        timestamp: 12345,
        ts_acc: 2,
        ..msg(proto::LOCATION)
    });
    v.push(Message {
        op_loc_type: 1,
        class_type: 1,
        op_valid: true,
        op_lat: 54.6860,
        op_lon: 25.2770,
        op_alt: 126.0,
        category: 1,
        ua_class: 2,
        sys_time: 245_000_000,
        ..msg(proto::SYSTEM)
    });
    v.push(Message {
        text: "LTUabcd1234efgh".into(),
        ..msg(proto::OPERATOR_ID)
    });
    v.push(Message {
        text: "Survey flight".into(),
        ..msg(proto::SELF_ID)
    });
    v.push(Message {
        auth_type: 1,
        auth_length: 17,
        auth_time: 245_000_000,
        auth_data: (0..17).map(|i| 0xA0 + i).collect(),
        ..msg(proto::AUTH)
    });
    v
}

pub fn drone2() -> Vec<Message> {
    vec![
        Message {
            id_type: 2,
            ua_type: 1,
            id: "FIN87astrdge12k8".into(),
            ..msg(proto::BASIC_ID)
        },
        Message {
            status: 2,
            height_type: 1,
            pos_valid: true,
            lat: 54.7001,
            lon: 25.3002,
            alt_baro: 410.0,
            alt_geo: 420.0,
            height: 300.0,
            speed: 70.0,
            direction: 275.0,
            horiz_acc: 11,
            vert_acc: 5,
            speed_acc: 4,
            timestamp: 600,
            ..msg(proto::LOCATION)
        },
        Message {
            op_loc_type: 0,
            class_type: 1,
            op_valid: true,
            op_lat: 54.6950,
            op_lon: 25.2900,
            op_alt: 110.0,
            category: 2,
            sys_time: 245_000_100,
            ..msg(proto::SYSTEM)
        },
        Message {
            text: "FINop-998877".into(),
            ..msg(proto::OPERATOR_ID)
        },
    ]
}

/// An open beacon (1, 2, 5.5, 11 Mbit/s rates, DS channel), `extra` elements at the end, the FCS added.
pub fn beacon(bssid: &[u8; 6], ssid: &str, channel: u8, extra: &[u8]) -> Vec<u8> {
    let mut f = vec![0x80, 0x00, 0x00, 0x00];
    f.extend_from_slice(&[0xFF; 6]);
    f.extend_from_slice(bssid);
    f.extend_from_slice(bssid);
    f.extend_from_slice(&[0x10, 0x00]);
    f.extend_from_slice(&[0; 8]);
    f.extend_from_slice(&[0x64, 0x00, 0x01, 0x00]);
    f.push(0);
    f.push(ssid.len() as u8);
    f.extend_from_slice(ssid.as_bytes());
    f.extend_from_slice(&[1, 4, 0x82, 0x84, 0x8B, 0x96, 3, 1, channel]);
    f.extend_from_slice(extra);
    dsss::append_fcs(&mut f);
    f
}

#[derive(Clone, Debug)]
pub struct GenCfg {
    /// Of each carrier in its own bandwidth (1 MHz BLE, 20 MHz Wi-Fi), dB; above 99: no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub ble: bool,
    pub wifi: bool,
    pub seed: u64,
}

impl Default for GenCfg {
    fn default() -> Self {
        GenCfg {
            snr_db: 30.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            ble: true,
            wifi: true,
            seed: 1,
        }
    }
}

/// The BLE loop: 2 ms lead, the seven messages of drone 1 2 ms apart, a non-drone beacon, 3 ms gap.
fn ble_loop(cfg: &GenCfg, offset: f64) -> Vec<Complex32> {
    let addr = [0x9A, 0x78, 0x56, 0x34, 0x12, 0xC6];
    let other = [0x01, 0x02, 0x03, 0x04, 0x05, 0xD0];
    let mut pkts: Vec<(Vec<u8>, f64)> = Vec::new();
    for (i, m) in drone1().iter().enumerate() {
        let mut p = addr.to_vec();
        p.extend(proto::ble_service_data(i as u8, m));
        pkts.push((ble::make_pdu(ble::ADV_NONCONN_IND, true, &p), 0.002));
    }
    let mut p = other.to_vec();
    p.extend_from_slice(&[2, 0x01, 0x06, 7, 0x09]);
    p.extend_from_slice(b"Thermo");
    pkts.push((ble::make_pdu(ble::ADV_NONCONN_IND, true, &p), 0.003));
    let mut x = vec![Complex32::default(); (0.002 * RATE) as usize];
    for (pdu, gap) in pkts {
        x.extend(ble::modulate(
            &ble::packet_bits(&pdu, 38),
            RATE,
            cfg.cfo_hz,
            cfg.clock_ppm,
        ));
        x.extend(vec![Complex32::default(); (gap * RATE) as usize]);
    }
    mix(&mut x, offset, RATE, 0);
    x
}

/// The Wi-Fi loop: three Remote ID beacons of drone 2, a home network's beacon, 3 ms apart.
fn wifi_loop(cfg: &GenCfg, offset: f64) -> Vec<Complex32> {
    let d2 = [0x60, 0x60, 0x1F, 0xAA, 0xBB, 0xCC];
    let ap = [0x00, 0x04, 0x0E, 0x11, 0x22, 0x33];
    let mut frames: Vec<Vec<u8>> = (0..3)
        .map(|k| beacon(&d2, "RID-DJI-2", 6, &proto::beacon_element(k, &drone2())))
        .collect();
    frames.push(beacon(&ap, "Home", 6, &[]));
    let mut x = vec![Complex32::default(); (0.001 * RATE) as usize];
    for f in frames {
        x.extend(dsss::modulate(
            &dsss::frame_symbols(&f, false),
            RATE,
            cfg.cfo_hz,
            cfg.clock_ppm,
        ));
        x.extend(vec![Complex32::default(); (0.003 * RATE) as usize]);
    }
    // the transmitter's spectral mask: pass +-5.4 MHz, stop from +-6.6 MHz
    rusty_air_sdr_dsp::ComplexFir::new(rusty_air_sdr_dsp::fir::lowpass_taps(0.3, 0.06)).process_in_place(&mut x);
    mix(&mut x, offset, RATE, 0);
    x
}

pub struct RidGen {
    ble: Vec<Complex32>,
    wifi: Vec<Complex32>,
    a_ble: f32,
    a_wifi: f32,
    noise: Rng,
    noise_power: f64,
    pos: usize,
}

impl RidGen {
    pub fn new(cfg: GenCfg) -> Self {
        let (_, boff, _, woff) = plan(DEFAULT_CENTRE);
        let a_wifi = 0.3f64;
        let n = if cfg.snr_db > 99.0 {
            0.0
        } else {
            a_wifi * a_wifi / 10f64.powf(cfg.snr_db / 10.0)
        };
        RidGen {
            ble: if cfg.ble {
                ble_loop(&cfg, boff)
            } else {
                Vec::new()
            },
            wifi: if cfg.wifi {
                wifi_loop(&cfg, woff)
            } else {
                Vec::new()
            },
            a_ble: (a_wifi / 20f64.sqrt()) as f32,
            a_wifi: a_wifi as f32,
            noise: Rng::new(cfg.seed),
            noise_power: n,
            pos: 0,
        }
    }
}

impl Generator for RidGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        for (i, v) in out.iter_mut().enumerate() {
            let k = self.pos + i;
            let mut s = Complex32::default();
            if !self.ble.is_empty() {
                s += self.ble[k % self.ble.len()] * self.a_ble;
            }
            if !self.wifi.is_empty() {
                s += self.wifi[k % self.wifi.len()] * self.a_wifi;
            }
            *v = s;
        }
        self.pos += out.len();
        self.noise.add_noise(out, self.noise_power);
    }
}
