// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ESP-NOW: the packets ESP8266 / ESP32 boards send each other with Espressif's connectionless protocol on one 2.4 GHz Wi-Fi channel,
//! through the Wi-Fi demodulator. Port of core/src/espnow (receive only; encrypted packets are shown as encrypted, never decrypted).

pub mod proto;
pub mod rx;
#[cfg(test)]
mod tests;

use crate::wifi::proto::{ApSpec, make_beacon};
use crate::wifi::signal::*;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use proto::{Build, make_frame};

pub const ID: ModeId = ModeId("esp_now");

/// The test scene (espnow_gen.cpp): a broadcast sensor text and a unicast binary struct at 1 Mbit/s, 2 Mbit/s with the long and the short
/// preamble, OFDM 6 and 12 Mbit/s, an encrypted unicast, a 600-byte v2 packet in three elements and an access point's beacon (not ESP-NOW).
/// `only_dsss1`: the 1 Mbit/s DSSS ones only.
pub fn test_schedule(only_dsss1: bool) -> Vec<GenFrame> {
    let mut v = Vec::new();
    let mut add = |b: &Build, phy: u8, gap: f64, amp: f64, cfo: f64| {
        if !only_dsss1 || phy == PHY_DSSS1 {
            v.push(GenFrame::new(make_frame(b), phy, gap, cfo, amp));
        }
    };
    let sensor = Build {
        body: b"temp=21.5C hum=40% bat=3.91V".to_vec(),
        seq: 100,
        ..Default::default()
    };
    add(&sensor, PHY_DSSS1, 0.002, 1.0, 0.);
    let button = Build {
        sa: [0x84, 0xCC, 0xA8, 0x44, 0x55, 0x66],
        da: [0x24, 0x6F, 0x28, 0x11, 0x22, 0x33],
        body: vec![
            0x01, 0x00, 0x00, 0x00, 0x2A, 0x00, 0x00, 0x00, 0xC3, 0xF5, 0x48, 0x40,
        ],
        seq: 7,
        ..Default::default()
    };
    add(&button, PHY_DSSS1, 0.0015, 0.7, 9e3);
    let mut fast = Build {
        sa: [0xA4, 0xCF, 0x12, 0x01, 0x02, 0x03],
        body: (0..200).map(|i| (i * 7 + 3) as u8).collect(),
        seq: 2000,
        ..Default::default()
    };
    add(&fast, PHY_DSSS2_LONG, 0.002, 0.9, -6e3);
    fast.seq += 1;
    fast.body.truncate(60);
    add(&fast, PHY_DSSS2_SHORT, 0.002, 0.9, -6e3);
    let mut ofdm = Build {
        sa: [0xEC, 0x94, 0xCB, 0x0A, 0x0B, 0x0C],
        body: b"hello from an ESP32-C3 at 6 Mbit/s".to_vec(),
        seq: 55,
        ..Default::default()
    };
    add(&ofdm, PHY_OFDM6, 0.002, 0.8, 0.);
    ofdm.body = b"and again at 12 Mbit/s".to_vec();
    ofdm.seq += 1;
    add(&ofdm, PHY_OFDM12, 0.002, 0.8, 0.);
    let enc = Build {
        sa: [0x30, 0xAE, 0xA4, 0x77, 0x88, 0x99],
        da: [0x84, 0xCC, 0xA8, 0x44, 0x55, 0x66],
        protected: true,
        pn: 0x1234,
        body: b"secret door code 4711".to_vec(),
        seq: 900,
        ..Default::default()
    };
    add(&enc, PHY_DSSS1, 0.002, 0.8, 0.);
    let big = Build {
        version: 2,
        body: (0..600).map(|i| b'A' + (i % 26) as u8).collect(),
        seq: 101,
        ..Default::default()
    };
    add(&big, PHY_DSSS1, 0.002, 1.0, 0.);
    if !only_dsss1 {
        let ap = ApSpec {
            bssid: [0x3C, 0x37, 0x86, 0x01, 0x02, 0x03],
            ssid: "RustyAirSDR-Home".into(),
            channel: 1,
            ..Default::default()
        };
        v.push(GenFrame::new(
            make_beacon(&ap, false, None),
            PHY_DSSS1,
            0.002,
            0.,
            1.0,
        ));
    }
    v
}

/// The test scene at 20 Msps, 25 dB SNR.
pub struct EspnowGen(pub WifiGen);

impl Default for EspnowGen {
    fn default() -> Self {
        EspnowGen(WifiGen::new(GenConfig {
            snr_db: 25.,
            frames: test_schedule(false),
            ..Default::default()
        }))
    }
}

impl Generator for EspnowGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.generate(out);
    }
}
