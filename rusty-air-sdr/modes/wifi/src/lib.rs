// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes of the C++ folders core/src/wifi, core/src/espnow, core/src/ble, core/src/bletrk, core/src/btc and
//! core/src/auracast: Wi-Fi access points from their beacons, ESP-NOW packets, Bluetooth LE advertising, BLE item trackers,
//! Bluetooth Classic discovery and Auracast broadcasts. Receive only; nothing protected is decrypted.
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

// Ported index-heavy DSP code reads closest to its source with index loops.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

use rusty_air_sdr_core::{ModeDef, ModeInfo};

pub mod auracast;
pub mod ble;
pub mod bletrk;
pub mod btc;
pub mod espnow;
pub mod util;
pub mod wifi;

const NETS: &str = "Wireless Networks";

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: ble::ID,
            name: "Bluetooth LE",
            group: NETS,
            blurb: "Bluetooth LE: the advertising packets devices broadcast openly",
            default_frequency: 2402e6,
            sample_rate: ble::RATE,
            source_rate: ble::RATE,
            bandwidth: 2e6,
            band_center: 0.0,
            audio: false,
            keys: "bluetooth ble le low energy advertising beacon ibeacon eddystone nrf connect scanner 2.4 ghz 2402 exposure notification",
        },
        receiver: || Box::new(ble::rx::BleReceiver::new()),
        generator: Some(|| Box::new(ble::BleGen::default())),
    },
    ModeDef {
        info: ModeInfo {
            id: bletrk::ID,
            name: "BLE tracker detector",
            group: NETS,
            blurb: "BLE tracker detector: item trackers around you, and an alert for one that follows you",
            default_frequency: 2402e6,
            sample_rate: ble::RATE,
            source_rate: ble::RATE,
            bandwidth: 2e6,
            band_center: 0.0,
            audio: false,
            keys: "ble tracker airtag apple find my tile chipolo smarttag samsung google find my device unwanted tracking stalking follow bluetooth item finder 2402",
        },
        receiver: || Box::new(bletrk::rx::TrackerReceiver::new()),
        generator: Some(|| Box::new(bletrk::TrackerGen::default())),
    },
    ModeDef {
        info: ModeInfo {
            id: wifi::ID,
            name: "Wi-Fi networks",
            group: NETS,
            blurb: "Wi-Fi networks: the access points around you, from the beacons they broadcast",
            default_frequency: 2437e6,
            sample_rate: wifi::RATE,
            source_rate: wifi::RATE,
            bandwidth: 20e6,
            band_center: 0.0,
            audio: false,
            keys: "wifi wi-fi wlan 802.11 802.11b 802.11a 802.11n 802.11ac 802.11ax 802.11be wi-fi 6 6e 7 access point ap ssid bssid beacon probe response fils wpa wpa2 wpa3 owe wep scanner 2.4 ghz 5 ghz 6 ghz channel dsss ofdm unii dfs psc rnr",
        },
        receiver: || Box::new(wifi::rx::WifiReceiver::new()),
        generator: Some(|| Box::new(wifi::WifiNetGen::default())),
    },
    ModeDef {
        info: ModeInfo {
            id: espnow::ID,
            name: "ESP-NOW",
            group: NETS,
            blurb: "ESP-NOW: ESP8266 / ESP32 packets on a 2.4 GHz Wi-Fi channel, devices and payloads (receive only; needs 20 MHz of bandwidth)",
            default_frequency: 2412e6,
            sample_rate: wifi::RATE,
            source_rate: wifi::RATE,
            bandwidth: 20e6,
            band_center: 0.0,
            audio: false,
            keys: "espnow esp-now esp now espressif esp32 esp8266 esp32-c3 esp32-s3 arduino iot 2.4 ghz wifi wi-fi action frame vendor 18:fe:34 mesh sensor maker diy",
        },
        receiver: || Box::new(espnow::rx::EspnowReceiver::new()),
        generator: Some(|| Box::new(espnow::EspnowGen::default())),
    },
    ModeDef {
        info: ModeInfo {
            id: btc::ID,
            name: "Bluetooth Classic",
            group: NETS,
            blurb: "Bluetooth Classic: devices and piconets from their access codes, discoverable devices with address and class (receive only)",
            default_frequency: 2441e6,
            sample_rate: btc::RATE,
            source_rate: btc::RATE,
            bandwidth: 20e6,
            band_center: 0.0,
            audio: false,
            keys: "bluetooth classic br edr bt lap uap inquiry giac fhs class of device piconet headset phone 2.4 ghz 2441 ubertooth libbtbb",
        },
        receiver: || Box::new(btc::rx::BtcReceiver::new()),
        generator: Some(|| Box::new(btc::BtcTestGen::default())),
    },
    ModeDef {
        info: ModeInfo {
            id: auracast::ID,
            name: "Auracast",
            group: NETS,
            blurb: "Auracast: Bluetooth LE Audio broadcasts, their names, programs and codecs from their announcements",
            default_frequency: auracast::CENTER,
            sample_rate: auracast::RATE,
            source_rate: auracast::RATE,
            bandwidth: 16e6,
            band_center: 0.0,
            audio: false,
            keys: "auracast le audio broadcast bluetooth lc3 big bis base biginfo broadcast audio announcement assistive listening 2.4 ghz 2440",
        },
        receiver: || Box::new(auracast::rx::AuracastReceiver::new()),
        generator: Some(|| Box::new(auracast::AuracastGen::default())),
    },
];
