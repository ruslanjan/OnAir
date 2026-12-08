// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes of the C++ folders core/src/wifi, core/src/espnow, core/src/ble, core/src/bletrk, core/src/btc and
//! core/src/auracast: Wi-Fi access points from their beacons, ESP-NOW packets, Bluetooth LE advertising, BLE item trackers,
//! Bluetooth Classic discovery and Auracast broadcasts. Receive only; nothing protected is decrypted.
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

// Ported index-heavy DSP code reads closest to its source with index loops.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

use onair_core::{ModeDef, ModeInfo};

pub mod ble;
pub mod bletrk;
pub mod util;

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
];
