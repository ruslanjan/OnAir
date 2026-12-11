// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes of the "Smart Devices & RFID" group: ISM sensors (the rtl_433 idea: an OOK / FSK pulse slicer and device
//! decoders), Sub-GHz sensors (the same decoders on a 250 kHz channel), Wireless M-Bus meters, Z-Wave, ANT+ sensors and NFC /
//! RFID 13.56 MHz. Every mode is receive only.
//!
//! Many device formats come from rtl_433 (GPL-2.0-or-later, <https://github.com/merbanan/rtl_433>); the KeeLoq layout from
//! rtl_433's hcs200.c (Copyright (C) 2019 667bdrm); DASH7 from Sub-IoT (Apache-2.0); HomeMatic from culfw / FHEM
//! (GPL-2.0-or-later); Davis from DavisRFM69; io-homecontrol from iown-homecontrol (CC0-1.0) and home_io_control (MIT);
//! Somfy RTS from rtl_433 (Matthias Schulz); Security+ 2.0 from rtl_433 (Peter Shipley) and secplus (Clayton Smith). Each
//! decoder names its source. See the repository's THIRD_PARTY.md.
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

// Ported index-heavy bit code reads closest to its sources with index loops.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

use rusty_air_sdr_core::{ModeDef, ModeInfo};

pub mod ant;
pub mod ism;
pub mod nfc;
pub mod util;
pub mod wmbus;
pub mod zwave;

const GROUP: &str = "Smart Devices & RFID";

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: ism::ID,
            name: "ISM sensors",
            group: GROUP,
            blurb: "Weather stations, tyre pressure sensors, remotes, energy and water meters on 315 / 433 / 868 / 915 MHz (the rtl_433 idea)",
            default_frequency: 433.92e6,
            sample_rate: ism::RATE,
            source_rate: ism::RATE,
            bandwidth: 1.6e6,
            band_center: 0.0,
            audio: false,
            keys: "rtl_433 weather station thermometer tpms tyre tire remote doorbell energy meter m-bus 433 868 915 z-wave zwave home automation ook fsk",
        },
        receiver: ism::receiver,
        generator: Some(ism::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: ism::SUB_ID,
            name: "Sub-GHz sensors",
            group: GROUP,
            blurb: "Sensors on one sub-GHz frequency (433.92 MHz and others) with the rtl_433-style decoders, on a 250 kHz channel",
            default_frequency: 433.92e6,
            sample_rate: ism::SUB_RATE,
            source_rate: 1.0e6,
            bandwidth: 200e3,
            band_center: 0.0,
            audio: false,
            keys: "rtl_433 sensors weather station thermometer hygrometer tpms tyre tire pressure door window remote doorbell energy meter 433 315 868 915 ook ask fsk acurite lacrosse oregon fine offset ecowitt bresser nexus",
        },
        receiver: ism::sub_receiver,
        generator: Some(ism::sub_generator),
    },
    ModeDef {
        info: ModeInfo {
            id: zwave::ID,
            name: "Z-Wave",
            group: GROUP,
            blurb: "Z-Wave smart home networks, nodes and commands (G.9959 R1 / R2 / R3; receive only, S0 / S2 payloads stay encrypted)",
            default_frequency: zwave::DEFAULT_HZ,
            sample_rate: zwave::RATE,
            source_rate: zwave::RATE,
            bandwidth: 1.8e6,
            band_center: 0.0,
            audio: false,
            keys: "z-wave zwave g.9959 smart home 868 908 921 home id node controller switch dimmer sensor lock thermostat r1 r2 r3 s0 s2",
        },
        receiver: zwave::receiver,
        generator: Some(zwave::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: wmbus::ID,
            name: "Wireless M-Bus (meters)",
            group: GROUP,
            blurb: "Wireless M-Bus water, heat, gas and electricity meters (EN 13757-4 S1 / T1 / C1 / R2 at 868 MHz, N and Wize at 169 MHz; AES payloads stay encrypted)",
            default_frequency: wmbus::DEFAULT_HZ,
            sample_rate: wmbus::RATE,
            source_rate: wmbus::RATE,
            bandwidth: 1.6e6,
            band_center: 0.0,
            audio: false,
            keys: "wireless m-bus wmbus mbus en 13757 meter water heat gas electricity heat cost allocator 868 169 s1 t1 c1 r2 n1 wize oms smart meter",
        },
        receiver: wmbus::receiver,
        generator: Some(wmbus::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: ant::ID,
            name: "ANT+ sensors",
            group: GROUP,
            blurb: "ANT+ heart rate straps, power meters, speed / cadence sensors and footpods on 2457 MHz (1 Mbit/s GFSK)",
            default_frequency: ant::proto::CHANNEL_HZ,
            sample_rate: ant::RATE,
            source_rate: ant::RATE,
            bandwidth: 2e6,
            band_center: 0.0,
            audio: false,
            keys: "ant+ ant plus sensor heart rate strap hrm power meter cadence speed footpod garmin wahoo 2457 2.4 ghz fitness cycling",
        },
        receiver: ant::receiver,
        generator: Some(ant::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: nfc::ID,
            name: "NFC / RFID 13.56 MHz",
            group: GROUP,
            blurb: "NFC and 13.56 MHz RFID: ISO 14443 Type A reader and tag frames, REQB / ATQB, ISO 15693 inventory, tag UIDs and NDEF (receive only)",
            default_frequency: nfc::DEFAULT_HZ,
            sample_rate: nfc::RATE,
            source_rate: nfc::RATE,
            bandwidth: 2.4e6,
            band_center: 0.0,
            audio: false,
            keys: "nfc rfid 13.56 iso 14443 15693 mifare ntag type a type b reqa atqa sak uid ndef tag reader contactless",
        },
        receiver: nfc::receiver,
        generator: Some(nfc::generator),
    },
];
