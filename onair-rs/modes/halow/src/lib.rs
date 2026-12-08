// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes of the C++ folders core/src/halow, core/src/rclink, core/src/xlink and core/src/lorawan: LoRaWAN across a whole
//! channel plan, Wi-Fi HaLow beacons, the radio-control and mesh links (Reticulum, ExpressLRS, MAVLink on SiK radios, FrSky,
//! FlySky, Futaba S-FHSS, Spektrum DSM) and the extra links (wfb-ng, mioty, DECT NR+, NPR-70, WINMOR). Receive only.
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

// Ported index-heavy DSP code reads closest to its source with index loops.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

use onair_core::{ModeDef, ModeInfo};

pub mod dsp;
pub mod halow;
pub mod lorawan;
pub mod util;

const MESH: &str = "Mesh & LoRa";

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: halow::ID,
            name: "Wi-Fi HaLow (802.11ah)",
            group: MESH,
            blurb: "Wi-Fi HaLow / 802.11ah: the long-range sub-GHz networks around you from their beacons (receive only, no decryption)",
            default_frequency: 864.5e6,
            sample_rate: halow::RATE,
            source_rate: halow::RATE,
            bandwidth: 4.0e6,
            band_center: 0.0,
            audio: false,
            keys: "wifi halow 802.11ah s1g sub-ghz sub ghz 868 915 863 902 928 long range iot sensor camera ssid bssid network beacon 1 mhz 2 mhz 4 mhz 8 mhz 16 mhz s1g wi-fi",
        },
        receiver: || Box::new(halow::rx::HalowReceiver::new(halow::RATE)),
        generator: Some(|| {
            Box::new(halow::testsig::HalowGen::new(halow::testsig::GenCfg::new(
                halow::RATE,
            )))
        }),
    },
    ModeDef {
        info: ModeInfo {
            id: lorawan::ID,
            name: "LoRaWAN (all channels)",
            group: MESH,
            blurb: "LoRaWAN (all channels): every channel of a regional plan at once (EU868, US915, AU915, AS923-1..4, EU433; 125 / 250 / 500 kHz, SF7 - SF12, gateway downlinks on inverted IQ, the FSK channel), headers only",
            default_frequency: 868.3e6,
            sample_rate: lorawan::RATE,
            source_rate: lorawan::RATE,
            bandwidth: 3.5e6,
            band_center: 0.0,
            audio: false,
            keys: "lorawan lora wan all channels plan eu868 us915 au915 as923 eu433 gateway devaddr deveui join iot ttn helium chirpstack wide capture multichannel fsk gfsk dr7 50 kbit 868.8",
        },
        receiver: || Box::new(lorawan::rx::LorawanReceiver::new(lorawan::RATE)),
        generator: Some(|| {
            Box::new(lorawan::testsig::LwGen::new(
                lorawan::testsig::GenCfg::for_plan(lorawan::plan::EU868, lorawan::RATE),
            ))
        }),
    },
];
