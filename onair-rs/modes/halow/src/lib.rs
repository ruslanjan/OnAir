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
pub mod rclink;
pub mod util;

const MESH: &str = "Mesh & LoRa";
const RC: &str = "Radio Control & Drones";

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
    ModeDef {
        info: ModeInfo {
            id: rclink::RETICULUM_ID,
            name: "Reticulum (RNode)",
            group: MESH,
            blurb: "Reticulum over RNode LoRa: announces (destination, name hash, Ed25519 signature checked), links and data packets; SF7 - SF11, 62.5 / 125 / 250 kHz searched (receive only, no decryption)",
            default_frequency: 869.525e6,
            sample_rate: rclink::RETICULUM_RATE,
            source_rate: rclink::RETICULUM_RATE,
            bandwidth: 0.8e6,
            band_center: 0.0,
            audio: false,
            keys: "reticulum rnode rns lora mesh nomadnet nomad network lxmf sideband announce destination identity ed25519 868 433 915",
        },
        receiver: || Box::new(rclink::receiver(rclink::RETICULUM_ID)),
        generator: Some(|| Box::new(rclink::generator(rclink::RETICULUM_ID))),
    },
    ModeDef {
        info: ModeInfo {
            id: rclink::SIK_ID,
            name: "MAVLink (SiK radio)",
            group: RC,
            blurb: "MAVLink v1 / v2 telemetry on SiK / 3DR / RFD900 radios: every air speed searched, plain and Golay coded packets, net id, message names, GPS position, battery and altitude",
            default_frequency: 433.5e6,
            sample_rate: rclink::SIK_RATE,
            source_rate: rclink::SIK_RATE,
            bandwidth: 2.0e6,
            band_center: 0.0,
            audio: false,
            keys: "mavlink sik 3dr rfd900 telemetry radio ardupilot px4 drone uav gcs mission planner qgroundcontrol gps position heartbeat 433 915 868 golay net id",
        },
        receiver: || Box::new(rclink::receiver(rclink::SIK_ID)),
        generator: Some(|| Box::new(rclink::generator(rclink::SIK_ID))),
    },
    ModeDef {
        info: ModeInfo {
            id: rclink::FRSKY_ID,
            name: "FrSky RC (D8 / D16)",
            group: RC,
            blurb: "FrSky D8 and D16 (ACCST / ACCESS-style X) 2.4 GHz RC links: transmitter id, channel values (D8), hop index and CRC checked frames",
            default_frequency: 2440e6,
            sample_rate: rclink::WIDE_RATE,
            source_rate: rclink::WIDE_RATE,
            bandwidth: 7.0e6,
            band_center: 0.0,
            audio: false,
            keys: "frsky d8 d16 accst x rc radio control taranis cc2500 2.4 ghz hopping transmitter receiver model aircraft drone",
        },
        receiver: || Box::new(rclink::receiver(rclink::FRSKY_ID)),
        generator: Some(|| Box::new(rclink::generator(rclink::FRSKY_ID))),
    },
    ModeDef {
        info: ModeInfo {
            id: rclink::FLYSKY_ID,
            name: "FlySky RC (AFHDS / 2A)",
            group: RC,
            blurb: "FlySky AFHDS and AFHDS 2A 2.4 GHz RC links: transmitter and receiver ids, the channel values",
            default_frequency: 2440e6,
            sample_rate: rclink::WIDE_RATE,
            source_rate: rclink::WIDE_RATE,
            bandwidth: 7.0e6,
            band_center: 0.0,
            audio: false,
            keys: "flysky afhds afhds2a 2a fs-i6 a7105 rc radio control 2.4 ghz hopping transmitter channels model",
        },
        receiver: || Box::new(rclink::receiver(rclink::FLYSKY_ID)),
        generator: Some(|| Box::new(rclink::generator(rclink::FLYSKY_ID))),
    },
    ModeDef {
        info: ModeInfo {
            id: rclink::SFHSS_ID,
            name: "Futaba RC (S-FHSS)",
            group: RC,
            blurb: "Futaba S-FHSS 2.4 GHz RC link: transmitter id, hop channel and hop code, the channel values (CRC checked)",
            default_frequency: 2440e6,
            sample_rate: rclink::WIDE_RATE,
            source_rate: rclink::WIDE_RATE,
            bandwidth: 7.0e6,
            band_center: 0.0,
            audio: false,
            keys: "futaba s-fhss sfhss fhss rc radio control cc2500 2.4 ghz hopping transmitter channels model",
        },
        receiver: || Box::new(rclink::receiver(rclink::SFHSS_ID)),
        generator: Some(|| Box::new(rclink::generator(rclink::SFHSS_ID))),
    },
    ModeDef {
        info: ModeInfo {
            id: rclink::DSM_ID,
            name: "Spektrum RC (DSM2 / DSMX)",
            group: RC,
            blurb: "Spektrum DSM2 and DSMX 2.4 GHz RC links: DSSS 1 Mchip/s, all 40 code sets searched, transmitter id, DSM2 or DSMX from the hop channel, the channel values",
            default_frequency: 2440e6,
            sample_rate: rclink::WIDE_RATE,
            source_rate: rclink::WIDE_RATE,
            bandwidth: 7.0e6,
            band_center: 0.0,
            audio: false,
            keys: "spektrum dsm dsm2 dsmx dsss cyrf6936 rc radio control 2.4 ghz hopping transmitter channels model aircraft",
        },
        receiver: || Box::new(rclink::receiver(rclink::DSM_ID)),
        generator: Some(|| Box::new(rclink::generator(rclink::DSM_ID))),
    },
];
