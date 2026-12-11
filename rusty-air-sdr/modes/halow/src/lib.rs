// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes of the C++ folders core/src/halow, core/src/rclink, core/src/xlink and core/src/lorawan: LoRaWAN across a whole
//! channel plan, Wi-Fi HaLow beacons, the radio-control and mesh links (Reticulum, ExpressLRS, MAVLink on SiK radios, FrSky,
//! FlySky, Futaba S-FHSS, Spektrum DSM) and the extra links (wfb-ng, mioty, DECT NR+, NPR-70, WINMOR). Receive only.
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

// Ported index-heavy DSP code reads closest to its source with index loops.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

use rusty_air_sdr_core::{ModeDef, ModeInfo};

pub mod dsp;
pub mod halow;
pub mod lorawan;
pub mod rclink;
pub mod util;
pub mod xlink;

const MESH: &str = "Mesh & LoRa";
const RC: &str = "Radio Control & Drones";
const NETS: &str = "Wireless Networks";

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
            id: rclink::ELRS_ID,
            name: "ExpressLRS",
            group: RC,
            blurb: "ExpressLRS RC links on the 900 MHz LoRa rates: link id, rate and hop index from SYNC frames; RC channels only with your own binding phrase (settings). 2.4 GHz FLRC and long-interleaver LoRa are not decodable. Tune the middle of the hop plan (EU868 866.4 MHz)",
            default_frequency: 866.425e6,
            sample_rate: rclink::WIDE_RATE,
            source_rate: rclink::WIDE_RATE,
            bandwidth: 6.8e6,
            band_center: 0.0,
            audio: false,
            keys: "elrs expresslrs rc drone fpv lora 868 915 433 sync binding phrase hop fhss",
        },
        receiver: || Box::new(rclink::receiver(rclink::ELRS_ID)),
        generator: Some(|| Box::new(rclink::generator(rclink::ELRS_ID))),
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
    ModeDef {
        info: ModeInfo {
            id: xlink::MIOTY_ID,
            name: "mioty",
            group: MESH,
            blurb: "mioty (TS-UNB, ETSI TS 103 357) uplinks: telegram splitting over 24 carriers, all 17 TSMA patterns, header and payload CRC, short address / EUI-64 and packet counter (payload stays encrypted)",
            default_frequency: 868.18e6,
            sample_rate: xlink::mioty::RATE,
            source_rate: 1.0e6,
            bandwidth: 100.0e3,
            band_center: 0.0,
            audio: false,
            keys: "mioty ts-unb tsunb telegram splitting tsma lpwan iot sensor 868 915 etsi ts 103 357 uplink behrtech",
        },
        receiver: || Box::new(xlink::receiver(xlink::MIOTY_ID)),
        generator: Some(|| Box::new(xlink::generator(xlink::MIOTY_ID))),
    },
    ModeDef {
        info: ModeInfo {
            id: xlink::NRPLUS_ID,
            name: "DECT NR+",
            group: MESH,
            blurb: "DECT NR+ (DECT-2020 NR) packets on a 1.728 MHz channel: the physical control channel (turbo coded): network id, transmitter and receiver ids, length, MCS, HARQ",
            default_frequency: 1881.792e6,
            sample_rate: xlink::nrplus::RATE,
            source_rate: 2.4e6,
            bandwidth: 1.6e6,
            band_center: 0.0,
            audio: false,
            keys: "dect nr+ nr plus dect-2020 2020 nr etsi ts 103 636 mesh iot 1.9 ghz 1880 pcc physical control channel",
        },
        receiver: || Box::new(xlink::receiver(xlink::NRPLUS_ID)),
        generator: Some(|| Box::new(xlink::generator(xlink::NRPLUS_ID))),
    },
    ModeDef {
        info: ModeInfo {
            id: xlink::WFB_ID,
            name: "wfb-ng / OpenHD",
            group: RC,
            blurb: "wfb-ng and OpenHD digital FPV video links: 802.11n HT frames injected in monitor mode (MCS 0 - 7), link id, radio port, FEC block and fragment, lost packets (the video is encrypted and stays so)",
            default_frequency: 5805e6,
            sample_rate: xlink::ht::RATE,
            source_rate: 20.0e6,
            bandwidth: 18.0e6,
            band_center: 0.0,
            audio: false,
            keys: "wfb-ng wfb wifibroadcast openhd fpv digital video drone 5.8 ghz 802.11n ht monitor mode injection rtl8812au link port fec",
        },
        receiver: || Box::new(xlink::receiver(xlink::WFB_ID)),
        generator: Some(|| Box::new(xlink::generator(xlink::WFB_ID))),
    },
    ModeDef {
        info: ModeInfo {
            id: xlink::NPR_ID,
            name: "New Packet Radio (NPR-70)",
            group: NETS,
            blurb: "New Packet Radio (NPR-70, F4HDK) on 70 cm: 4GFSK sync words at 50 - 500 ksym/s and the radio network id (the payload is whitened and not read)",
            default_frequency: 437.0e6,
            sample_rate: xlink::NPR_RATE,
            source_rate: 2.4e6,
            bandwidth: 2.0e6,
            band_center: 0.0,
            audio: false,
            keys: "npr npr-70 new packet radio f4hdk 70 cm 430 437 ham ip si4463 4gfsk data network",
        },
        receiver: || Box::new(xlink::receiver(xlink::NPR_ID)),
        generator: Some(|| Box::new(xlink::generator(xlink::NPR_ID))),
    },
    ModeDef {
        info: ModeInfo {
            id: xlink::WINMOR_ID,
            name: "WINMOR",
            group: NETS,
            blurb: "WINMOR HF data (Winlink): frame pilots, the tuning error and the raw frame-type tones (frames cannot be read from the specification)",
            default_frequency: 7.1e6,
            sample_rate: xlink::winmor::RATE,
            source_rate: 2.4e6,
            bandwidth: 3.0e3,
            band_center: 0.0,
            audio: false,
            keys: "winmor winlink hf data email pactor alternative kn6kb pilot 1500 hz usb",
        },
        receiver: || Box::new(xlink::receiver(xlink::WINMOR_ID)),
        generator: Some(|| Box::new(xlink::generator(xlink::WINMOR_ID))),
    },
];
