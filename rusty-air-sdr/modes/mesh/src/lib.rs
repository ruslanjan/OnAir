// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes on LoRa: Meshtastic, MeshCore, LoRa APRS, MeshCom and LoRaWAN. One LoRa physical layer (chirp sync, SF5 - SF12,
//! any bandwidth the sample rate allows, coding rates 4/5 - 4/8, explicit header, CRC, soft decoding) under five packet layers.
//! Receive only: Meshtastic channels are decrypted with the public default key (AES-CTR) and the keys the user adds, MeshCore
//! group channels with the Public key, user keys and (optionally) the directory of public hashtag channels; LoRaWAN payloads
//! stay encrypted (headers only).
//!
//! The LoRa PHY follows tapparelj/gr-lora_sdr (EPFL, GPL-3.0) and the paper by Tapparel et al. (2020); the packet formats come
//! from meshtastic/firmware and protobufs (GPL-3.0), meshcore-dev/MeshCore (MIT), the LoRa APRS iGate / tracker firmware
//! (GPL-3.0), icssw-org/MeshCom-Firmware (MIT) and the LoRaWAN specifications; the channel directory from
//! marcelverdult/meshcore-channels (CC0-1.0). See the repository's THIRD_PARTY.md.
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

// Ported index-heavy DSP code reads closest to its source with index loops.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

use rusty_air_sdr_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};

pub mod crypto;
pub mod directory;
pub mod phy;
pub mod presets;
pub mod proto;
pub mod rx;
pub mod testsig;

#[cfg(test)]
mod tests;

use presets::Proto;
use rx::{MeshReceiver, ModeCfg};

pub const MESHTASTIC: ModeCfg = ModeCfg {
    id: ModeId("meshtastic"),
    proto: Proto::Meshtastic,
    rate: 2.0e6,
    default_hz: 869.525e6,
};
pub const MESHCORE: ModeCfg = ModeCfg {
    id: ModeId("meshcore"),
    proto: Proto::MeshCore,
    rate: 2.0e6,
    default_hz: 869.618e6,
};
pub const LORA_APRS: ModeCfg = ModeCfg {
    id: ModeId("lora_aprs"),
    proto: Proto::LoraAprs,
    rate: 500e3,
    default_hz: 433.775e6,
};
pub const MESHCOM: ModeCfg = ModeCfg {
    id: ModeId("meshcom"),
    proto: Proto::MeshCom,
    rate: 1.0e6,
    default_hz: 433.175e6,
};
pub const LORAWAN: ModeCfg = ModeCfg {
    id: ModeId("lorawan"),
    proto: Proto::Lorawan,
    rate: 1.0e6,
    default_hz: 868.3e6,
};

fn rx_of(c: ModeCfg) -> Box<dyn Receiver> {
    Box::new(MeshReceiver::new(c))
}
fn gen_of(c: ModeCfg) -> Box<dyn Generator> {
    Box::new(testsig::MeshGen::new(c, testsig::GenOpts::default()))
}

const MESH: &str = "Mesh & LoRa";
const HAM: &str = "Amateur - Voice & Packet";

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: LORAWAN.id,
            name: "LoRaWAN",
            group: MESH,
            blurb: "LoRaWAN monitor, EU868 (868.1 / 868.3 / 868.5 MHz) or US915, SF7 - SF12: message types, DevAddr and network, frame counters, MAC commands, join requests (only the clear headers; payloads stay encrypted)",
            default_frequency: LORAWAN.default_hz,
            sample_rate: LORAWAN.rate,
            source_rate: LORAWAN.rate,
            bandwidth: 600e3,
            band_center: 0.0,
            audio: false,
            keys: "lorawan lora wan iot ttn the things network helium chirpstack gateway devaddr deveui join 868 915 sensor",
        },
        receiver: || rx_of(LORAWAN),
        generator: Some(|| gen_of(LORAWAN)),
    },
    ModeDef {
        info: ModeInfo {
            id: MESHTASTIC.id,
            name: "Meshtastic",
            group: MESH,
            blurb: "Meshtastic LoRa mesh messages, positions and telemetry (868 and 915 MHz bands, and 2.4 GHz LoRa)",
            default_frequency: MESHTASTIC.default_hz,
            sample_rate: MESHTASTIC.rate,
            source_rate: MESHTASTIC.rate,
            bandwidth: 250e3,
            band_center: 0.0,
            audio: false,
            keys: "meshtastic mesh lora longfast aes default key node position telemetry lora_24 2.4 ghz",
        },
        receiver: || rx_of(MESHTASTIC),
        generator: Some(|| gen_of(MESHTASTIC)),
    },
    ModeDef {
        info: ModeInfo {
            id: MESHCORE.id,
            name: "MeshCore",
            group: MESH,
            blurb: "MeshCore LoRa mesh adverts and messages (868 and 915 MHz bands, and 2.4 GHz LoRa)",
            default_frequency: MESHCORE.default_hz,
            sample_rate: MESHCORE.rate,
            source_rate: MESHCORE.rate,
            bandwidth: 62.5e3,
            band_center: 0.0,
            audio: false,
            keys: "meshcore mesh lora advert public channel hashtag repeater companion",
        },
        receiver: || rx_of(MESHCORE),
        generator: Some(|| gen_of(MESHCORE)),
    },
    ModeDef {
        info: ModeInfo {
            id: LORA_APRS.id,
            name: "LoRa APRS",
            group: HAM,
            blurb: "LoRa APRS on 70 cm, 433.775 MHz in Europe (SF12, 125 kHz)",
            default_frequency: LORA_APRS.default_hz,
            sample_rate: LORA_APRS.rate,
            source_rate: 1.0e6,
            bandwidth: 125e3,
            band_center: 0.0,
            audio: false,
            keys: "lora aprs 433 igate tracker",
        },
        receiver: || rx_of(LORA_APRS),
        generator: Some(|| gen_of(LORA_APRS)),
    },
    ModeDef {
        info: ModeInfo {
            id: MESHCOM.id,
            name: "MeshCom",
            group: HAM,
            blurb: "MeshCom LoRa nodes on 70 cm, 433.175 MHz in Europe",
            default_frequency: MESHCOM.default_hz,
            sample_rate: MESHCOM.rate,
            source_rate: MESHCOM.rate,
            bandwidth: 250e3,
            band_center: 0.0,
            audio: false,
            keys: "meshcom lora mesh 433",
        },
        receiver: || rx_of(MESHCOM),
        generator: Some(|| gen_of(MESHCOM)),
    },
];
