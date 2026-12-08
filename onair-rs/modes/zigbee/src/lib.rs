// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes on IEEE 802.15.4 and other low-power IoT radios: Zigbee / 802.15.4 and Thread (2.4 GHz O-QPSK and the
//! sub-GHz BPSK PHYs). Receive only; nothing is decrypted beyond what the C++ app does.
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

// Ported index-heavy DSP code reads closest to its source with index loops.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

use onair_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};

pub mod ieee154;
pub mod util;

const MESH: &str = "Mesh & LoRa";

pub const ZIGBEE: ModeId = ModeId("zigbee");
pub const THREAD: ModeId = ModeId("thread");
/// The 802.15.4 receivers run at 4 Msps (one 2 MHz channel; the sub-GHz BPSK channels fit too).
pub const IEEE154_RATE: f64 = 4.0e6;

fn zigbee_rx() -> Box<dyn Receiver> {
    Box::new(ieee154::rx::Ieee154Receiver::new(
        ZIGBEE,
        false,
        IEEE154_RATE,
    ))
}
fn zigbee_gen() -> Box<dyn Generator> {
    let cfg = ieee154::testsig::GenConfig::new(IEEE154_RATE, ieee154::testsig::zigbee_schedule());
    Box::new(ieee154::testsig::Ieee154Gen::new(ZIGBEE, cfg))
}
fn thread_rx() -> Box<dyn Receiver> {
    Box::new(ieee154::rx::Ieee154Receiver::new(
        THREAD,
        true,
        IEEE154_RATE,
    ))
}
fn thread_gen() -> Box<dyn Generator> {
    let cfg = ieee154::testsig::GenConfig::new(IEEE154_RATE, ieee154::testsig::thread_schedule());
    Box::new(ieee154::testsig::Ieee154Gen::new(THREAD, cfg))
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: ZIGBEE,
            name: "Zigbee / 802.15.4",
            group: MESH,
            blurb: "Zigbee / 802.15.4: networks and devices from the headers every sniffer sees (receive only, no decryption; needs a fast 2.4 GHz radio)",
            default_frequency: 2405.0e6,
            sample_rate: IEEE154_RATE,
            source_rate: IEEE154_RATE,
            bandwidth: 2.0e6,
            band_center: 0.0,
            audio: false,
            keys: "zigbee 802.15.4 ieee 802154 thread zigbee3 zha hue ikea tradfri aqara xiaomi lumi smartthings pan coordinator router o-qpsk 2405 2.4 ghz iot sensor smart home mesh channel 11 15 20 25 26 beacon 868 915 bpsk",
        },
        receiver: zigbee_rx,
        generator: Some(zigbee_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: THREAD,
            name: "Thread",
            group: MESH,
            blurb: "Thread: networks and devices from beacons and 802.15.4 headers, 6LoWPAN where sent in the clear (receive only, encrypted traffic is shown as encrypted; needs a fast 2.4 GHz radio)",
            default_frequency: 2405.0e6,
            sample_rate: IEEE154_RATE,
            source_rate: IEEE154_RATE,
            bandwidth: 2.0e6,
            band_center: 0.0,
            audio: false,
            keys: "thread openthread matter 802.15.4 ieee 802154 6lowpan mle meshcop border router nest google apple homepod eero smart home mesh ipv6 network name o-qpsk 2405 2.4 ghz iot sensor channel 11 15 20 25 26 beacon",
        },
        receiver: thread_rx,
        generator: Some(thread_gen),
    },
];
