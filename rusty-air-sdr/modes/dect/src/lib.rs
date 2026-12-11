// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes of the C++ folder core/src/dect: DECT cordless phones and base stations on one carrier (1.152 Mbit/s
//! GFSK bursts): base stations from their beacons (RFPI), the A-field tails, slot activity and a burst log.
//! Receive only; the B-field (voice, encrypted in calls) is not decoded.
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

use rusty_air_sdr_core::{ModeDef, ModeId, ModeInfo};

pub mod proto;
pub mod rx;
pub mod testsig;

#[cfg(test)]
mod tests;

/// The mode id.
pub const ID: ModeId = ModeId("dect_cordless_phones");
/// Receiver input rate: 4 samples per bit.
pub const RATE: f64 = 4.608e6;

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: ID,
        name: "DECT cordless phones",
        group: "Smart Devices & RFID",
        blurb: "DECT cordless phones and base stations on the ten carriers 1881.792 - 1897.344 MHz (Europe; 1.152 Mbit/s GFSK, 10 ms frames of 24 slots): every base station from the beacon it sends every frame, with its RFPI (the manufacturer code and system number inside it), level and the slots it uses, the system information tails and a burst log with base and handset bursts. Activity and signalling only: calls are encrypted and the voice is not decoded, nothing is transmitted. Needs a radio that reaches 1.9 GHz at 5 Msps or more (HackRF, Pluto, LimeSDR, BladeRF, USRP, SDRplay).",
        default_frequency: proto::CARRIER0_MHZ * 1e6,
        sample_rate: RATE,
        source_rate: 5.0e6,
        bandwidth: 1.728e6,
        band_center: 0.0,
        audio: false,
        keys: "dect cordless phone phones base station rfpi gfsk 1.9 ghz 1880 1900 dect 6.0 gap cat-iq handset beacon",
    },
    receiver: || Box::new(rx::DectReceiver::new()),
    generator: Some(|| Box::new(testsig::DectGen::default())),
}];
