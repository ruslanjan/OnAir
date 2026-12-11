// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes of the nRF24 crate: the nRF24L01 Enhanced ShockBurst sniffer (port of core/src/nrf24) and the TBS
//! Crossfire identifier (port of the Crossfire part of core/src/rclink, on the burst finder of rusty-air-sdr-mode-halow).

// Numeric code indexes several arrays with one counter, as the C++ it follows.
#![allow(clippy::needless_range_loop)]
// `!(x >= y)` on floats is meant: it is true for NaN as well, which is how bad input is turned away
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod crossfire;
pub mod esp32;
pub mod proto;
pub mod rx;
#[cfg(test)]
mod tests;
pub mod testsig;
#[cfg(test)]
mod xf_tests;

use rusty_air_sdr_core::{ModeDef, ModeInfo};

const RC: &str = "Radio Control & Drones";

/// The default test signal: the seven test frames at 1 Mbit/s, 2 Mbit/s and 250 kbit/s in turn, Eb/N0 20 dB
/// (of the 2 Mbit/s frames; the slower ones are 3 and 9 dB stronger), the carrier 50 kHz off.
pub fn nrf24_generator() -> testsig::Nrf24Gen {
    let mut c = testsig::GenConfig::new(rx::RATE);
    c.frames = testsig::test_frames(2);
    c.rates = vec![1000, 2000, 250];
    c.rate_kbps = 2000;
    c.ebn0_db = 20.0;
    c.cfo_hz = 50e3;
    testsig::Nrf24Gen::new(rx::ID, c)
}

/// The default Crossfire test signal: the 915 MHz paired plan heard at 915 MHz, 30 dB in the burst width.
pub fn crossfire_generator() -> crossfire::XfGen {
    crossfire::XfGen::new(crossfire::XfConfig::new(915.0e6, crossfire::RATE))
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: rx::ID,
            name: "nRF24L01 (needs a user test)",
            group: RC,
            blurb: "nRF24L01: Enhanced ShockBurst frames of mice, sensors and remotes on one 2.4 GHz channel (needs a 2.4 GHz SDR)",
            default_frequency: 2402.0e6,
            sample_rate: rx::RATE,
            source_rate: rx::RATE,
            bandwidth: 2.6e6,
            band_center: 0.0,
            audio: false,
            keys: "nrf24 nrf24l01 nrf24l01+ enhanced shockburst esb 2.4 ghz gfsk mouse keyboard logitech unifying sniffer address crc sensor remote rc toy 250 kbit 1 mbit 2 mbit marc newlin mousejack",
        },
        receiver: || Box::new(rx::Nrf24Receiver::new(rx::RATE)),
        generator: Some(|| Box::new(nrf24_generator())),
    },
    ModeDef {
        info: ModeInfo {
            id: crossfire::ID,
            name: "TBS Crossfire",
            group: RC,
            blurb: "TBS Crossfire 868 / 915 MHz long-range RC link, identification and measurements only: the 150 Hz FSK mode is recognised from its hop pattern (6.67 ms hops on a 260 kHz grid); band, hop channels, packet rate and level. No packet is decoded (the radio protocol is not published)",
            default_frequency: 915.0e6,
            sample_rate: crossfire::RATE,
            source_rate: crossfire::RATE,
            bandwidth: 8.0e6,
            band_center: 0.0,
            audio: false,
            keys: "tbs crossfire crsf 868 915 long range rc link fpv drone radio control hopping fsk 150 hz",
        },
        receiver: || Box::new(crossfire::CrossfireReceiver::new(crossfire::RATE)),
        generator: Some(|| Box::new(crossfire_generator())),
    },
];
