// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: Globalstar, an activity monitor of the L-band terminal uplink (port of C++ core/src/globalstar).
//! Receive only: power, occupancy and Doppler of the 13 CDMA channels; the spread and encrypted content is not decoded.

pub mod rx;
pub mod synth;
pub use rusty_air_sdr_dsp::noise as util;

#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Generator, ModeDef, ModeInfo, Receiver};

/// The receiver's input rate (as the C++ tuning: 10 Msps covers 7 of the 13 channels).
pub const RATE: f64 = 10_000_000.0;

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: rx::ID,
        name: "Globalstar",
        group: "Mobile & Data Satellites",
        blurb: "Globalstar: channel activity and Doppler (content is not decoded)",
        default_frequency: rx::DEFAULT_DIAL_HZ,
        sample_rate: RATE,
        source_rate: RATE,
        bandwidth: 10_000_000.0,
        band_center: 0.0,
        audio: false,
        keys: "globalstar gstar satellite phone iot l-band 1610 1618 1626 cdma doppler occupancy activity spot",
    },
    receiver: || -> Box<dyn Receiver> { Box::new(rx::GlobalstarRx::new(RATE)) },
    generator: Some(|| -> Box<dyn Generator> {
        Box::new(synth::GlobalstarGen::new(RATE, synth::GenConfig::default()))
    }),
}];
