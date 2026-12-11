// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! KAVB: the KAAL video link, 1 to 2 MHz wide (700 to 1400 ksym/s, 16- or 64-QAM with LDPC, packets in FEC groups). No video decoder.

pub mod av;
pub mod live;
pub mod phy;
pub mod rx;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{ModeDef, ModeId, ModeInfo};

pub const ID: ModeId = ModeId("kavb");

pub const MODE: ModeDef = ModeDef {
    info: ModeInfo {
        id: ID,
        name: "KAVB",
        group: "Kris custom modes",
        blurb: "KAVB: KAAL video link, 1-2 MHz wide (no video decoder in this build)",
        default_frequency: 1290.0e6,
        sample_rate: live::INPUT_RATE,
        source_rate: live::INPUT_RATE,
        bandwidth: 2.0e6,
        band_center: 0.0,
        audio: false,
        keys: "kavb kris custom video link packets",
    },
    receiver: || Box::new(live::KavbRx::new()),
    generator: Some(|| Box::new(signal::KavbGen::new())),
};
