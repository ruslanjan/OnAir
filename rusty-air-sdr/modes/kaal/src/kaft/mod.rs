// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! KAFT: one-way file transfer of the KAAL family, 1 MHz, 500 kHz or 200 kHz wide (BPSK to 1024-QAM with LDPC 7680, CRC-32 per block).

pub mod frame;
pub mod live;
pub mod rx;
pub mod session;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{ModeDef, ModeId, ModeInfo};

pub const ID: ModeId = ModeId("kaft");

pub const MODE: ModeDef = ModeDef {
    info: ModeInfo {
        id: ID,
        name: "KAFT",
        group: "Kris custom modes",
        blurb: "KAFT: KAAL file transfer, 200 kHz to 1 MHz wide",
        default_frequency: 1290.0e6,
        sample_rate: rx::INPUT_RATE,
        source_rate: rx::INPUT_RATE,
        bandwidth: 1.0e6,
        band_center: 0.0,
        audio: false,
        keys: "kaft kris custom file transfer save",
    },
    receiver: || Box::new(live::KaftRx::new()),
    generator: Some(|| Box::new(signal::KaftGen::new())),
};
