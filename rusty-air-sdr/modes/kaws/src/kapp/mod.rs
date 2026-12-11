// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! KAPP: the packet mode of the KAAL family, 100 kHz wide (80 ksym/s, BPSK to 1024-QAM with LDPC, bursts with selective repeat).

pub mod burst;
pub mod frame;
pub mod rx;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{ModeDef, ModeInfo};

pub const MODE: ModeDef = ModeDef {
    info: ModeInfo {
        id: rx::ID,
        name: "KAPP",
        group: "Kris custom modes",
        blurb: "KAPP: KAAL packet data, 100 kHz wide",
        default_frequency: 433.0e6,
        sample_rate: frame::RATE,
        source_rate: 1_024_000.0,
        bandwidth: 100_000.0,
        band_center: 0.0,
        audio: false,
        keys: "kapp kris custom packet data message arq",
    },
    receiver: || Box::new(rx::KappRx::new()),
    generator: Some(|| Box::new(signal::KappGen::new())),
};
