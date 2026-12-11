// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! KAIT: pictures in bursts of about 10 s, 190 kHz wide (158 ksym/s, layered BPSK to 64-QAM with LDPC, an embedded wavelet picture code).

pub mod codec;
pub mod frame;
pub mod live;
pub mod rx;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{ModeDef, ModeId, ModeInfo};

pub const ID: ModeId = ModeId("kait");

pub const MODE: ModeDef = ModeDef {
    info: ModeInfo {
        id: ID,
        name: "KAIT",
        group: "Kris custom modes",
        blurb: "KAIT: pictures in 10 s bursts, 190 kHz wide",
        default_frequency: 433.0e6,
        sample_rate: frame::RATE,
        source_rate: 1_000_000.0,
        bandwidth: 200_000.0,
        band_center: 0.0,
        audio: false,
        keys: "kait kris custom picture image burst",
    },
    receiver: || Box::new(live::KaitRx::new()),
    generator: Some(|| Box::new(signal::KaitGen::new())),
};
