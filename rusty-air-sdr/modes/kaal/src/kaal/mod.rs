// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! KAAL: digital voice with a beacon side channel (`core/src/kaal`). Only the beacon is ported: callsign, position, grid, power and a short text
//! in BPSK at 1000 sym/s, 4.5 kHz above the voice channel.

pub mod beacon;
pub mod live;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{ModeDef, ModeId, ModeInfo};

pub const ID: ModeId = ModeId("kaal");
pub const RATE: f64 = 48_000.0;

pub const MODE: ModeDef = ModeDef {
    info: ModeInfo {
        id: ID,
        name: "KAAL",
        group: "Kris custom modes",
        blurb: "KAAL beacon: callsign, position and text, BPSK 1000 sym/s at +4.5 kHz",
        default_frequency: 433.0e6,
        sample_rate: RATE,
        source_rate: 240_000.0,
        bandwidth: 12_000.0,
        band_center: 3_000.0,
        audio: false,
        keys: "kaal kris custom beacon voice position aprs",
    },
    receiver: || Box::new(live::KaalRx::new()),
    generator: Some(|| Box::new(signal::KaalGen::new())),
};
