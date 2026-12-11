// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! KAWS: the HF weak-signal chat and beacon mode of the KAAL family (2.4 kHz, upper sideband). Physical layer: `rust/rusty_air_sdr_kaws`.

pub mod dsp;
pub mod frame;
pub mod rx;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{ModeDef, ModeInfo};

pub const MODE: ModeDef = ModeDef {
    info: ModeInfo {
        id: rx::ID,
        name: "KAWS",
        group: "Kris custom modes",
        blurb: "KAWS: HF weak-signal chat and beacons, 2.4 kHz",
        default_frequency: 14.1e6,
        sample_rate: dsp::RATE,
        source_rate: 2_400_000.0,
        bandwidth: 2400.0,
        band_center: 1500.0,
        audio: false,
        keys: "kaws kris custom hf weak signal chat beacon ssb usb slot utc chirp lattice",
    },
    receiver: || Box::new(rx::KawsRx::new()),
    generator: Some(|| Box::new(signal::KawsGen::new())),
};
