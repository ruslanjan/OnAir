// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: GNSS. A GPS L1 C/A receiver: FFT acquisition, FLL / PLL / DLL
//! tracking, bit and frame sync, LNAV subframes, ephemeris, ionosphere and UTC,
//! pseudoranges and a least-squares position, velocity and time fix; a
//! satellite table and a sky plot. The test signal simulates a sky of GPS
//! satellites seen from a known place.

pub mod acq;
pub mod codes;
pub mod nav;
pub mod rx;
pub mod sim;
pub mod sky;
pub mod solve;
pub mod track;

#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{ModeDef, ModeId, ModeInfo};

/// The id of the GNSS mode.
pub const ID: ModeId = ModeId("gnss");

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: ID,
        name: "GNSS",
        group: "Navigation",
        blurb: "GNSS: satellite tracking and position fix (GPS L1 C/A), needs an active antenna",
        default_frequency: 1_575.42e6,
        sample_rate: acq::FS,
        source_rate: 2_400_000.0,
        bandwidth: 2_046_000.0,
        band_center: 0.0,
        audio: false,
        keys: "gnss gps l1 c/a navstar satellite navigation position fix sky plot ephemeris pseudorange 1575.42",
    },
    receiver: || Box::new(rx::GpsRx::new()),
    generator: Some(|| Box::new(sim::GpsGen::new())),
}];
