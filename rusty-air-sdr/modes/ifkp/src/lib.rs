// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR mode IFKP (Incremental Frequency Keying Plus, the fldigi keyboard mode): 33 tones, the step between tones is
//! the data, speeds 0.5 / 1.0 / 2.0 found automatically. Port of core/src/ifkp and the IFKP side of core/src/fsq
//! (kbd33, kbd33_station, kbd33_gen). Input: 12 kHz complex baseband, the dial (suppressed carrier) at 0 Hz and the
//! upper sideband audio at positive frequencies (100 .. 3900 Hz searched), as the other HF text modes.

// Numeric code indexes several arrays with one counter, as the C++ it follows.
#![allow(clippy::needless_range_loop)]
// `!(x >= y)` on floats is meant: it is true for NaN as well, which is how bad input is turned away
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod kbd33;
pub mod rx;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{ModeDef, ModeInfo};

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: rx::ID,
        name: "IFKP",
        group: "Amateur - Text Modes",
        blurb: "IFKP (Incremental Frequency Keying Plus) keyboard chat: 33 tones, speeds 0.5, 1.0 and 2.0 found automatically, 14.083 MHz",
        default_frequency: 14.083e6,
        sample_rate: rx::RATE,
        source_rate: 2_400_000.0,
        bandwidth: 3_800.0,
        band_center: 2_000.0,
        audio: false,
        keys: "ifkp incremental frequency keying fldigi keyboard chat mfsk hf amateur digital",
    },
    receiver: rx::receiver,
    generator: Some(rx::generator),
}];
