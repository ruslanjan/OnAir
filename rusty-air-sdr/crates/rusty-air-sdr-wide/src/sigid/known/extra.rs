// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Rows that the C++ table does not have (written by hand for the port).

use super::super::Mod;
use super::{Known, Sync, mb};

/// The extra rows; they go after the converted C++ rows.
pub const EXTRA: &[Known] = &[
    Known {
        // finding N5: a continuous 3600 Bd FSK carrier was "not known", and the
        // C++ said "CubeSat telemetry"; the port decodes this control channel
        name: "Motorola Type II (SmartNet / SmartZone)",
        mode_id: "motorola_type_ii",
        sub_id: "",
        family: "Trunked radio",
        mods: mb(Mod::Fsk2) | mb(Mod::Gmsk),
        module: Mod::Fsk2,
        rates: &[3600.0],
        bw: &[6000.0, 7000.0],
        dev_outer: 0.0,
        duty: 1,
        burst_ms: 0.0,
        period_ms: 0.0,
        sync: Sync::None,
        bands: &[136.0, 174.0, 380.0, 512.0, 806.0, 870.0, 896.0, 941.0],
        note: "outbound signalling words, 3600 bit/s FSK, keyed all the time on a 12.5 / 25 kHz raster",
        tones: 0,
        tone_hz: 0.0,
        source: 0,
    },
    Known {
        // a control channel at 429 MHz read "4FSK 3600 Bd, Motorola Type II": the
        // row was missing (the mode list knew only its width), and the two audio
        // tones of FFSK look like four FSK levels to the level search
        name: "MPT1327 trunking",
        mode_id: "mpt1327_trunking",
        sub_id: "",
        family: "Trunked radio",
        mods: mb(Mod::Fm) | mb(Mod::Fsk4),
        module: Mod::Fm,
        rates: &[1200.0],
        bw: &[6000.0, 8000.0],
        dev_outer: 0.0,
        duty: 0,
        burst_ms: 0.0,
        period_ms: 0.0,
        sync: Sync::None,
        bands: &[68.0, 88.0, 136.0, 174.0, 200.0, 240.0, 300.0, 512.0],
        note: "FFSK 1200 bit/s, audio tones 1200 / 1800 Hz on narrow FM; control channels keyed all the time",
        tones: 2,
        tone_hz: 600.0,
        source: 0,
    },
];
