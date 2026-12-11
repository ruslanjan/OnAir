// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes of the KAAL family on narrow channels: KAWS (HF weak-signal chat and beacons) and KAPP (packet data).

pub mod kapp;
pub mod kaws;
// The test helpers are the ones of the kaal crate (one source file).
#[cfg(test)]
#[path = "../../kaal/src/testutil.rs"]
mod testutil;

use rusty_air_sdr_core::ModeDef;

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[kaws::MODE, kapp::MODE];
