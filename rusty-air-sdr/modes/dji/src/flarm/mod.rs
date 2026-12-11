// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FLARM (C++ `core/src/flarm`): glider and light-aircraft collision-avoidance broadcasts on 868.2 and 868.4 MHz, old
//! protocol (V6) decoded with the public key scheme, the newer protocol only counted.

pub mod proto;
pub mod rx;
#[cfg(test)]
mod tests;
pub mod testsig;

use rusty_air_sdr_core::ModeId;

pub const ID: ModeId = ModeId("flarm");
/// The receiver's input rate (8 samples per chip), centred on 868.3 MHz.
pub const RATE: f64 = 800_000.0;
