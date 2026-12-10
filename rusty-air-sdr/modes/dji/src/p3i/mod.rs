// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! PilotAware P3i (C++ `core/src/p3i`): the traffic-awareness broadcast of PilotAware units on 869.525 MHz, 2-FSK 38.4 kbit/s.

pub mod proto;
pub mod rx;
#[cfg(test)]
mod tests;
pub mod testsig;

use rusty_air_sdr_core::ModeId;

pub const ID: ModeId = ModeId("pilotaware_p3i");
/// The receiver's input rate: 8 samples per bit.
pub const RATE: f64 = 307_200.0;
