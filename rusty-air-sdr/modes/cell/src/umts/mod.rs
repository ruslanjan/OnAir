// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! UMTS (3G) cells in a 5 MHz channel, from the synchronisation channels and the pilot: primary scrambling code, code
//! group, Ec/Io, level and carrier offset, and from the broadcast channel the operator and the cell identity.
//! Receive only.

pub mod bch;
pub mod cell;
pub mod rx;
pub mod ssc;
#[cfg(test)]
mod tests;
pub mod testsig;

use rusty_air_sdr_core::ModeId;

pub const UMTS: ModeId = ModeId("umts");
pub const UMTS_RATE: f64 = 7.68e6;
