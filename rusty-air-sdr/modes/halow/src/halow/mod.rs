// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wi-Fi HaLow (802.11ah) network monitor from S1G beacons, receive only.

pub mod chain;
pub mod mac;
pub mod oui;
pub mod phy;
pub mod ppdu;
pub mod rx;
#[cfg(test)]
mod tests;
pub mod testsig;

use rusty_air_sdr_core::ModeId;

pub const ID: ModeId = ModeId("wi_fi_halow_802_11ah");
/// The receiver's input rate: the 1 / 2 / 4 MHz grid, and the 1 / 2 MHz sub-channels at +-0.5 MHz.
pub const RATE: f64 = 4.0e6;
