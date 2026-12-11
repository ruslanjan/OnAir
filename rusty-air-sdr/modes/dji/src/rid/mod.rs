// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Drone Remote ID (C++ `core/src/rid`): ASTM F3411 / ASD-STAN EN 4709-002 Open Drone ID over Bluetooth LE advertising and
//! 802.11b Wi-Fi beacons, from one 20 Msps capture of the 2.4 GHz band.

pub mod ble;
pub mod dsss;
pub mod proto;
pub mod rx;
#[cfg(test)]
mod tests;
pub mod testsig;

use rusty_air_sdr_core::ModeId;

pub const ID: ModeId = ModeId("drone_remote_id");
pub const RATE: f64 = 20e6;
