// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DJI drones (C++ `core/src/dji`): wideband OFDM burst trains classified by their shape (OcuSync-like, Lightbridge-like,
//! unknown wideband OFDM), and DJI DroneID decoded to the serial number, position, home point and pilot position.

pub mod dsp;
pub mod proto;
pub mod rx;
#[cfg(test)]
mod tests;
pub mod testsig;

use rusty_air_sdr_core::ModeId;

pub const ID: ModeId = ModeId("dji_drones");
pub const RATE: f64 = 20e6;
