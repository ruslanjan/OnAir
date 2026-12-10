// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LoRaWAN (all channels): every channel of a regional plan in one wide capture, LoRa and FSK, headers only.

pub mod fsk;
pub mod plan;
pub mod rx;
#[cfg(test)]
mod tests;
pub mod testsig;

use rusty_air_sdr_core::ModeId;

pub const ID: ModeId = ModeId("lorawan_all_channels");
pub const RATE: f64 = 4.0e6;
