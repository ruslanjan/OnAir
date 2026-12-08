// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LoRaWAN (all channels): every channel of a regional plan in one wide capture, LoRa and FSK, headers only.

pub mod fsk;
pub mod testsig;
pub mod plan;
pub mod rx;
#[cfg(test)]
mod tests;

use onair_core::ModeId;

pub const ID: ModeId = ModeId("lorawan_all");
pub const RATE: f64 = 4.0e6;
