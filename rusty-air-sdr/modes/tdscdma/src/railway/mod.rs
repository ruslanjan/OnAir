// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! KLW (end-of-train) and TDCS (train dispatch) messages of the Chinese railway CIR: 1200 bit/s FFSK on an FM
//! channel, BCH(26,16) words and a CRC-16. Receive only.

pub mod modem;
pub mod proto;
pub mod rx;
#[cfg(test)]
mod tests;
pub mod testsig;

use rusty_air_sdr_core::ModeId;

pub const KLW: ModeId = ModeId("klw");
pub const TDCS: ModeId = ModeId("tdcs");
/// The receivers' input rate.
pub const RAILWAY_RATE: f64 = 48_000.0;
