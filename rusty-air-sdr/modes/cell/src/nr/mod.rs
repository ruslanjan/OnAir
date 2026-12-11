// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! 5G NR cells from the SS/PBCH block: the physical cell id from PSS and SSS, the SSB index (beam) from the PBCH
//! DMRS, and the MIB from the PBCH (polar code, CRC24C), with SS-RSRP, SS-RSRQ and SS-SINR. Only what every cell
//! broadcasts to all phones is decoded; nothing is decrypted. Receive only.

pub mod phy;
pub mod polar;
pub mod rx;
pub mod search;
#[cfg(test)]
mod tests;
pub mod testsig;

use rusty_air_sdr_core::ModeId;

pub const NR: ModeId = ModeId("nr");
/// The channel rate: one 30 kHz SSB (7.2 MHz) at 256 x SCS.
pub const NR_RATE: f64 = 7.68e6;
