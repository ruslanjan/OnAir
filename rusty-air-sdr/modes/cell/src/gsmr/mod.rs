// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GSM-R: GSM base stations (railway GSM-R 921 - 925 MHz and the public GSM 850 / 900, DCS 1800, PCS 1900 bands) from
//! their public broadcast: FCCH, SCH (BSIC, frame number), BCCH System Information 1 - 4 (cell identity, location area,
//! operator, channel lists, access parameters), SI2ter / SI13 headers, and the CCCH load by message kind. Receive only;
//! nothing addressed to a mobile is decoded.

pub mod phy;
pub mod rx;
pub mod si;
#[cfg(test)]
mod tests;
pub mod testsig;

use rusty_air_sdr_core::ModeId;

pub const GSMR: ModeId = ModeId("gsmr");
/// 5 Msps: the whole railway band (921 - 925 MHz) in one capture.
pub const GSMR_RATE: f64 = 5.0e6;
