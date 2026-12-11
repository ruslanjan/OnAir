// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Cell towers, LTE: the cells around you from what every cell broadcasts in the clear to all phones (3GPP TS
//! 36.211 / 212 / 213 / 331): physical cell id, bandwidth and antenna ports (MIB), and on SI-RNTI the operator
//! (MCC / MNC), tracking area, cell identity and band (SIB1). Nothing addressed to a phone is decoded: a DCI is
//! accepted only when its CRC matches SI-RNTI. Receive only.

pub mod asn;
pub mod phy;
pub mod rx;
pub mod search;
#[cfg(test)]
mod tests;
pub mod testsig;

use rusty_air_sdr_core::ModeId;

pub const LTE: ModeId = ModeId("lte");
/// The channel rate: a 10 MHz carrier (50 RBs) at FFT 1024.
pub const LTE_RATE: f64 = 15.36e6;
