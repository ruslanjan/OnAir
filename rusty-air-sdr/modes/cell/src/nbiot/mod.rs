// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! NB-IoT cells (LTE narrowband IoT, one 180 kHz carrier): the cell id from NPSS / NSSS, the MIB-NB from the NPBCH
//! (operation mode, SIB1 scheduling, access barring) and SIB1-NB from the NPDSCH (operator, tracking area, cell
//! identity, band). Every UE-specific channel, the uplink and user data are never decoded. Receive only.

pub mod phy;
pub mod rx;
pub mod search;
#[cfg(test)]
mod tests;
pub mod testsig;

use rusty_air_sdr_core::ModeId;

pub const NBIOT: ModeId = ModeId("nbiot");
pub const NBIOT_RATE: f64 = 240_000.0;
