// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TD-SCDMA (3G TDD, 1.28 Mcps) cells: the downlink pilot's SYNC-DL code (the code group), the cell parameter
//! (scrambling code and midamble) from time slot 0, the frame parity and the P-CCPCH position from the SYNC-DL phase
//! quadruples, level and carrier offset. Receive only; the broadcast channel is not decoded.

pub mod phy;
pub mod rx;
pub mod tables;
#[cfg(test)]
mod tests;
pub mod testsig;

use rusty_air_sdr_core::ModeId;

pub const TDSCDMA: ModeId = ModeId("td_scdma_cells");
