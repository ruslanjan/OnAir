// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! COSPAS-SARSAT 406 MHz distress beacons, first and second generation (port of `core/src/sarsat/`).

pub mod demod;
pub mod proto;
pub mod rx;
pub mod sgb;
#[cfg(test)]
mod tests;
pub mod tx;

/// The receiver's input rate: 4 samples a chip of the second-generation bursts.
pub const RATE: f64 = 153_600.0;
