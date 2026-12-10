// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GOES / Meteosat DCS data collection platform reports, and Meteosat HRDCP (port of `core/src/goesdcs/`).

// The CCSDS pieces (randomiser, Reed-Solomon, convolutional code, Viterbi) are the ones of the wxsat crate.
pub use rusty_air_sdr_mode_wxsat::ccsds;
pub mod hrdcp_proto;
pub mod hrdcp_rx;
pub mod hrdcp_tx;
pub mod proto;
pub mod rx;
pub mod tx;

#[cfg(test)]
mod hrdcp_tests;
#[cfg(test)]
mod tests;

/// The rate the receiver works at: the whole 401.7 - 402.1 MHz uplink band.
pub const RATE: f64 = 480_000.0;
pub const DEFAULT_HZ: f64 = 401.9e6;

/// Meteosat HRDCP: the 402.2005 - 402.4345 MHz part of the regional band.
pub const HRDCP_RATE: f64 = 240_000.0;
pub const HRDCP_DEFAULT_HZ: f64 = 402.3e6;
