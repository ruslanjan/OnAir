// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GOES / Meteosat DCS data collection platform reports, and Meteosat HRDCP (port of `core/src/goesdcs/`).

pub mod proto;
pub mod rx;
pub mod tx;

#[cfg(test)]
mod tests;

/// The rate the receiver works at: the whole 401.7 - 402.1 MHz uplink band.
pub const RATE: f64 = 480_000.0;
pub const DEFAULT_HZ: f64 = 401.9e6;
