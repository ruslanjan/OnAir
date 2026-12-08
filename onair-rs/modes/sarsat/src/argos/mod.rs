// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Argos: PTT-A2 platform uplink bursts at 401.65 MHz and the 465.9875 MHz satellite downlink (port of `core/src/argos/`).

pub mod demod;
pub mod proto;
pub mod rx;
pub mod tx;

#[cfg(test)]
mod tests;

pub const RATE: f64 = rx::RATE;
