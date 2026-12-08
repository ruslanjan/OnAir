// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: Inmarsat BGAN (ETSI TS 102 744 Family SL) forward bearers. Receive only: carriers, bearer
//! types, spot beams, satellites and network from the broadcast signalling; no user data, no subscriber
//! identity.

#![allow(clippy::needless_range_loop)]

pub mod demod;
pub mod generator;
pub mod phy;
pub mod sig;
mod tables_index;

use onair_core::{ModeDef, ModeId};

/// The mode id.
pub const ID: ModeId = ModeId("inmarsat_bgan");
/// Receiver input rate.
pub const RATE: f64 = 2_000_000.0;

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[];

#[cfg(test)]
mod tests;
