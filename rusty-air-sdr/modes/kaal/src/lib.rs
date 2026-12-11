// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes of the KAAL family on wide channels: KAAL (digital voice and beacon), KAFT (file transfer), KAVB (video link), KAIT (pictures).
//! The `kris` module holds the code shared by the whole family (also used by KAPP in `rusty-air-sdr-mode-kaws`).

pub mod kaal;
pub mod kaft;
pub mod kait;
pub mod kavb;
pub mod kris;
#[cfg(test)]
mod testutil;

use rusty_air_sdr_core::ModeDef;

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[kaal::MODE, kaft::MODE, kavb::MODE, kait::MODE];
