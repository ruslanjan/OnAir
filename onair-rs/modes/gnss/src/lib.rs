// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: GNSS (GPS L1 C/A receiver: acquisition, tracking, LNAV,
//! ephemeris, pseudoranges and a least-squares position fix).

pub mod codes;
pub mod nav;

use onair_core::ModeDef;

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[];
