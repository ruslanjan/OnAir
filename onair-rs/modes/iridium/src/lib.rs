// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: Iridium, Inmarsat Aero, Inmarsat-C and Inmarsat (all carriers).
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

use onair_core::ModeDef;

pub mod acarspos;
pub mod iridium;
pub mod util;

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[];
