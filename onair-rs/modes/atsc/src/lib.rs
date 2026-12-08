// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: ATSC 1.0 (8-VSB) terrestrial television.

#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

pub mod fec;

use onair_core::ModeDef;

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[];
