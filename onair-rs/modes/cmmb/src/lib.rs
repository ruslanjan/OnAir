// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: CMMB (China Mobile Multimedia Broadcasting, GY/T 220.1-2006).

#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

pub mod defs;
pub mod fec;
pub mod ldpc;
pub mod tables;
pub mod tx;
pub mod signal;
pub mod ofdm;
pub mod chain;

use onair_core::ModeDef;

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[];
