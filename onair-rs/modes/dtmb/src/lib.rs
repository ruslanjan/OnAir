// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: DTMB digital terrestrial television (GB 20600-2006), 8 or 6 MHz channels.

// signal processing indexes several arrays in step
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

pub mod defs;
pub mod fft;
pub mod ldpc;
pub mod ldpc_tables;

use onair_core::ModeDef;

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[];
