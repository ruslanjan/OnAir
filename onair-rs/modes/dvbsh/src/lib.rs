// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: DVB-SH (ETSI EN 302 583), the OFDM form SH-A and the TDM form SH-B.

#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

pub mod fec;

use onair_core::ModeDef;

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[];
