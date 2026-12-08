// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: analog TV (PAL, SECAM, NTSC with FM, A2 or NICAM-728 sound),
//! analog FPV video, MAC (D2-MAC / D-MAC) and MUSE.

pub mod atv;
pub mod util;

use onair_core::ModeDef;

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[];
