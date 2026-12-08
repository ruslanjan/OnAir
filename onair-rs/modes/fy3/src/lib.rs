// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: FY-3 AHRPT, FY-3 MPT and the generic HRPT / AHRPT (MetOp). Port of core/src/fy3 and
//! core/src/hrpt. Formats follow SatDump (GPL-3.0, Aang23 and contributors), as the C++ does.

#![allow(clippy::needless_range_loop, clippy::collapsible_if)]

pub mod ccsds;
pub mod demod;
pub mod fy3;
pub mod util;

use onair_core::ModeDef;

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[];
