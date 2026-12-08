// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: ham science (hamsci).
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

pub mod evt;
pub mod evt_gen;
pub mod fsk441;
pub mod iscat;
pub mod jt6m;
pub mod pi4;
pub mod pulsar;
pub mod qrss;
pub mod rio;
pub mod sid;
pub mod throb;
pub mod util;

use onair_core::ModeDef;

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[];
