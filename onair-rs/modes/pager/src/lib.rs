// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: pagers. FLEX (1600/2, 3200/2, 3200/4, 6400/4), Multitone Paging (a detector) and MOBITEX. POCSAG is in `onair-modes`.

pub mod flex;
pub mod mobitex;
pub mod multitone;
#[cfg(test)]
mod testutil;
pub mod util;

use onair_core::ModeDef;

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[flex::MODE, multitone::MODE, mobitex::MODE];
