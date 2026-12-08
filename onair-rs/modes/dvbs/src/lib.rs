// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: DVB-S / DVB-S2 satellite television, DVB-NIP and the TV satellite beacon decoder; and a DVB-S2
//! receiver library (see the README).

#![allow(
    clippy::needless_range_loop,
    clippy::too_many_arguments,
    clippy::type_complexity
)]
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod s1;
pub mod s2;

use onair_core::ModeDef;

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[];

pub mod demod;
pub mod dsp;
pub mod signal;
pub mod spec;

#[cfg(test)]
mod tests;
