// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: ATSC 3.0 (NextGen TV).

// signal processing indexes several arrays in step
#![allow(
    clippy::needless_range_loop,
    clippy::too_many_arguments,
    clippy::type_complexity
)]
// `!(x > y)` is meant: it is also true for NaN
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod alp;
pub mod bb;
pub mod bch;
pub mod bicm;
pub mod bootstrap;
pub mod fft;
pub mod frame;
pub mod ip;
pub mod l1;
pub mod ldpc;
pub mod ofdm;
pub mod preamble;
pub mod remux;
pub mod route;
pub mod subframe;
pub mod sync;
pub mod tables;
pub mod ti;
pub mod util;

use onair_core::ModeDef;

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[];
