// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: ATSC 1.0 (8-VSB) terrestrial television.

// signal processing indexes several arrays in step
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]
// `!(x > y)` is meant: it is also true for NaN
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod demod;
pub mod eq;
pub mod fec;
pub mod mh;
pub mod modulator;
pub mod receiver;

#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Generator, ModeDef, ModeInfo, Receiver};

fn atsc_rx() -> Box<dyn Receiver> {
    Box::new(receiver::AtscReceiver::new(receiver::RATE))
}

fn atsc_gen() -> Box<dyn Generator> {
    receiver::generator()
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: receiver::ATSC,
        name: "ATSC",
        group: "TV",
        blurb: "ATSC 1.0, 8-VSB (US, Canada, Mexico, South Korea)",
        default_frequency: 539e6,
        sample_rate: receiver::RATE,
        source_rate: receiver::RATE,
        bandwidth: 6e6,
        band_center: 0.0,
        audio: true,
        keys: "atsc 8vsb 8-vsb vsb psip digital television tv north america usa us canada mexico korea",
    },
    receiver: atsc_rx,
    generator: Some(atsc_gen),
}];
