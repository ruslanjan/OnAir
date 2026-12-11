// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: ATSC 3.0 (NextGen TV).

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
pub use rusty_air_sdr_fec::bch;
pub mod bicm;
pub mod bootstrap;
pub mod fft;
pub mod frame;
pub mod generator;
pub mod ip;
pub mod l1;
pub mod ldpc;
pub mod ofdm;
pub mod preamble;
pub mod receiver;
pub mod remux;
pub mod route;
pub mod subframe;
pub mod sync;
pub mod tables;
pub mod ti;
pub mod util;

#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Generator, ModeDef, ModeInfo, Receiver};

fn atsc3_rx() -> Box<dyn Receiver> {
    Box::new(receiver::Atsc3Receiver::new(receiver::RATE))
}

fn atsc3_gen() -> Box<dyn Generator> {
    Box::new(generator::Atsc3Gen::new(generator::Channel::default()))
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: receiver::ATSC3,
        name: "ATSC 3.0",
        group: "TV",
        blurb: "ATSC 3.0, NextGen TV",
        default_frequency: 593e6,
        sample_rate: receiver::RATE,
        source_rate: receiver::RATE,
        bandwidth: 5.832e6,
        band_center: 0.0,
        audio: true,
        keys: "atsc3 atsc 3.0 nextgen next gen tv ofdm ldpc plp route dash lls slt alp a/322 a/331 usa korea",
    },
    receiver: atsc3_rx,
    generator: Some(atsc3_gen),
}];
