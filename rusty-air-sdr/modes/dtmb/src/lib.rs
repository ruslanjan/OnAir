// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: DTMB digital terrestrial television (GB 20600-2006), 8 or 6 MHz channels.

// signal processing indexes several arrays in step
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]
// `!(x > y)` is meant: it is also true for NaN
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod chain;
pub mod defs;
pub mod demod;
pub mod fft;
pub mod front;
pub mod ldpc;
pub mod ldpc_tables;
pub mod map;
pub mod receiver;
pub mod rx;
pub mod signal;
pub mod sync;
pub mod tx;

#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Generator, ModeDef, ModeInfo, Receiver};

fn dtmb_rx() -> Box<dyn Receiver> {
    Box::new(receiver::DtmbReceiver::new())
}

fn dtmb_gen() -> Box<dyn Generator> {
    Box::new(receiver::DtmbGen::default())
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: receiver::DTMB,
        name: "DTMB",
        group: "TV",
        blurb: "DTMB / DTMB-A digital TV (China, Hong Kong, Cuba), 8 or 6 MHz channel",
        default_frequency: 530e6,
        sample_rate: receiver::RATE,
        source_rate: receiver::RATE,
        bandwidth: 7.94e6,
        band_center: 0.0,
        audio: true,
        keys: "dtmb dtmb-a gb 20600 dmb-th tds-ofdm china hong kong macau cuba pakistan digital terrestrial television tv",
    },
    receiver: dtmb_rx,
    generator: Some(dtmb_gen),
}];
