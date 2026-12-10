// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: DVB-C (EN 300 429 / J.83 annex A and C) and DVB-C2 (EN 302 769) digital cable television.

#![allow(
    clippy::needless_range_loop,
    clippy::too_many_arguments,
    clippy::type_complexity,
    clippy::neg_cmp_op_on_partial_ord
)]

pub mod c;
pub mod c2;
pub mod scope;
pub mod util;

#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Generator, ModeDef, ModeInfo, Receiver};

fn dvbc_rx() -> Box<dyn Receiver> {
    Box::new(c::mode::DvbcReceiver::new())
}

fn dvbc_gen() -> Box<dyn Generator> {
    Box::new(c::mode::DvbcGen::new(c::signal::SignalConfig::default()))
}

fn dvbc2_rx() -> Box<dyn Receiver> {
    Box::new(c2::mode::Dvbc2Receiver::new())
}

fn dvbc2_gen() -> Box<dyn Generator> {
    Box::new(c2::mode::Dvbc2Gen::new(c2::mode::Dvbc2Gen::default_config()))
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: c2::mode::ID,
            name: "DVB-C2",
            group: "TV",
            blurb: "DVB-C2 second generation digital cable television (OFDM), needs the cable network as the input (not an antenna)",
            default_frequency: c2::mode::DEFAULT_FREQUENCY,
            sample_rate: c2::mode::RATE,
            source_rate: c2::mode::RATE,
            bandwidth: 7.61e6,
            band_center: 0.0,
            audio: true,
            keys: "dvbc2 dvb-c2 c2 cable ofdm en 302 769 catv tv second generation",
        },
        receiver: dvbc2_rx,
        generator: Some(dvbc2_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: c::mode::ID,
            name: "DVB-C",
            group: "TV",
            blurb: "DVB-C digital cable television, needs the cable network as the input (not an antenna)",
            default_frequency: 346e6,
            sample_rate: c::mode::RATE,
            source_rate: c::mode::RATE,
            bandwidth: 8e6,
            band_center: 0.0,
            audio: true,
            keys: "dvbc dvb-c cable qam j.83 annex catv tv",
        },
        receiver: dvbc_rx,
        generator: Some(dvbc_gen),
    },
];
