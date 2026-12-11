// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: DVB-SH (ETSI EN 302 583), the OFDM form SH-A and the TDM form SH-B.

#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]
// `!(x > y)` is meant: it is also true for NaN
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod fec;
pub use rusty_air_sdr_dsp::fixed_fft as fft;
pub use rusty_air_sdr_dsp::scfront as front;
pub mod ofdm;
pub mod ofdm_gen;
pub mod receiver;
pub mod rx;
pub mod tdm;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Generator, ModeDef, ModeInfo, Receiver};

fn make_rx() -> Box<dyn Receiver> {
    Box::new(receiver::DvbshReceiver::new())
}

fn make_gen() -> Box<dyn Generator> {
    Box::new(receiver::DvbshGen::new(receiver::GenConfig::default()))
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: receiver::ID,
        name: "DVB-SH",
        group: "TV",
        blurb: "DVB-SH: satellite and terrestrial mobile TV (S band 2170 - 2200 MHz, also UHF and L band), OFDM and TDM forms",
        default_frequency: 2177.5e6,
        sample_rate: receiver::RATE,
        source_rate: receiver::RATE,
        bandwidth: 5e6,
        band_center: 0.0,
        audio: true,
        keys: "dvbsh dvb-sh sh-a sh-b tdm mobile tv s-band satellite turbo en302583",
    },
    receiver: make_rx,
    generator: Some(make_gen),
}];
