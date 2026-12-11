// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: DVB-T and DVB-T2 terrestrial television, and the TV standard detector.

// signal processing indexes several arrays in step
#![allow(
    clippy::needless_range_loop,
    clippy::too_many_arguments,
    clippy::type_complexity
)]
// `!(x > y)` is meant: it is also true for NaN
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod dvbt;
pub use rusty_air_sdr_dsp::fixed_fft as fft;
pub mod ofdm;
pub mod receiver;
pub mod t2;
pub use rusty_air_sdr_fec::viterbi_k7 as viterbi;

use rusty_air_sdr_core::{Generator, ModeDef, ModeInfo, Receiver};

fn dvb_rx() -> Box<dyn Receiver> {
    Box::new(receiver::DvbReceiver::new())
}

fn tv_auto_rx() -> Box<dyn Receiver> {
    Box::new(receiver::TvAutoReceiver::new())
}

fn dvb_gen() -> Box<dyn Generator> {
    receiver::dvb_generator()
}

fn tv_auto_gen() -> Box<dyn Generator> {
    receiver::tv_auto_generator()
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: receiver::DVB,
            name: "DVB",
            group: "TV",
            blurb: "DVB-T2 and DVB-T, automatic (Europe, Middle East, Africa, Asia, Australia)",
            default_frequency: 522e6,
            sample_rate: receiver::RATE,
            source_rate: receiver::RATE,
            bandwidth: 7.61e6,
            band_center: 0.0,
            audio: true,
            keys: "dvb dvb-t dvb-t2 t2 digital terrestrial television tv freeview hd ofdm ldpc plp",
        },
        receiver: dvb_rx,
        generator: Some(dvb_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: receiver::TV_AUTO,
            name: "TV (auto)",
            group: "TV",
            blurb: "TV, automatic: the standard and its parameters are measured from the signal",
            default_frequency: 522e6,
            sample_rate: receiver::RATE,
            source_rate: receiver::RATE,
            bandwidth: 7.61e6,
            band_center: 0.0,
            audio: true,
            keys: "auto automatic detect tv dvb dvb-t dvb-t2 dvb-c dvb-s isdb atsc dtmb analog which standard",
        },
        receiver: tv_auto_rx,
        generator: Some(tv_auto_gen),
    },
];
