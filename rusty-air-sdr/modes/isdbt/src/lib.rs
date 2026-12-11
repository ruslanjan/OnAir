// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: ISDB-T, ISDB-TSB and ISDB-S (BS).

// signal processing indexes several arrays in step
#![allow(
    clippy::needless_range_loop,
    clippy::too_many_arguments,
    clippy::type_complexity
)]
// `!(x > y)` is meant: it is also true for NaN
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod arib;
pub mod isdbs;
pub mod isdbt;
pub mod receiver;

use rusty_air_sdr_core::{Generator, ModeDef, ModeInfo, Receiver};

fn isdbt_rx() -> Box<dyn Receiver> {
    Box::new(receiver::IsdbtReceiver::new(receiver::ISDB_T))
}
fn isdbtsb_rx() -> Box<dyn Receiver> {
    Box::new(receiver::IsdbtReceiver::new(receiver::ISDB_TSB))
}
fn isdbt_gen() -> Box<dyn Generator> {
    receiver::isdbt_generator()
}
fn isdbtsb_gen() -> Box<dyn Generator> {
    receiver::isdbtsb_generator()
}
fn isdbs_rx() -> Box<dyn Receiver> {
    Box::new(isdbs::receiver::IsdbsReceiver::new())
}
fn isdbs_gen() -> Box<dyn Generator> {
    isdbs::receiver::isdbs_generator()
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: receiver::ISDB_T,
            name: "ISDB-T",
            group: "TV",
            blurb: "ISDB-T (Japan, Brazil, South America)",
            default_frequency: 473.142857e6,
            sample_rate: receiver::RATE_T,
            source_rate: receiver::RATE_T,
            bandwidth: 5.572e6,
            band_center: 0.0,
            audio: true,
            keys: "isdb isdb-t isdbt sbtvd isdb-tb japan brazil digital terrestrial television tv one-seg 1seg arib",
        },
        receiver: isdbt_rx,
        generator: Some(isdbt_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: receiver::ISDB_TSB,
            name: "ISDB-TSB",
            group: "TV",
            blurb: "ISDB-TSB: Japanese narrow-band broadcasting of one or three ISDB-T segments (430 kHz or 1.3 MHz). Tune the centre of the band, 2 Msps",
            default_frequency: 100.0e6,
            sample_rate: receiver::RATE_TSB,
            source_rate: receiver::RATE_TSB,
            bandwidth: 1.3e6,
            band_center: 0.0,
            audio: true,
            keys: "isdb tsb isdb-tsb sb arib std-b29 one segment three segment 1seg oneseg narrow band digital radio japan v-low",
        },
        receiver: isdbtsb_rx,
        generator: Some(isdbtsb_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: isdbs::receiver::ISDB_S,
            name: "ISDB-S (BS)",
            group: "TV",
            blurb: "ISDB-S: BS satellite TV of Japan (ARIB STD-B20), clear streams only. Tune the transponder centre at the LNB's L-band IF, 39 Msps or more",
            default_frequency: 1049.48e6,
            sample_rate: isdbs::receiver::RATE_S,
            source_rate: isdbs::receiver::RATE_S,
            bandwidth: 34.5e6,
            band_center: 0.0,
            audio: true,
            keys: "isdbs isdb-s bs japan satellite tv nhk 110e arib tc8psk",
        },
        receiver: isdbs_rx,
        generator: Some(isdbs_gen),
    },
];
