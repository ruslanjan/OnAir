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

use onair_core::{Generator, ModeDef, ModeInfo, Receiver};

fn dvbs_rx() -> Box<dyn Receiver> {
    Box::new(receiver::DvbsReceiver::new())
}
fn dvbs_gen() -> Box<dyn Generator> {
    receiver::generator()
}

fn nip_rx() -> Box<dyn Receiver> {
    Box::new(nip::NipReceiver::new())
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: receiver::DVBS,
            name: "DVB-S/S2",
            group: "TV",
            blurb: "DVB-S / S2 / S2X satellite television, needs a dish and an LNB",
            default_frequency: 1500e6,
            sample_rate: receiver::RATE,
            source_rate: receiver::RATE,
            bandwidth: 8e6,
            band_center: 0.0,
            audio: true,
            keys: "dvb-s dvb-s2 s2x dvbs satellite tv television lnb dish qpsk 8psk apsk ldpc bch viterbi reed-solomon gse",
        },
        receiver: dvbs_rx,
        generator: Some(dvbs_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: nip::DVBNIP,
            name: "DVB-NIP",
            group: "TV",
            blurb: "DVB-NIP: internet data over DVB-S2, service lists and files (receive only; simulated only)",
            default_frequency: 1500e6,
            sample_rate: receiver::RATE,
            source_rate: receiver::RATE,
            bandwidth: 8e6,
            band_center: 0.0,
            audio: false,
            keys: "dvb-nip dvbnip native ip gse gse-lite dvb-s2 satellite multicast flute nif sif dvb-i service list mabr ts 103 876",
        },
        receiver: nip_rx,
        generator: Some(nip::generator),
    },
];

pub mod demod;
pub mod dsp;
pub mod ip;
pub mod nip;
pub mod receiver;
pub mod signal;
pub mod spec;

#[cfg(test)]
mod tests;
