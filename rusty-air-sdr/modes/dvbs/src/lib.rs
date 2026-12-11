// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: DVB-S / DVB-S2 satellite television, DVB-NIP and the TV satellite beacon decoder; and a DVB-S2
//! receiver library (see the README).

#![allow(
    clippy::needless_range_loop,
    clippy::too_many_arguments,
    clippy::type_complexity
)]
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod s1;
pub mod s2;
pub mod satbeacon;

use rusty_air_sdr_core::{Generator, ModeDef, ModeInfo, Receiver};

fn dvbs_rx() -> Box<dyn Receiver> {
    Box::new(receiver::DvbsReceiver::new())
}
fn dvbs_gen() -> Box<dyn Generator> {
    receiver::generator()
}

fn nip_rx() -> Box<dyn Receiver> {
    Box::new(nip::NipReceiver::new())
}

fn satbeacon_rx() -> Box<dyn Receiver> {
    Box::new(satbeacon::SatBeaconReceiver::new())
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
    ModeDef {
        info: ModeInfo {
            id: satbeacon::SATBEACON,
            name: "TV sat beacon decoder",
            group: "TV",
            blurb: "TV sat beacon decoder: carrier level, offset and drift, with telemetry frames and a decoded view when the beacon carries data",
            default_frequency: 11705.25e6,
            sample_rate: satbeacon::RATE,
            source_rate: satbeacon::RATE,
            bandwidth: 1.75e6,
            band_center: 0.0,
            audio: false,
            keys: "tv sat beacon decoder satellite beacon carrier cw ku band lnb telemetry tracking beacon propagation drift c/n0 geostationary subcarrier bpsk frames pm phase modulation reference carrier 11.7 ghz",
        },
        receiver: satbeacon_rx,
        generator: Some(satbeacon::generator),
    },
];

pub mod demod;
pub use rusty_air_sdr_dsp::scfront as dsp;
pub mod ip;
pub mod nip;
pub mod receiver;
pub mod signal;
pub mod spec;

#[cfg(test)]
mod tests;
