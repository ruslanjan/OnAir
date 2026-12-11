// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: Inmarsat BGAN (ETSI TS 102 744 Family SL) forward bearers. Receive only: carriers, bearer
//! types, spot beams, satellites and network from the broadcast signalling; no user data, no subscriber
//! identity.

#![allow(clippy::needless_range_loop)]

pub mod demod;
pub mod detect;
pub mod generator;
pub mod phy;
pub mod rx;
pub mod sig;
mod tables_index;

use rusty_air_sdr_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};

/// The mode id.
pub const ID: ModeId = ModeId("inmarsat_bgan");
/// Receiver input rate.
pub const RATE: f64 = 2_000_000.0;

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: ID,
        name: "Inmarsat BGAN",
        group: "Mobile & Data Satellites",
        blurb: "Inmarsat BGAN: forward carriers, bearer types, spot beams and network from the broadcast signalling (needs a user test, signalling only)",
        default_frequency: 1545.0e6,
        sample_rate: RATE,
        source_rate: RATE,
        bandwidth: 1.6e6,
        band_center: 0.0,
        audio: false,
        keys: "bgan inmarsat i-4 alphasat family sl ts 102 744 l-band satcom 1545 1550 16qam spot beam isatphone",
    },
    receiver: rx_new,
    generator: Some(gen_new),
}];

fn rx_new() -> Box<dyn Receiver> {
    Box::new(rx::BganReceiver::new())
}

fn gen_new() -> Box<dyn Generator> {
    Box::new(generator::BganGen::new())
}

#[cfg(test)]
mod tests;
