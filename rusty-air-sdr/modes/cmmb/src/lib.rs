// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: CMMB (China Mobile Multimedia Broadcasting, GY/T 220.1-2006).

#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

pub mod chain;
pub mod defs;
pub mod fec;
pub mod ldpc;
pub mod mfs;
pub mod ofdm;
pub mod receiver;
pub mod signal;
pub mod tables;
pub mod tx;

use rusty_air_sdr_core::{Generator, ModeDef, ModeInfo, Receiver};

fn rx() -> Box<dyn Receiver> {
    Box::new(receiver::CmmbReceiver::new())
}

fn gen_() -> Box<dyn Generator> {
    receiver::generator()
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: receiver::ID,
        name: "CMMB",
        group: "TV",
        blurb: "CMMB, the Chinese mobile multimedia broadcasting channel (GY/T 220.1-2006): beacon, OFDM, RS and LDPC, \
                transport stream out",
        default_frequency: 530e6,
        sample_rate: defs::SAMPLE_RATE,
        source_rate: defs::SAMPLE_RATE,
        bandwidth: 8e6,
        band_center: 0.0,
        audio: true,
        keys: "cmmb china mobile multimedia broadcast cmmb2006 gyt220 cmb mobile tv stimi",
    },
    receiver: rx,
    generator: Some(gen_),
}];
