// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: amateur voice and packet. Simplex FM (the general receiver in narrow FM with squelch), M17 (4FSK, Codec 2 voice),
//! D-STAR (GMSK; header, slow data, GPS; AMBE voice frames counted), Yaesu System Fusion (C4FM; callsigns, slow data, GPS; voice
//! sub-frames counted) and CATS (balloon packet radio, 2-FSK 9600 bd, LDPC).

#![allow(clippy::needless_range_loop)]

pub mod common;
pub mod simplex;

use onair_core::{Generator, ModeDef, ModeInfo, Receiver};

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: simplex::ID,
        name: "Simplex FM",
        group: "Amateur - Voice & Packet",
        blurb: "Simplex FM voice on the amateur bands (the general receiver in narrow FM with squelch, 12.5 or 25 kHz filter, CTCSS sub-tone read and tone gate)",
        default_frequency: 145.500e6,
        sample_rate: simplex::FS,
        source_rate: 2_000_000.0,
        bandwidth: 12_500.0,
        band_center: 0.0,
        audio: true,
        keys: "simplex fm nfm 2m 70cm 145.500 433.500 146.520 446.000 calling frequency amateur ham voice analogue analog repeater walkie ctcss",
    },
    receiver: || -> Box<dyn Receiver> { Box::new(simplex::SimplexFmRx::new()) },
    generator: Some(|| -> Box<dyn Generator> { Box::new(simplex::SimplexFmGen::new(Some(30.0))) }),
}];
