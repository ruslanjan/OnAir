// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: analog and direct-mode trunking — MPT1327 trunking, TETRA DMO, LTR trunking and the OpenSky identifier
//! (ports of `core/src/mpt1327`, `core/src/tetradmo`, `core/src/ltr` and `core/src/opensky`).

pub mod common;
pub mod ltr;
pub mod mpt1327;
pub mod opensky;
#[cfg(test)]
mod testutil;
pub mod tetradmo;

use rusty_air_sdr_core::{ModeDef, ModeInfo};

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: mpt1327::ID,
            name: "MPT1327 trunking",
            group: "Two-way Radio",
            blurb: "MPT1327 trunking: the control channel messages of analog trunked radio systems",
            default_frequency: 170.0e6,
            sample_rate: 24_000.0,
            source_rate: 240_000.0,
            bandwidth: 12_500.0,
            band_center: 0.0,
            audio: false,
            keys: "mpt1327 mpt 1327 mpt1343 trunking trunked analog ffsk 1200 control channel aloha gtc ccsc tsc uk pmr",
        },
        receiver: mpt1327::receiver,
        generator: Some(mpt1327::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: ltr::ID,
            name: "LTR trunking",
            group: "Two-way Radio",
            blurb: "LTR trunking: the subaudible control words of an analog trunked system",
            default_frequency: 460.0e6,
            sample_rate: 24_000.0,
            source_rate: 240_000.0,
            bandwidth: 25_000.0,
            band_center: 0.0,
            audio: false,
            keys: "ltr logic trunked radio trunking subaudible 300 baud repeater talkgroup",
        },
        receiver: ltr::receiver,
        generator: Some(ltr::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: tetradmo::ID,
            name: "TETRA DMO",
            group: "Two-way Radio",
            blurb: "TETRA Direct Mode: DSB and DNB bursts, DM-SETUP and the calls",
            default_frequency: 427.0e6,
            sample_rate: 72_000.0,
            source_rate: 240_000.0,
            bandwidth: 25_000.0,
            band_center: 0.0,
            audio: false,
            keys: "tetra dmo direct mode",
        },
        receiver: tetradmo::receiver,
        generator: Some(tetradmo::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: opensky::ID,
            name: "OpenSky identifier",
            group: "Two-way Radio",
            blurb: "OpenSky: identification only, the channel is measured and nothing is decoded",
            default_frequency: 851.0125e6,
            sample_rate: 96_000.0,
            source_rate: 240_000.0,
            bandwidth: 25_000.0,
            band_center: 0.0,
            audio: false,
            keys: "opensky macom harris fmp",
        },
        receiver: opensky::receiver,
        generator: Some(opensky::generator),
    },
];
