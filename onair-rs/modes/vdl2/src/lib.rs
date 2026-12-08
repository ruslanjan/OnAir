// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: the VHF data links of aviation (VDL Modes 2, 3 and 4), ADS-L, Mode A/C replies and ASTERIX surveillance data.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

pub mod common;
pub mod d8psk;
pub mod rs;
pub mod vdl2;

use onair_core::{ModeDef, ModeInfo};

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: vdl2::ID,
        name: "VDL2",
        group: "Aircraft Datalinks",
        blurb: "VDL Mode 2: ACARS and ATN messages between aircraft and ground stations, positions on a map",
        default_frequency: vdl2::rx::DEFAULT_CENTER,
        sample_rate: vdl2::rx::RATE,
        source_rate: 2_000_000.0,
        bandwidth: 400_000.0,
        band_center: 0.0,
        audio: false,
        keys: "vdl vdl2 avlc acars atn cpdlc ads-c x.25 clnp datalink",
    },
    receiver: vdl2::receiver,
    generator: Some(vdl2::generator),
}];
