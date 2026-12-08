// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: cellular and railway broadcast receivers (cell search and the public broadcast information only;
//! no decryption, nothing addressed to a device). Receive only.
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

// Ported index-heavy DSP code reads closest to its source with index loops.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

use onair_core::{ModeDef, ModeInfo};

pub mod lbj;
pub mod util;

const GROUP: &str = "Cellular & Rail";

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: lbj::LBJ,
        name: "LBJ",
        group: GROUP,
        blurb: "LBJ (Chinese railway train proximity warning) on about 821.2375 MHz: FM voice channel with 1200 bit/s FSK data for train number, kilometre marker, locomotive ID, direction and speed (receive only)",
        default_frequency: 821.2375e6,
        sample_rate: 48_000.0,
        source_rate: 960_000.0,
        bandwidth: 25_000.0,
        band_center: 0.0,
        audio: false,
        keys: "lbj chinese railway train warning 821 821.2375 cr-lbj locomotive km marker kilometre 列车接近预警",
    },
    receiver: || Box::new(lbj::rx::LbjReceiver::new()),
    generator: Some(|| Box::new(lbj::testsig::LbjGen::new(48_000.0, 25.0, 0.0, false, 1))),
}];
