// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir maritime modes: NAVTEX, DSC, weather fax, marine VHF voice, VDES and ATIS (inland waterways).
//! Port of core/src/marine, core/src/marinevhf, core/src/vdes and core/src/atis.

// Numeric code indexes several arrays with one counter, as the C++ it follows.
#![allow(clippy::needless_range_loop)]

pub mod dsc;
pub mod mmsi;
pub mod navtex;
pub mod util;

use onair_core::{ModeDef, ModeInfo};

const SRC_RATE: f64 = 2_400_000.0;
const GROUP: &str = "Maritime";

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: navtex::ID,
            name: "NAVTEX",
            group: GROUP,
            blurb: "NAVTEX navigational and weather warnings to ships, 518 kHz (SITOR-B)",
            default_frequency: 518_000.0,
            sample_rate: navtex::RATE,
            source_rate: SRC_RATE,
            bandwidth: 1_000.0,
            band_center: 0.0,
            audio: false,
            keys: "navtex sitor-b fec 518 490 4209.5 maritime safety information msi gmdss nbdp",
        },
        receiver: || Box::new(navtex::NavtexReceiver::new()),
        generator: Some(|| Box::new(navtex::NavtexGen::new())),
    },
    ModeDef {
        info: ModeInfo {
            id: dsc::ID,
            name: "DSC",
            group: GROUP,
            blurb: "DSC digital selective calling: distress alerts and calls, MF/HF and VHF channel 70",
            default_frequency: 2_187_500.0,
            sample_rate: dsc::RATE,
            source_rate: SRC_RATE,
            bandwidth: 1_000.0,
            band_center: 0.0,
            audio: false,
            keys: "dsc marine distress digital selective calling m.493 channel 70 2187.5 mmsi gmdss",
        },
        receiver: || Box::new(dsc::DscReceiver::new()),
        generator: Some(|| Box::new(dsc::DscGen::new())),
    },
];
