// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: HF monitoring. HF beacons (NCDXF/IARU, Long Dashes, single-letter beacons).

pub mod beacon;
pub mod common;

use onair_core::{ModeDef, ModeInfo};

const HF_MON: &str = "HF Monitoring";

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: beacon::ID,
        name: "HF beacons",
        group: HF_MON,
        blurb: "HF beacons: what is open from here, band by band",
        default_frequency: beacon::DEFAULT_HZ,
        sample_rate: beacon::RATE,
        source_rate: beacon::RATE,
        bandwidth: 0.8 * beacon::RATE,
        band_center: 0.0,
        audio: true,
        keys: "hf beacons beacon propagation ncdxf iaru ibp long dashes australia single letter russian marker priyom maximum usable open band 20m 15m 10m skip dx",
    },
    receiver: beacon::receiver,
    generator: Some(beacon::generator),
}];
