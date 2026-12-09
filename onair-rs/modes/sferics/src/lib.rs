// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: sferics (lightning), lightning position from several stations, HF chirp ionospheric sounders,
//! radio astronomy (the hydrogen line) and meteor scatter. Ports of C++ core/src/sferics, core/src/iono,
//! core/src/astro and core/src/mscatter.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

pub mod sferics;
pub mod util;

use onair_core::{Generator, ModeDef, ModeInfo, Receiver};

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: sferics::ID,
        name: "Sferics (lightning)",
        group: "Science & Sensing",
        blurb: "Sferics: lightning strikes counted from their radio crackle",
        default_frequency: 3.0e6,
        sample_rate: sferics::RATE,
        source_rate: 2_000_000.0,
        bandwidth: 500_000.0,
        band_center: 0.0,
        audio: false,
        keys: "sferics sferic atmospherics lightning thunderstorm storm strike flash vlf lf hf crackle blitzortung static noise burst impulse",
    },
    receiver: || -> Box<dyn Receiver> { Box::new(sferics::SfericsRx::new(sferics::RATE)) },
    generator: Some(|| -> Box<dyn Generator> {
        Box::new(sferics::SfericsGen::new(
            sferics::RATE,
            sferics::GenConfig::default(),
        ))
    }),
}];
