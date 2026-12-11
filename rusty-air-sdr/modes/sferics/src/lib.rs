// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: sferics (lightning), lightning position from several stations, HF chirp ionospheric sounders,
//! radio astronomy (the hydrogen line) and meteor scatter. Ports of C++ core/src/sferics, core/src/iono,
//! core/src/astro and core/src/mscatter.
// `!(x > 0.0)` is meant: it is also true for NaN.
#![allow(
    clippy::needless_range_loop,
    clippy::too_many_arguments,
    clippy::neg_cmp_op_on_partial_ord
)]

pub mod astro;
pub mod iono;
pub mod ltpos;
pub mod mscatter;
pub mod sferics;
pub mod util;

use rusty_air_sdr_core::{Generator, ModeDef, ModeInfo, Receiver};

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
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
    },
    ModeDef {
        info: ModeInfo {
            id: ltpos::ID,
            name: "Lightning position (network)",
            group: "Science & Sensing",
            blurb: "Lightning position: strikes located from several stations' arrival times",
            default_frequency: 0.1e6,
            sample_rate: ltpos::RATE,
            source_rate: 1_000_000.0,
            bandwidth: 500_000.0,
            band_center: 0.0,
            audio: false,
            keys: "lightning position network tdoa time difference arrival strike location map sferics stations blitzortung vlf lf common view gps",
        },
        receiver: || -> Box<dyn Receiver> { Box::new(ltpos::LtposRx::new(ltpos::RATE)) },
        generator: Some(|| -> Box<dyn Generator> {
            Box::new(ltpos::sim::LtposGen::new(
                ltpos::RATE,
                ltpos::sim::GenConfig::default(),
            ))
        }),
    },
    ModeDef {
        info: ModeInfo {
            id: iono::ID,
            name: "Ionospheric sounders",
            group: "Science & Sensing",
            blurb: "Ionospheric sounders: chirp ionosondes and the ionogram they give",
            default_frequency: iono::DEFAULT_MHZ * 1e6,
            sample_rate: iono::RATE,
            source_rate: iono::RATE,
            bandwidth: iono::RATE * 0.9,
            band_center: 0.0,
            audio: false,
            keys: "ionosonde ionospheric sounder chirp chirpsounder oblique sounding ionogram fmcw sweep hf propagation virtual height group range f layer muf codar",
        },
        receiver: || -> Box<dyn Receiver> { Box::new(iono::IonoRx::new(iono::RATE)) },
        generator: Some(|| -> Box<dyn Generator> {
            Box::new(iono::IonoGen::new(
                iono::RATE,
                iono::DEFAULT_MHZ * 1e6,
                0.063,
                1,
            ))
        }),
    },
    ModeDef {
        info: ModeInfo {
            id: astro::ID,
            name: "Radio astronomy",
            group: "Science & Sensing",
            blurb: "Radio astronomy: the hydrogen line of the Milky Way",
            default_frequency: astro::dsp::HI_HZ,
            sample_rate: astro::RATE,
            source_rate: astro::RATE,
            bandwidth: astro::RATE,
            band_center: 0.0,
            audio: false,
            keys: "radio astronomy hydrogen line 21 cm h1 hi neutral hydrogen oh maser milky way galaxy radial velocity doppler lsr telescope dish horn integration",
        },
        receiver: || -> Box<dyn Receiver> { Box::new(astro::AstroRx::new(astro::RATE)) },
        generator: Some(|| -> Box<dyn Generator> {
            Box::new(astro::AstroGen::new(
                astro::RATE,
                Some(astro::SYNTH_LINE_DB),
                1,
            ))
        }),
    },
    ModeDef {
        info: ModeInfo {
            id: mscatter::ID,
            name: "Meteor scatter",
            group: "Science & Sensing",
            blurb: "Meteor scatter: echoes of a beacon (GRAVES 143.050 MHz) from meteor trails, counted per hour and day",
            default_frequency: 143.050e6,
            sample_rate: mscatter::RATE,
            source_rate: 2e6,
            bandwidth: 12_000.0,
            band_center: 0.0,
            audio: false,
            keys: "meteor scatter graves radar 143.050 ping echo trail underdense overdense shower perseids geminids quadrantids forward scatter doppler count",
        },
        receiver: || -> Box<dyn Receiver> { Box::new(mscatter::MscatterRx::new(mscatter::RATE)) },
        generator: Some(|| -> Box<dyn Generator> {
            Box::new(mscatter::MscatterGen::new(mscatter::GenConfig::default()))
        }),
    },
];
