// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: SSDV pictures, e-Czas (the Polish 225 kHz time signal) and NOAA Weather Radio SAME.
//! Ports of C++ core/src/ssdv, core/src/eczas and core/src/same.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

pub mod eczas;
pub mod eczas_gen;
pub mod fm;
pub mod same;
pub mod same_gen;
pub mod ssdv;
pub use rusty_air_sdr_dsp::noise as util;

#[cfg(test)]
mod eczas_tests;
#[cfg(test)]
mod same_tests;

use rusty_air_sdr_core::{Generator, ModeDef, ModeInfo, Receiver};

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: ssdv::ID,
            name: "SSDV pictures",
            group: "Weather & Sondes",
            blurb: "SSDV: balloon and satellite pictures, built up packet by packet",
            default_frequency: 434.650e6,
            sample_rate: ssdv::RATE,
            source_rate: 1_000_000.0,
            bandwidth: 50_000.0,
            band_center: 0.0,
            audio: false,
            keys: "ssdv slow scan digital video balloon hab picture image jpeg horus ukhas satellite phil heron fsphil rtty fsk wenet ldpc project horus swift 115200 imagery",
        },
        receiver: || -> Box<dyn Receiver> { Box::new(ssdv::SsdvRx::new()) },
        generator: Some(|| -> Box<dyn Generator> {
            Box::new(ssdv::synth::SsdvGen::new(ssdv::synth::GenConfig::default()))
        }),
    },
    ModeDef {
        info: ModeInfo {
            id: same::ID,
            name: "NOAA Weather Radio SAME",
            group: "Weather & Sondes",
            blurb: "NOAA Weather Radio SAME: weather and emergency alerts, decoded and explained (receive only)",
            default_frequency: 162.550e6,
            sample_rate: same::RATE,
            source_rate: 1_000_000.0,
            bandwidth: 25_000.0,
            band_center: 0.0,
            audio: false,
            keys: "same eas noaa weather radio nwr wx alert alerts warning watch tornado severe thunderstorm flood hurricane required weekly test rwt 162.400 162.425 162.450 162.475 162.500 162.525 162.550 attention tone 1050 emergency alert system canada weatheradio",
        },
        receiver: || -> Box<dyn Receiver> { Box::new(same::SameRx::new()) },
        generator: Some(|| -> Box<dyn Generator> {
            Box::new(same_gen::SameGen::new(same_gen::GenConfig::default()))
        }),
    },
    ModeDef {
        info: ModeInfo {
            id: eczas::ID,
            name: "e-Czas (225 kHz, Poland)",
            group: "Weather & Sondes",
            blurb: "e-Czas: Polish official time on 225 kHz long wave, decoded; needs a long-wave capable radio or an upconverter",
            default_frequency: 225_000.0,
            sample_rate: eczas::RATE,
            source_rate: 256_000.0,
            bandwidth: 1_000.0,
            band_center: 0.0,
            audio: false,
            keys: "eczas e-czas czas urzedowy gum poland polish time signal 225 khz long wave lw longwave polskie radio program pierwszy solec kujawski pcsk225 time code clock leap second summer time dst ntp offset",
        },
        receiver: || -> Box<dyn Receiver> { Box::new(eczas::EczasRx::new()) },
        generator: Some(|| -> Box<dyn Generator> {
            Box::new(eczas_gen::EczasGen::new(eczas_gen::GenConfig::default()))
        }),
    },
];
