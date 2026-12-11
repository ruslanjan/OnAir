// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: airband and aviation navaids. Airband AM voice (several channels at once), SELCAL, the tone decoders
//! (CTCSS, DCS, DTMF, five-tone selcall, two-tone pages), VOR, ILS, NDB, DME and Loran-C (ports of `core/src/airband`,
//! `core/src/tones`, `core/src/selcal`, `core/src/vor`, `core/src/ndb`, `core/src/dme`, `core/src/eloran`).

#![allow(clippy::needless_range_loop)]
#![allow(clippy::too_many_arguments)]

pub mod airband;
pub mod common;
pub mod dme;
pub mod eloran;
pub mod ident;
pub mod ndb;
pub mod tones;
pub mod vor;

use rusty_air_sdr_core::{ModeDef, ModeInfo};

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: airband::ID,
            name: "Airband",
            group: "Navaids & Radar",
            blurb: "Airband: tower, ground and ATIS voice on several channels at once",
            default_frequency: airband::DEFAULT_DIAL,
            sample_rate: airband::RATE,
            source_rate: airband::RATE,
            bandwidth: 1_000_000.0,
            band_center: 0.0,
            audio: true,
            keys: "airband aviation am voice tower ground atis approach 8.33 25 khz vhf uhf military guard 121.5 243",
        },
        receiver: || Box::new(airband::AirbandRx::new()),
        generator: Some(|| Box::new(airband::test_gen())),
    },
    ModeDef {
        info: ModeInfo {
            id: vor::VOR_ID,
            name: "VOR",
            group: "Navaids & Radar",
            blurb: "VOR: your bearing from a navigation beacon, its Morse identification and voice",
            default_frequency: 113.0e6,
            sample_rate: vor::RATE,
            source_rate: 1_000_000.0,
            bandwidth: 25_000.0,
            band_center: 0.0,
            audio: true,
            keys: "vor dvor navaid radial bearing beacon navigation",
        },
        receiver: || Box::new(vor::VorRx::new(false)),
        generator: Some(|| Box::new(vor::vor_test_gen())),
    },
    ModeDef {
        info: ModeInfo {
            id: vor::ILS_ID,
            name: "ILS",
            group: "Navaids & Radar",
            blurb: "ILS: left / right of the runway centreline and above / below the glide path",
            default_frequency: 110.3e6,
            sample_rate: vor::RATE,
            source_rate: 1_000_000.0,
            bandwidth: 25_000.0,
            band_center: 0.0,
            audio: true,
            keys: "ils localizer glideslope glide slope marker approach landing",
        },
        receiver: || Box::new(vor::VorRx::new(true)),
        generator: Some(|| Box::new(vor::ils_test_gen())),
    },
    ModeDef {
        info: ModeInfo {
            id: ndb::ID,
            name: "NDB",
            group: "Navaids & Radar",
            blurb: "NDB: the Morse identification of a long-wave navigation beacon",
            default_frequency: 382.0e3,
            sample_rate: ndb::RATE,
            source_rate: 250_000.0,
            bandwidth: 3_000.0,
            band_center: 0.0,
            audio: true,
            keys: "ndb non-directional beacon navaid morse ident long wave lw lf beacon band 190 535 khz 400 hz 1020 hz locator",
        },
        receiver: || Box::new(ndb::NdbRx::new()),
        generator: Some(|| Box::new(ndb::test_gen())),
    },
    ModeDef {
        info: ModeInfo {
            id: dme::ID,
            name: "DME",
            group: "Navaids & Radar",
            blurb: "DME: distance measuring equipment beacons, pulse pairs and ident",
            default_frequency: 1104.0e6,
            sample_rate: dme::RATE,
            source_rate: dme::RATE,
            bandwidth: 1_000_000.0,
            band_center: 0.0,
            audio: false,
            keys: "dme distance measuring equipment navigation ils vor tacan x y channel ident beacon aviation",
        },
        receiver: || Box::new(dme::DmeRx::default()),
        generator: Some(|| Box::new(dme::test_gen())),
    },
    ModeDef {
        info: ModeInfo {
            id: eloran::ID,
            name: "eLoran / Loran-C",
            group: "Navaids & Radar",
            blurb: "eLoran / Loran-C: 100 kHz hyperbolic navigation pulses, GRI and station arrival times",
            default_frequency: 100.0e3,
            sample_rate: eloran::RATE,
            source_rate: 500_000.0,
            bandwidth: 30_000.0,
            band_center: 0.0,
            audio: false,
            keys: "eloran loran loran-c lorac chayka rsdn gri 100 khz navigation hyperbolic pulse chain master secondary",
        },
        receiver: || Box::new(eloran::LoranRx::new()),
        generator: Some(|| Box::new(eloran::test_gen())),
    },
    ModeDef {
        info: ModeInfo {
            id: tones::SELCAL_ID,
            name: "SELCAL (aircraft tone call)",
            group: "Navaids & Radar",
            blurb: "SELCAL: which aircraft is being called on the channel",
            default_frequency: 8.891e6,
            sample_rate: tones::RATE,
            source_rate: 240_000.0,
            bandwidth: 6_000.0,
            band_center: 0.0,
            audio: true,
            keys: "selcal aircraft tone call arinc 714 hf volmet oceanic airband aviation code crew alert",
        },
        receiver: || Box::new(tones::TonesRx::new(true)),
        generator: Some(|| Box::new(tones::selcal_test_gen())),
    },
    ModeDef {
        info: ModeInfo {
            id: tones::TONES_ID,
            name: "Tone decoders (CTCSS, DCS, DTMF, selcall)",
            group: "Two-way Radio",
            blurb: "Tone decoders: CTCSS, DCS, DTMF, ZVEI / CCIR / EEA selcall, SELCAL and two-tone pages from FM audio or a sound card",
            default_frequency: 145.5e6,
            sample_rate: tones::RATE,
            source_rate: 240_000.0,
            bandwidth: 25_000.0,
            band_center: 0.0,
            audio: true,
            keys: "tone tones ctcss pl tone dcs dpl digital coded squelch dtmf touch tone zvei zvei1 zvei2 ccir eea eia dzvei five tone 5 tone selcall selective calling selcal aviation two tone paging quick call squelch sub audible subaudible golay",
        },
        receiver: || Box::new(tones::TonesRx::new(false)),
        generator: Some(|| Box::new(tones::tones_test_gen())),
    },
];
