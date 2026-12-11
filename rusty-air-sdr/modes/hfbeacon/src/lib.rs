// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: HF monitoring. HF beacons (NCDXF/IARU, Long Dashes, single-letter beacons), the Datawell buoy HF link.

// DSP loops index several arrays with one counter, as the C++ they port
#![allow(clippy::needless_range_loop)]

pub mod beacon;
pub mod common;
pub mod datawell;
pub mod milhf;
pub mod shortwave;

use rusty_air_sdr_core::{ModeDef, ModeInfo};

const HF_MON: &str = "HF Monitoring";

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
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
    },
    ModeDef {
        info: ModeInfo {
            id: datawell::ID,
            name: "Datawell Buoy HF Link",
            group: HF_MON,
            blurb: "Datawell Buoy HF Link: wave heights, periods and spectra from wave buoys on HF (receive only)",
            default_frequency: datawell::DEFAULT_HZ,
            sample_rate: datawell::RATE,
            source_rate: 240_000.0,
            bandwidth: 600.0,
            band_center: 1500.0,
            audio: false,
            keys: "datawell waverider buoy wave buoy dwr dwr4 mkiii wr-sg hxv hva fsk 2fsk 4fsk hf link 29 mhz 30 mhz 35 mhz telemetry ocean waves wave height significant",
        },
        receiver: datawell::receiver,
        generator: Some(datawell::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: milhf::ID,
            name: "HF waveform ID",
            group: HF_MON,
            blurb: "HF waveform ID: what kind of HF data signal this is (an estimate; identification only)",
            default_frequency: milhf::DEFAULT_HZ,
            sample_rate: milhf::RATE,
            source_rate: 240_000.0,
            bandwidth: 3600.0,
            band_center: 1800.0,
            audio: false,
            keys: "hf waveform identifier identification military government stanag 4285 4539 4481 mil-std-188-110 link 11 clew slew link 22 ale pactor cis-12 cis-36-50 mfsk buzzer uvb-76 numbers station sigidwiki",
        },
        receiver: milhf::receiver,
        generator: Some(milhf::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: shortwave::ID,
            name: "Shortwave",
            group: HF_MON,
            blurb: "Shortwave listening with one-click decoders: retune and they follow",
            default_frequency: shortwave::DEFAULT_HZ,
            sample_rate: shortwave::RATE,
            source_rate: 2_400_000.0,
            bandwidth: 9000.0,
            band_center: 0.0,
            audio: true,
            keys: "shortwave hf sw radio listen am usb lsb cw rtty psk31 ft8 ft4 wspr js8 sstv olivia contestia mfsk ale navtex wefax weather fax decoders utility broadcast ham amateur bands",
        },
        receiver: shortwave::receiver,
        generator: Some(shortwave::generator),
    },
];
