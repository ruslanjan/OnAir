// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: the VHF data links of aviation (VDL Modes 2, 3 and 4), ADS-L, Mode A/C replies and ASTERIX surveillance data.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

pub mod adsl;
pub mod asterix;
pub mod common;
pub mod d8psk;
pub mod modeac;
pub mod rs;
pub mod vdl2;
pub mod vdl3;
pub mod vdl4;

use rusty_air_sdr_core::{ModeDef, ModeInfo};

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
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
    },
    ModeDef {
        info: ModeInfo {
            id: modeac::ID,
            name: "Mode A/C",
            group: "Aircraft Datalinks",
            blurb: "Mode A/C: squawks and altitudes of aircraft answering secondary radar",
            default_frequency: modeac::rx::DEFAULT_FREQ,
            sample_rate: modeac::rx::RATE,
            source_rate: modeac::rx::RATE,
            bandwidth: 2_000_000.0,
            band_center: 0.0,
            audio: false,
            keys: "mode a mode c modeac squawk transponder altitude gillham secondary radar ssr spi ident 7700 7600 7500 1200 1090 aircraft adsb",
        },
        receiver: modeac::receiver,
        generator: Some(modeac::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: adsl::ID,
            name: "ADS-L",
            group: "Aircraft Datalinks",
            blurb: "ADS-L: light aircraft conspicuity on 868 and 869.5 MHz",
            default_frequency: adsl::rx::DEFAULT_CENTER,
            sample_rate: adsl::rx::RATE,
            source_rate: adsl::rx::RATE,
            bandwidth: 1_750_000.0,
            band_center: 0.0,
            audio: false,
            keys: "adsl ads-l adsl4 srd860 iconspicuity ogn flarm glider paraglider easa sesar 868 aviation",
        },
        receiver: adsl::receiver,
        generator: Some(adsl::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: asterix::ID,
            name: "ASTERIX",
            group: "Aircraft Datalinks",
            blurb: "ASTERIX: radar and ADS-B surveillance data from UDP or a file",
            default_frequency: 1090e6,
            sample_rate: asterix::rx::RATE,
            source_rate: 250_000.0,
            bandwidth: 10_000.0,
            band_center: 0.0,
            audio: false,
            keys: "asterix eurocontrol radar surveillance cat021 cat048 cat062 cat 21 48 62 psr ssr mode s track tracks udp multicast pcap sdps atc",
        },
        receiver: asterix::receiver,
        generator: Some(asterix::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: vdl4::ID,
            name: "VDL4",
            group: "Aircraft Datalinks",
            blurb: "VDL Mode 4: synchronization and DLS bursts, CPR positions when decoded in the clear",
            default_frequency: vdl4::rx::DEFAULT_CENTER,
            sample_rate: vdl4::rx::RATE,
            source_rate: 2_048_000.0,
            bandwidth: 300_000.0,
            band_center: 0.0,
            audio: false,
            keys: "vdl vdl4 stdma gfsk sync burst dls cpr ads-b datalink experimental",
        },
        receiver: vdl4::receiver,
        generator: Some(vdl4::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: vdl3::ID,
            name: "VDL3",
            group: "Aircraft Datalinks",
            blurb: "VDL Mode 3: management, voice and data bursts on a 25 kHz VHF channel, receive only",
            default_frequency: vdl3::rx::DEFAULT_CENTER,
            sample_rate: vdl3::rx::RATE,
            source_rate: 1_000_000.0,
            bandwidth: 25_000.0,
            band_center: 0.0,
            audio: false,
            keys: "vdl vdl3 vdl mode 3 tdma d8psk nexcom voice data link golay reed-solomon airband experimental",
        },
        receiver: vdl3::receiver,
        generator: Some(vdl3::generator),
    },
];
