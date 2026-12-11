// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR maritime modes: NAVTEX, DSC, weather fax, marine VHF voice, VDES and ATIS (inland waterways).
//! Port of core/src/marine, core/src/marinevhf, core/src/vdes and core/src/atis.

// Numeric code indexes several arrays with one counter, as the C++ it follows.
#![allow(clippy::needless_range_loop)]
// `!(a < b)` on purpose: NaN goes the safe way.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod atis;
pub mod dsc;
pub mod mmsi;
pub mod navtex;
pub mod util;
pub mod vdes;
pub mod vhf;
pub mod voice;
pub mod wefax;

use rusty_air_sdr_core::{ModeDef, ModeInfo};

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
    ModeDef {
        info: ModeInfo {
            id: wefax::ID,
            name: "Weather fax",
            group: GROUP,
            blurb: "HF weather fax (radiofax): weather charts for ships on upper sideband",
            default_frequency: 7_878_100.0,
            sample_rate: wefax::RATE,
            source_rate: SRC_RATE,
            bandwidth: 3_600.0,
            band_center: 2_000.0,
            audio: false,
            keys: "wefax weather fax radiofax hf fax marine chart ioc 576 288 lpm 120 hamfax",
        },
        receiver: || Box::new(wefax::WefaxReceiver::new()),
        generator: Some(|| Box::new(wefax::WefaxGen::new())),
    },
    ModeDef {
        info: ModeInfo {
            id: atis::ID,
            name: "ATIS (inland waterways)",
            group: GROUP,
            blurb: "ATIS, the Automatic Transmitter Identification System of the European inland waterways (not AIS): the identity a VHF radio sends after each transmission, decoded with country and call sign; narrow FM voice",
            default_frequency: 156_500_000.0,
            sample_rate: atis::RATE,
            source_rate: SRC_RATE,
            bandwidth: 16_000.0,
            band_center: 0.0,
            audio: true,
            keys: "atis automatic transmitter identification system inland waterways rhine danube rhone ris river ship identity call sign etsi 300 698 vhf 156 not ais",
        },
        receiver: || Box::new(atis::AtisReceiver::new()),
        generator: Some(|| Box::new(atis::AtisGen::new())),
    },
    ModeDef {
        info: ModeInfo {
            id: vdes::ID,
            name: "VDES",
            group: GROUP,
            blurb: "VDES (VHF Data Exchange System, ITU-R M.2092): ASM messages on 161.950 / 162.000 MHz decoded (GMSK 9.6 kbit/s, AIS framing, CRC checked), AIS-like frames with their position; VDE-TER bursts on 157.2 and 161.8 MHz detected with bandwidth, level and modulation class (frames not decoded)",
            default_frequency: vdes::DEFAULT_DIAL,
            sample_rate: vdes::RATE,
            source_rate: SRC_RATE,
            bandwidth: 400_000.0,
            band_center: 0.0,
            audio: false,
            keys: "vdes vde-ter vde ter asm m.2092 maritime vhf data exchange 157.2 161.8 161.975 162.025 pi/4-qpsk 8psk 16qam ais",
        },
        receiver: || Box::new(vdes::VdesReceiver::new()),
        generator: Some(|| Box::new(vdes::VdesGen::new())),
    },
    ModeDef {
        info: ModeInfo {
            id: vhf::ID,
            name: "Marine VHF",
            group: GROUP,
            blurb: "Marine VHF voice, channels 1 to 88 at 156 to 162 MHz: narrow FM with squelch, every channel of the span at once with names and uses (16 distress, 70 DSC, 13 bridge to bridge ...), scan, priority watch on 16, a call log; regional plans (ITU, Europe, Baltic, USA, Canada)",
            default_frequency: vhf::DEFAULT_DIAL,
            sample_rate: vhf::RATE,
            source_rate: SRC_RATE,
            bandwidth: 1_000_000.0,
            band_center: 0.0,
            audio: true,
            keys: "marine vhf channel 16 channel 70 voice fm ship coast guard bridge to bridge sar 156 157 160 161 162 mhz usa canada baltic ch scan",
        },
        receiver: || Box::new(vhf::MarineVhfReceiver::new()),
        generator: Some(|| Box::new(vhf::MarineVhfGen::new())),
    },
];
