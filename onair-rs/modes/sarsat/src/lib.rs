// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: rescue and tracking beacons and platforms, and the W1A voiceband modes.
//!
//! * COSPAS-SARSAT 406 MHz (first and second generation beacons) - `core/src/sarsat/`
//! * Argos (uplink PTT-A2 and downlink) - `core/src/argos/`
//! * GOES DCS and Meteosat HRDCP - `core/src/goesdcs/`

#![allow(
    clippy::needless_range_loop,
    clippy::collapsible_if,
    clippy::neg_cmp_op_on_partial_ord
)]

pub mod argos;
pub mod goesdcs;
pub mod sarsat;
pub mod util;

use onair_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};

const SARSAT: ModeId = ModeId("cospas_sarsat_406_mhz");
const ARGOS: ModeId = ModeId("argos");
const GOES_DCS: ModeId = ModeId("goes_dcs");
const HRDCP: ModeId = ModeId("meteosat_hrdcp");

fn sarsat_rx() -> Box<dyn Receiver> {
    Box::new(sarsat::rx::SarsatReceiver::new(SARSAT, sarsat::RATE))
}
fn sarsat_gen() -> Box<dyn Generator> {
    Box::new(sarsat::tx::SarsatGen::new(
        SARSAT,
        sarsat::RATE,
        &sarsat::tx::GenOptions::default(),
    ))
}

fn argos_rx() -> Box<dyn Receiver> {
    Box::new(argos::rx::ArgosReceiver::new(ARGOS))
}
fn argos_gen() -> Box<dyn Generator> {
    Box::new(argos::tx::ArgosGen::new(
        ARGOS,
        argos::RATE,
        &argos::tx::GenOptions::default(),
    ))
}

fn goes_dcs_rx() -> Box<dyn Receiver> {
    Box::new(goesdcs::rx::DcsReceiver::new(
        GOES_DCS,
        goesdcs::RATE,
        "GOES DCS",
    ))
}
fn goes_dcs_gen() -> Box<dyn Generator> {
    Box::new(goesdcs::tx::DcsGen::new(
        GOES_DCS,
        goesdcs::RATE,
        &goesdcs::tx::GenOptions::default(),
    ))
}

fn hrdcp_rx() -> Box<dyn Receiver> {
    Box::new(goesdcs::hrdcp_rx::HrdcpReceiver::new(
        HRDCP,
        goesdcs::HRDCP_RATE,
    ))
}
fn hrdcp_gen() -> Box<dyn Generator> {
    Box::new(goesdcs::hrdcp_tx::HrdcpGen::new(
        HRDCP,
        goesdcs::HRDCP_RATE,
        &goesdcs::hrdcp_tx::GenOptions::default(),
    ))
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: SARSAT,
            name: "COSPAS-SARSAT 406 MHz",
            group: "Rescue & Tracking",
            blurb: "COSPAS-SARSAT: 406 MHz distress beacon messages decoded, with the country and position on a map (receive only)",
            default_frequency: 406.028e6,
            sample_rate: sarsat::RATE,
            source_rate: 1_536_000.0,
            bandwidth: 100_000.0,
            band_center: 20_000.0,
            audio: false,
            keys: "sarsat cospas-sarsat cospas 406 406.025 406.028 406.037 406.040 406.050 406.076 epirb elt plb beacon distress emergency sos hex id mid mmsi 121.5 homing t.001 t.018 sgb second generation search and rescue sar maritime aviation personal locator",
        },
        receiver: sarsat_rx,
        generator: Some(sarsat_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: ARGOS,
            name: "Argos",
            group: "Rescue & Tracking",
            blurb: "Argos: PTT-A2 platform bursts at 401.65 MHz (ID, data, Doppler curve) and the 465.9875 MHz satellite downlink HDLC frames (receive only)",
            default_frequency: 401.65e6,
            sample_rate: argos::RATE,
            source_rate: 1_024_000.0,
            bandwidth: 100_000.0,
            band_center: 0.0,
            audio: false,
            keys: "argos ptt ptt-a2 platform transmitter terminal 401.65 401.650 465.9875 cls cnes noaa metop wildlife buoy drifter tracking doppler satellite data collection dcs",
        },
        receiver: argos_rx,
        generator: Some(argos_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: GOES_DCS,
            name: "GOES DCS",
            group: "Rescue & Tracking",
            blurb: "GOES / Meteosat DCS: data collection platform reports (100, 300 and 1200 bit/s) from the whole 401.7 - 402.1 MHz band, with the platform table (receive only)",
            default_frequency: goesdcs::DEFAULT_HZ,
            sample_rate: goesdcs::RATE,
            source_rate: 960_000.0,
            bandwidth: 480_000.0,
            band_center: 0.0,
            audio: false,
            keys: "goes dcs dcp data collection platform 401.7 401.8 401.9 402 noaa nesdis meteosat himawari eumetsat hydrology river gauge rain weather station telemetry pseudo-binary",
        },
        receiver: goes_dcs_rx,
        generator: Some(goes_dcs_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: HRDCP,
            name: "Meteosat HRDCP",
            group: "Rescue & Tracking",
            blurb: "Meteosat High Rate DCP: 1200 symbol/s offset QPSK platform messages, Viterbi, Reed-Solomon and CRC checked (receive only)",
            default_frequency: goesdcs::HRDCP_DEFAULT_HZ,
            sample_rate: goesdcs::HRDCP_RATE,
            source_rate: 960_000.0,
            bandwidth: 240_000.0,
            band_center: 0.0,
            audio: false,
            keys: "meteosat hrdcp high rate dcp dcs data collection platform eumetsat 402.2 402.3 402.4 oqpsk synop weather station hydrology",
        },
        receiver: hrdcp_rx,
        generator: Some(hrdcp_gen),
    },
];
