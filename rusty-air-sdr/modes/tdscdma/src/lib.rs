// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: TD-SCDMA and CDMA2000 cells (cell search and the public broadcast only), and the Chinese railway
//! KLW and TDCS messages. Receive only: nothing is decrypted and no user traffic is decoded.
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

// Ported index-heavy DSP code reads closest to its source with index loops.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

use rusty_air_sdr_core::{ModeDef, ModeInfo};

pub mod cdma;
pub mod railway;
pub mod tdscdma;
pub mod util;

const GROUP: &str = "Cellular & Rail";

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: railway::KLW,
            name: "KLW",
            group: GROUP,
            blurb: "Chinese railway end-of-train messages: 1200 bit/s FFSK, BCH and CRC, locomotive and tail IDs, brake pressure, commands and clock calibration (receive only)",
            default_frequency: 866.2375e6,
            sample_rate: railway::RAILWAY_RATE,
            source_rate: 960_000.0,
            bandwidth: 35_000.0,
            band_center: 0.0,
            audio: false,
            keys: "klw chinese railway end of train tail pressure ffsk cir 客车列尾 风压",
        },
        receiver: || {
            Box::new(railway::rx::RailwayReceiver::new(
                railway::proto::Protocol::Klw,
            ))
        },
        generator: Some(|| {
            Box::new(railway::testsig::RailwayGen::new(
                railway::proto::Protocol::Klw,
                25.0,
                0.0,
                0.0,
                false,
                1,
            ))
        }),
    },
    ModeDef {
        info: ModeInfo {
            id: railway::TDCS,
            name: "TDCS",
            group: GROUP,
            blurb: "Chinese railway train dispatch messages: 1200 bit/s FFSK, BCH and CRC, train and locomotive IDs, speed, mileage, consist and station fields (receive only)",
            default_frequency: 457.55e6,
            sample_rate: railway::RAILWAY_RATE,
            source_rate: 960_000.0,
            bandwidth: 35_000.0,
            band_center: 0.0,
            audio: false,
            keys: "tdcs dmis chinese railway train dispatch ffsk cir 车次 公里标",
        },
        receiver: || {
            Box::new(railway::rx::RailwayReceiver::new(
                railway::proto::Protocol::Tdcs,
            ))
        },
        generator: Some(|| {
            Box::new(railway::testsig::RailwayGen::new(
                railway::proto::Protocol::Tdcs,
                25.0,
                0.0,
                0.0,
                false,
                1,
            ))
        }),
    },
    ModeDef {
        info: ModeInfo {
            id: cdma::CDMA2000,
            name: "CDMA2000 cells",
            group: GROUP,
            blurb: "cdma2000 / IS-95 base stations in a 1.25 MHz channel: every pilot by PN offset (Ec/Io, level, carrier offset) and its Sync Channel Message: system and network identity (SID, NID), pilot PN, protocol revision, system time, leap seconds, local time offset, paging channel rate and frequency. Receive only, public broadcast",
            default_frequency: 878.49e6,
            sample_rate: cdma::phy::FS,
            source_rate: cdma::phy::FS,
            bandwidth: 1.25e6,
            band_center: 0.0,
            audio: false,
            keys: "cdma cdma2000 is-95 is95 1x 2g 3g pilot pn sync channel sid nid base station band class 0 800 pcs 1900 verizon sprint",
        },
        receiver: || Box::new(cdma::rx::CdmaReceiver::new()),
        generator: Some(|| {
            Box::new(cdma::testsig::CdmaGen::new(
                &cdma::testsig::test_cells(),
                0.0,
                10.0,
                0.0,
                1,
            ))
        }),
    },
    ModeDef {
        info: ModeInfo {
            id: tdscdma::TDSCDMA,
            name: "TD-SCDMA cells",
            group: GROUP,
            blurb: "TD-SCDMA (3G TDD, 1.28 Mcps) cells in a 1.6 MHz channel: the downlink pilot's SYNC-DL code (code group), the cell parameter (scrambling code and midamble) from time slot 0, the frame parity and P-CCPCH position from the SYNC-DL phases, level and carrier offset. Receive only; the broadcast channel is not decoded",
            default_frequency: 2017.4e6,
            sample_rate: tdscdma::phy::FS,
            source_rate: tdscdma::phy::FS,
            bandwidth: 1.6e6,
            band_center: 0.0,
            audio: false,
            keys: "td-scdma tdscdma 3g tdd china mobile 1.28 mcps dwpts sync-dl midamble cell parameter code group band a f 2010 1880",
        },
        receiver: || Box::new(tdscdma::rx::TdscdmaReceiver::new()),
        generator: Some(|| {
            Box::new(tdscdma::testsig::TdscdmaGen::new(
                &tdscdma::testsig::test_cells(),
                0.0,
                10.0,
                0.0,
                1,
            ))
        }),
    },
];
