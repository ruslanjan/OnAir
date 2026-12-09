// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: TD-SCDMA and CDMA2000 cells (cell search and the public broadcast only), and the Chinese railway
//! KLW and TDCS messages. Receive only: nothing is decrypted and no user traffic is decoded.
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

// Ported index-heavy DSP code reads closest to its source with index loops.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

use onair_core::{ModeDef, ModeInfo};

pub mod railway;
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
];
