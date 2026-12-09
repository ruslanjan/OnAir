// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: DGPS beacons (MSK, RTCM SC-104 v2), SBAS (L1 250 bit
//! messages, DO-229) and NavIC (IRNSS L5 SPS navigation messages).

pub mod dgps;
pub mod dsss;
pub mod fec;
pub mod front;
pub mod navic;
pub mod sbas;
pub mod util;

use onair_core::{ModeDef, ModeInfo};

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: dgps::ID,
            name: "DGPS beacon",
            group: "Navigation",
            blurb: "DGPS beacons: the differential correction stations that broadcast GPS corrections (283.5 - 325 kHz, MSK 50 / 100 / 200 bit/s, RTCM SC-104)",
            default_frequency: 300.0e3,
            sample_rate: dgps::FS,
            source_rate: 960_000.0,
            bandwidth: 500.0,
            band_center: 0.0,
            audio: false,
            keys: "dgps beacon differential gps rtcm sc-104 msk 300 khz 200 bit",
        },
        receiver: || Box::new(dgps::DgpsRx::new()),
        generator: Some(|| Box::new(dgps::DgpsGen::default())),
    },
    ModeDef {
        info: ModeInfo {
            id: sbas::ID,
            name: "SBAS",
            group: "Navigation",
            blurb: "SBAS: the correction messages of the geostationary augmentation satellites (WAAS, EGNOS, MSAS, GAGAN, 1575.42 MHz), needs an active antenna",
            default_frequency: sbas::L1_HZ,
            sample_rate: dsss::FS,
            source_rate: 2_400_000.0,
            bandwidth: 2_046_000.0,
            band_center: 0.0,
            audio: false,
            keys: "sbas waas egnos msas gagan sdcm bdsbas kass augmentation geostationary correction corrections udre ionospheric grid igp prn mask 123 127 131 133 135 138 integrity l1",
        },
        receiver: || Box::new(sbas::SbasRx::new()),
        generator: Some(|| Box::new(sbas::SbasGen::default())),
    },
];
