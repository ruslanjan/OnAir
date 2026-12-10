// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: radiosondes (RS41, RS92, DFM, M10 / M20, LMS6, iMet, iMet-54, MRZ, iMS-100, GTH), time signals (DCF77, MSF,
//! WWVB, JJY, BPC, RBU, WWV / WWVH) and Horus balloon telemetry (Horus Binary v1 / v2 4FSK and RTTY).

// Numeric code indexes several arrays with one counter, as the C++ it follows.
#![allow(clippy::needless_range_loop)]
// `!(x >= y)` on floats is meant: it is true for NaN as well, which is how bad input is turned away
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod horus;
pub mod sonde;
pub mod time;
pub mod util;

use rusty_air_sdr_core::{ModeDef, ModeInfo};

const GROUP: &str = "Weather & Sondes";

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: sonde::ID,
            name: "Radiosonde",
            group: GROUP,
            blurb: "Radiosonde weather balloons: position, altitude and weather data",
            default_frequency: 403.0e6,
            sample_rate: sonde::RATE,
            source_rate: 2_400_000.0,
            bandwidth: 20_000.0,
            band_center: 0.0,
            audio: false,
            keys: "radiosonde sonde weather balloon rs41 rs92 dfm m10 m20 lms6 imet mrz meisei ims-100 gth 400 403 406 mhz",
        },
        receiver: sonde::receiver,
        generator: Some(sonde::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: time::ID,
            name: "Time signals",
            group: GROUP,
            blurb: "Time signals: the time and date from the LF and HF time stations",
            default_frequency: 77_500.0,
            sample_rate: time::RATE,
            source_rate: 2_400_000.0,
            bandwidth: 2_000.0,
            band_center: 0.0,
            audio: false,
            keys: "time signal clock dcf77 msf wwvb jjy wwv wwvh atomic clock radio clock time code lf 77.5 khz 60 khz 40 khz utc leap second dst summer time bpc hla",
        },
        receiver: time::receiver,
        generator: Some(time::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: horus::ID,
            name: "Horus balloons",
            group: GROUP,
            blurb: "Horus Binary and RTTY high-altitude balloons: position, altitude, temperature, voltage, satellites (receive only)",
            default_frequency: 434.2e6,
            sample_rate: horus::RATE,
            source_rate: 2_400_000.0,
            bandwidth: 3_000.0,
            band_center: 0.0,
            audio: false,
            keys: "horus binary 4fsk horusdemodlib horus-gui balloon hab high altitude rtty ukhas rs41ng sondehub amateur payload 434 434.650 437.6",
        },
        receiver: horus::receiver,
        generator: Some(horus::generator),
    },
];
