// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: Mode S uplink (1030 MHz interrogations) and CODAR / HF ocean radar. Ports of C++ core/src/uplink and
//! core/src/codar.
// `!(x > y)` is meant: it is also true for NaN.
#![allow(
    clippy::too_many_arguments,
    clippy::needless_range_loop,
    clippy::neg_cmp_op_on_partial_ord
)]

pub mod codar;
pub mod uplink;

use rusty_air_sdr_core::{ModeDef, ModeInfo};

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: uplink::ID,
            name: "Mode S uplink",
            group: "Radar",
            blurb: "Mode S uplink: interrogators, rotation periods, aircraft asked for registers, TCAS coordination",
            default_frequency: 1030.0e6,
            sample_rate: uplink::RATE,
            source_rate: uplink::RATE,
            bandwidth: 8.0e6,
            band_center: 0.0,
            audio: false,
            keys: "mode s uplink 1030 interrogation interrogator radar ssr all-call roll-call tcas acas uf11 comm-b bds sidelobe",
        },
        receiver: uplink::receiver,
        generator: Some(uplink::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: codar::ID,
            name: "CODAR / HF ocean radar",
            group: "Radar",
            blurb: "CODAR / HF ocean radar: the coastal radar chirps on the HF bands (receive only)",
            default_frequency: codar::DEFAULT_HZ,
            sample_rate: codar::RATE,
            source_rate: codar::RATE,
            bandwidth: 0.9 * codar::RATE,
            band_center: 0.0,
            audio: false,
            keys: "codar seasonde wera hf radar ocean radar oceanographic fmcw chirp sweep sweeps current surface 4 mhz 13 mhz 25 mhz 42 mhz call sign morse cw id ilfm",
        },
        receiver: codar::receiver,
        generator: Some(codar::generator),
    },
];
