// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: x40c, a part of the C++ 4.0 signal modes (`core/src/x40`): the meters (FM SINAD, FSK parameters, Y-factor
//! noise figure, CW keying, noise floor, NFM deviation and CTCSS, AFSK tones, transmitter stability, crest factor, occupied
//! bandwidth, stream glitches) and the interference-hunting finders (power-line noise, occupancy, intermodulation, spurs and
//! images, frequency hoppers, birdies, bursts, spectral kurtosis). All are measurement modes: they report tables, text and
//! pictures, no decodes.

#![allow(clippy::needless_range_loop)]
#![allow(clippy::neg_cmp_op_on_partial_ord)]
#![allow(clippy::too_many_arguments)]

pub mod common;
pub mod sinad;

use onair_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};

#[allow(clippy::too_many_arguments)]
const fn def(
    id: ModeId,
    name: &'static str,
    group: &'static str,
    blurb: &'static str,
    freq: f64,
    rate: f64,
    source_rate: f64,
    bw: f64,
    keys: &'static str,
    receiver: fn() -> Box<dyn Receiver>,
    generator: fn() -> Box<dyn Generator>,
) -> ModeDef {
    ModeDef {
        info: ModeInfo {
            id,
            name,
            group,
            blurb,
            default_frequency: freq,
            sample_rate: rate,
            source_rate,
            bandwidth: bw,
            band_center: 0.0,
            audio: false,
            keys,
        },
        receiver,
        generator: Some(generator),
    }
}

const METERS: &str = "Meters";
const HUNT: &str = "Interference Hunting";

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    def(
        sinad::ID,
        "FM SINAD meter",
        METERS,
        "FM SINAD: SINAD, THD, deviation",
        146.52e6,
        sinad::RATE,
        sinad::RATE,
        16_000.0,
        "sinad fm thd distortion deviation sensitivity 12 db test tone 1 khz repeater audio quality",
        sinad::receiver,
        sinad::generator,
    ),
];
