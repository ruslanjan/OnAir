// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: x40b, a part of the C++ 4.0 signal modes (`core/src/x40`): the OOK pulse analyser, SCADA telemetry,
//! RC PPM, the passband classifier, FSK modems, the Rivet HF modes (XPA, XPA2, CROWD36, F01, F06, GW FSK), the UVB-76
//! and VLF MSK monitors and the meters (MER, frequency accuracy, PTT log, input health, phase noise, SSB test).

#![allow(clippy::needless_range_loop)]
#![allow(clippy::neg_cmp_op_on_partial_ord)]
#![allow(clippy::too_many_arguments)]

pub mod common;
pub mod rcppm;

use onair_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};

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

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    def(
        rcppm::ID,
        "RC model PPM (72 MHz)",
        "Radio Control & Drones",
        "RC model PPM: channel count and stick values",
        72.35e6,
        rcppm::RATE,
        1_000_000.0,
        40_000.0,
        "rc model ppm radio control transmitter channels servo 72 mhz 35 mhz 27 mhz aircraft futaba jr",
        rcppm::receiver,
        rcppm::generator,
    ),
];
