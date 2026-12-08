// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: x40a, a part of the C++ 4.0 signal modes (`core/src/x40`): broadcast monitors (FM, AM, STL, DARC), navaids
//! and radar (ILS markers, GRAVES, radar pulses, SSR interrogations), navigation (GNSS interference, RTK RTCM3), the
//! satellite Doppler logger, science (Radio Jove bursts, beacon propagation, fading), DCR, Golay paging and the
//! RFID / Qi decoders.

#![allow(clippy::needless_range_loop)]
#![allow(clippy::neg_cmp_op_on_partial_ord)]
#![allow(clippy::too_many_arguments)]

pub mod common;
pub mod darc;
pub mod ammon;
pub mod fmmon;
pub mod marker;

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

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    def(
        fmmon::ID,
        "FM modulation monitor",
        "Broadcast Radio",
        "FM monitor: deviation, pilot, RDS, MPX power",
        100.0e6,
        fmmon::RATE,
        1_000_000.0,
        200_000.0,
        "fm modulation monitor deviation pilot 19 khz rds injection mpx power sca subcarrier stereo overmodulation bs.412 broadcast engineer",
        fmmon::receiver,
        fmmon::generator,
    ),
    def(
        ammon::ID,
        "AM modulation monitor",
        "Broadcast Radio",
        "AM monitor: depth, peaks, hum, bandwidth",
        1.0e6,
        ammon::RATE,
        250_000.0,
        12_000.0,
        "am modulation monitor depth overmodulation carrier offset hum asymmetry audio bandwidth mw sw lw broadcast",
        ammon::receiver,
        ammon::generator,
    ),
    def(
        marker::ID,
        "ILS marker beacons (75 MHz)",
        "Navaids & Radar",
        "ILS marker beacons: outer, middle and inner marker tones and keying",
        75.0e6,
        marker::RATE,
        250_000.0,
        12_000.0,
        "ils marker beacon outer middle inner 75 mhz 400 1300 3000 hz localizer glide path approach",
        marker::receiver,
        marker::generator,
    ),

    def(
        darc::ID,
        "DARC",
        "Broadcast Radio",
        "FM 76 kHz data subcarrier",
        100.0e6,
        darc::RATE,
        1_000_000.0,
        200_000.0,
        "darc data radio channel fm 76 khz subcarrier msk 16 kbit/s multiplex japan broadcast vics traffic",
        darc::receiver,
        darc::generator,
    ),
];
