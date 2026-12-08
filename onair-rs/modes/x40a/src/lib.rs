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
pub mod fmmon;

use onair_core::{ModeDef, ModeInfo};

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: fmmon::ID,
        name: "FM modulation monitor",
        group: "Broadcast Radio",
        blurb: "FM monitor: deviation, pilot, RDS, MPX power",
        default_frequency: 100.0e6,
        sample_rate: fmmon::RATE,
        source_rate: 1_000_000.0,
        bandwidth: 200_000.0,
        band_center: 0.0,
        audio: false,
        keys: "fm modulation monitor deviation pilot 19 khz rds injection mpx power sca subcarrier stereo overmodulation bs.412 broadcast engineer",
    },
    receiver: fmmon::receiver,
    generator: Some(fmmon::generator),
}];
