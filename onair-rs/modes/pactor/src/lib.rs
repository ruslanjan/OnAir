// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! OnAir modes: PACTOR-I (core/src/pactor), Robust Packet (core/src/rpr), STANAG 4539 high-rate serial tone, 3G-ALE
//! and Link 11 CLEW (core/src/hfutil). Every receiver takes complex baseband with the dial (suppressed carrier) at 0 Hz
//! and reads its upper sideband.

#![allow(clippy::needless_range_loop)]
#![allow(clippy::too_many_arguments)]

pub mod link11;
pub mod pactor1;

#[cfg(test)]
mod testutil;

use onair_core::{ModeDef, ModeInfo};
use onair_mode_hfutil::common::{RATE24, SRC_RATE};

const HF_DATA: &str = "HF Data";

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: pactor1::ID,
            name: "PACTOR-I (experimental)",
            group: HF_DATA,
            blurb: "PACTOR-I: HF ARQ and FEC packets of both stations, monitor only (experimental)",
            default_frequency: 14.080e6,
            sample_rate: pactor1::RATE,
            source_rate: SRC_RATE,
            bandwidth: 3_000.0,
            band_center: 1_500.0,
            audio: false,
            keys: "pactor pactor-i pactor 1 scs hf arq fec unproto amtor sitor fsk 100 baud 200 baud memory arq huffman amateur digital winlink",
        },
        receiver: pactor1::receiver,
        generator: Some(pactor1::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: link11::ID,
            name: "Link 11 CLEW",
            group: HF_DATA,
            blurb: "Link 11 CLEW: message detector and frame structure, no data (simulated signals only)",
            default_frequency: 7.0e6,
            sample_rate: RATE24,
            source_rate: SRC_RATE,
            bandwidth: 3_000.0,
            band_center: 1_500.0,
            audio: false,
            keys: "link 11 link-11 clew tadil a mil-std-188-203 16 tone 605 2915 doppler hf tactical data link frame",
        },
        receiver: link11::receiver,
        generator: Some(link11::generator),
    },
];
