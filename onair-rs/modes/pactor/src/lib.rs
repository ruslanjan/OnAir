// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! OnAir modes: PACTOR-I (core/src/pactor), Robust Packet (core/src/rpr), STANAG 4539 high-rate serial tone, 3G-ALE
//! and Link 11 CLEW (core/src/hfutil). Every receiver takes complex baseband with the dial (suppressed carrier) at 0 Hz
//! and reads its upper sideband.

#![allow(clippy::needless_range_loop)]
#![allow(clippy::too_many_arguments)]

pub mod pactor1;

#[cfg(test)]
mod testutil;

use onair_core::{ModeDef, ModeInfo};
use onair_mode_hfutil::common::SRC_RATE;

const HF_DATA: &str = "HF Data";

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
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
}];
