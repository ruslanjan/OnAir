// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: the WSJT-X family (FT8, FT4, FT2, WSPR, JT65, JT9, JT4, Q65, FST4 / FST4W, MSK144).
// The DSP and code tables are ported index by index from the C++ (and WSJT-X's Fortran): indexed loops keep them
// comparable line by line. `!(x > 0.0)` is meant: it is also true for NaN.
#![allow(
    clippy::needless_range_loop,
    clippy::too_many_arguments,
    clippy::neg_cmp_op_on_partial_ord
)]

pub mod common;
pub mod conv;
pub mod dsp;
pub mod fst4;
pub mod ftx;
pub mod jt4;
pub mod jt65;
pub mod jt72;
pub mod jt9;
pub mod ldpc;
pub mod msg77;
pub mod msk144;
pub mod q65;
pub mod rx;
pub mod signal;
pub mod tables;
pub mod wave;
pub mod wsprmsg;

use rusty_air_sdr_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};
use rx::WsjtRx;
use signal::{GenOptions, WsjtGen};
use wave::Mode;

const GROUP: &str = "Amateur - Weak Signal";
/// The USB audio band shown on the spectrum, Hz.
const BW: f64 = 2800.0;

const fn info(
    id: &'static str,
    name: &'static str,
    blurb: &'static str,
    keys: &'static str,
    freq: f64,
) -> ModeInfo {
    ModeInfo {
        id: ModeId(id),
        name,
        group: GROUP,
        blurb,
        default_frequency: freq,
        sample_rate: common::AUDIO_RATE,
        source_rate: 2_400_000.0,
        bandwidth: BW,
        band_center: BW / 2.0,
        audio: false,
        keys,
    }
}

macro_rules! mode_def {
    ($id:literal, $mode:expr, $name:literal, $blurb:literal, $keys:literal, $freq:expr) => {
        ModeDef {
            info: info($id, $name, $blurb, $keys, $freq),
            receiver: || -> Box<dyn Receiver> { Box::new(WsjtRx::new(ModeId($id))) },
            generator: Some(|| -> Box<dyn Generator> {
                let mut o = GenOptions::new($mode);
                o.utc_align = true;
                Box::new(WsjtGen::new(ModeId($id), o))
            }),
        }
    };
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    mode_def!(
        "ft8",
        Mode::Ft8,
        "FT8",
        "FT8 weak-signal contacts in 15 s slots, 14.074 MHz",
        "ft8 wsjt hf digital",
        14.074e6
    ),
    mode_def!(
        "ft4",
        Mode::Ft4,
        "FT4",
        "FT4 contest mode in 7.5 s slots, 14.080 MHz",
        "ft4 wsjt hf digital",
        14.080e6
    ),
    mode_def!(
        "ft2",
        Mode::Ft2,
        "FT2",
        "FT2 in 3.75 s slots, 14.084 MHz",
        "ft2 wsjt hf digital",
        14.084e6
    ),
    mode_def!(
        "wspr",
        Mode::Wspr,
        "WSPR",
        "WSPR propagation beacons in 2 minute slots, 14.0956 MHz",
        "wspr wsjt hf digital beacon propagation",
        14.0956e6
    ),
    mode_def!(
        "jt65",
        Mode::Jt65,
        "JT65",
        "JT65 weak-signal contacts (65-FSK, Reed-Solomon, 60 s periods, sub-modes A, B, C), 14.076 MHz",
        "jt65 wsjt hf digital eme",
        14.076e6
    ),
    mode_def!(
        "jt9",
        Mode::Jt9,
        "JT9",
        "JT9 weak-signal contacts (9-FSK, convolutional code, 60 s periods, 15 Hz wide), 14.078 MHz",
        "jt9 wsjt hf digital",
        14.078e6
    ),
    mode_def!(
        "q65",
        Mode::Q65,
        "Q65",
        "Q65 (A to E, 15 s to 5 min periods) for EME, scatter and weak-signal work: Q-ary repeat-accumulate code, 65-FSK",
        "q65 wsjt hf digital eme scatter",
        14.100e6
    ),
    mode_def!(
        "fst4",
        Mode::Fst4,
        "FST4",
        "FST4 and FST4W (15 s to 30 min periods, 4-GFSK, LDPC (240,101) / (240,74)) for LF, MF and HF weak-signal contacts and beacons",
        "fst4 fst4w wsjt hf digital beacon lf mf",
        1.8366e6
    ),
    mode_def!(
        "msk144",
        Mode::Msk144,
        "MSK144",
        "MSK144 meteor scatter (72 ms frames, 2000 baud, 15 s periods): decodes the short bursts of meteor trails",
        "msk144 wsjt meteor scatter",
        28.145e6
    ),
    mode_def!(
        "jt4",
        Mode::Jt4,
        "JT4",
        "JT4 EME weak-signal contacts (4-FSK, convolutional code, 47 s transmissions, sub-modes A to G)",
        "jt4 wsjt eme moonbounce hf digital",
        144.120e6
    ),
];

#[cfg(test)]
mod tests;
