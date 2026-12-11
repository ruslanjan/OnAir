// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: HD Radio (NRSC-5), CDR (China Digital Radio, GY/T 268) and AM stereo (C-QUAM). Port of `core/src/hdr`, `core/src/cdr`
//! and `core/src/cquam`. See README.md for what is ported and what is not.

pub mod cdr;
pub mod cquam;
pub mod hd;
pub mod util;

#[cfg(test)]
mod tests_cdr;
#[cfg(test)]
mod tests_cquam;
#[cfg(test)]
mod tests_hd;

use rusty_air_sdr_core::{ModeDef, ModeInfo};

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: hd::ID,
            name: "HD Radio",
            group: "Broadcast Radio",
            blurb: "HD Radio: the digital part of hybrid FM and AM stations",
            default_frequency: 98.5e6,
            sample_rate: hd::rx::RATE,
            source_rate: 2_000_000.0,
            bandwidth: 400_000.0,
            band_center: 0.0,
            audio: true,
            keys: "hd radio nrsc-5 nrsc5 iboc ibiquity xperi digital fm am hybrid sis psd lot album art station logo usa",
        },
        receiver: || Box::new(hd::rx::HdrReceiver::new()),
        generator: Some(|| Box::new(hd::txgen::HdrGen::new())),
    },
    ModeDef {
        info: ModeInfo {
            id: cdr::ID,
            name: "CDR",
            group: "Broadcast Radio",
            blurb: "CDR: China's digital radio in the FM band",
            default_frequency: 106.1e6,
            sample_rate: cdr::rx::RATE,
            source_rate: 2_000_000.0,
            bandwidth: 500_000.0,
            band_center: 0.0,
            audio: true,
            keys: "cdr china digital radio gy/t 268 cdradio ofdm ldpc dra dra+ fm band hybrid sarft nrta",
        },
        receiver: || Box::new(cdr::rx::CdrReceiver::new()),
        generator: Some(|| Box::new(cdr::txgen::CdrGen::new())),
    },
    ModeDef {
        info: ModeInfo {
            id: cquam::ID,
            name: "AM stereo (C-QUAM)",
            group: "Broadcast Radio",
            blurb: "AM stereo: C-QUAM on medium wave, stereo found by its 25 Hz pilot",
            default_frequency: 999.0e3,
            sample_rate: cquam::RATE,
            source_rate: 2_000_000.0,
            bandwidth: 20_000.0,
            band_center: 0.0,
            audio: true,
            keys: "cquam c-quam am stereo am-stereo motorola medium wave mw pilot 25 hz kahn harris magnavox",
        },
        receiver: || Box::new(cquam::CquamReceiver::new()),
        generator: Some(|| Box::new(cquam::CquamGen::new())),
    },
];
