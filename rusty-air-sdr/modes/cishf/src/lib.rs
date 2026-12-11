// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: CIS (Russian) HF data modes and STANAG 4481 FSK, receive only (port of core/src/cishf and
//! core/src/hfutil/hfu_4481.cpp). The CIS receivers take complex baseband at 12 kHz with the dial (suppressed carrier) at
//! 0 Hz and read the upper sideband; STANAG 4481 takes 24 kHz.

// Numeric code indexes several arrays with one counter, as the C++ it follows.
#![allow(clippy::needless_range_loop)]

pub mod bee;
pub mod cis12;
pub mod cis14;
pub mod cis3000;
pub mod cis36;
pub mod dsp;
pub mod fsk;
pub mod r#gen;
pub mod ofdm;
pub mod rx;
pub mod s4481;

#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};
use rx::{CisGen, CisReceiver, Kind};

const GROUP: &str = "HF Telegraph & FSK";
/// Source rate asked of a radio.
const SRC_RATE: f64 = 2_400_000.0;

macro_rules! cis_row {
    ($id:literal, $name:literal, $blurb:literal, $keys:literal, $kind:expr, $rx:ident, $gen:ident) => {{
        fn $rx() -> Box<dyn Receiver> {
            Box::new(CisReceiver::new(ModeId($id), $kind))
        }
        fn $gen() -> Box<dyn Generator> {
            Box::new(CisGen::new(ModeId($id), $kind))
        }
        ModeDef {
            info: ModeInfo {
                id: ModeId($id),
                name: $name,
                group: GROUP,
                blurb: $blurb,
                default_frequency: 8.0e6,
                sample_rate: dsp::RATE,
                source_rate: SRC_RATE,
                bandwidth: 4_000.0,
                band_center: 2_000.0,
                audio: false,
                keys: $keys,
            },
            receiver: $rx,
            generator: Some($gen),
        }
    }};
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    cis_row!(
        "cis_bee",
        "CIS-36-50 / 50-50 (BEE)",
        "CIS-36-50 / CIS-50-50 (BEE): message framing of the Russian Navy FSK system, characters as hex (receive only, simulated only)",
        "cis-36-50 cis-50-50 cis36 cis50 bee bee-36 bee36 t600 t-600 russian navy fsk hf sigidwiki",
        Kind::Bee,
        rx_bee,
        gen_bee
    ),
    cis_row!(
        "cis_14",
        "CIS-14",
        "CIS-14: 96 Bd FSK, 14-bit frames shown raw (receive only, simulated only)",
        "cis-14 cis14 amor amor96 russian fsk 96 baud hf sigidwiki",
        Kind::Cis14,
        rx_cis14,
        gen_cis14
    ),
    cis_row!(
        "cis_12_ms5",
        "CIS-12 (MS5)",
        "CIS-12 (MS5): 12-carrier PSK modem, pilot and phase steps (physical layer only, simulated only)",
        "cis-12 cis12 ms5 ms-5 at-3004d at3004d at-3104d fire t-230 russian 12 tone psk 3300 pilot hf sigidwiki",
        Kind::Cis12,
        rx_cis12,
        gen_cis12
    ),
    cis_row!(
        "cis_36_mfsk",
        "CIS-36 (MFSK)",
        "CIS-36 MFSK: identification only (simulated only)",
        "cis-36 cis36 mfsk-36 mfsk36 russian mfsk arq hf identification sigidwiki",
        Kind::Cis36,
        rx_cis36,
        gen_cis36
    ),
    cis_row!(
        "cis_ofdm_hdr",
        "CIS OFDM HDR",
        "CIS OFDM HDR (CIS-45 / 60 / 93): identification only (simulated only)",
        "cis-45 cis45 cis-60 cis60 cis-93 cis93 cis ofdm hdr modem russian ofdm hf identification sigidwiki",
        Kind::Hdr,
        rx_hdr,
        gen_hdr
    ),
    cis_row!(
        "cis_128",
        "CIS-128",
        "CIS-128: identification only (simulated only)",
        "cis-128 cis128 russian ofdm 128 tone hf identification sigidwiki",
        Kind::C128,
        rx_c128,
        gen_c128
    ),
    cis_row!(
        "cis_3000",
        "CIS-3000",
        "CIS-3000: identification only (simulated only)",
        "cis-3000 cis3000 russian single carrier 8psk 3000 baud hf identification sigidwiki",
        Kind::C3000,
        rx_c3000,
        gen_c3000
    ),
    ModeDef {
        info: ModeInfo {
            id: s4481::ID,
            name: "STANAG 4481 FSK",
            group: GROUP,
            blurb: "STANAG 4481 FSK: naval broadcast, single or 16-channel FSK, plain text shown (simulated signals only)",
            default_frequency: 7.0e6,
            sample_rate: s4481::RATE,
            source_rate: SRC_RATE,
            bandwidth: 3_400.0,
            band_center: 1_700.0,
            audio: false,
            keys: "stanag 4481 naval broadcast fsk ratt vft multichannel 16 channel 850 85 hz shift ita2 75 baud",
        },
        receiver: s4481::receiver,
        generator: Some(s4481::generator),
    },
];
