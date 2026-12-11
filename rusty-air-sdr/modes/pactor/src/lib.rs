// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! RustyAirSDR modes: PACTOR-I (core/src/pactor), Robust Packet (core/src/rpr), STANAG 4539 high-rate serial tone, 3G-ALE
//! and Link 11 CLEW (core/src/hfutil). Every receiver takes complex baseband with the dial (suppressed carrier) at 0 Hz
//! and reads its upper sideband.

#![allow(clippy::needless_range_loop)]
#![allow(clippy::too_many_arguments)]

pub mod ale3g;
pub mod hdr;
pub mod link11;
pub mod pactor1;
pub mod rpr;

#[cfg(test)]
mod testutil;

use rusty_air_sdr_core::{ModeDef, ModeInfo};
use rusty_air_sdr_mode_hfutil::common::{RATE24, SRC_RATE};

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
    ModeDef {
        info: ModeInfo {
            id: rpr::ID,
            name: "Robust Packet (RPR, needs a user test)",
            group: HF_DATA,
            blurb: "Robust Packet: HF AX.25 packet, 8 OFDM carriers, speed level and bursts (physical layer only, needs a recording)",
            default_frequency: 10.1473e6,
            sample_rate: rpr::RATE,
            source_rate: SRC_RATE,
            bandwidth: 3_000.0,
            band_center: 1_500.0,
            audio: false,
            keys: "rpr robust packet scs hf aprs winlink ax25 ax.25 ofdm dbpsk dqpsk 8 carriers 500 hz 10147.3 30m tracker dsp tnc",
        },
        receiver: rpr::receiver,
        generator: Some(rpr::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: ale3g::ID,
            name: "3G-ALE",
            group: HF_DATA,
            blurb: "3G-ALE: third-generation HF link setup, traffic management and HDL / LDL data bursts BW0 to BW4 (simulated signals only)",
            default_frequency: 7.0e6,
            sample_rate: RATE24,
            source_rate: SRC_RATE,
            bandwidth: 3_000.0,
            band_center: 1_800.0,
            audio: false,
            keys: "3g-ale 3g ale third generation stanag 4538 mil-std-188-141b appendix c bw0 hf link establishment le_call handshake bw1 bw2 bw3 bw4 hdl ldl tm_request traffic management",
        },
        receiver: ale3g::receiver,
        generator: Some(ale3g::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: hdr::ID,
            name: "STANAG 4539",
            group: HF_DATA,
            blurb: "STANAG 4539: MIL-STD-188-110C high-rate HF data modem, 3200 to 12800 bit/s (simulated signals only)",
            default_frequency: 7.0e6,
            sample_rate: RATE24,
            source_rate: SRC_RATE,
            bandwidth: 3_000.0,
            band_center: 1_800.0,
            audio: false,
            keys: "stanag 4539 mil-std-188-110c 110b appendix c high rate hdr hf modem qam 9600 64qam 5066 data utility",
        },
        receiver: hdr::receiver,
        generator: Some(hdr::generator),
    },
];
