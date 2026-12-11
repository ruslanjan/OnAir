// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR HF text modes: CW (skimmer), JS8Call, CP16, PSK31, FSQ, ARDOP (monitor), MT63, SITOR and the ROS detector.
//! The sideband modes take complex baseband at 12 kHz centred on the dial (suppressed carrier) frequency and read its
//! upper sideband (positive frequencies); CW takes 48 kHz and reads both sides of the dial.

// Numeric code indexes several arrays with one counter, as the C++ it follows.
#![allow(clippy::needless_range_loop)]
// `!(x >= y)` on floats is meant: it is true for NaN as well, which is how bad input is turned away
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod ardop;
pub mod common;
pub mod cp16;
pub mod cw;
pub mod fsq;
pub mod js8;
pub mod mt63;
pub mod psk;
pub mod roshf;
pub mod sitor;

use rusty_air_sdr_core::{ModeDef, ModeInfo};

const SRC_RATE: f64 = 2_400_000.0;
const TEXT: &str = "Amateur - Text Modes";

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: cw::ID,
            name: "CW",
            group: TEXT,
            blurb: "CW (Morse) skimmer: every signal in a 14 kHz window, 5 to 50 WPM, on the HF CW segments",
            default_frequency: 14.020e6,
            sample_rate: cw::RATE,
            source_rate: SRC_RATE,
            bandwidth: 14_000.0,
            band_center: 0.0,
            audio: false,
            keys: "cw morse skimmer hf amateur telegraphy",
        },
        receiver: cw::receiver,
        generator: Some(cw::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: psk::ID,
            name: "PSK31",
            group: TEXT,
            blurb: "PSK31 / PSK63 keyboard chat (BPSK and QPSK): every signal in the 3 kHz passband at once, 14.070 MHz",
            default_frequency: 14.070e6,
            sample_rate: common::RATE,
            source_rate: SRC_RATE,
            bandwidth: 3_800.0,
            band_center: 2_000.0,
            audio: false,
            keys: "psk31 psk63 bpsk qpsk psk varicode keyboard chat hf amateur digital",
        },
        receiver: psk::receiver,
        generator: Some(psk::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: js8::ID,
            name: "JS8Call",
            group: TEXT,
            blurb: "JS8Call keyboard messaging (8-FSK, normal / fast / turbo slots): heartbeats, directed messages, relays, 14.078 MHz",
            default_frequency: 14.078e6,
            sample_rate: common::RATE,
            source_rate: SRC_RATE,
            bandwidth: 3_000.0,
            band_center: 1_700.0,
            audio: false,
            keys: "js8 js8call ft8 weak signal messaging heartbeat relay grid hf amateur digital",
        },
        receiver: js8::receiver,
        generator: Some(js8::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: sitor::ID,
            name: "SITOR",
            group: TEXT,
            blurb: "SITOR-B (FEC) and SITOR-A / AMTOR (ARQ) teletype, CCIR 476, 100 baud FSK with 170 Hz shift: NAVTEX and HF coast stations",
            default_frequency: 518.0e3,
            sample_rate: common::RATE,
            source_rate: SRC_RATE,
            bandwidth: 3_000.0,
            band_center: 1_700.0,
            audio: false,
            keys: "sitor ccir 476 fec-b navtex teletype hf marine coast station sitor-a amtor arq selcall",
        },
        receiver: sitor::receiver,
        generator: Some(sitor::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: fsq::ID,
            name: "FSQ",
            group: TEXT,
            blurb: "FSQ (Fast Simple QSO) keyboard chat: 33 tones, speeds 1.5 to 6 baud found automatically, directed messages with sender, addressee and command, 14.105 MHz",
            default_frequency: 14.105e6,
            sample_rate: common::RATE,
            source_rate: SRC_RATE,
            bandwidth: 3_800.0,
            band_center: 2_000.0,
            audio: false,
            keys: "fsq fast simple qso fldigi directed keyboard chat mfsk hf amateur digital",
        },
        receiver: fsq::receiver,
        generator: Some(fsq::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: roshf::ID,
            name: "ROS (HF)",
            group: TEXT,
            blurb: "ROS weak-signal HF chat mode (detector): every 2 s the last 16 s are measured for the publicly described ROS physical layer, one tone at a time on a fine grid (about 144 tones, 15.6 Hz apart), about 2.25 kHz wide, 4 / 8 / 16 baud; the sub-mode is named, the text is NOT decoded (no public spec)",
            default_frequency: 14.080e6,
            sample_rate: common::RATE,
            source_rate: SRC_RATE,
            bandwidth: 3_000.0,
            band_center: 1_550.0,
            audio: false,
            keys: "ros hf ros16 ros8 ros4 mfsk weak signal detector hf amateur digital",
        },
        receiver: roshf::receiver,
        generator: Some(roshf::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: mt63::ID,
            name: "MT63",
            group: TEXT,
            blurb: "MT63 keyboard chat (500 / 1000 / 2000 Hz, short or long interleave, found automatically): 64 carriers with Walsh-Hadamard coded characters that survive fades and interference, 14.1095 MHz",
            default_frequency: 14.1095e6,
            sample_rate: common::RATE,
            source_rate: SRC_RATE,
            bandwidth: 3_800.0,
            band_center: 2_000.0,
            audio: false,
            keys: "mt63 olivia walsh hadamard keyboard chat hf amateur digital",
        },
        receiver: mt63::receiver,
        generator: Some(mt63::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: ardop::ID,
            name: "ARDOP",
            group: TEXT,
            blurb: "ARDOP (Amateur Radio Digital Open Protocol, the HF modem of Winlink) frames on 200, 500, 1000 and 2000 Hz channels, monitor only: the two-tone leader and the 4FSK frame type of every frame, connect requests, IDs and pings with call signs and grid square, ACK / NAK quality, and the data of the 4FSK frames that pass their CRC; PSK and QAM data frames are listed by header",
            default_frequency: 14.103e6,
            sample_rate: common::RATE,
            source_rate: SRC_RATE,
            bandwidth: 3_000.0,
            band_center: 1_500.0,
            audio: false,
            keys: "ardop winlink hf radio email arq fsk psk amateur digital",
        },
        receiver: ardop::receiver,
        generator: Some(ardop::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: cp16::ID,
            name: "CP16",
            group: TEXT,
            blurb: "CP16, the Chinese Radio Amateurs Club picture text: 16 carriers 10 to 20 Hz apart keyed by 16 x 16 dot characters, read on a waterfall (1 to 4 s a character). Finds the carriers and the rows by itself on either sideband, shows the picture and reads the characters (built-in Latin glyphs)",
            default_frequency: 7.050e6,
            sample_rate: common::RATE,
            source_rate: SRC_RATE,
            bandwidth: 8_000.0,
            band_center: 0.0,
            audio: false,
            keys: "cp16 cp-16 crac chinese pattern hanzi gb2312 waterfall picture text weak signal emergency hf digital amateur",
        },
        receiver: cp16::receiver,
        generator: Some(cp16::generator),
    },
];
