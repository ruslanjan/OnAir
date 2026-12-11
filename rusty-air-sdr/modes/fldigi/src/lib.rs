// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes of the fldigi family (core/src/hfdig): RTTY, Olivia, Contestia, MFSK, THOR, DominoEX, Hellschreiber, SSTV,
//! HamDRM and FreeDV. Every receiver takes complex baseband at 12 kHz centred on the dial (suppressed carrier) frequency and
//! decodes its upper sideband, as the C++ HF digital receiver does.

// Numeric code indexes several arrays with one counter, as the C++ it follows.
#![allow(clippy::needless_range_loop)]

pub mod common;
pub mod freedv;
pub mod hamdrm;
pub mod kbd;
pub mod rtty;
pub mod sstv;

use rusty_air_sdr_core::{Generator, ModeDef, ModeInfo, Receiver};

const SRC_RATE: f64 = 2_400_000.0;

const fn usb_info(
    id: rusty_air_sdr_core::ModeId,
    name: &'static str,
    group: &'static str,
    blurb: &'static str,
    freq: f64,
    keys: &'static str,
) -> ModeInfo {
    ModeInfo {
        id,
        name,
        group,
        blurb,
        default_frequency: freq,
        sample_rate: common::RATE,
        source_rate: SRC_RATE,
        bandwidth: 3_000.0,
        band_center: 1_700.0,
        audio: false,
        keys,
    }
}

fn rtty_rx() -> Box<dyn Receiver> {
    Box::new(rtty::RttyReceiver::new())
}
fn rtty_gen() -> Box<dyn Generator> {
    Box::new(rtty::RttyGen::default())
}

macro_rules! kbd_fns {
    ($rx:ident, $gen:ident, $fam:expr) => {
        fn $rx() -> Box<dyn Receiver> {
            Box::new(kbd::KbdReceiver::new($fam))
        }
        fn $gen() -> Box<dyn Generator> {
            Box::new(kbd::KbdGen::family($fam))
        }
    };
}
kbd_fns!(olivia_rx, olivia_gen, kbd::Family::Olivia);
kbd_fns!(contestia_rx, contestia_gen, kbd::Family::Contestia);
kbd_fns!(mfsk_rx, mfsk_gen, kbd::Family::Mfsk);
kbd_fns!(thor_rx, thor_gen, kbd::Family::Thor);
kbd_fns!(dominoex_rx, dominoex_gen, kbd::Family::Dominoex);
kbd_fns!(hell_rx, hell_gen, kbd::Family::Hell);

fn sstv_rx() -> Box<dyn Receiver> {
    Box::new(sstv::SstvReceiver::new())
}
fn sstv_gen() -> Box<dyn Generator> {
    Box::new(sstv::SstvGen::default())
}

fn hamdrm_rx() -> Box<dyn Receiver> {
    Box::new(hamdrm::HamdrmReceiver::new())
}
fn hamdrm_gen() -> Box<dyn Generator> {
    Box::new(hamdrm::HamdrmGen::default())
}
fn freedv_rx() -> Box<dyn Receiver> {
    Box::new(freedv::FreedvReceiver::new())
}
fn freedv_gen() -> Box<dyn Generator> {
    Box::new(freedv::FreedvGen::default())
}

const TEXT: &str = "Amateur - Text Modes";
const IMAGES: &str = "Amateur - Images & Data";
const VOICE: &str = "Amateur - Voice & Packet";

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: usb_info(
            rtty::ID,
            "RTTY",
            TEXT,
            "RTTY teletype (45.45 bd, 170 Hz shift) on upper sideband, 1 to 30 MHz",
            14.080e6,
            "rtty hf digital teletype",
        ),
        receiver: rtty_rx,
        generator: Some(rtty_gen),
    },
    ModeDef {
        info: usb_info(
            kbd::OLIVIA_ID,
            "Olivia",
            TEXT,
            "Olivia MFSK keyboard mode with Walsh-Hadamard coding, weak-signal text, 14.1065 MHz",
            14.1065e6,
            "olivia mfsk keyboard hf digital text",
        ),
        receiver: olivia_rx,
        generator: Some(olivia_gen),
    },
    ModeDef {
        info: usb_info(
            kbd::CONTESTIA_ID,
            "Contestia",
            TEXT,
            "Contestia (Olivia with 6-bit characters, upper case, faster), 14.1095 MHz",
            14.1095e6,
            "contestia olivia keyboard hf digital text",
        ),
        receiver: contestia_rx,
        generator: Some(contestia_gen),
    },
    ModeDef {
        info: usb_info(
            kbd::MFSK_ID,
            "MFSK",
            TEXT,
            "MFSK4 to MFSK128 keyboard modes (MFSK16 is the usual one) with forward error correction, 14.0785 MHz; MFSK16 / 32 / 64 / 128 also show the pictures of Shortwave Radiogram",
            14.0785e6,
            "mfsk mfsk16 mfsk32 mfsk64 mfsk128 keyboard hf digital text pictures images shortwave radiogram voa wrmi",
        ),
        receiver: mfsk_rx,
        generator: Some(mfsk_gen),
    },
    ModeDef {
        info: usb_info(
            kbd::THOR_ID,
            "THOR",
            TEXT,
            "THOR keyboard modes (4 to 100) with incremental frequency keying and FEC, 14.077 MHz",
            14.077e6,
            "thor keyboard hf digital text",
        ),
        receiver: thor_rx,
        generator: Some(thor_gen),
    },
    ModeDef {
        info: usb_info(
            kbd::DOMINOEX_ID,
            "DominoEX",
            TEXT,
            "DominoEX keyboard modes (4 to 22) with incremental frequency keying, 14.0715 MHz",
            14.0715e6,
            "dominoex domino keyboard hf digital text",
        ),
        receiver: dominoex_rx,
        generator: Some(dominoex_gen),
    },
    ModeDef {
        info: usb_info(
            kbd::HELL_ID,
            "Hellschreiber",
            TEXT,
            "Hellschreiber (Feld Hell, Slow Hell, Hell 80, HellX5): text as a picture of dots, 14.063 MHz",
            14.063e6,
            "hell hellschreiber feld slow hell80 keyboard hf digital picture",
        ),
        receiver: hell_rx,
        generator: Some(hell_gen),
    },
    ModeDef {
        info: usb_info(
            sstv::ID,
            "SSTV",
            IMAGES,
            "SSTV slow-scan TV pictures (Martin, Scottie, Robot, PD) on upper sideband",
            14.230e6,
            "sstv hf digital pictures",
        ),
        receiver: sstv_rx,
        generator: Some(sstv_gen),
    },
    ModeDef {
        info: usb_info(
            hamdrm::ID,
            "HamDRM",
            IMAGES,
            "HamDRM / EasyPal digital SSTV: pictures as files over DRM-style OFDM in 2.3 or 2.5 kHz of upper sideband, 14.233 MHz",
            14.233e6,
            "hamdrm easypal qsstv drm digital sstv dsstv pictures jpeg hf",
        ),
        receiver: hamdrm_rx,
        generator: Some(hamdrm_gen),
    },
    ModeDef {
        info: ModeInfo {
            audio: true,
            ..usb_info(
                freedv::ID,
                "FreeDV",
                VOICE,
                "FreeDV 1600 digital voice (Codec 2) on upper sideband, 14.236 MHz",
                14.236e6,
                "freedv hf digital voice codec2",
            )
        },
        receiver: freedv_rx,
        generator: Some(freedv_gen),
    },
];
