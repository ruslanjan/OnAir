// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: analog TV (PAL, SECAM, NTSC with FM, A2 or NICAM-728 sound),
//! analog FPV video, MAC (D2-MAC / D-MAC) and MUSE.

// Signal code indexes several arrays with one counter; ranges read clearer there.
#![allow(clippy::needless_range_loop)]

pub mod atv;
pub mod fpv;
pub mod mac;
pub mod muse;
pub mod util;

use atv::rx::AtvRx;
use atv::tx::{AtvGen, AtvGenConfig, Sound2};
use rusty_air_sdr_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};

pub const ANALOG_TV: ModeId = ModeId("analog_tv");
pub const ATV_RATE: f64 = 10e6;

fn atv_rx() -> Box<dyn Receiver> {
    Box::new(AtvRx::new(ANALOG_TV, ATV_RATE))
}

fn atv_gen() -> Box<dyn Generator> {
    let cfg = AtvGenConfig {
        rate: ATV_RATE,
        teletext: true,
        wss: Some(8),
        sound2: Sound2::NicamStereo,
        ..Default::default()
    };
    match AtvGen::new(ANALOG_TV, cfg) {
        Some(g) => Box::new(g),
        None => Box::new(atv::tx::Silence(ANALOG_TV)),
    }
}

fn fpv_rx() -> Box<dyn Receiver> {
    Box::new(fpv::FpvRx::default())
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: ANALOG_TV,
            name: "Analog TV",
            group: "TV",
            blurb: "Analogue TV: PAL, SECAM and NTSC with FM, NICAM-728 or A2 stereo sound",
            default_frequency: 600e6,
            sample_rate: ATV_RATE,
            source_rate: ATV_RATE,
            bandwidth: 8e6,
            band_center: 0.0,
            audio: true,
            keys: "atv pal secam ntsc nicam a2 zweikanalton teletext wss closed captions television analogue",
        },
        receiver: atv_rx,
        generator: Some(atv_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: fpv::ID,
            name: "FPV video (analog)",
            group: "TV",
            blurb: "Analog FPV video links (drones, 5.8 GHz bands A, B, E, F, R, L and 1.2 GHz): scan the channels, watch the picture live, record it",
            default_frequency: 5806e6,
            sample_rate: fpv::RATE,
            source_rate: fpv::RATE,
            bandwidth: 17e6,
            band_center: 0.0,
            audio: true,
            keys: "fpv fpv video drone first person view analog video vtx race raceband fatshark boscam 5.8 5.8ghz 1.2 1.2ghz 1.3 goggles osd",
        },
        receiver: fpv_rx,
        generator: Some(fpv::test_generator),
    },
    ModeDef {
        info: ModeInfo {
            id: mac::ID,
            name: "MAC",
            group: "TV",
            blurb: "MAC/packet satellite TV: picture, 4:3 / 16:9, channel name, digital sound, EuroCrypt detected",
            default_frequency: 1200e6,
            sample_rate: mac::RATE,
            source_rate: mac::RATE,
            bandwidth: 27e6,
            band_center: 0.0,
            audio: true,
            keys: "mac d2-mac d2mac dmac d-mac packet satellite tv eurocrypt multiplexed analogue components",
        },
        receiver: mac::receiver,
        generator: Some(mac::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: muse::ID,
            name: "MUSE",
            group: "TV",
            blurb: "Japanese Hi-Vision analogue HDTV (1990s satellite)",
            default_frequency: 1200e6,
            sample_rate: muse::RATE,
            source_rate: muse::RATE,
            bandwidth: 27e6,
            band_center: 0.0,
            audio: false,
            keys: "muse hi-vision hivision hdtv 1125 japan nhk bs satellite analogue",
        },
        receiver: muse::receiver,
        generator: Some(muse::generator),
    },
];
