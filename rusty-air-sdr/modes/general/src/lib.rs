// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: amateur voice and packet. Simplex FM (the general receiver in narrow FM with squelch), M17 (4FSK, Codec 2 voice),
//! D-STAR (GMSK; header, slow data, GPS; AMBE voice frames counted), Yaesu System Fusion (C4FM; callsigns, slow data, GPS; voice
//! sub-frames counted) and CATS (balloon packet radio, 2-FSK 9600 bd, LDPC).

#![allow(clippy::needless_range_loop)]

pub mod cats;
pub mod common;
pub mod dstar;
pub mod fusion;
pub mod m17;
pub mod simplex;

use rusty_air_sdr_core::{Generator, ModeDef, ModeInfo, Receiver};

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: simplex::ID,
            name: "Simplex FM",
            group: "Amateur - Voice & Packet",
            blurb: "Simplex FM voice on the amateur bands (the general receiver in narrow FM with squelch, 12.5 or 25 kHz filter, CTCSS sub-tone read and tone gate)",
            default_frequency: 145.500e6,
            sample_rate: simplex::FS,
            source_rate: 2_000_000.0,
            bandwidth: 12_500.0,
            band_center: 0.0,
            audio: true,
            keys: "simplex fm nfm 2m 70cm 145.500 433.500 146.520 446.000 calling frequency amateur ham voice analogue analog repeater walkie ctcss",
        },
        receiver: || -> Box<dyn Receiver> { Box::new(simplex::SimplexFmRx::new()) },
        generator: Some(|| -> Box<dyn Generator> {
            Box::new(simplex::SimplexFmGen::new(Some(30.0)))
        }),
    },
    ModeDef {
        info: ModeInfo {
            id: m17::rx::ID,
            name: "M17",
            group: "Amateur - Voice & Packet",
            blurb: "M17 open digital voice and data (4FSK, 9 kHz), 2 m and 70 cm: callsigns, text, positions, SMS packets and Codec 2 voice",
            default_frequency: 433.475e6,
            sample_rate: m17::rx::FS,
            source_rate: 2_000_000.0,
            bandwidth: 12_500.0,
            band_center: 0.0,
            audio: true,
            keys: "m17 digital voice codec2 codec 2 amateur vhf uhf 4fsk sms gnss",
        },
        receiver: || -> Box<dyn Receiver> { Box::new(m17::rx::M17Rx::new()) },
        generator: Some(|| -> Box<dyn Generator> {
            Box::new(m17::signal::M17Gen::new(
                m17::signal::test_schedule(),
                Some(30.0),
                1,
            ))
        }),
    },
    ModeDef {
        info: ModeInfo {
            id: dstar::rx::ID,
            name: "D-STAR",
            group: "Amateur - Voice & Packet",
            blurb: "D-STAR digital voice (GMSK 4800 bit/s, 6.25 kHz), 2 m and 70 cm: callsigns, repeaters, messages and D-PRS / GPS positions (AMBE voice frames counted, not decoded)",
            default_frequency: 145.375e6,
            sample_rate: dstar::rx::FS,
            source_rate: 2_000_000.0,
            bandwidth: 6_250.0,
            band_center: 0.0,
            audio: true,
            keys: "dstar d-star dv digital voice ambe icom jarl d-prs amateur vhf uhf repeater gmsk",
        },
        receiver: || -> Box<dyn Receiver> { Box::new(dstar::rx::DstarRx::new()) },
        generator: Some(|| -> Box<dyn Generator> {
            Box::new(dstar::signal::DstarGen::new(
                dstar::signal::test_schedule(),
                Some(30.0),
                1,
            ))
        }),
    },
    ModeDef {
        info: ModeInfo {
            id: fusion::rx::ID,
            name: "Yaesu Fusion",
            group: "Amateur - Voice & Packet",
            blurb: "Yaesu System Fusion (C4FM 4800 symbols/s, 12.5 kHz), 2 m and 70 cm, receive only: callsigns, call mode, slow data and GPS (voice sub-frames counted, not decoded)",
            default_frequency: 145.0e6,
            sample_rate: fusion::rx::FS,
            source_rate: 2_000_000.0,
            bandwidth: 12_500.0,
            band_center: 0.0,
            audio: true,
            keys: "yaesu fusion system fusion ysf c4fm dn vw wires-x digital voice ambe amateur vhf uhf repeater",
        },
        receiver: || -> Box<dyn Receiver> { Box::new(fusion::rx::FusionRx::new()) },
        generator: Some(|| -> Box<dyn Generator> {
            Box::new(fusion::signal::FusionGen::new(
                fusion::signal::test_schedule(),
                Some(30.0),
                1,
            ))
        }),
    },
    ModeDef {
        info: ModeInfo {
            id: cats::rx::ID,
            name: "CATS",
            group: "Amateur - Voice & Packet",
            blurb: "CATS (Communication And Telemetry System), receive only: the balloon packet radio. 2-FSK 9600 bd, LDPC rate 1/2; callsign and SSID, time, GPS position and altitude, speed and comment",
            default_frequency: 432.0e6,
            sample_rate: cats::rx::FS,
            source_rate: 2_000_000.0,
            bandwidth: 25_000.0,
            band_center: 0.0,
            audio: false,
            keys: "cats communication and telemetry system balloon packet radio high altitude aprs replacement 9600 baud 2fsk ldpc libcats ve3kcn",
        },
        receiver: || -> Box<dyn Receiver> { Box::new(cats::rx::CatsRx::new()) },
        generator: Some(|| -> Box<dyn Generator> {
            Box::new(cats::rx::CatsGen::new(Some(30.0), 1))
        }),
    },
];

#[cfg(test)]
mod registry_checks {
    use super::MODES;
    use rusty_air_sdr_core::{Complex32, GROUPS, RxOutput};

    /// The checks of `rusty_air_sdr_modes::registry` for this crate's modes: sane infos, generators feed their receivers, bad input.
    #[test]
    fn modes_sane() {
        for d in MODES {
            let i = &d.info;
            assert!(
                i.id.0
                    .bytes()
                    .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_')
            );
            assert!(GROUPS.contains(&i.group));
            assert!(i.source_rate >= i.sample_rate && i.bandwidth > 0.0);
            let mut rx = (d.receiver)();
            assert_eq!(rx.mode(), i.id);
            rx.set_tuning(i.default_frequency, 0.0);
            let mut g = (d.generator.unwrap())();
            assert_eq!(g.mode(), i.id);
            let mut block = vec![Complex32::default(); 4096];
            let mut out = RxOutput::default();
            for _ in 0..((0.2 * i.sample_rate) as usize).div_ceil(4096) {
                g.generate(&mut block);
                rx.process(&block, &mut out);
            }
            rx.process(&block[..7], &mut out);
            rx.process(&[], &mut out);
            rx.reset();
            let mut junk = vec![Complex32::new(f32::NAN, f32::INFINITY); 5000];
            junk[100] = Complex32::new(1e30, -1e30);
            rx.process(&junk, &mut out);
            rx.process(&vec![Complex32::new(1.0, 0.0); 10_000], &mut out);
            let _ = rx.status();
            assert!(rx.set_param("no-such-key", "x").is_err());
        }
    }
}
