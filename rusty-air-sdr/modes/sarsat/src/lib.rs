// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: rescue and tracking beacons and platforms, and the W1A voiceband modes.
//!
//! * COSPAS-SARSAT 406 MHz (first and second generation beacons) - `core/src/sarsat/`
//! * Argos (uplink PTT-A2 and downlink) - `core/src/argos/`
//! * GOES DCS and Meteosat HRDCP - `core/src/goesdcs/`
//! * ELT 121.5 MHz, Voice inversion scrambler and HF packet 300 Bd - `core/src/w1a/`

#![allow(
    clippy::needless_range_loop,
    clippy::collapsible_if,
    clippy::neg_cmp_op_on_partial_ord
)]

pub mod argos;
pub mod goesdcs;
pub mod sarsat;
pub mod util;
pub mod w1a;

use rusty_air_sdr_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};

const SARSAT: ModeId = ModeId("cospas_sarsat_406_mhz");
const ARGOS: ModeId = ModeId("argos");
const GOES_DCS: ModeId = ModeId("goes_dcs");
const HRDCP: ModeId = ModeId("meteosat_hrdcp");
const ELT: ModeId = ModeId("elt_121_5_mhz");
const INVERT: ModeId = ModeId("voice_inversion_scrambler");
const PACKET: ModeId = ModeId("hf_packet_300_bd");

fn sarsat_rx() -> Box<dyn Receiver> {
    Box::new(sarsat::rx::SarsatReceiver::new(SARSAT, sarsat::RATE))
}
fn sarsat_gen() -> Box<dyn Generator> {
    Box::new(sarsat::tx::SarsatGen::new(
        SARSAT,
        sarsat::RATE,
        &sarsat::tx::GenOptions::default(),
    ))
}

fn argos_rx() -> Box<dyn Receiver> {
    Box::new(argos::rx::ArgosReceiver::new(ARGOS))
}
fn argos_gen() -> Box<dyn Generator> {
    Box::new(argos::tx::ArgosGen::new(
        ARGOS,
        argos::RATE,
        &argos::tx::GenOptions::default(),
    ))
}

fn goes_dcs_rx() -> Box<dyn Receiver> {
    Box::new(goesdcs::rx::DcsReceiver::new(
        GOES_DCS,
        goesdcs::RATE,
        "GOES DCS",
    ))
}
fn goes_dcs_gen() -> Box<dyn Generator> {
    Box::new(goesdcs::tx::DcsGen::new(
        GOES_DCS,
        goesdcs::RATE,
        &goesdcs::tx::GenOptions::default(),
    ))
}

fn hrdcp_rx() -> Box<dyn Receiver> {
    Box::new(goesdcs::hrdcp_rx::HrdcpReceiver::new(
        HRDCP,
        goesdcs::HRDCP_RATE,
    ))
}
fn hrdcp_gen() -> Box<dyn Generator> {
    Box::new(goesdcs::hrdcp_tx::HrdcpGen::new(
        HRDCP,
        goesdcs::HRDCP_RATE,
        &goesdcs::hrdcp_tx::GenOptions::default(),
    ))
}

fn elt_rx() -> Box<dyn Receiver> {
    Box::new(w1a::elt::EltReceiver::new(ELT))
}
fn elt_gen() -> Box<dyn Generator> {
    let x = w1a::elt::gen_elt(&w1a::elt::EltOptions::default());
    Box::new(w1a::LoopGen::new(ELT, w1a::impair(&x, 0.0, 30.0, 0.0, 7)))
}
fn invert_rx() -> Box<dyn Receiver> {
    Box::new(w1a::invert::InvertReceiver::new(INVERT))
}
fn invert_gen() -> Box<dyn Generator> {
    let x = w1a::invert::gen_invert(&w1a::invert::InvertOptions::default());
    Box::new(w1a::LoopGen::new(
        INVERT,
        w1a::impair(&x, 0.0, 30.0, 0.0, 7),
    ))
}
fn packet_rx() -> Box<dyn Receiver> {
    Box::new(w1a::packet::PacketReceiver::new(PACKET))
}
fn packet_gen() -> Box<dyn Generator> {
    let x = w1a::packet::gen_packet(&w1a::packet::PacketOptions::default());
    Box::new(w1a::LoopGen::new(
        PACKET,
        w1a::impair(&x, 0.0, 30.0, 0.0, 7),
    ))
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: SARSAT,
            name: "COSPAS-SARSAT 406 MHz",
            group: "Rescue & Tracking",
            blurb: "COSPAS-SARSAT: 406 MHz distress beacon messages decoded, with the country and position on a map (receive only)",
            default_frequency: 406.028e6,
            sample_rate: sarsat::RATE,
            source_rate: 1_536_000.0,
            bandwidth: 100_000.0,
            band_center: 20_000.0,
            audio: false,
            keys: "sarsat cospas-sarsat cospas 406 406.025 406.028 406.037 406.040 406.050 406.076 epirb elt plb beacon distress emergency sos hex id mid mmsi 121.5 homing t.001 t.018 sgb second generation search and rescue sar maritime aviation personal locator",
        },
        receiver: sarsat_rx,
        generator: Some(sarsat_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: ARGOS,
            name: "Argos",
            group: "Rescue & Tracking",
            blurb: "Argos: PTT-A2 platform bursts at 401.65 MHz (ID, data, Doppler curve) and the 465.9875 MHz satellite downlink HDLC frames (receive only)",
            default_frequency: 401.65e6,
            sample_rate: argos::RATE,
            source_rate: 1_024_000.0,
            bandwidth: 100_000.0,
            band_center: 0.0,
            audio: false,
            keys: "argos ptt ptt-a2 platform transmitter terminal 401.65 401.650 465.9875 cls cnes noaa metop wildlife buoy drifter tracking doppler satellite data collection dcs",
        },
        receiver: argos_rx,
        generator: Some(argos_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: GOES_DCS,
            name: "GOES DCS",
            group: "Rescue & Tracking",
            blurb: "GOES / Meteosat DCS: data collection platform reports (100, 300 and 1200 bit/s) from the whole 401.7 - 402.1 MHz band, with the platform table (receive only)",
            default_frequency: goesdcs::DEFAULT_HZ,
            sample_rate: goesdcs::RATE,
            source_rate: 960_000.0,
            bandwidth: 480_000.0,
            band_center: 0.0,
            audio: false,
            keys: "goes dcs dcp data collection platform 401.7 401.8 401.9 402 noaa nesdis meteosat himawari eumetsat hydrology river gauge rain weather station telemetry pseudo-binary",
        },
        receiver: goes_dcs_rx,
        generator: Some(goes_dcs_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: HRDCP,
            name: "Meteosat HRDCP",
            group: "Rescue & Tracking",
            blurb: "Meteosat High Rate DCP: 1200 symbol/s offset QPSK platform messages, Viterbi, Reed-Solomon and CRC checked (receive only)",
            default_frequency: goesdcs::HRDCP_DEFAULT_HZ,
            sample_rate: goesdcs::HRDCP_RATE,
            source_rate: 960_000.0,
            bandwidth: 240_000.0,
            band_center: 0.0,
            audio: false,
            keys: "meteosat hrdcp high rate dcp dcs data collection platform eumetsat 402.2 402.3 402.4 oqpsk synop weather station hydrology",
        },
        receiver: hrdcp_rx,
        generator: Some(hrdcp_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: ELT,
            name: "ELT 121.5 MHz",
            group: "Rescue & Tracking",
            blurb: "ELT 121.5 MHz: the swept-tone AM homing signal of emergency locator transmitters detected, with its sweep rate and range (detection only)",
            default_frequency: 121.5e6,
            sample_rate: w1a::RATE,
            source_rate: 2_000_000.0,
            bandwidth: 12_000.0,
            band_center: 0.0,
            audio: false,
            keys: "elt 121.5 121.500 emergency locator transmitter epirb plb homing swept tone siren am aviation distress beacon",
        },
        receiver: elt_rx,
        generator: Some(elt_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: INVERT,
            name: "Voice inversion scrambler",
            group: "Two-way Radio",
            blurb: "Voice inversion scrambler: full-band inverted speech on narrow FM detected, its carrier found and the audio descrambled",
            default_frequency: 145.5e6,
            sample_rate: w1a::RATE,
            source_rate: 2_000_000.0,
            bandwidth: 12_000.0,
            band_center: 0.0,
            audio: true,
            keys: "voice inversion scrambler scrambled speech descramble inverted audio privacy nfm fm two-way radio",
        },
        receiver: invert_rx,
        generator: Some(invert_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: PACKET,
            name: "HF packet 300 Bd",
            group: "Amateur - Voice & Packet",
            blurb: "HF packet radio: AX.25 frames in 300 Bd AFSK (1600 / 1800 Hz) on the upper sideband",
            default_frequency: 14.1e6,
            sample_rate: w1a::RATE,
            source_rate: 2_000_000.0,
            bandwidth: 4_000.0,
            band_center: 0.0,
            audio: false,
            keys: "hf packet 300 baud bd ax.25 ax25 afsk 1600 1800 200 hz shift usb aprs 10.1476 14.105 14.1 30m 20m tnc",
        },
        receiver: packet_rx,
        generator: Some(packet_gen),
    },
];
