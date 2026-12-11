// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: x40b, a part of the C++ 4.0 signal modes (`core/src/x40`): the OOK pulse analyser, SCADA telemetry,
//! RC PPM, the passband classifier, FSK modems, the Rivet HF modes (XPA, XPA2, CROWD36, F01, F06, GW FSK), the UVB-76
//! and VLF MSK monitors and the meters (MER, frequency accuracy, PTT log, input health, phase noise, SSB test).

#![allow(clippy::needless_range_loop)]
#![allow(clippy::neg_cmp_op_on_partial_ord)]
#![allow(clippy::too_many_arguments)]

pub mod common;
pub mod crowd36;
pub mod evm;
pub mod f01;
pub mod f06;
pub mod freqacc;
pub mod fskmodem;
pub mod gw;
pub mod inputhealth;
pub mod ookpulse;
pub mod passband;
pub mod phasenoise;
pub mod pttlog;
pub mod rcppm;
pub mod rivet;
pub mod scada;
pub mod scada_proto;
pub mod ssbtest;
pub mod uvb76;
pub mod vlfmsk;
pub mod xpa;

use rusty_air_sdr_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};

const fn def(
    id: ModeId,
    name: &'static str,
    group: &'static str,
    blurb: &'static str,
    freq: f64,
    rate: f64,
    source_rate: f64,
    bw: f64,
    keys: &'static str,
    receiver: fn() -> Box<dyn Receiver>,
    generator: fn() -> Box<dyn Generator>,
) -> ModeDef {
    ModeDef {
        info: ModeInfo {
            id,
            name,
            group,
            blurb,
            default_frequency: freq,
            sample_rate: rate,
            source_rate,
            bandwidth: bw,
            band_center: 0.0,
            audio: false,
            keys,
        },
        receiver,
        generator: Some(generator),
    }
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    def(
        ookpulse::ID,
        "OOK / ASK pulse analyser",
        "Smart Devices & RFID",
        "OOK analyser: modulation, bits, timings, repeats",
        433.92e6,
        ookpulse::RATE,
        250_000.0,
        200_000.0,
        "ook ask pulse analyser key fob remote pwm ppm manchester pt2262 ev1527 timing bits 433 315 868 rtl_433",
        ookpulse::receiver,
        ookpulse::generator,
    ),
    def(
        rcppm::ID,
        "RC model PPM (72 MHz)",
        "Radio Control & Drones",
        "RC model PPM: channel count and stick values",
        72.35e6,
        rcppm::RATE,
        1_000_000.0,
        40_000.0,
        "rc model ppm radio control transmitter channels servo 72 mhz 35 mhz 27 mhz aircraft futaba jr",
        rcppm::receiver,
        rcppm::generator,
    ),
    def(
        uvb76::ID,
        "UVB-76 buzzer monitor",
        "HF Monitoring",
        "UVB-76: buzz rate and breaks",
        4.625e6,
        uvb76::RATE,
        250_000.0,
        12_000.0,
        "uvb-76 uvb76 buzzer the buzzer 4625 khz russia numbers station mdz",
        uvb76::receiver,
        uvb76::generator,
    ),
    def(
        vlfmsk::ID,
        "VLF MSK transmitter monitor",
        "HF Monitoring",
        "VLF MSK: carrier, bit rate, on / off",
        24.0e3,
        vlfmsk::RATE,
        48_000.0,
        3_000.0,
        "vlf msk naval 24 khz naa nlk nml npm nwc hwu gqd dho38 submarine 200 baud long wave",
        vlfmsk::receiver,
        vlfmsk::generator,
    ),
    def(
        freqacc::ID,
        "Carrier frequency accuracy meter",
        "Meters",
        "Frequency meter: offset, ppm, drift, Allan deviation",
        10.0e6,
        freqacc::RATE,
        48_000.0,
        6_000.0,
        "frequency accuracy ppm calibration reference carrier allan deviation drift offset wwv sdr error",
        freqacc::receiver,
        freqacc::generator,
    ),
    def(
        pttlog::ID,
        "PTT and duty-cycle logger",
        "Meters",
        "PTT logger: transmissions, lengths, duty cycle",
        146.52e6,
        pttlog::RATE,
        48_000.0,
        12_500.0,
        "ptt duty cycle transmission log kerchunk stuck key repeater usage push to talk",
        pttlog::receiver,
        pttlog::generator,
    ),
    def(
        inputhealth::ID,
        "SDR input health meter",
        "Meters",
        "Input health: level, clipping, DC, IQ mismatch",
        145.0e6,
        inputhealth::RATE,
        2_000_000.0,
        250_000.0,
        "sdr input health level clipping overload dc offset iq imbalance image rejection gain headroom dbfs",
        inputhealth::receiver,
        inputhealth::generator,
    ),
    def(
        phasenoise::ID,
        "Phase noise meter",
        "Meters",
        "Phase noise: L(f), spurs, jitter",
        10.0e6,
        phasenoise::RATE,
        250_000.0,
        200_000.0,
        "phase noise dbc hz oscillator jitter spur reference clock lo single sideband measurement",
        phasenoise::receiver,
        phasenoise::generator,
    ),
    def(
        ssbtest::ID,
        "SSB transmitter test meter",
        "Meters",
        "SSB test: carrier, opposite sideband, IMD3/5/7",
        14.2e6,
        ssbtest::RATE,
        48_000.0,
        8_000.0,
        "ssb transmitter test imd intermodulation two tone carrier suppression opposite sideband harmonics pep linearity ham",
        ssbtest::receiver,
        ssbtest::generator,
    ),
    def(
        passband::ID,
        "Passband signal classifier",
        "Amateur - Text Modes",
        "Passband: what each signal in 48 kHz is",
        145.9e6,
        passband::RATE,
        96_000.0,
        48_000.0,
        "passband signal classifier transponder linear cw ssb carrier rtty psk activity band scan spotter qo-100 satellite transponder",
        passband::receiver,
        passband::generator,
    ),
    def(
        evm::ID,
        "Modulation quality (MER) meter",
        "Meters",
        "MER meter: modulation, symbol rate, MER, EVM",
        435.0e6,
        evm::RATE,
        250_000.0,
        90_000.0,
        "mer evm modulation error ratio quality constellation bpsk qpsk 8psk symbol rate blind",
        evm::receiver,
        evm::generator,
    ),
    def(
        fskmodem::ID,
        "FSK modems (Bell 103, V.21, V.23, Bell 202)",
        "HF Telegraph & FSK",
        "FSK modems: Bell 103, V.21, V.23 and Bell 202 bytes",
        7.85e6,
        fskmodem::RATE,
        48_000.0,
        6_800.0,
        "bell 103 v.21 v.23 bell 202 fsk modem afsk async 300 baud 1200 baud chu time signal 7850 3330 14670 telephone",
        fskmodem::receiver,
        fskmodem::generator,
    ),
    def(
        xpa::ID,
        "XPA (10 / 20 Bd)",
        "HF Telegraph & FSK",
        "XPA number-group MFSK sender, 10 and 20 baud",
        6.0e6,
        rivet::RATE,
        48_000.0,
        3_000.0,
        "xpa mfsk 20 tone number station 10 baud 20 baud russian intelligence rivet five figure groups",
        xpa::receiver,
        xpa::generator,
    ),
    def(
        xpa::ID2,
        "XPA2",
        "HF Telegraph & FSK",
        "XPA2 number-group MFSK sender, 7.8125 baud",
        6.0e6,
        rivet::RATE,
        48_000.0,
        3_000.0,
        "xpa2 mfsk 16 tone number station 7.8 baud russian intelligence rivet five figure groups",
        xpa::receiver2,
        xpa::generator2,
    ),
    def(
        crowd36::ID,
        "CROWD36",
        "HF Telegraph & FSK",
        "CROWD36 34-tone MFSK, 40 baud, raw characters",
        6.0e6,
        rivet::RATE,
        48_000.0,
        3_000.0,
        "crowd36 mfsk 34 tones 40 baud russian diplomatic intelligence rivet letter groups hf",
        crowd36::receiver,
        crowd36::generator,
    ),
    def(
        f01::ID,
        "FSK200/500 (F01)",
        "HF Telegraph & FSK",
        "FSK200/500: 200 baud, 500 Hz shift ITA2 figure groups",
        6.0e6,
        rivet::RATE,
        48_000.0,
        3_000.0,
        "fsk200/500 fsk200 500 f01 200 baud 500 hz shift ita2 baudot figure groups russian diplomatic intelligence rivet hf",
        f01::receiver,
        f01::generator,
    ),
    def(
        f06::ID,
        "FSK200/1000 (F06, F06a)",
        "HF Telegraph & FSK",
        "FSK200/1000: 200 baud, 1000 Hz shift blocks, figures or files",
        6.0e6,
        rivet::RATE,
        48_000.0,
        3_000.0,
        "fsk200/1000 fsk200 1000 f06 f06a 200 baud 1000 hz shift blocks crc figure groups file russian diplomatic rivet hf",
        f06::receiver,
        f06::generator,
    ),
    def(
        gw::ID,
        "GW FSK (100 Bd)",
        "HF Telegraph & FSK",
        "GW FSK: Globe Wireless 100 baud ship-shore bursts",
        8.4e6,
        rivet::RATE,
        48_000.0,
        3_000.0,
        "gw fsk globe wireless 100 baud 200 hz shift ship shore marine hf mmsi position channel marker rivet",
        gw::receiver,
        gw::generator,
    ),
    def(
        scada::ID,
        "SCADA radio telemetry (Modbus, DNP3)",
        "Smart Devices & RFID",
        "SCADA data radios: Modbus RTU and DNP3 over AFSK, 2-FSK, 4-FSK",
        952.0125e6,
        scada::RATE,
        250_000.0,
        40_000.0,
        "scada telemetry modbus rtu dnp3 bell 202 v.23 afsk 2-fsk 4-fsk 4800 9600 19200 mas 928 952 450 900 utility pipeline data radio",
        scada::receiver,
        scada::generator,
    ),
];
