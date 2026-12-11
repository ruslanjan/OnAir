// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: x40c, a part of the C++ 4.0 signal modes (`core/src/x40`): the meters (FM SINAD, FSK parameters, Y-factor
//! noise figure, CW keying, noise floor, NFM deviation and CTCSS, AFSK tones, transmitter stability, crest factor, occupied
//! bandwidth, stream glitches) and the interference-hunting finders (power-line noise, occupancy, intermodulation, spurs and
//! images, frequency hoppers, birdies, bursts, spectral kurtosis). All are measurement modes: they report tables, text and
//! pictures, no decodes.

#![allow(clippy::needless_range_loop)]
#![allow(clippy::neg_cmp_op_on_partial_ord)]
#![allow(clippy::too_many_arguments)]

pub mod afsk;
pub mod birdie;
pub mod burst;
pub mod common;
pub mod cwkeying;
pub mod fskan;
pub mod glitch;
pub mod hop;
pub mod intermod;
pub mod nfmdev;
pub mod noisefloor;
pub mod occbw;
pub mod occupancy;
pub mod papr;
pub mod plnoise;
pub mod sinad;
pub mod speckurt;
pub mod spur;
pub mod tracks;
pub mod txstab;
pub mod yfactor;

use rusty_air_sdr_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};

#[allow(clippy::too_many_arguments)]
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

const METERS: &str = "Meters";
const HUNT: &str = "Interference Hunting";

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    def(
        sinad::ID,
        "FM SINAD meter",
        METERS,
        "FM SINAD: SINAD, THD, deviation",
        146.52e6,
        sinad::RATE,
        sinad::RATE,
        16_000.0,
        "sinad fm thd distortion deviation sensitivity 12 db test tone 1 khz repeater audio quality",
        sinad::receiver,
        sinad::generator,
    ),
    def(
        nfmdev::ID,
        "Narrowband FM deviation and CTCSS meter",
        METERS,
        "NFM meter: voice deviation, CTCSS tone and deviation",
        146.52e6,
        nfmdev::RATE,
        nfmdev::RATE,
        16_000.0,
        "nfm deviation ctcss tone pl two-way radio repeater handheld over-deviation voice peak 12.5 khz",
        nfmdev::receiver,
        nfmdev::generator,
    ),
    def(
        afsk::ID,
        "AFSK (TNC) tone tuner",
        METERS,
        "AFSK tuner: tones, twist, deviation per burst",
        144.39e6,
        afsk::RATE,
        afsk::RATE,
        16_000.0,
        "afsk bell 202 1200 baud aprs tnc ax.25 twist deviation tone level packet transmitter setup mark space",
        afsk::receiver,
        afsk::generator,
    ),
    def(
        txstab::ID,
        "Transmitter frequency stability meter",
        METERS,
        "Tx stability: key-up step, settling, drift, offset",
        146.52e6,
        txstab::RATE,
        txstab::RATE,
        16_000.0,
        "transmitter frequency stability drift warm up settling key-up step ppm handheld repeater offset",
        txstab::receiver,
        txstab::generator,
    ),
    def(
        cwkeying::ID,
        "CW keying quality meter",
        METERS,
        "CW keying: wpm, dah ratio, gaps, weight, rise, chirp",
        7.03e6,
        cwkeying::RATE,
        cwkeying::RATE,
        4_000.0,
        "cw keying quality morse wpm dit dah weight spacing rise time key clicks chirp fist keyer",
        cwkeying::receiver,
        cwkeying::generator,
    ),
    def(
        yfactor::ID,
        "Noise figure (Y-factor) meter",
        METERS,
        "Noise figure: Y-factor, NF for the source ENR",
        145.0e6,
        yfactor::RATE,
        2_000_000.0,
        200_000.0,
        "noise figure y factor nf enr noise source lna gain measurement sdr sensitivity hot cold",
        yfactor::receiver,
        yfactor::generator,
    ),
    def(
        fskan::ID,
        "FSK parameter analyser",
        METERS,
        "FSK analyser: baud, levels, shift, index",
        433.92e6,
        fskan::RATE,
        fskan::RATE,
        100_000.0,
        "fsk gfsk msk 4fsk symbol rate shift modulation index deviation unknown signal analyser baud",
        fskan::receiver,
        fskan::generator,
    ),
    def(
        papr::ID,
        "Crest factor (PAPR / CCDF) meter",
        METERS,
        "PAPR: crest factor and CCDF against Gaussian",
        145.0e6,
        papr::RATE,
        papr::RATE,
        500_000.0,
        "papr crest factor ccdf peak to average power ofdm headroom amplifier backoff clipping gaussian",
        papr::receiver,
        papr::generator,
    ),
    def(
        occbw::ID,
        "Occupied bandwidth meter",
        METERS,
        "Occupied bandwidth: 99 %, x dB, centre, adjacent power",
        145.0e6,
        occbw::RATE,
        occbw::RATE,
        500_000.0,
        "occupied bandwidth 99 percent x db 26 db emission designator itu sm.328 acpr adjacent channel power spectrum width transmitter",
        occbw::receiver,
        occbw::generator,
    ),
    def(
        glitch::ID,
        "SDR stream glitch detector",
        METERS,
        "Glitches: dropped samples, zero runs, repeats, level steps",
        145.0e6,
        glitch::RATE,
        glitch::RATE,
        2_000_000.0,
        "sdr glitch dropped samples overrun usb buffer repeat zero agc level step stream health debug",
        glitch::receiver,
        glitch::generator,
    ),
    def(
        plnoise::ID,
        "Power-line noise locator",
        HUNT,
        "Noise locator: impulse rate, repetition, level",
        7.1e6,
        plnoise::RATE,
        plnoise::RATE,
        20_000.0,
        "power line noise interference rfi arcing insulator impulse noise dimmer switching supply mains 100 hz 120 hz noise hunting locator",
        plnoise::receiver,
        plnoise::generator,
    ),
    def(
        noisefloor::ID,
        "Noise floor logger",
        METERS,
        "Noise floor: sub-band floors, rises, baseline",
        145.0e6,
        noisefloor::RATE,
        noisefloor::RATE,
        2_000_000.0,
        "noise floor logger rfi interference rise baseline sub-band monitor switching supply inverter led urban noise",
        noisefloor::receiver,
        noisefloor::generator,
    ),
    def(
        occupancy::ID,
        "Spectrum occupancy monitor",
        HUNT,
        "Occupancy: busy channels, duty cycle, transmissions",
        145.0e6,
        occupancy::RATE,
        occupancy::RATE,
        2_000_000.0,
        "occupancy channel duty cycle busy spectrum band usage activity monitor",
        occupancy::receiver,
        occupancy::generator,
    ),
    def(
        speckurt::ID,
        "Spectral kurtosis RFI finder",
        HUNT,
        "Spectral kurtosis: clean share, pulsed and steady regions",
        145.0e6,
        speckurt::RATE,
        speckurt::RATE,
        2_000_000.0,
        "spectral kurtosis sk rfi pulsed steady carrier radio astronomy non-gaussian interference radar burst detector",
        speckurt::receiver,
        speckurt::generator,
    ),
    def(
        hop::ID,
        "Frequency-hopper analyser",
        HUNT,
        "Hopper analyser: hop rate, channels, spacing, dwell",
        433.9e6,
        hop::RATE,
        hop::RATE,
        2_000_000.0,
        "frequency hopping hopper fhss hop rate dwell channels spacing spread spectrum analyser",
        hop::receiver,
        hop::generator,
    ),
    def(
        burst::ID,
        "Burst finder",
        HUNT,
        "Burst finder: frequency, length, bandwidth, repetition",
        433.92e6,
        burst::RATE,
        burst::RATE,
        2_000_000.0,
        "burst transient short transmission key fob sensor repetition period tdma wide capture",
        burst::receiver,
        burst::generator,
    ),
    def(
        intermod::ID,
        "Intermodulation finder",
        HUNT,
        "Intermod finder: products of strong signals and their verdict",
        145.0e6,
        intermod::RATE,
        intermod::RATE,
        2_000_000.0,
        "intermodulation intermod imd third order product overload front end sdr attenuator ghost signal",
        intermod::receiver,
        intermod::generator,
    ),
    def(
        spur::ID,
        "Spur and image finder",
        HUNT,
        "Spur finder: DC spike, images, harmonics, fixed spurs",
        145.0e6,
        spur::RATE,
        spur::RATE,
        2_000_000.0,
        "spur image iq imbalance dc offset harmonic alias mirror sdr rejection converter",
        spur::receiver,
        spur::generator,
    ),
    def(
        birdie::ID,
        "Persistent carrier (birdie) finder",
        HUNT,
        "Birdie finder: persistent carriers, level, drift",
        145.0e6,
        birdie::RATE,
        birdie::RATE,
        2_000_000.0,
        "birdie persistent carrier interference qrm spur noise source narrow steady rfi drift",
        birdie::receiver,
        birdie::generator,
    ),
];
