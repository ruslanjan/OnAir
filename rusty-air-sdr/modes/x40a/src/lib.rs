// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: x40a, a part of the C++ 4.0 signal modes (`core/src/x40`): broadcast monitors (FM, AM, STL, DARC), navaids
//! and radar (ILS markers, GRAVES, radar pulses, SSR interrogations), navigation (GNSS interference, RTK RTCM3), the
//! satellite Doppler logger, science (Radio Jove bursts, beacon propagation, fading), DCR, Golay paging and the
//! RFID / Qi decoders.

#![allow(clippy::needless_range_loop)]
#![allow(clippy::neg_cmp_op_on_partial_ord)]
#![allow(clippy::too_many_arguments)]

pub mod ammon;
pub mod beacon;
pub mod common;
pub mod darc;
pub mod dcr;
pub mod dopplerlog;
pub mod em4100;
pub mod fading;
pub mod fmmon;
pub mod gnssjam;
pub mod graves;
pub mod gsc;
pub mod jove;
pub mod marker;
pub mod nxdn;
pub mod qi;
pub mod radar;
pub mod rtk;
pub mod ssrint;
pub mod stl;
pub mod uhfrfid;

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

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    def(
        fmmon::ID,
        "FM modulation monitor",
        "Broadcast Radio",
        "FM monitor: deviation, pilot, RDS, MPX power",
        100.0e6,
        fmmon::RATE,
        1_000_000.0,
        200_000.0,
        "fm modulation monitor deviation pilot 19 khz rds injection mpx power sca subcarrier stereo overmodulation bs.412 broadcast engineer",
        fmmon::receiver,
        fmmon::generator,
    ),
    def(
        ammon::ID,
        "AM modulation monitor",
        "Broadcast Radio",
        "AM monitor: depth, peaks, hum, bandwidth",
        1.0e6,
        ammon::RATE,
        250_000.0,
        12_000.0,
        "am modulation monitor depth overmodulation carrier offset hum asymmetry audio bandwidth mw sw lw broadcast",
        ammon::receiver,
        ammon::generator,
    ),
    def(
        marker::ID,
        "ILS marker beacons (75 MHz)",
        "Navaids & Radar",
        "ILS marker beacons: outer, middle and inner marker tones and keying",
        75.0e6,
        marker::RATE,
        250_000.0,
        12_000.0,
        "ils marker beacon outer middle inner 75 mhz 400 1300 3000 hz localizer glide path approach",
        marker::receiver,
        marker::generator,
    ),
    def(
        darc::ID,
        "DARC",
        "Broadcast Radio",
        "FM 76 kHz data subcarrier",
        100.0e6,
        darc::RATE,
        1_000_000.0,
        200_000.0,
        "darc data radio channel fm 76 khz subcarrier msk 16 kbit/s multiplex japan broadcast vics traffic",
        darc::receiver,
        darc::generator,
    ),
    def(
        graves::ID,
        "GRAVES meteor echoes",
        "Radar",
        "GRAVES: meteor echo list",
        143.050e6,
        graves::RATE,
        250_000.0,
        4_000.0,
        "graves radar 143.050 mhz meteor scatter echo doppler space surveillance france",
        graves::receiver,
        graves::generator,
    ),
    def(
        dopplerlog::ID,
        "Satellite Doppler curve logger",
        "CubeSats & Small Sats",
        "Doppler logger: TCA, Doppler span, slope, carrier",
        435.0e6,
        dopplerlog::RATE,
        250_000.0,
        30_000.0,
        "doppler curve satellite beacon pass tca closest approach cubesat carrier frequency fit",
        dopplerlog::receiver,
        dopplerlog::generator,
    ),
    def(
        jove::ID,
        "Radio Jove bursts",
        "Science & Sensing",
        "Radio Jove: burst list",
        20.1e6,
        jove::RATE,
        250_000.0,
        12_000.0,
        "radio jove jupiter sun solar burst 20.1 mhz s-burst l-burst radio astronomy",
        jove::receiver,
        jove::generator,
    ),
    def(
        beacon::ID,
        "Beacon propagation monitor",
        "Science & Sensing",
        "Beacon monitor: path class, level, Doppler spread",
        144.4e6,
        beacon::RATE,
        250_000.0,
        4_000.0,
        "beacon propagation monitor aurora sporadic-e es tropo fading doppler spread cw 144 mhz 50 mhz 28 mhz ncdxf",
        beacon::receiver,
        beacon::generator,
    ),
    def(
        fading::ID,
        "Fading analyser",
        "Science & Sensing",
        "Fading: K-factor, fade rate and depth, Doppler spread",
        144.4e6,
        fading::RATE,
        250_000.0,
        6_000.0,
        "fading analyser rician k factor rayleigh fade rate doppler spread multipath level distribution beacon path",
        fading::receiver,
        fading::generator,
    ),
    def(
        radar::ID,
        "Radar pulse analyser",
        "Radar",
        "Radar pulses: PRI, width, stagger, antenna turn",
        9410.0e6,
        radar::RATE,
        2_000_000.0,
        1_500_000.0,
        "radar pulse analyser pri prf pulse width stagger jitter marine radar x band s band weather radar atc scan period antenna rotation",
        radar::receiver,
        radar::generator,
    ),
    def(
        ssrint::ID,
        "SSR interrogations (1030 MHz)",
        "Radar",
        "SSR interrogations: which modes the radars around you ask, and how often",
        1030.0e6,
        ssrint::RATE,
        4_000_000.0,
        2_000_000.0,
        "ssr secondary surveillance radar interrogation 1030 mhz mode a mode c mode s p1 p2 p3 p4 p6 sidelobe suppression iff transponder",
        ssrint::receiver,
        ssrint::generator,
    ),
    def(
        gnssjam::ID,
        "GNSS interference detector",
        "Navigation",
        "GNSS interference: class, level, sweep",
        1575.42e6,
        gnssjam::RATE,
        4_000_000.0,
        2_000_000.0,
        "gnss gps jammer interference chirp jamming spoofing l1 1575 l2 1227 glonass galileo beidou detector sawtooth",
        gnssjam::receiver,
        gnssjam::generator,
    ),
    def(
        em4100::ID,
        "EM4100 LF RFID (125 kHz)",
        "Smart Devices & RFID",
        "EM4100 tags: ID and modulation depth",
        125e3,
        em4100::RATE,
        250_000.0,
        20_000.0,
        "em4100 em4102 rfid lf 125 khz tag manchester proximity card access control fob",
        em4100::receiver,
        em4100::generator,
    ),
    def(
        qi::ID,
        "Qi wireless charging",
        "Smart Devices & RFID",
        "Qi: packets from the phone to the charger",
        140e3,
        qi::RATE,
        250_000.0,
        20_000.0,
        "qi wireless charging wpc inductive charger phone load modulation 110 205 khz packet control error",
        qi::receiver,
        qi::generator,
    ),
    def(
        uhfrfid::ID,
        "UHF RFID reader (EPC Gen2)",
        "Smart Devices & RFID",
        "UHF RFID: reader commands, Tari and tag rate",
        865.7e6,
        uhfrfid::RATE,
        2_000_000.0,
        1_000_000.0,
        "uhf rfid epc gen2 iso 18000-63 reader query ack select tari pie 865 868 902 928 mhz tag inventory",
        uhfrfid::receiver,
        uhfrfid::generator,
    ),
    def(
        rtk::ID,
        "RTK radio (RTCM3)",
        "Navigation",
        "RTK radio links: RTCM 3 corrections, base position and message counts (receive only; simulated only)",
        439.5e6,
        rtk::RATE,
        250_000.0,
        25_000.0,
        "rtk rtcm rtcm3 gnss correction base station rover survey uhf 430 440 mhz gmsk 4fsk pacific crest satel trimble",
        rtk::receiver,
        rtk::generator,
    ),
    def(
        gsc::ID,
        "Golay paging (GSC)",
        "Pagers",
        "GSC pager messages (simulated only)",
        929.6125e6,
        gsc::RATE,
        250_000.0,
        12_500.0,
        "gsc golay sequential code pager paging motorola 300 600 baud tone numeric alphanumeric voice page",
        gsc::receiver,
        gsc::generator,
    ),
    def(
        dcr::ID,
        "DCR (Japan digital convenience radio)",
        "Two-way Radio",
        "DCR: user codes, call signs, calls and data (351 MHz channel scan)",
        351.2875e6,
        dcr::RATE,
        250_000.0,
        6_250.0,
        "dcr digital convenience radio japan arib std-t98 351 mhz 4fsk nxdn48 user code call sign",
        dcr::receiver,
        dcr::generator,
    ),
    ModeDef {
        info: ModeInfo {
            id: stl::ID,
            name: "STL link (studio-to-transmitter)",
            group: "Broadcast Radio",
            blurb: "STL link: composite or mono analogue studio-to-transmitter audio (simulated only)",
            default_frequency: 947.5e6,
            sample_rate: stl::RATE,
            source_rate: 1_000_000.0,
            bandwidth: 400_000.0,
            band_center: 0.0,
            audio: true,
            keys: "stl studio transmitter link aural broadcast composite mpx fm 950 mhz part 74 stereo pilot rds sca",
        },
        receiver: stl::receiver,
        generator: Some(stl::generator),
    },
];
