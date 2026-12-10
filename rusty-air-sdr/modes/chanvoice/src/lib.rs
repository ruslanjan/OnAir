// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: channelised analog voice (CB, FRS / GMRS, PMR446, amateur FM repeaters, HF voice, MDC-1200, FleetSync,
//! wireless microphones) and trunked / digital two-way radio signalling. Digital voice frames are counted, never decoded.

#![allow(clippy::needless_range_loop)]

pub mod analog;
pub mod common;
pub mod dpmr;
pub mod edacs;
pub mod fsk;
pub mod nxdn;
pub mod p25p2;
pub mod smartnet;
pub mod tetrapol;

use analog::plan::Service;
use rusty_air_sdr_core::{Generator, ModeDef, ModeInfo, Receiver};

macro_rules! analog_mode {
    ($svc:ident, $name:expr, $group:expr, $blurb:expr, $keys:expr, $bw:expr) => {
        ModeDef {
            info: ModeInfo {
                id: rusty_air_sdr_core::ModeId(analog::id_str(Service::$svc)),
                name: $name,
                group: $group,
                blurb: $blurb,
                default_frequency: analog::plan::plan_centre_mhz_const(Service::$svc),
                sample_rate: analog::rate_of(Service::$svc),
                source_rate: if analog::rate_of(Service::$svc) > 1_000_000.0 {
                    10_000_000.0
                } else {
                    2_000_000.0
                },
                bandwidth: $bw,
                band_center: 0.0,
                audio: true,
                keys: $keys,
            },
            receiver: || -> Box<dyn Receiver> { analog::receiver(Service::$svc) },
            generator: Some(|| -> Box<dyn Generator> { analog::generator(Service::$svc) }),
        }
    };
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    analog_mode!(
        Cb,
        "CB radio",
        "Two-way Radio",
        "CB radio, 27 MHz: the 40-channel plan of your region (CEPT, the German 80, the UK 27/81 or the USA), AM, FM and SSB decided from the signal, every channel of the span at once, a busy-channel list",
        "cb citizens band 27 mhz 11 metre 11m channel 9 channel 19 truckers breaker am fm ssb usb lsb 40 channels 80 channels 27/81 walkie",
        4500.0
    ),
    analog_mode!(
        Frs,
        "FRS / GMRS",
        "Two-way Radio",
        "FRS and GMRS (USA, Canada) 462 and 467 MHz, 22 channels, narrow FM with the CTCSS tone or DCS code of each transmission, GMRS repeater outputs, a busy-channel list",
        "frs gmrs family radio service general mobile radio 462 467 walkie talkie ctcss dcs privacy code repeater midland motorola",
        200000.0
    ),
    analog_mode!(
        Pmr,
        "PMR446 analog",
        "Two-way Radio",
        "Analog PMR446 (Europe) 446.00625 - 446.19375 MHz, 16 channels, narrow FM with the CTCSS tone or DCS code of each transmission, a busy-channel list",
        "pmr446 pmr 446 walkie talkie licence free analog fm ctcss dcs code europe motorola cobra midland baofeng",
        200000.0
    ),
    analog_mode!(
        Mdc,
        "MDC-1200",
        "Two-way Radio",
        "MDC-1200 (Motorola) unit ID bursts on analog FM: every FM carrier of the span is followed and the 1200 bit/s burst that opens or closes a transmission is decoded. Kenwood FleetSync is a separate mode",
        "mdc1200 mdc 1200 motorola unit id ptt id selcall signalling radio id",
        200000.0
    ),
    analog_mode!(
        Mic,
        "Wireless mic finder",
        "Two-way Radio",
        "Finds wireless microphones and in-ear monitors: wide FM carriers in the UHF bands of your region (470 - 694 MHz, 823 - 832 MHz, 863 - 865 MHz; USA 470 - 698, 902 - 928, 944 - 952 MHz) and narrow FM carriers in the VHF bands, with deviation and FM or not, and the audio of the strongest",
        "wireless microphone mic radio mic sennheiser shure in ear monitor iem pmse uhf 470 694 823 863 902 theatre stage tv band finder vhf",
        1800000.0
    ),
    analog_mode!(
        Fsync,
        "Kenwood FleetSync",
        "Two-way Radio",
        "Kenwood FleetSync unit ID bursts on analog FM: every FM carrier of the span is followed and the 1200 bit/s FFSK data burst at the start of a transmission is decoded (FleetSync and FleetSync II). Fleet and unit number are shown; the other bits are shown as raw words",
        "fleetsync kenwood fleet sync ani unit id selcall signalling radio id ffsk",
        200000.0
    ),
    analog_mode!(
        Ham,
        "Ham FM repeaters",
        "Amateur - Voice & Packet",
        "Amateur FM repeaters and simplex on 2 m and 70 cm: the repeater outputs of your IARU region with their input offsets, the CTCSS tone or DCS code heard on each, calling channels, a busy-channel list",
        "ham amateur repeater fm 2m 70cm 144 145 146 147 430 433 438 440 442 offset shift tone ctcss pl dcs calling 145.500 146.520 simplex",
        200000.0
    ),
    analog_mode!(
        HfVoice,
        "HFGCS / HF voice",
        "HF Monitoring",
        "HF voice in USB on fixed frequencies: the HFGCS primary frequencies (4724, 8992, 11175 and 15016 kHz), the MARS and Canadian Forces relays and the VOLMET weather broadcasts with their schedules",
        "hfgcs hf global communications system skyking eam emergency action message volmet shannon gander new york raf military one aviation weather hf usb 4724 8992 11175 15016 mars",
        80000.0
    ),
    ModeDef {
        info: ModeInfo {
            id: nxdn::ID,
            name: "NXDN",
            group: "Two-way Radio",
            blurb: "NXDN digital two-way radio: NXDN48 (6.25 kHz) and NXDN96 (12.5 kHz), conventional and trunked: unit IDs, talkgroups, status, short data and site information (voice frames counted, not decoded)",
            default_frequency: 446.106_25e6,
            sample_rate: 48_000.0,
            source_rate: 2_000_000.0,
            bandwidth: 12_500.0,
            band_center: 0.0,
            audio: true,
            keys: "nxdn nxdn48 nxdn96 kenwood nexedge icom idas digital voice two-way radio trunking ambe",
        },
        receiver: nxdn::receiver,
        generator: Some(nxdn::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: dpmr::ID,
            name: "dPMR / PMR446",
            group: "Two-way Radio",
            blurb: "dPMR (ETSI TS 102 490) digital two-way radio, 6.25 kHz: own and called IDs, colour codes, status, short messages and packet data (PMR446 digital channels 1 to 16 and the licensed bands; voice frames counted, not decoded)",
            default_frequency: 446.103_125e6,
            sample_rate: 48_000.0,
            source_rate: 2_000_000.0,
            bandwidth: 6_250.0,
            band_center: 0.0,
            audio: true,
            keys: "dpmr pmr446 pmr 446 digital pmr walkie talkie icom kenwood dpmr446 two-way radio colour color code ambe",
        },
        receiver: dpmr::receiver,
        generator: Some(dpmr::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: edacs::ID,
            name: "EDACS trunking",
            group: "Two-way Radio",
            blurb: "EDACS control channel, 9600 bit/s: the outbound frames framed by the dotting, three copies voted, the 12 BCH check bits verified, the Barker sync word, and the calls, talkgroups and site read in the Standard / Networked layout (or Extended Addressing). No ProVoice decoding, nothing encrypted (receive only)",
            default_frequency: 856.0e6,
            sample_rate: 76_800.0,
            source_rate: 2_000_000.0,
            bandwidth: 25_000.0,
            band_center: 0.0,
            audio: false,
            keys: "edacs trunking control channel 9600 gfsk ge harris m/a-com",
        },
        receiver: edacs::receiver,
        generator: Some(edacs::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: smartnet::ID,
            name: "Motorola Type II",
            group: "Two-way Radio",
            blurb: "Motorola Type II (SmartNet / SmartZone) control channel, 3600 bit/s: the 84-bit outbound words with parity repair and CRC check, system ID, site and adjacent sites, group, private and digital grants, patches, affiliations and the talkgroups (voice channels not followed, nothing encrypted decoded)",
            default_frequency: 851.5125e6,
            sample_rate: 36_000.0,
            source_rate: 2_000_000.0,
            bandwidth: 12_500.0,
            band_center: 0.0,
            audio: false,
            keys: "motorola type ii smartnet smartzone trunking control channel osw 3600 talkgroup",
        },
        receiver: smartnet::receiver,
        generator: Some(smartnet::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: tetrapol::ID,
            name: "TETRAPOL",
            group: "Two-way Radio",
            blurb: "TETRAPOL (PAS 0001) GMSK 8 kbit/s: frame sync with automatic polarity, scrambling constant and UHF / VHF coding, data blocks, HDLC and signalling (D_SYSTEM_INFO, group activations, neighbouring cells, paging, call start and end, the talking party); voice frames counted and calls marked clear or encrypted, never decoded",
            default_frequency: 392.0e6,
            sample_rate: 64_000.0,
            source_rate: 2_000_000.0,
            bandwidth: 12_500.0,
            band_center: 0.0,
            audio: false,
            keys: "tetrapol pas 0001 gmsk 8 kbit police gendarmerie matra eads airbus public safety trunking",
        },
        receiver: tetrapol::receiver,
        generator: Some(tetrapol::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: p25p2::ID,
            name: "P25 Phase 2",
            group: "Two-way Radio",
            blurb: "APCO P25 Phase 2 TDMA, 6000 symbols/s H-DQPSK: burst sync and I-ISCH, the two time slots, descrambling (WACN, system and NAC as settings), the encryption sync (algorithm and key ID) and the MAC PDUs: PTT and end of call, voice channel users, grants, site, network, adjacent sites and channel identifiers. Voice frames counted, not decoded",
            default_frequency: 851.0e6,
            sample_rate: 48_000.0,
            source_rate: 2_000_000.0,
            bandwidth: 12_500.0,
            band_center: 0.0,
            audio: true,
            keys: "p25 phase 2 phase ii apco project 25 tdma hdqpsk trunking public safety ambe+2 talkgroup",
        },
        receiver: p25p2::receiver,
        generator: Some(p25p2::generator),
    },
];
