// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: cellular and railway broadcast receivers (cell search and the public broadcast information only;
//! no decryption, nothing addressed to a device). Receive only.
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

// Ported index-heavy DSP code reads closest to its source with index loops.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

use rusty_air_sdr_core::{ModeDef, ModeInfo};

pub mod dsp;
pub mod ebicab;
pub mod fec;
pub mod gsmr;
pub mod lbj;
pub mod lte;
pub mod nbiot;
pub mod nr;
pub mod umts;
pub mod util;

const GROUP: &str = "Cellular & Rail";

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: lbj::LBJ,
            name: "LBJ",
            group: GROUP,
            blurb: "LBJ (Chinese railway train proximity warning) on about 821.2375 MHz: FM voice channel with 1200 bit/s FSK data for train number, kilometre marker, locomotive ID, direction and speed (receive only)",
            default_frequency: 821.2375e6,
            sample_rate: 48_000.0,
            source_rate: 960_000.0,
            bandwidth: 25_000.0,
            band_center: 0.0,
            audio: false,
            keys: "lbj chinese railway train warning 821 821.2375 cr-lbj locomotive km marker kilometre 列车接近预警",
        },
        receiver: || Box::new(lbj::rx::LbjReceiver::new()),
        generator: Some(|| Box::new(lbj::testsig::LbjGen::new(48_000.0, 25.0, 0.0, false, 1))),
    },
    ModeDef {
        info: ModeInfo {
            id: ebicab::EBICAB,
            name: "EBICab / Eurobalise (needs a user test)",
            group: GROUP,
            blurb: "Railway balise up-link, receive only and untested on air: the Eurobalise FSK up-link around 4.234 MHz (3.951 / 4.516 MHz, 564.48 kbit/s) decoded to the long (1023 bit) and short (341 bit) telegrams of UNISIG SUBSET-036 with the header fields NID_C, NID_BG, N_PIG. EBICab 700 / 900 bursts are listed with their length and first bits only",
            default_frequency: 4.234e6,
            sample_rate: ebicab::EBICAB_RATE,
            source_rate: 10.0e6,
            bandwidth: 1.8e6,
            band_center: 0.0,
            audio: false,
            keys: "ebicab eurobalise balise etcs ertms atp sweden norway finland jkv bombardier alstom subset-036 4.234 mhz 27.095 mhz train",
        },
        receiver: || Box::new(ebicab::rx::EbicabReceiver::new(ebicab::EBICAB_RATE)),
        generator: Some(|| {
            Box::new(ebicab::testsig::EbicabGen::new(
                ebicab::testsig::EbicabGenConfig {
                    ebn0_db: 25.0,
                    ..ebicab::testsig::EbicabGenConfig::new(ebicab::EBICAB_RATE)
                },
            ))
        }),
    },
    ModeDef {
        info: ModeInfo {
            id: umts::UMTS,
            name: "UMTS cells",
            group: GROUP,
            blurb: "UMTS (3G) cells in a 5 MHz channel, from the synchronisation channels and the pilot: primary scrambling code, code group, Ec/Io, level and carrier offset, and the operator and cell identity from the broadcast channel. Receive only",
            default_frequency: 2112.8e6,
            sample_rate: umts::UMTS_RATE,
            source_rate: umts::UMTS_RATE,
            bandwidth: 5.0e6,
            band_center: 0.0,
            audio: false,
            keys: "umts wcdma 3g cell psc primary scrambling code cpich sch nodeb utran ec/io band 1 2100 900",
        },
        receiver: || Box::new(umts::rx::UmtsReceiver::new()),
        generator: Some(|| {
            Box::new(umts::testsig::UmtsGen::new(
                &umts::testsig::test_cells(0.0),
                umts::UMTS_RATE,
                10.0,
                0.0,
                1,
            ))
        }),
    },
    ModeDef {
        info: ModeInfo {
            id: gsmr::GSMR,
            name: "GSM-R",
            group: GROUP,
            blurb: "GSM base stations, railway GSM-R (921 - 925 MHz) and the public GSM 850 / 900, DCS 1800 and PCS 1900 bands: cell identity, location area, operator, channel lists, and the paging / access load of the common control channel (message kinds only). Receive only, public broadcast",
            default_frequency: 922.8e6,
            sample_rate: gsmr::GSMR_RATE,
            source_rate: gsmr::GSMR_RATE,
            bandwidth: 4.8e6,
            band_center: 0.0,
            audio: false,
            keys: "gsm-r gsmr gsm 900 1800 dcs cell census railway train rail bcch arfcn bsic lac etcs",
        },
        receiver: || Box::new(gsmr::rx::GsmrReceiver::new(gsmr::GSMR_RATE)),
        generator: Some(|| {
            Box::new(gsmr::testsig::GsmrGen::new(
                gsmr::testsig::test_cells(),
                gsmr::GSMR_RATE,
                25.0,
                0.0,
                0.0,
                1,
            ))
        }),
    },
    ModeDef {
        info: ModeInfo {
            id: nr::NR,
            name: "5G NR cells",
            group: GROUP,
            blurb: "5G NR cells from the SS/PBCH block at the sync raster points of the channel (30 and 15 kHz SSBs): physical cell id, SSB index and beams, band and GSCN, SS-RSRP / RSRQ / SINR, carrier offset, and the MIB (SFN, subcarrier spacing, k_SSB, CORESET#0, search space 0, barred, SIB1 scheduled). Receive only, public broadcast",
            default_frequency: 3541.44e6,
            sample_rate: nr::NR_RATE,
            source_rate: nr::NR_RATE,
            bandwidth: 7.2e6,
            band_center: 0.0,
            audio: false,
            keys: "5g nr new radio cell ssb pbch mib pci gscn n78 n77 3.5 ghz sync raster beam rsrp gnodeb",
        },
        receiver: || Box::new(nr::rx::NrReceiver::new(nr::NR_RATE)),
        generator: Some(|| {
            Box::new(nr::testsig::NrGen::new(
                nr::testsig::default_scene(),
                nr::NR_RATE,
                10.0,
                0.0,
                0.0,
                1,
            ))
        }),
    },
    ModeDef {
        info: ModeInfo {
            id: lte::LTE,
            name: "Cell towers",
            group: GROUP,
            blurb: "LTE cells on the dial frequency from what every cell broadcasts to all phones: physical cell id, bandwidth and antenna ports (MIB), and from SIB1 on SI-RNTI the operator (MCC / MNC), tracking area, eNB and cell identity, band and barring, with RSRP / RSRQ / SINR and the carrier and clock offsets. GSM cells are in the GSM-R mode. Receive only, public broadcast",
            default_frequency: 1842.5e6,
            sample_rate: lte::LTE_RATE,
            source_rate: lte::LTE_RATE,
            bandwidth: 10.0e6,
            band_center: 0.0,
            audio: false,
            keys: "lte 4g cell tower enodeb pci mib sib1 plmn mcc mnc tac cell id rsrp band 3 1800 800 2600 operator",
        },
        receiver: || Box::new(lte::rx::LteReceiver::new(lte::LTE_RATE)),
        generator: Some(|| {
            Box::new(lte::testsig::LteGen::new(
                lte::testsig::default_scene(),
                lte::LTE_RATE,
                15.0,
                0.0,
                0.0,
                1,
            ))
        }),
    },
    ModeDef {
        info: ModeInfo {
            id: nbiot::NBIOT,
            name: "NB-IoT cells",
            group: GROUP,
            blurb: "NB-IoT (LTE narrowband IoT) cells on one 180 kHz carrier: physical cell id from NPSS / NSSS, operation mode (standalone, guard band, in-band), antenna ports and SIB1 scheduling from the MIB-NB, and from SIB1-NB the operator, tracking area, cell identity and band. Receive only, public broadcast",
            default_frequency: 791.1e6,
            sample_rate: nbiot::NBIOT_RATE,
            source_rate: 1.92e6,
            bandwidth: 200_000.0,
            band_center: 0.0,
            audio: false,
            keys: "nb-iot nbiot narrowband iot lte cat-nb1 npss nsss npbch mib-nb sib1-nb cell pci band 20 8 800 900",
        },
        receiver: || Box::new(nbiot::rx::NbiotReceiver::new(nbiot::NBIOT_RATE)),
        generator: Some(|| {
            Box::new(nbiot::testsig::NbiotGen::new(
                0,
                nbiot::NBIOT_RATE,
                10.0,
                0.0,
                0.0,
                1,
            ))
        }),
    },
];
