// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: DMR, P25 phase 1, TETRA (network information) and digital voice auto-detection. The signalling is decoded
//! (calls, talkgroups, radio IDs, colour codes, encryption state, data messages, positions); voice frames go to the
//! user's codec plug-ins through `rusty_air_sdr_core::codec` (no codec is part of this crate).

pub mod auto;
pub mod common;
pub mod dmr;
pub mod p25;
pub mod tetra;

use rusty_air_sdr_core::{ModeDef, ModeInfo};

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: dmr::ID,
            name: "DMR",
            group: "Two-way Radio",
            blurb: "DMR two-slot digital voice and data, 12.5 kHz channel",
            default_frequency: 446.106_25e6,
            sample_rate: 48_000.0,
            source_rate: 2_400_000.0,
            bandwidth: 12_500.0,
            band_center: 0.0,
            audio: true,
            keys: "dmr tier ii motorola mototrbo hytera talkgroup colour color code",
        },
        receiver: dmr::receiver,
        generator: Some(dmr::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: p25::ID,
            name: "P25",
            group: "Two-way Radio",
            blurb: "APCO Project 25 Phase 1 (TIA-102) digital two-way radio, C4FM, 12.5 kHz: conventional channels and trunked control channels",
            default_frequency: 851.0125e6,
            sample_rate: 48_000.0,
            source_rate: 2_000_000.0,
            bandwidth: 12_500.0,
            band_center: 0.0,
            audio: true,
            keys: "p25 apco project 25 tia-102 phase 1 c4fm imbe public safety police fire ems trunking talkgroup control channel wacn nac op25 dsd",
        },
        receiver: p25::receiver,
        generator: Some(p25::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: tetra::ID,
            name: "TETRA",
            group: "Two-way Radio",
            blurb: "TETRA base stations (ETSI EN 300 392): network code, colour code, location area, carriers, neighbour cells, services and whether encryption is used (receive only, public broadcast, nothing decrypted)",
            default_frequency: 392.5e6,
            sample_rate: 72_000.0,
            source_rate: 2_000_000.0,
            bandwidth: 25_000.0,
            band_center: 0.0,
            audio: true,
            keys: "tetra trunked radio emergency services police pmr mcc mnc colour color code bsch bnch sysinfo base station network info",
        },
        receiver: tetra::receiver,
        generator: Some(tetra::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: auto::ID,
            name: "Digital voice (auto)",
            group: "Two-way Radio",
            blurb: "Finds out which digital voice system is on the air (DMR, P25 phase 1, NXDN, D-STAR, dPMR, Yaesu Fusion, TETRA) from its frame syncs, says how sure it is, and decodes DMR, P25 and TETRA",
            default_frequency: 446.106_25e6,
            sample_rate: 72_000.0,
            source_rate: 2_400_000.0,
            bandwidth: 25_000.0,
            band_center: 0.0,
            audio: true,
            keys: "auto automatic detect digital voice dmr p25 nxdn dstar d-star dpmr fusion ysf tetra which system",
        },
        receiver: auto::receiver,
        generator: Some(auto::generator),
    },
];
