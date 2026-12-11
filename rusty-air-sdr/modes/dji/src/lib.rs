// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes of the C++ folders core/src/p3i, core/src/flarm, core/src/rid and core/src/dji: drones and light aviation.
//! PilotAware P3i and FLARM aircraft, Drone Remote ID (ASTM F3411 over BLE advertising and Wi-Fi beacons) and DJI DroneID.
//! Receive only.
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

// Ported index-heavy DSP code reads closest to its source with index loops.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

use rusty_air_sdr_core::{ModeDef, ModeInfo};

pub mod dji;
pub mod flarm;
pub mod p3i;
pub mod rid;
pub mod util;

const DRONES: &str = "Drones & Light Aviation";

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: dji::ID,
            name: "DJI drones",
            group: DRONES,
            blurb: "DJI drones on 2.4 / 5.8 GHz: OcuSync / Lightbridge-like burst trains classified by their shape (a guess, with a confidence), and DroneID decoded to the serial number, position, home point and pilot position (receive only; the video link is never decoded)",
            default_frequency: 2440e6,
            sample_rate: dji::RATE,
            source_rate: dji::RATE,
            bandwidth: 20e6,
            band_center: 0.0,
            audio: false,
            keys: "dji drone drones ocusync lightbridge droneid drone id mavic mini phantom inspire dronesecurity zadoff chu turbo ofdm 2.4 ghz 5.8 ghz uav uas fpv video link hackrf pluto",
        },
        receiver: || Box::new(dji::rx::DjiReceiver::new()),
        generator: Some(|| Box::new(dji::testsig::DjiGen::new(dji::testsig::GenCfg::default()))),
    },
    ModeDef {
        info: ModeInfo {
            id: rid::ID,
            name: "Drone Remote ID",
            group: DRONES,
            blurb: "Drone Remote ID (ASTM F3411 / EN 4709-002 Open Drone ID) on 2.4 GHz from BLE advertising and Wi-Fi beacons at once: serial or session ID, UA type, position, height, speed, track, operator position and ID on a table and the map (receive only)",
            default_frequency: 2432e6,
            sample_rate: rid::RATE,
            source_rate: rid::RATE,
            bandwidth: 20e6,
            band_center: 0.0,
            audio: false,
            keys: "drone remote id rid uas uav open drone id opendroneid astm f3411 en 4709 asd-stan dji operator serial bluetooth wifi beacon 2.4 ghz faa easa",
        },
        receiver: || Box::new(rid::rx::RidReceiver::new()),
        generator: Some(|| Box::new(rid::testsig::RidGen::new(rid::testsig::GenCfg::default()))),
    },
    ModeDef {
        info: ModeInfo {
            id: flarm::ID,
            name: "FLARM",
            group: DRONES,
            blurb: "FLARM gliders and light aircraft on 868.2 / 868.4 MHz: old-protocol positions (set the receiver position), type, altitude, speed, track, climb; newer protocol counted; no-track and stealth aircraft never shown (receive only)",
            default_frequency: 868.3e6,
            sample_rate: flarm::RATE,
            source_rate: 1.0e6,
            bandwidth: 400e3,
            band_center: 0.0,
            audio: false,
            keys: "flarm glider gliders soaring light aircraft collision avoidance ogn open glider network 868 868.2 868.4 sailplane",
        },
        receiver: || Box::new(flarm::rx::FlarmReceiver::new()),
        generator: Some(|| {
            Box::new(flarm::testsig::FlarmGen::new(
                flarm::testsig::GenCfg::default(),
            ))
        }),
    },
    ModeDef {
        info: ModeInfo {
            id: p3i::ID,
            name: "PilotAware P3i",
            group: DRONES,
            blurb: "PilotAware P3i aircraft on 869.525 MHz: ICAO address, position, altitude, speed and track on a table and the map (receive only)",
            default_frequency: 869.525e6,
            sample_rate: p3i::RATE,
            source_rate: 1.0e6,
            bandwidth: 60e3,
            band_center: 0.0,
            audio: false,
            keys: "pilotaware p3i pilot aware light aircraft glider traffic awareness 869.525 869 ogn flarm adsl",
        },
        receiver: || Box::new(p3i::rx::P3iReceiver::new()),
        generator: Some(|| Box::new(p3i::testsig::P3iGen::new(p3i::testsig::GenCfg::default()))),
    },
];
