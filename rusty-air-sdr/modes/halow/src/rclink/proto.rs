// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Packet layers of the radio-control and mesh links (no radio): Reticulum over RNode LoRa, ExpressLRS OTA frames, MAVLink v1 / v2
//! inside SiK radio packets (plain and Golay coded), FrSky D8 / D16, FlySky AFHDS / AFHDS 2A and Futaba S-FHSS. Receive only.
//! Port of core/src/rclink/rc_proto.cpp. Sources (formats read, re-implemented): RNS Packet.py / Identity.py, RNode_Firmware,
//! ExpressLRS OTA.h / OTA.cpp, mavlink.io, SiK radio firmware, DIY-Multiprotocol-TX-Module (FrSky, FlySky, Futaba layouts).

use super::mav_table::MAV;
use crate::util::hex_compact;
use rusty_air_sdr_mode_mesh::crypto::{ed25519_public, ed25519_sign, ed25519_verify, sha256};

mod elrs;
mod mavlink;
mod rc;
mod reticulum;

pub use elrs::*;
pub use mavlink::*;
pub use rc::*;
pub use reticulum::*;

pub const RETICULUM: u32 = 1;
pub const ELRS: u32 = 2;
pub const SIK: u32 = 4;
pub const FRSKY: u32 = 8;
pub const FLYSKY: u32 = 16;
pub const SFHSS: u32 = 32;
pub const DSM: u32 = 64;

pub fn proto_name(p: u32) -> &'static str {
    match p {
        RETICULUM => "Reticulum",
        ELRS => "ExpressLRS",
        SIK => "MAVLink / SiK",
        FRSKY => "FrSky",
        FLYSKY => "FlySky",
        SFHSS => "Futaba S-FHSS",
        DSM => "Spektrum DSM",
        _ => "?",
    }
}

/// One decoded frame.
#[derive(Clone, Debug, Default)]
pub struct Decoded {
    pub ok: bool,
    pub proto: u32,
    pub id: String,
    pub kind: String,
    pub detail: String,
    pub encrypted: bool,
    /// lat, lon, alt m
    pub pos: Option<(f64, f64, f64)>,
    pub volt: Option<f64>,
    pub rel_alt: Option<f64>,
}

impl Decoded {
    fn new(proto: u32) -> Self {
        Decoded {
            proto,
            ..Decoded::default()
        }
    }
}

#[cfg(test)]
mod tests;
