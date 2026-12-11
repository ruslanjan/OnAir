// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright 2015, Oliver Jowett <oliver@mutability.co.uk>
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors (Rust port)

//! The display functions of dump978's `uat_decode.c` (Part of dump978, a UAT decoder), ported to Rust: the text
//! dump978 prints for a downlink (ADS-B / TIS-B) message and for an uplink frame with its information frames and
//! FIS-B APDUs. The decoding half of that file is `rust/rusty_air_sdr_uat`.
//!
//! Licence notice of the original file:
//!
//! This file is free software: you may copy, redistribute and/or modify it
//! under the terms of the GNU General Public License as published by the
//! Free Software Foundation, either version 2 of the License, or (at your
//! option) any later version.
//!
//! This file is distributed in the hope that it will be useful, but
//! WITHOUT ANY WARRANTY; without even the implied warranty of
//! MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
//! General Public License for more details.
//!
//! You should have received a copy of the GNU General Public License
//! along with this program.  If not, see <http://www.gnu.org/licenses/>.

use rusty_air_sdr_uat::downlink::*;
use rusty_air_sdr_uat::uplink::{Fisb, Info, Uplink};
use std::fmt::Write;

mod display_sv;

pub use display_sv::*;

const ADDRESS_QUALIFIER_NAMES: [&str; 8] = [
    "ICAO address via ADS-B",
    "reserved (national use)",
    "ICAO address via TIS-B",
    "TIS-B track file address",
    "Vehicle address",
    "Fixed ADS-B Beacon Address",
    "reserved (6)",
    "reserved (7)",
];

const EMITTER_CATEGORY_NAMES: [&str; 40] = [
    "No information",
    "Light <= 7000kg",
    "Medium Wake 7000-34000kg",
    "Medium Wake 34000-136000kg",
    "Medium Wake High Vortex 34000-136000kg",
    "Heavy >= 136000kg",
    "Highly Maneuverable",
    "Rotorcraft",
    "reserved (8)",
    "Glider/Sailplane",
    "Lighter than air",
    "Parachutist / sky diver",
    "Ultra light / hang glider / paraglider",
    "reserved (13)",
    "UAV",
    "Space / transatmospheric",
    "reserved (16)",
    "Emergency vehicle",
    "Service vehicle",
    "Point obstacle",
    "Cluster obstacle",
    "Line obstacle",
    "reserved (22)",
    "reserved (23)",
    "reserved (24)",
    "reserved (25)",
    "reserved (26)",
    "reserved (27)",
    "reserved (28)",
    "reserved (29)",
    "reserved (30)",
    "reserved (31)",
    "reserved (32)",
    "reserved (33)",
    "reserved (34)",
    "reserved (35)",
    "reserved (36)",
    "reserved (37)",
    "reserved (38)",
    "reserved (39)",
];

const EMERGENCY_STATUS_NAMES: [&str; 8] = [
    "No emergency",
    "General emergency",
    "Lifeguard / Medical emergency",
    "Minimum fuel",
    "No communications",
    "Unlawful interference",
    "Downed aircraft",
    "reserved",
];

const DLAC_ALPHABET: &[u8; 64] =
    b"\x03ABCDEFGHIJKLMNOPQRSTUVWXYZ\x1A\t\x1E\n| !\"#$%&'()*+,-./0123456789:;<=>?";

const INFO_FRAME_TYPE_NAMES: [&str; 16] = [
    "FIS-B APDU",
    "Reserved for Developmental Use",
    "Reserved for Future Use (2)",
    "Reserved for Future Use (3)",
    "Reserved for Future Use (4)",
    "Reserved for Future Use (5)",
    "Reserved for Future Use (6)",
    "Reserved for Future Use (7)",
    "Reserved for Future Use (8)",
    "Reserved for Future Use (9)",
    "Reserved for Future Use (10)",
    "Reserved for Future Use (11)",
    "Reserved for Future Use (12)",
    "Reserved for Future Use (13)",
    "Reserved for Future Use (14)",
    "TIS-B/ADS-R Service Status",
];
