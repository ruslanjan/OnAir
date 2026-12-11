// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! 802.11p / ITS-G5 safety messages on 10 MHz channels at 5.9 GHz: J2735 BSM (WSMP, checked against the published example of
//! the Kitt project) and ETSI CAM, and beyond CAM: SPATEM, MAPEM (SAE J2735 / ETSI TS 103 301), IVIM (ISO 19321), CPM
//! (TS 103 324) and VAM (TS 103 300-3). UPER, read field by field from the ASN.1; only the leading, fixed-layout part of each
//! message is decoded. A signed message carries its payload in the clear; an encrypted one does not match and shows its
//! header only. Signatures are never checked. Receive only.

use super::ofdm80211::OfdmRx;
use super::{Dec, Facts, Motion, Sink};
use rusty_air_sdr_core::Complex32;

mod its_frame;
mod spat;

pub use its_frame::*;
pub use spat::*;

struct Uper<'a> {
    p: &'a [u8],
    pos: usize,
    bad: bool,
}

/// A C-ITS message beyond CAM.
#[derive(Clone, Debug, Default)]
pub struct ItsMsg {
    pub kind: &'static str,
    pub text: String,
    pub station: u32,
    pub pos: bool,
    pub has_pos: bool,
    pub header_only: bool,
    pub lat: f64,
    pub lon: f64,
}

/// A J2735 BSM core.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Bsm {
    pub msg_cnt: u32,
    pub id: u32,
    pub lat: i32,
    pub lon: i32,
    pub elev: i32,
    pub speed: u32,
    pub heading: u32,
}

/// An ETSI CAM.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Cam {
    pub station: u32,
    pub protocol: u32,
    pub station_type: i32,
    pub lat: i32,
    pub lon: i32,
}

/// What a frame carried.
#[derive(Clone, Debug, Default)]
pub struct ItsFrame {
    pub kind: String,
    pub id: String,
    pub text: String,
    pub pos: Option<(f64, f64)>,
    pub motion: Motion,
}

/// The 802.11p receiver at 10 Msps.
pub struct Its {
    rx: OfdmRx,
    frames: u64,
    msgs: u64,
}

// ---------------------------------------------------------------- test signal

/// The published J2735 BSM example (Kitt project).
pub const BSM_EXAMPLE: &str =
    "0014251200000A252F24E6D03FEF9CCC88740D5F7FFFFFFFF098D5F0FDFA1FA1007FFF00004B1090";

pub use crate::util::unhex;
