// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! BGAN forward-bearer signalling (ETSI TS 102 744-3-1): the broadcast Bearer Control PDUs of a FEC block,
//! to plain language.
//!
//! Only broadcast system information is read. PDUs addressed to one terminal (common-signalling addresses
//! carrying IMSI / TMSI / IMEI, connection PDUs) are counted and never parsed or stored; no user data and no
//! subscriber identity leaves this file. The generator side (`build_block`) makes synthetic blocks for the
//! test signal only.

use std::collections::BTreeMap;
use std::fmt::Write;

mod parse_avp_list;
mod parse_block;

pub use parse_avp_list::*;
pub use parse_block::*;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct SatLoc {
    pub id: i32,
    pub lon_deg: f64,
    pub primary_mhz: f64,
    pub alternate_mhz: f64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct PrimaryBearer {
    pub spot: i32,
    pub mhz: f64,
    pub fb_type: i32,
    pub fbearer: i32,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Plmn {
    pub mcc: i32,
    pub mnc: i32,
    pub mnc_digits: usize,
}

/// What one carrier has said so far.
#[derive(Clone, Debug, PartialEq)]
pub struct CarrierSig {
    pub have_bb: bool,
    pub rnc: i32,
    pub net_ver: i32,
    pub frame_no: i32,
    pub fbearer: i32,
    pub bct_id: i32,
    pub spot_beam: i32,
    /// BeamInfo: 0 global, 1 regional, 2 narrow; -1 not heard.
    pub beam_type: i32,
    pub beam_spot: i32,
    /// The first entry is the satellite this bearer comes from.
    pub sats: Vec<SatLoc>,
    /// By spot-beam id.
    pub primaries: BTreeMap<i32, PrimaryBearer>,
    pub plmns: Vec<Plmn>,
    /// GPS time of frame number 0: year, month, day, hour, minute, second, ms.
    pub utc: Option<[i32; 7]>,
    /// Satellite state vector in units of 488 m.
    pub state: Option<[i32; 3]>,
    pub return_mhz: f64,
    pub return_bearer: i32,
    pub sched_reserved_sum: u32,
    pub sched_slots_sum: u32,
    pub schedules: u32,
    pub connections_listed: u32,
    pub spot_map_total: i32,
    pub spot_map_version: i32,
    pub bearer_table_entries: i32,
    pub gps_eph_prn: i32,
    /// The catalogue of the system information broadcast here.
    pub sys_info_index: String,
    pub broadcast_pdus: u64,
    pub connection_pdus: u64,
    pub addressed_pdus: u64,
    pub bad_pdus: u64,
    /// Per FEC block, subtype of the next frame (X4/16); -1 = as the unique word says.
    pub next_code_rate: [i32; 16],
    /// 1 = this block is 16-QAM in the next frame.
    pub next_code_mod16: [bool; 16],
    pub have_next_code: bool,
}

const PLAN_RESERVED_SHORT: [u32; 16] = [0, 8, 8, 7, 6, 5, 4, 8, 7, 6, 5, 4, 3, 2, 1, 0];
const PLAN_RESERVED_COUNT: [u32; 16] = [0, 2, 5, 4, 3, 2, 1, 8, 7, 6, 5, 4, 3, 2, 1, 0];

/// Kind of a block from [`parse_block`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BlockKind {
    /// No good PDU (decoder failure, or not this subtype).
    Bad,
    /// At least one valid CRC.
    Good,
    /// All zero.
    Empty,
}

// ---- test signal ----

/// What the test signal broadcasts.
#[derive(Clone, Debug)]
pub struct TxSig {
    pub rnc: i32,
    pub net_ver: i32,
    pub bct_id: i32,
    pub spot_beam: i32,
    pub fbearer: i32,
    pub beam_type: i32,
    pub sat_id: i32,
    pub lon_deg: f64,
    pub mcc: i32,
    pub mnc: i32,
    pub primary_mhz: f64,
    pub empty_later_blocks: bool,
}
