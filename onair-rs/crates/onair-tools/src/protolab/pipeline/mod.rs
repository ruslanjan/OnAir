// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Protocol Lab: the whole analysis. Several demodulators, both polarities
//! and every line coding are tried; the reading that explains the packets
//! best (a CRC that holds, a sync word that the packets share, a clean baud
//! rate) comes first.

use super::crc::{CrcHit, CrcOptions, search_crc};
use super::demod::{
    Burst, BurstParams, Demod, Soft, demodulate, estimate_baud, find_bursts, slice_bits,
};
use super::fields::{FieldReport, analyse_fields};
use super::frame::{
    Coding, SyncInfo, WHITENINGS, bits_to_bytes, decode_line, find_sync, has_flag, hdlc_frames,
    whiten,
};
use crate::util::{Cf, sanitise};
use serde::{Deserialize, Serialize};

mod analyse;

pub use analyse::{analyse, analyse_packets, best_confident};

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Candidate {
    pub demod: Demod,
    pub coding: Coding,
    pub invert: bool,
    pub lsb_first: bool,
    pub baud: f64,
    pub baud_quality: f64,
    pub levels: usize,
    pub sync: SyncInfo,
    /// Empty: none.
    pub whitening: String,
    /// Bytes from the sync word on.
    pub packets: Vec<Vec<u8>>,
    pub crc: Vec<CrcHit>,
    pub score: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AnalyseOptions {
    pub demod: Demod,
    /// 0: estimate.
    pub baud: f64,
    pub try_crc: bool,
    pub generic_crc: bool,
    pub bursts: BurstParams,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Report {
    pub packets_found: usize,
    pub bursts: Vec<Burst>,
    /// Best first.
    pub candidates: Vec<Candidate>,
    pub fields: FieldReport,
    pub note: String,
}

#[derive(Clone, Default)]
struct Stage {
    c: Candidate,
    /// Decoded bits per packet.
    bits: Vec<Vec<u8>>,
    /// Sync start per packet (bit index).
    ss: Vec<Option<usize>>,
    /// How many bits before the sync the first byte starts (a guess).
    delta0: usize,
    hdlc: bool,
    structural: f64,
}
