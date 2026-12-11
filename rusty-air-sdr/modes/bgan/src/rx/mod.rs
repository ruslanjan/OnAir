// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The BGAN receiver: finds every carrier of a wide capture, gives each a channel and a demodulator at
//! the symbol rate its width suggests, and tells a GMR-2 class (IsatPhone type) carrier by its spectrum
//! lines. Output: the carrier table, the primary bearers announced, the signalling of each carrier and
//! one decode per broadcast PDU (repeats are held back).

use crate::demod::BearerDemod;
use crate::detect::{CarrierDetector, DetectorConfig};
use crate::phy::{BEARERS, subtype_name};
use crate::sig::{
    CarrierSig, describe_beam_type, describe_satellite, fbearer_type_name, return_bearer_type_name,
};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use rusty_air_sdr_dsp::{Mixer, Resampler};
use rustfft::FftPlanner;
use std::collections::{BTreeMap, HashMap};

mod channelize;
mod publish;

use publish::*;

/// One row of the carrier table.
#[derive(Clone, Debug, Default)]
pub struct CarrierRow {
    pub id: i32,
    /// Absolute, 0 when the radio frequency is not known.
    pub freq_hz: f64,
    pub offset_hz: f64,
    pub width_hz: f64,
    pub snr_db: f32,
    /// 0 not identified, 1 BGAN forward bearer, 2 GMR-2 class carrier.
    pub kind: i32,
    /// 0 searching, 1 frame sync, 2 signalling decoded.
    pub state: i32,
    pub bearer: String,
    pub subtype: String,
    pub cfo_hz: f64,
    pub cn0_dbhz: f64,
    pub frames: u64,
    pub blocks_ok: u64,
    pub blocks_bad: u64,
    pub load: f32,
    pub structure_only: bool,
    pub spot_beam: i32,
    pub beam_type: i32,
    pub plmn: String,
    pub satellite: String,
    pub sig: Option<CarrierSig>,
}

struct Chan {
    id: i32,
    offset_hz: f64,
    width_hz: f64,
    snr_db: f32,
    rates: Vec<i32>,
    rate_idx: usize,
    rate_since: f64,
    last_carrier: f64,
    mixer: Mixer,
    resampler: Resampler,
    out_rate: f64,
    demod: Option<BearerDemod>,
    tail: Vec<Complex32>,
    gmr_check_age: u32,
    gmr_votes: u32,
    gmr: bool,
    work: Vec<Complex32>,
    out: Vec<Complex32>,
}

/// The Inmarsat BGAN receiver.
pub struct BganReceiver {
    rate: f64,
    center_hz: f64,
    max_carriers: usize,
    every_pdu: bool,
    decode_all: bool,
    det: CarrierDetector,
    chans: Vec<Chan>,
    archive: Vec<CarrierRow>,
    beams: BTreeMap<i32, (f64, String)>,
    recent: HashMap<(i32, String), f64>,
    next_publish: f64,
    decodes: u64,
    status_text: String,
    locked: bool,
    best_snr: Option<f32>,
}
