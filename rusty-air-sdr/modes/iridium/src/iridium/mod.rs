// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Iridium: burst detection over the L-band channel set, DQPSK demodulation, frames (ring alert, broadcast, sync, paging,
//! messaging, data, voice), pager messages, short burst data with ACARS and SafetyCast. Port of `core/src/iridium`.
//!
//! The C++ runs the demodulator on a worker thread fed from a ring of samples; here everything runs in `process`, in sample
//! order, so the decodes never depend on timing or on the block size.

pub mod frame;
pub mod phy;
pub mod sbd;
pub mod synth;

#[cfg(test)]
mod tests;

use crate::acarspos::{decode_text, label_text, parse_text_position};
use crate::util::{clean, cut, utc_text};
use frame::{BurstBits, Frame, FrameType, MsgAssembler, decode_burst};
use rusty_air_sdr_core::{
    Complex32 as C, Decode, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use phy::{
    BurstDemod, BurstDetector, DetectedBurst, MAX_SYMBOLS_NORMAL, MAX_SYMBOLS_SIMPLEX,
    SIMPLEX_MIN_HZ,
};
use sbd::{IdaAssembler, IdaPacket, acars_reg, parse_sbd, safetycast_from_sbd};
use std::collections::{BTreeMap, VecDeque};

mod frame_ok;
mod report;

pub const ID: ModeId = ModeId("iridium");
/// Input rate: an RTL-SDR's 2.4 MS/s on 1626.25 MHz covers the simplex channels (ring alerts, pager) and the duplex
/// channels from 1625.2 MHz. The receiver works at any rate (the C++ default is 10 MS/s for the whole band).
pub const RATE: f64 = 2.4e6;
pub const DEFAULT_HZ: f64 = 1626.25e6;

const MAX_LIST: usize = 100;
const QUEUE_CAP: usize = 256;

#[derive(Clone, Default)]
struct SatInfo {
    frames: u64,
    beams: Vec<i32>,
    pos: Option<(f64, f64, f64)>,
    last_heard: f64,
    last_decode: f64,
    last_time_decode: f64,
    ira: u64,
    ibc: u64,
}

#[derive(Clone)]
struct AcarsMsg {
    time: f64,
    downlink: bool,
    reg: String,
    label: String,
    block_id: char,
    flight: String,
    text: String,
    more: bool,
    updated: f64,
    keys: Vec<String>,
    repeats: u32,
    crc: i32,
    freq_hz: f64,
    emitted: bool,
}

#[derive(Clone, Default)]
struct Aircraft {
    reg: String,
    icao: u32,
    flight: String,
    messages: u32,
    last_label: String,
    last_heard: f64,
    pos: Option<(f64, f64)>,
    alt_ft: Option<i32>,
}

#[derive(Clone)]
struct Recent {
    t: f64,
    f: f64,
    level: f32,
}

/// The Iridium receiver.
pub struct IridiumRx {
    rate: f64,
    center_hz: f64,
    thr_db: f64,
    soft: bool,
    det: BurstDetector,
    demod: BurstDemod,
    ring: Vec<C>,
    mask: u64,
    written: u64,
    found: Vec<DetectedBurst>,
    waiting: VecDeque<DetectedBurst>,
    recent: VecDeque<Recent>,
    pager: MsgAssembler,
    ida: IdaAssembler,
    // statistics
    bursts: u64,
    demodulated: u64,
    uw_ok: u64,
    frames_ok: u64,
    frames_bad: u64,
    dropped: u64,
    duplicates: u64,
    type_count: BTreeMap<String, u64>,
    snr_sum: f64,
    snr_n: u64,
    snr_db: Option<f32>,
    level_db: f32,
    last_ok: f64,
    decodes: u64,
    next_report: u64,
    // tables
    sats: BTreeMap<i32, SatInfo>,
    ring_alerts: VecDeque<Vec<String>>,
    pager_msgs: VecDeque<Vec<String>>,
    acars: Vec<AcarsMsg>,
    acars_repeats: u64,
    aircraft: Vec<Aircraft>,
    safetycast: Vec<(sbd::SafetyCast, u32, f64)>,
    packets: u64,
    iridium_utc: Option<(f64, f64)>,
}
