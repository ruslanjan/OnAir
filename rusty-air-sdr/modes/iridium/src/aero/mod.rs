// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Inmarsat Aero: a band search finds the P-channel carriers (up to 12), each gets a front end (mixer + CIC decimator to about
//! 48 kHz) and demodulators for 600, 1200 and 10500 bit/s until one of them holds frame sync; the frames go to the SU layer for
//! logons, the system table and ACARS messages. Port of `core/src/aero` (aero_rx.cpp and the files it uses).
//!
//! The C++ runs the channel bookkeeping at whatever block the caller hands it; here the input is cut at the band-search and report
//! boundaries, so channels start, merge and drop at the same sample whatever the block size.

pub mod demod;
pub mod phy;
pub mod su;
pub mod synth;

#[cfg(test)]
mod tests;

use crate::acarspos::{decode_text, label_text, parse_text_position};
use crate::util::{FftF, clean, cut};
use demod::{Demod, FrameEvent, Front};
use rusty_air_sdr_core::{
    Complex32 as C, Decode, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::{BTreeMap, VecDeque};
use std::f64::consts::PI;
use su::{Acars, Logon, SuDecoder, block_bytes, parse_system_su, split_sus};

mod channel;
mod message;
mod regions;
mod search_evaluate;
mod tables;

pub const ID: ModeId = ModeId("inmarsat_aero");
pub const RATE: f64 = 1.2e6;
/// between the 600 / 1200 bit/s group (about 1545.1 MHz) and 10500 bit/s (about 1546.0 MHz)
pub const DEFAULT_HZ: f64 = 1545.57e6;
const RATES: [u32; 3] = [600, 1200, 10500];
const MAX_CHANNELS: usize = 12;
const MAX_MESSAGES: usize = 300;
const MAX_LOGONS: usize = 200;
const MAX_AIRCRAFT: usize = 200;
const SLICES: u32 = 16;
const FAST_PERIODS: i64 = 4;

/// A carrier the band search found: centre (input coordinates), width, peak over the floor.
#[derive(Clone, Copy, Debug)]
pub struct Region {
    pub freq: f64,
    pub width: f64,
    pub peak_db: f64,
}

struct Channel {
    id: u32,
    freq: f64,
    front: Front,
    dem: [Option<Demod>; 3],
    active: Option<usize>,
    last_seen: i64,
    last_sync: f64,
    last_good: f64,
    level_db: f32,
    ebn0: f32,
    frames: u64,
    uw_misses: u64,
    sus_ok: u64,
    sus_bad: u64,
    ber: f32,
    announced: bool,
    su_dec: SuDecoder,
}

struct MsgEntry {
    time: f64,
    offset_hz: f64,
    msg: Acars,
    bit_rate: u32,
    pos: Option<(f64, f64)>,
}

#[derive(Default, Clone)]
struct Aircraft {
    aes: u32,
    reg: String,
    flight: String,
    logged_on: Option<bool>,
    messages: u64,
    positions: u64,
    pos: Option<(f64, f64)>,
    alt_ft: Option<i32>,
    track: Option<f64>,
    last_label: String,
    last_heard: f64,
    bit_rate: u32,
}

struct SysEntry {
    kind: u8,
    sat_id: i32,
    lon: f64,
    ges: i32,
    bit_rate: u32,
    p_mhz: f64,
    spot: bool,
    count: u64,
}

/// The Aero machinery on one complex input: also used by the all-carriers mode.
pub struct AeroCore {
    id: ModeId,
    prefix: &'static str,
    rate: f64,
    samples: u64,
    /// where the radio's DC spike sits in the input (Hz), when the channel is tuned away from it
    pub dc_hz: Option<f64>,
    /// 0 = whole input; else the band search only looks within +-hz of 0
    pub search_limit_hz: f64,
    /// most channels at once
    pub max_channels: usize,
    /// carriers that another decoder holds (input coordinates): no Aero channel is started within 3 kHz of them
    pub exclude: Vec<f64>,
    // band search
    nfft: usize,
    fft: FftF,
    win: Vec<f32>,
    acc: Vec<f32>,
    acc_prev: Vec<f32>,
    fbuf: Vec<C>,
    fpos: usize,
    slices_done: u32,
    period_len: u64,
    period_pos: u64,
    slice_gap: u64,
    period: i64,
    pending: Vec<(f64, i64)>,
    /// the regions of the last search (for the all-carriers mode)
    pub regions: Vec<Region>,
    pub floor_db: f32,
    chans: Vec<Channel>,
    next_id: u32,
    tmp: Vec<C>,
    // tables
    types: BTreeMap<u8, u64>,
    logons: VecDeque<(f64, Logon, usize)>,
    messages: VecDeque<MsgEntry>,
    aircraft: Vec<Aircraft>,
    sys: Vec<SysEntry>,
    pub messages_total: u64,
    pub logons_total: u64,
    pub positions_total: u64,
    pub frames_total: u64,
    pub sus_ok: u64,
    pub sus_bad: u64,
    pub decodes: u64,
    /// the same message heard on two channels (or again within two minutes): counted, decoded once
    pub repeats: u64,
}

/// The Inmarsat Aero receiver.
pub struct AeroRx {
    core: AeroCore,
    next_report: u64,
    written: u64,
    level_db: f32,
    buf: Vec<C>,
}
