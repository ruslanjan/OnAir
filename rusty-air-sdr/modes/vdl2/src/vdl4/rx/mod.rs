// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! VDL Mode 4 receiver: every channel of a list at once (default: the six European VDL4 channels).
//!
//! Per channel (as the C++ receiver 4.1): mix to baseband, a linear-phase Gaussian channel filter (-3 dB at +-11 kHz) at 8 samples per
//! bit, a one-bit differential detector (the phase turned over one bit, from three neighbouring products), the carrier error taken out
//! as the angle of the summed products over the 24 training bits, a squelch on the in-channel power, the sync hunted at the tail of the
//! stream with up to 6 errors and the best fit within 5 bits, then the alignment refined to the sample over the ramp and the training
//! sequence before the bits are read. A burst heard on a neighbouring channel too counts once, on the channel where it is strongest.

use super::proto::*;
use crate::common::{Channelizer, channels_text, dist_nm, parse_channels, pos_plausible};
use rusty_air_sdr_core::{Complex32, Decode, Param, Receiver, Result, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_dsp::fir::{Window, lowpass_taps_with};
use std::collections::{HashMap, VecDeque};
use std::f64::consts::PI;

mod chan;
mod demod_sample;
mod vdl4_rx_receiver;

pub use chan::*;

pub const RATE: f64 = 614_400.0;
pub const DEFAULT_CENTER: f64 = 136.85e6;
/// Samples per bit of the demodulator.
const OSR: usize = 8;
/// The channel filter's rate (16 samples per bit).
const FS1: f64 = BIT_RATE * 16.0;
const FIR_HALF: usize = 12;
const FIR_LEN: usize = 2 * FIR_HALF + 1;
const CHAN_F3: f64 = 11_000.0;
/// Line bits kept after the sync.
const BURST_BITS: usize = 480;
const SYNC_SAMPLES: usize = OSR * SYNC_BITS;
const SYNC_ERR: usize = 6;
const LINE_MAX: usize = 4 * OSR * (BURST_BITS + 64);
const MAX_AIRCRAFT: usize = 500;

struct Chan {
    freq: f64,
    in_band: bool,
    chz: Channelizer,
    buf: Vec<Complex32>,
    hist: [Complex32; 2 * FIR_LEN],
    hpos: usize,
    dec: usize,
    /// Samples at 8 per bit so far.
    n_out: u64,
    line: Vec<f32>,
    /// `line[0]` is sample `line_base` of the stream.
    line_base: u64,
    ch_pwr: f32,
    floor: f32,
    floor_n: u32,
    d8: [Complex32; OSR],
    d8pos: usize,
    z1: Complex32,
    z2: Complex32,
    zr: [Complex32; SYNC_SAMPLES],
    zr_pos: usize,
    z_sum: Complex32,
    z_recalc: u32,
    /// Bursts found and waiting for their data: (line index where the data is in, line index of the sync's end, power at the sync).
    pending: VecDeque<(usize, usize, f32)>,
    cool: usize,
    lock_left: usize,
    best_err: usize,
    best_n: usize,
    lock_pwr: f32,
    bursts: u64,
    good: u64,
    bad: u64,
    level_db: f32,
    last_heard: f64,
}

/// A good frame as found on a channel.
struct Frame {
    t: f64,
    ch: usize,
    snr: f32,
    level: f32,
    cfo: f64,
    bytes: Vec<u8>,
}

#[derive(Clone, Debug, Default)]
struct Aircraft {
    addr: u32,
    src_type: u32,
    freq: f64,
    msgs: u32,
    last: f64,
    level: f32,
    pos: Option<(f64, f64, f64)>,
    alt_ft: Option<i32>,
    /// The last even and odd CPR reports: (lat, lon, time).
    cpr: [Option<(u32, u32, f64)>; 2],
    rejects: u32,
}

pub struct Vdl4Rx {
    center: f64,
    offset: f64,
    want: Vec<f64>,
    ch: Vec<Chan>,
    taps: [f32; FIR_LEN],
    rebuild: bool,
    samples: u64,
    held: Vec<Frame>,
    aircraft: HashMap<u32, Aircraft>,
    reference: Option<(f64, f64)>,
    expiry: f64,
    next_table: u64,
    decodes: u64,
    last_good: f64,
    last_snr: f32,
}
