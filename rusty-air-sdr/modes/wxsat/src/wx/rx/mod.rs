// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Receiver of the wxsat links (port of core/src/wxsat/wxsat_rx.cpp): one receiver, one profile per mode.
//! PM with a residual carrier and Manchester chips (NOAA HRPT, DSB, Meteor HRPT), BPSK (NOAA GAC,
//! RDAS with NRZ-M), QPSK with the CCSDS convolutional code and Reed-Solomon interleave 5 (AWS, MSG raw).

use super::proto::*;
use super::{Profile, ProfileInfo};
use crate::apt::parse_bool;
use crate::ccsds::{self, Deframer, Packet, PacketDemux, Viterbi, xform};
use crate::demod::Demod;
use crate::util::{Picture, sat8};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ImageOut, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};

mod msg_packet;
mod with_rate;

const PUB_SEC: f64 = 1.0;

pub struct WxReceiver {
    p: Profile,
    info: &'static ProfileInfo,
    rate: f64,
    dem: Demod,
    // Manchester
    prev_chip: f32,
    chip_n: u64,
    def: [Deframer; 2],
    def_use: Option<usize>,
    nrz_prev: u8,
    // QPSK + Viterbi
    pairs: Vec<i8>,
    pairs_since: usize,
    search_lock: bool,
    xt: usize,
    vit: Viterbi,
    def_ccsds: Deframer,
    msu: Deframer,
    vis_def: [Deframer; 3],
    ir_def: Deframer,
    demux: Vec<PacketDemux>,
    mwr: MwrDecoder,
    mwr_lo: [f32; MWR_CHANNELS],
    mwr_hi: [f32; MWR_CHANNELS],
    mwr_init: bool,
    hirs: HirsDecoder,
    // pictures
    pics: Vec<Picture>,
    views: [String; 2],
    line_count: usize,
    last_ms: Option<u32>,
    last_idx: usize,
    msg_last: Option<usize>,
    discs: u64,
    // counters
    frames_ok: u64,
    frames_bad: u64,
    rs_corrected: u64,
    packets: u64,
    scid: Option<u32>,
    sat: &'static str,
    n_in: u64,
    next_pub: u64,
    last_good: u64,
    last_acq: u64,
    pending: Vec<Decode>,
    final_images: Vec<ImageOut>,
}
