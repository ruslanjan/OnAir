// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The receiver of the five modes: the mode's channel plan (every LoRa setting of the region that falls inside the band gets a
//! channel filter and a demodulator), the packet layer on every frame with a good CRC, decodes, the node and message tables and
//! the status. Port of core/src/mesh/mesh_rx.cpp (one protocol per mode here; the C++ ran all of them in one receiver).

use crate::directory::DIRECTORY;
use crate::phy::{ChanBuf, Channelizer, Demod, Params, RxFrame};
use crate::presets::{self, CORE_PRESETS, CORE_REGIONS, Proto, Setting};
use crate::proto::{self, Keys, Packet};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::{HashMap, HashSet, VecDeque};

/// Input is processed in blocks of this size, so the result does not depend on how the input was cut.
const BLOCK: usize = 4096;
const NODE_CAP: usize = 300;
const MSG_CAP: usize = 100;

/// What one mode is: protocol, input rate, default frequency.
#[derive(Clone, Copy, Debug)]
pub struct ModeCfg {
    pub id: ModeId,
    pub proto: Proto,
    pub rate: f64,
    pub default_hz: f64,
}

struct Dec {
    dm: Demod,
    set: Setting,
}

struct Chan {
    ch: Channelizer,
    buf: ChanBuf,
    freq_hz: f64,
    base: i64,
    decs: Vec<Dec>,
}

#[derive(Clone, Debug, Default)]
struct NodeRow {
    id: String,
    name: String,
    short: String,
    hw: String,
    role: String,
    pos: Option<(f64, f64)>,
    battery: f64,
    voltage: f64,
    detail: String,
    snr: f64,
    packets: u64,
    hops: i32,
    last: f64,
}

struct MsgRow {
    time: f64,
    channel: String,
    from: String,
    to: String,
    text: String,
    hops: i32,
}

/// Does a channel of `bw` at `off` from the centre get a demodulator at this input rate?
pub fn channel_fits(rate: f64, off: f64, bw: f64) -> bool {
    off.abs() + 0.5 * bw + 25e3 < 0.45 * rate && rate >= 2.2 * bw
}

pub struct MeshReceiver {
    cfg: ModeCfg,
    tuned_hz: f64,
    region: String,
    preset: String,
    all_presets: bool,
    channels: String,
    directory: bool,
    keys: Keys,
    dirty: bool,
    chans: Vec<Chan>,
    plan_text: String,
    pend: Vec<Complex32>,
    n_proc: i64,
    frames: Vec<RxFrame>,
    nodes: Vec<NodeRow>,
    node_idx: HashMap<String, usize>,
    msgs: VecDeque<MsgRow>,
    msg_seen: HashSet<String>,
    nodes_changed: bool,
    msgs_changed: bool,
    n_frames: u64,
    n_crc_bad: u64,
    n_good: u64,
    last_good_t: f64,
    last_snr: Option<f32>,
    last_level: f32,
}

fn primary_region(p: Proto) -> &'static str {
    match p {
        Proto::Meshtastic => "EU_868",
        Proto::MeshCore => "Europe",
        Proto::Lorawan => "EU868",
        _ => "",
    }
}

const ALL: &str = "All";

mod chans;
mod tables;
