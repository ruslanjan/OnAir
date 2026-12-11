// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Wi-SUN FAN monitor. Port of core/src/wisun/wisun_rx.cpp.
//!
//! A polyphase filter bank cuts the input into bins of about 300 kHz (each at twice the bin rate). A burst detector per bin
//! (smoothed power against a slow floor) collects each burst with some look-back; at its end the burst is demodulated on every
//! band-plan channel of that bin, at every FSK mode the channel carries (fastest first): mixed to the channel, low-pass filtered,
//! FM-discriminated, the 0101 preamble and the start-of-frame delimiter searched at eight sample phases, then the PHR and the
//! PSDU sliced with a decision-directed level and timing. PN9 de-whitening, the FCS (a 4-octet FCS with up to 14 weak bits
//! flipped by syndrome search) and the MAC / Wi-SUN IE parser (rust/rusty_air_sdr_wisun). One decode per frame; tables of frames, PANs,
//! nodes and links. Everything runs in input order (no worker thread), so any block split gives the same decodes.

use super::proto::*;
use crate::ieee154::mac::vendor_of_ext;
use crate::util::hex;
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use rusty_air_sdr_wisun::{mac, phy};
use rustfft::{Fft, FftPlanner};
use std::collections::HashMap;
use std::f64::consts::PI;
use std::sync::Arc;

mod demod;
mod frames;
mod tables;

type C32 = Complex32;
type C64 = rustfft::num_complex::Complex<f64>;

const TAPS_PER_BRANCH: usize = 16;
const LOOK: usize = 96;
const HANG: i32 = 160;
const MAX_BURST_SEC: f64 = 0.35;
const FLOOR_MIN: f32 = 1e-9;
const PHASES: usize = 8;
const SEARCH_BITS: usize = 512;
const MAX_BIT_RATE: u32 = 150_000;
const CHASE: usize = 14;
const LOG_MAX: usize = 300;
const PAN_MAX: usize = 64;
const NODE_MAX: usize = 500;
const LINK_MAX: usize = 500;
/// The lowest input rate (a few channels at a time).
pub const MIN_RATE: f64 = 2e6;

/// A windowed-sinc low-pass (Blackman), unity gain at 0 Hz; fc in cycles per sample.
fn lowpass(n: usize, fc: f64) -> Vec<f32> {
    let mut h = vec![0f32; n];
    let mut sum = 0.0;
    for (i, v) in h.iter_mut().enumerate() {
        let m = i as f64 - (n - 1) as f64 / 2.0;
        let s = if m == 0.0 {
            2.0 * fc
        } else {
            (2.0 * PI * fc * m).sin() / (PI * m)
        };
        let a = 2.0 * PI * i as f64 / (n - 1) as f64;
        let w = 0.42 - 0.5 * a.cos() + 0.08 * (2.0 * a).cos();
        *v = (s * w) as f32;
        sum += s * w;
    }
    if sum.abs() > 1e-12 {
        h.iter_mut().for_each(|v| *v = (*v as f64 / sum) as f32);
    }
    h
}

#[derive(Default)]
struct Bin {
    used: bool,
    active: bool,
    quiet: i32,
    start: i64,
    zero_up_to: i64,
    buf: Vec<C32>,
    chans: Vec<usize>,
}

struct Chan {
    mhz: f64,
    off_hz: f64,
    rates: Vec<PhyRate>,
}

struct RateDef {
    br: u32,
    h: f64,
    decim: usize,
    lp: Vec<f32>,
}

struct Demod {
    ri: usize,
    mixed: Vec<C32>,
    f: Vec<f32>,
    z_prev: C32,
    have_prev: bool,
    lo: C64,
    step: C64,
}

struct Job {
    buf: Vec<C32>,
    start: i64,
    chans: Vec<usize>,
}

struct LogRow {
    sec: f64,
    mhz: f64,
    channel: i32,
    br: u32,
    kind: String,
    src: String,
    dst: String,
    pan: Option<u16>,
    len: usize,
    rssi: f32,
    snr: f32,
    ies: String,
    info: String,
}

#[derive(Default)]
struct PanRow {
    pan: u16,
    net_name: String,
    packets: u64,
    rssi: f32,
    last: f64,
    pan_size: i32,
    pan_version: i32,
    border_router: String,
    unicast: String,
    broadcast: String,
    phy_modes: String,
}

#[derive(Default)]
struct NodeRow {
    eui: u64,
    role: String,
    pan: Option<u16>,
    packets: u64,
    encrypted: u64,
    frame_counter: u32,
    rssi: f32,
    snr: f32,
    last: f64,
    last_mhz: f64,
    info: String,
    authenticator: String,
    eap: String,
    unicast: String,
    routing_cost: i32,
}

#[derive(Default)]
struct LinkRow {
    src: u64,
    dst: u64,
    frames: u64,
    acks: u64,
    rsl: Option<i32>,
    rssi: f32,
    last: f64,
}

pub struct WisunReceiver {
    id: ModeId,
    rate: f64,
    centre: f64,
    region_set: String,
    region: String,
    band_name: String,
    running: bool,
    m: usize,
    dd: usize,
    n_taps: usize,
    out_rate: f64,
    proto: Vec<f32>,
    fft: Option<Arc<dyn Fft<f32>>>,
    scratch: Vec<C32>,
    fb: Vec<C32>,
    xr: Vec<f32>,
    xi: Vec<f32>,
    x_pos: usize,
    frame: i64,
    bins: Vec<Bin>,
    h_pavg: Vec<f32>,
    h_floor: Vec<f32>,
    ring: Vec<C32>,
    h_act: Vec<bool>,
    chans: Vec<Chan>,
    all_mhz: Vec<f64>,
    rate_defs: Vec<RateDef>,
    recent: Vec<(f64, u32)>,
    // results
    n_in: i64,
    level: f32,
    snr_avg: f64,
    ok: u64,
    /// The lock: frames with a good CRC, held for seconds of input.
    lock_hold: rusty_air_sdr_core::lock::LockHold,
    bad: u64,
    fec: u64,
    corrected: u64,
    mode_switches: u64,
    bursts: u64,
    encrypted: u64,
    log: Vec<LogRow>,
    pans: Vec<PanRow>,
    nodes: Vec<NodeRow>,
    node_idx: HashMap<u64, usize>,
    links: Vec<LinkRow>,
    pending: Vec<Decode>,
}

impl WisunReceiver {
    pub fn new(id: ModeId, rate: f64, centre_hz: f64) -> Self {
        let mut r = WisunReceiver {
            id,
            rate,
            centre: centre_hz,
            region_set: String::new(),
            region: String::new(),
            band_name: String::new(),
            running: false,
            m: 0,
            dd: 0,
            n_taps: 0,
            out_rate: 0.0,
            proto: Vec::new(),
            fft: None,
            scratch: Vec::new(),
            fb: Vec::new(),
            xr: Vec::new(),
            xi: Vec::new(),
            x_pos: 0,
            frame: 0,
            bins: Vec::new(),
            h_pavg: Vec::new(),
            h_floor: Vec::new(),
            ring: Vec::new(),
            h_act: Vec::new(),
            chans: Vec::new(),
            all_mhz: Vec::new(),
            rate_defs: Vec::new(),
            recent: Vec::new(),
            n_in: 0,
            level: -200.0,
            snr_avg: 0.0,
            ok: 0,
            lock_hold: rusty_air_sdr_core::lock::LockHold::new(10.0),
            bad: 0,
            fec: 0,
            corrected: 0,
            mode_switches: 0,
            bursts: 0,
            encrypted: 0,
            log: Vec::new(),
            pans: Vec::new(),
            nodes: Vec::new(),
            node_idx: HashMap::new(),
            links: Vec::new(),
            pending: Vec::new(),
        };
        r.setup();
        r
    }

    /// The channels the receiver covers (MHz).
    pub fn channels_mhz(&self) -> Vec<f64> {
        self.chans.iter().map(|c| c.mhz).collect()
    }

    fn setup(&mut self) {
        self.bins.clear();
        self.chans.clear();
        self.xr.clear();
        self.xi.clear();
        self.x_pos = 0;
        self.frame = 0;
        self.recent.clear();
        self.n_in = 0;
        self.running = self.rate >= MIN_RATE - 1.0 && self.rate.is_finite();
        if !self.running {
            return;
        }
        let mut m = 4usize;
        while self.rate / (m as f64 * 2.0) >= 250e3 && m < 1024 {
            m *= 2;
        }
        self.m = m;
        self.dd = m / 2;
        self.n_taps = TAPS_PER_BRANCH * m;
        let bin_hz = self.rate / m as f64;
        self.out_rate = 2.0 * bin_hz;
        self.proto = lowpass(self.n_taps, 1.0 / m as f64);
        let fft = FftPlanner::new().plan_fft_forward(m);
        self.scratch = vec![C32::new(0.0, 0.0); fft.get_inplace_scratch_len()];
        self.fft = Some(fft);
        self.fb = vec![C32::new(0.0, 0.0); m];
        let c = self.centre;
        let bp = band_plan(&self.region_set).unwrap_or_else(|| band_plan_for(c / 1e6));
        self.region = bp.id.to_string();
        self.band_name = bp.name.to_string();
        let plans = plans_of(&self.region);
        let mut all = Vec::new();
        for p in &plans {
            for k in 0..p.channels {
                if channel_usable(p, k) {
                    all.push(channel_mhz(p, k));
                }
            }
        }
        all.sort_by(f64::total_cmp);
        all.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
        self.all_mhz = all;
        self.bins = (0..m)
            .map(|_| Bin {
                zero_up_to: -1,
                ..Bin::default()
            })
            .collect();
        self.h_pavg = vec![0.0; m];
        self.h_floor = vec![0.0; m];
        self.ring = vec![C32::new(0.0, 0.0); LOOK * m];
        self.h_act = vec![false; m];
        for k in 0..m {
            let f = (if k < m / 2 {
                k as f64
            } else {
                k as f64 - m as f64
            }) * bin_hz;
            self.bins[k].used = f.abs() <= 0.5 * self.rate - bin_hz * 0.75;
        }
        let edge = 0.45 * self.rate;
        for &mhz in &self.all_mhz {
            let off = mhz * 1e6 - c;
            if c <= 0.0 || off.abs() > edge {
                continue;
            }
            let kr = (off / bin_hz).round() as i64;
            let k = kr.rem_euclid(m as i64) as usize;
            if !self.bins[k].used {
                continue;
            }
            let mut rates: Vec<PhyRate> = Vec::new();
            for p in &plans {
                let n = channel_of(p, mhz);
                if n < 0 || (channel_mhz(p, n) - mhz).abs() > 1e-6 {
                    continue;
                }
                for r in p.rates {
                    if r.bit_rate == 0 || r.bit_rate > MAX_BIT_RATE || rates.contains(&r) {
                        continue;
                    }
                    rates.push(r);
                }
            }
            rates.sort_by_key(|r| std::cmp::Reverse(r.bit_rate));
            if rates.is_empty() {
                continue;
            }
            self.bins[k].chans.push(self.chans.len());
            self.chans.push(Chan {
                mhz,
                off_hz: off - kr as f64 * bin_hz,
                rates,
            });
        }
        // one chain for each FSK mode the channels carry
        self.rate_defs.clear();
        for ch in &self.chans {
            for pr in &ch.rates {
                if self
                    .rate_defs
                    .iter()
                    .any(|x| x.br == pr.bit_rate && x.h == pr.mod_index)
                {
                    continue;
                }
                let br = pr.bit_rate as f64;
                let decim = ((self.out_rate / (br * 5.0)).floor() as usize).max(1);
                let cut = pr.mod_index * br / 2.0 + 0.35 * br;
                let n = ((5.5 * self.out_rate / (0.6 * cut)) as usize).max(31) | 1;
                self.rate_defs.push(RateDef {
                    br: pr.bit_rate,
                    h: pr.mod_index,
                    decim,
                    lp: lowpass(n, cut / self.out_rate),
                });
            }
        }
    }
}
