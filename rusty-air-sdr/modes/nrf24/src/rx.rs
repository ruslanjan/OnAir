// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! nRF24L01(+) Enhanced ShockBurst sniffer (port of core/src/nrf24/nrf24_rx.cpp). The channel is received by three
//! demodulators at once, one per data rate (250 kbit/s, 1 and 2 Mbit/s): each is a short box filter, an FM
//! discriminator and, when a burst found from the signal power has ended, a slicer with a clock loop over the stored
//! samples of the burst (pre-roll included, so the preamble is complete). The bits go to the sniffer
//! (`proto::sniff`): candidate address lengths and positions, a frame is accepted when its CRC is right. CRC-8 frames
//! wait for a third sight of the same frame (or an address already known).

use crate::proto::{self, Candidate};
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use std::collections::{HashMap, VecDeque};
use std::f64::consts::PI;

mod demod;
mod tables;

pub const ID: ModeId = ModeId("nrf24");
/// Input rate: the channel at 0 Hz (2 Mbit/s frames are about +-1.3 MHz wide).
pub const RATE: f64 = 8.0e6;

/// `box_sym`: the length of the average over the discriminator output before the slicer, in symbols (measured in the
/// C++: 0.5 for 250 kbit/s, 1 for the faster rates).
struct RateDef {
    kbps: u32,
    bps: f64,
    dev_hz: f64,
    cutoff_hz: f64,
    box_sym: f64,
}
const RATES: [RateDef; 3] = [
    RateDef {
        kbps: 250,
        bps: 250e3,
        dev_hz: 160e3,
        cutoff_hz: 450e3,
        box_sym: 0.5,
    },
    RateDef {
        kbps: 1000,
        bps: 1e6,
        dev_hz: 160e3,
        cutoff_hz: 900e3,
        box_sym: 1.0,
    },
    RateDef {
        kbps: 2000,
        bps: 2e6,
        dev_hz: 320e3,
        cutoff_hz: 1500e3,
        box_sym: 1.0,
    },
];
/// Before the detection point: the detector is up to about a time constant late.
const PRE_ROLL_SEC: f64 = 70e-6;
const MAX_BURST_SEC: f64 = 5e-3;
/// The burst detector looks at the signal through the narrowest of the filters.
const DET_CUTOFF_HZ: f64 = 450e3;
const FRAMES_MAX: usize = 200;
const DEVICES_MAX: usize = 100;
/// A frame with the same content within this time is a repeat (a retransmission), counted, not a new decode.
const REPEAT_SEC: f64 = 2.0;

/// Two cascaded running sums of length L (a triangular low-pass), complex.
#[derive(Clone, Default)]
struct Box2 {
    b1: Vec<Complex32>,
    b2: Vec<Complex32>,
    s1r: f64,
    s1i: f64,
    s2r: f64,
    s2i: f64,
    p1: usize,
    p2: usize,
    inv: f64,
}

impl Box2 {
    fn new(l: usize) -> Self {
        let l = l.max(1);
        Box2 {
            b1: vec![Complex32::default(); l],
            b2: vec![Complex32::default(); l],
            inv: 1.0 / l as f64,
            ..Default::default()
        }
    }
    fn push(&mut self, x: Complex32) -> Complex32 {
        let n = self.b1.len();
        self.s1r += x.re as f64 - self.b1[self.p1].re as f64;
        self.s1i += x.im as f64 - self.b1[self.p1].im as f64;
        self.b1[self.p1] = x;
        self.p1 = (self.p1 + 1) % n;
        let m1 = Complex32::new((self.s1r * self.inv) as f32, (self.s1i * self.inv) as f32);
        self.s2r += m1.re as f64 - self.b2[self.p2].re as f64;
        self.s2i += m1.im as f64 - self.b2[self.p2].im as f64;
        self.b2[self.p2] = m1;
        self.p2 = (self.p2 + 1) % n;
        Complex32::new((self.s2r * self.inv) as f32, (self.s2i * self.inv) as f32)
    }
}

/// A burst detector: the signal through a filter, its power averaged over a few independent samples of the filtered
/// noise, against a noise floor that follows the quiet times. `update` returns power / floor.
struct Det {
    bx: Box2,
    pe: f32,
    nf: f32,
    a_pe: f32,
    a_down: f32,
    a_up: f32,
    init: bool,
    count: u64,
    warm: u64,
    tau: f64,
}

impl Det {
    fn new(fs: f64, cutoff_hz: f64) -> Self {
        let tau = 6.0 / cutoff_hz;
        Det {
            bx: Box2::new((0.32 * fs / cutoff_hz).round().max(1.0) as usize),
            pe: 0.0,
            nf: 0.0,
            a_pe: (1.0 - (-1.0 / (tau * fs)).exp()) as f32,
            a_down: (1.0 - (-1.0 / (20e-6 * fs)).exp()) as f32,
            a_up: (1.0 - (-1.0 / (50e-3 * fs)).exp()) as f32,
            init: false,
            count: 0,
            warm: (300e-6 * fs) as u64,
            tau,
        }
    }
    fn update(&mut self, m: Complex32, in_burst: bool) -> f32 {
        let y = self.bx.push(m);
        self.pe += (y.norm_sqr() - self.pe) * self.a_pe;
        if !self.init {
            self.nf = self.pe;
            self.count += 1;
            if self.count > self.warm {
                self.init = true;
            }
            return 0.0;
        }
        if !in_burst {
            let a = if self.pe < self.nf {
                self.a_down
            } else {
                self.a_up
            };
            self.nf += (self.pe - self.nf) * a;
        }
        self.pe / (self.nf + 1e-12)
    }
}

#[derive(Clone, Copy)]
struct Path {
    idx: usize,
    d: usize,
    r2: f64,
    sps: f64,
    box_len: usize,
}

/// One accepted frame (a row of the frames table).
#[derive(Clone, Debug)]
pub struct FrameEntry {
    pub time_sec: f64,
    pub rate_kbps: u32,
    pub address: String,
    pub addr_len: usize,
    pub payload_len: usize,
    pub pid: u8,
    pub no_ack: bool,
    pub crc_bits: u32,
    pub payload_hex: String,
    pub text: String,
    pub snr_db: f32,
    pub repeats: u32,
}

#[derive(Clone, Debug)]
pub struct Device {
    pub address: String,
    pub addr_len: usize,
    pub rate_kbps: u32,
    pub crc_bits: u32,
    pub count: u64,
    pub last_payload_len: usize,
    pub first_sec: f64,
    pub last_sec: f64,
}

pub struct Nrf24Receiver {
    fs: f64,
    path: [Path; 3],
    n_in: u64,
    det: Det,
    peak: f32,
    in_b: bool,
    b_samples: u64,
    last_above: u64,
    below: usize,
    hold: usize,
    tau: f64,
    snr: f32,
    ring: Vec<Complex32>,
    burst_raw: Vec<Complex32>,
    rpos: usize,
    rfill: usize,
    max_raw: usize,
    pre_raw: usize,
    d_buf: Vec<f32>,
    p_buf: Vec<f32>,
    sm_buf: Vec<f32>,
    sel_buf: Vec<f32>,
    ep_active: bool,
    ep_got: bool,
    ep_strong: bool,
    ep_weak: Vec<(Candidate, usize)>,
    burst_snr: f32,
    recent_keys: VecDeque<(String, u64)>,
    pow_acc: f64,
    pow_n: u64,
    level_db: f32,
    snr_ema: f32,
    frames: VecDeque<FrameEntry>,
    devices: VecDeque<Device>,
    ok: u64,
    bad: u64,
    n_bursts: u64,
    n16: u64,
    n8: u64,
    nr: [u64; 3],
    last_frame_sec: f64,
    last_burst_sec: f64,
    last_cfo: f64,
    known_addr: HashMap<String, u32>,
    pending: HashMap<String, u32>,
    /// content key -> time of its last sight (repeats within REPEAT_SEC are merged)
    seen: HashMap<String, f64>,
    new_decodes: Vec<Decode>,
    dirty: bool,
}

impl Default for Nrf24Receiver {
    fn default() -> Self {
        Self::new(RATE)
    }
}

impl Nrf24Receiver {
    pub fn new(fs: f64) -> Self {
        let fs = if fs.is_finite() && fs >= 4e6 {
            fs
        } else {
            RATE
        };
        let path = std::array::from_fn(|i| {
            let d = ((fs / (RATES[i].bps * 12.0)) as usize).max(1);
            let r2 = fs / d as f64;
            Path {
                idx: i,
                d,
                r2,
                sps: r2 / RATES[i].bps,
                box_len: (0.32 * fs / RATES[i].cutoff_hz).round().max(1.0) as usize,
            }
        });
        let det = Det::new(fs, DET_CUTOFF_HZ);
        let ring_len = (PRE_ROLL_SEC * fs).ceil() as usize + 16;
        let max_raw = (MAX_BURST_SEC * fs) as usize;
        Nrf24Receiver {
            fs,
            path,
            n_in: 0,
            tau: det.tau,
            det,
            peak: 0.0,
            in_b: false,
            b_samples: 0,
            last_above: 0,
            below: 0,
            hold: ((8e-6 * fs) as usize).max(1),
            snr: 0.0,
            ring: vec![Complex32::default(); ring_len],
            burst_raw: Vec::with_capacity(max_raw + ring_len),
            rpos: 0,
            rfill: 0,
            max_raw,
            pre_raw: 0,
            d_buf: Vec::new(),
            p_buf: Vec::new(),
            sm_buf: Vec::new(),
            sel_buf: Vec::new(),
            ep_active: false,
            ep_got: false,
            ep_strong: false,
            ep_weak: Vec::new(),
            burst_snr: 0.0,
            recent_keys: VecDeque::new(),
            pow_acc: 0.0,
            pow_n: 0,
            level_db: -200.0,
            snr_ema: 0.0,
            frames: VecDeque::new(),
            devices: VecDeque::new(),
            ok: 0,
            bad: 0,
            n_bursts: 0,
            n16: 0,
            n8: 0,
            nr: [0; 3],
            last_frame_sec: -1e9,
            last_burst_sec: -1e9,
            last_cfo: 0.0,
            known_addr: HashMap::new(),
            pending: HashMap::new(),
            seen: HashMap::new(),
            new_decodes: Vec::new(),
            dirty: false,
        }
    }

    fn now_sec(&self) -> f64 {
        self.n_in as f64 / self.fs
    }

    pub fn frames(&self) -> &VecDeque<FrameEntry> {
        &self.frames
    }
    pub fn devices(&self) -> &VecDeque<Device> {
        &self.devices
    }
    /// Bursts heard, and those no frame explained.
    pub fn bursts(&self) -> (u64, u64) {
        (self.n_bursts, self.bad)
    }
    /// The slicer's middle of the last CRC-16 frame: the carrier offset in Hz.
    pub fn cfo_hz(&self) -> f64 {
        self.last_cfo
    }

    /// Closes a burst that is still open (end of a recording, tests).
    pub fn flush(&mut self, out: &mut RxOutput) {
        if self.in_b {
            self.end_burst();
        }
        self.emit(out);
    }

    fn emit(&mut self, out: &mut RxOutput) {
        out.decodes.append(&mut self.new_decodes);
        if self.dirty {
            self.dirty = false;
            out.tables.extend(self.tables());
        }
    }
}

impl Receiver for Nrf24Receiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            let m =
                if x.re.is_finite() && x.im.is_finite() && x.re.abs() < 1e15 && x.im.abs() < 1e15 {
                    x
                } else {
                    Complex32::default()
                };
            self.sample(m);
            self.n_in += 1;
        }
        if self.pow_n as f64 >= 0.05 * self.fs {
            self.level_db = (10.0 * (self.pow_acc / self.pow_n as f64 + 1e-20).log10()) as f32;
            self.pow_acc = 0.0;
            self.pow_n = 0;
        }
        self.emit(out);
    }
    fn status(&self) -> RxStatus {
        let t = self.now_sec();
        let locked = t - self.last_frame_sec < 30.0;
        let text = if self.ok > 0 || self.n_bursts > 0 {
            format!(
                "{} frames (CRC-16 {}, CRC-8 {}; 250k {}, 1M {}, 2M {}), {} addresses, {} bursts ({} unexplained), carrier {:+.0} kHz",
                self.ok,
                self.n16,
                self.n8,
                self.nr[0],
                self.nr[1],
                self.nr[2],
                self.devices.len(),
                self.n_bursts,
                self.bad,
                self.last_cfo / 1e3
            )
        } else {
            "listening for Enhanced ShockBurst frames (250 kbit/s, 1 and 2 Mbit/s)".into()
        };
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: (t - self.last_burst_sec < 30.0).then_some(self.snr_ema),
            text,
            decodes: self.ok,
        }
    }
    fn reset(&mut self) {
        *self = Nrf24Receiver::new(self.fs);
    }
}
