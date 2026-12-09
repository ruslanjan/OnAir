// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! nRF24L01(+) Enhanced ShockBurst sniffer (port of core/src/nrf24/nrf24_rx.cpp). The channel is received by three
//! demodulators at once, one per data rate (250 kbit/s, 1 and 2 Mbit/s): each is a short box filter, an FM
//! discriminator and, when a burst found from the signal power has ended, a slicer with a clock loop over the stored
//! samples of the burst (pre-roll included, so the preamble is complete). The bits go to the sniffer
//! (`proto::sniff`): candidate address lengths and positions, a frame is accepted when its CRC is right. CRC-8 frames
//! wait for a third sight of the same frame (or an address already known).

use crate::proto::{self, Candidate};
use onair_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use std::collections::{HashMap, VecDeque};
use std::f64::consts::PI;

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

    /// One path's discriminator output for the stored burst (filter, decimate, FM discriminator) and the power.
    fn demod(&mut self, p: Path) {
        let mut bx = Box2::new(p.box_len);
        let mut prev = Complex32::new(1.0, 0.0);
        self.d_buf.clear();
        self.p_buf.clear();
        let k = (p.r2 / (2.0 * PI)) as f32;
        let mut dc = 0;
        for &x in &self.burst_raw {
            let y = bx.push(x);
            dc += 1;
            if dc < p.d {
                continue;
            }
            dc = 0;
            let z = y * prev.conj();
            prev = y;
            self.d_buf.push(z.im.atan2(z.re) * k);
            self.p_buf.push(y.norm_sqr());
        }
    }

    /// The bits of one path's burst: levels from the burst itself, then a clock loop on the transitions. `pre` is
    /// where the detector fired, `active_end` where the signal ended. Returns the slicer's middle (Hz) on success.
    fn slice(
        &mut self,
        p: Path,
        pre: usize,
        active_end: usize,
        invert: bool,
        bits: &mut Vec<u8>,
    ) -> Option<f64> {
        let d = &self.d_buf;
        let pw = &self.p_buf;
        let n = d.len();
        if n < 32 {
            return None;
        }
        let b = ((p.sps * RATES[p.idx].box_sym).round() as usize).max(1);
        let sm = &mut self.sm_buf;
        sm.resize(n, 0.0);
        let mut acc = 0f64;
        for i in 0..n {
            acc += d[i] as f64;
            if i >= b {
                acc -= d[i - b] as f64;
            }
            sm[i] = (acc / (i + 1).min(b) as f64) as f32;
        }
        let pre = pre.min(n);
        let a0 = n.min(pre + b);
        let a1 = (a0 + 1).max(n.min(active_end));
        if a1 <= a0 + 16 || a1 > n {
            return None;
        }
        // the burst's own power, from its middle half
        let (m0, m1) = (a0 + (a1 - a0) / 4, a1 - (a1 - a0) / 4);
        let mean = pw[m0..m1].iter().map(|&v| v as f64).sum::<f64>() / (m1 - m0).max(1) as f64;
        // the two levels: the 4 % and 96 % points of the smoothed discriminator where the signal is (the C++ took
        // every sample of the window; on a short burst the noise after its end, a few samples of wild discriminator
        // output, moved the levels off and the frame was lost)
        let s = &mut self.sel_buf;
        s.clear();
        s.extend(
            (a0..a1)
                .filter(|&i| pw[i] as f64 >= 0.25 * mean)
                .map(|i| sm[i]),
        );
        if s.len() < 16 {
            return None;
        }
        let i_lo = (0.04 * (s.len() - 1) as f64) as usize;
        let i_hi = (0.96 * (s.len() - 1) as f64) as usize;
        s.select_nth_unstable_by(i_hi, |a, b| a.total_cmp(b));
        let hi = s[i_hi];
        s[..i_hi].select_nth_unstable_by(i_lo, |a, b| a.total_cmp(b));
        let lo = s[i_lo];
        if !(hi - lo >= 0.6 * RATES[p.idx].dev_hz as f32) {
            return None; // no two-level FSK of this size here
        }
        let mid = 0.5 * (hi + lo);
        // where the signal really starts: the first place where the power (averaged over a few microseconds) is over
        // half the burst's own level; the slicer starts there, so noise before the burst does not move its clock
        let start = {
            let pb = ((p.sps * 0.5).max(3e-6 * p.r2).round() as usize).max(1);
            let lim = (pre + (self.tau * p.r2).ceil() as usize).min(n);
            let mut ps = 0f64;
            let mut first = 0;
            for i in 0..lim {
                ps += pw[i] as f64;
                if i >= pb {
                    ps -= pw[i - pb] as f64;
                }
                if ps / (i + 1).min(pb) as f64 > mean / 2.0 {
                    first = i;
                    break;
                }
            }
            first.saturating_sub(pb / 2)
        };
        bits.clear();
        let mut prev_lev = false;
        let mut have_lev = false;
        let mut ph = 0f32;
        let mut locked = false;
        let step = (1.0 / p.sps) as f32;
        for i in start..a1 {
            let lev = (sm[i] > mid) != invert;
            if !have_lev {
                prev_lev = lev;
                have_lev = true;
                continue;
            }
            if !locked {
                if lev != prev_lev {
                    // the first transition is a bit edge
                    locked = true;
                    ph = 0.0;
                    prev_lev = lev;
                }
                continue;
            }
            if lev != prev_lev {
                ph *= 0.65;
            }
            prev_lev = lev;
            ph += step;
            if ph >= 0.5 {
                ph -= 1.0;
                bits.push(lev as u8);
            }
        }
        (bits.len() >= 40).then_some(mid as f64)
    }

    fn add_frame(&mut self, c: &Candidate, rate_idx: usize) {
        let f = &c.frame;
        let addr = proto::hex(&f.address);
        let payload_hex = proto::hex(&f.payload);
        let content = format!("{addr}/{}/{}/{payload_hex}", f.pid, f.no_ack as u8);
        if c.weak {
            // CRC-8 is right by chance 1 in 256 per candidate: accept only an address already known, or the same
            // content a third time
            match self.known_addr.get(&addr) {
                // this address sends CRC-16 frames: a CRC-8 match is a damaged frame that passed by chance
                Some(16) => return,
                Some(_) => {}
                None => {
                    if self.pending.len() > 256 {
                        self.pending.clear();
                    }
                    let n = self.pending.entry(content.clone()).or_insert(0);
                    *n += 1;
                    if *n < 3 {
                        return;
                    }
                    self.pending.remove(&content);
                }
            }
        }
        if self.known_addr.len() > 500 {
            self.known_addr.clear();
        }
        self.known_addr.insert(addr.clone(), f.crc_bits);
        self.ok += 1;
        if f.crc_bits == 16 {
            self.n16 += 1;
        } else {
            self.n8 += 1;
        }
        self.nr[rate_idx] += 1;
        let now = self.now_sec();
        self.last_frame_sec = now;
        self.dirty = true;
        let kbps = RATES[rate_idx].kbps;
        let repeat = self
            .seen
            .get(&content)
            .is_some_and(|&t| now - t < REPEAT_SEC);
        if self.seen.len() > 512 {
            self.seen.retain(|_, t| now - *t < REPEAT_SEC);
            if self.seen.len() > 512 {
                self.seen.clear();
            }
        }
        self.seen.insert(content, now);
        let same = |e: &FrameEntry| {
            e.address == addr
                && e.payload_hex == payload_hex
                && e.pid == f.pid
                && e.no_ack == f.no_ack
        };
        if repeat {
            if let Some(e) = self.frames.iter_mut().find(|e| same(e)) {
                e.repeats += 1;
                e.time_sec = now;
            }
        } else {
            let e = FrameEntry {
                time_sec: now,
                rate_kbps: kbps,
                address: addr.clone(),
                addr_len: f.address.len(),
                payload_len: f.payload.len(),
                pid: f.pid,
                no_ack: f.no_ack,
                crc_bits: f.crc_bits,
                payload_hex: payload_hex.clone(),
                text: proto::printable(&f.payload),
                snr_db: self.burst_snr,
                repeats: 0,
            };
            let summary = format!(
                "{addr}: {} bytes \"{}\" ({} kbit/s, CRC-{}, PID {}{})",
                e.payload_len,
                e.text,
                kbps,
                f.crc_bits,
                f.pid,
                if f.no_ack { ", no ACK" } else { "" }
            );
            self.new_decodes.push(
                Decode::new(ID, summary)
                    .field("address", &addr)
                    .field("address_bytes", f.address.len())
                    .field("rate_kbps", kbps)
                    .field("crc_bits", f.crc_bits)
                    .field("pid", f.pid)
                    .field("no_ack", f.no_ack)
                    .field("payload_len", f.payload.len())
                    .field("payload_hex", &payload_hex)
                    .field("payload_text", &e.text)
                    .field("snr_db", format!("{:.0}", self.burst_snr))
                    .field("cfo_hz", format!("{:.0}", self.last_cfo)),
            );
            self.frames.push_front(e);
            self.frames.truncate(FRAMES_MAX);
        }
        let dv = match self.devices.iter().position(|x| x.address == addr) {
            Some(i) => &mut self.devices[i],
            None => {
                self.devices.push_front(Device {
                    address: addr.clone(),
                    addr_len: f.address.len(),
                    rate_kbps: kbps,
                    crc_bits: f.crc_bits,
                    count: 0,
                    last_payload_len: 0,
                    first_sec: now,
                    last_sec: now,
                });
                self.devices.truncate(DEVICES_MAX);
                &mut self.devices[0]
            }
        };
        dv.count += 1;
        dv.last_sec = now;
        dv.rate_kbps = kbps;
        dv.crc_bits = f.crc_bits;
        dv.last_payload_len = f.payload.len();
    }

    /// A frame is taken once even when more than one path found it (a signal two filters both see).
    fn take_frame(&mut self, c: &Candidate, rate_idx: usize) {
        let f = &c.frame;
        let key = format!(
            "{}/{}/{}/{}",
            proto::hex(&f.address),
            proto::hex(&f.payload),
            f.pid,
            f.no_ack as u8
        );
        let win = (2e-3 * self.fs) as u64;
        if self
            .recent_keys
            .iter()
            .any(|r| r.0 == key && self.n_in - r.1 < win)
        {
            return;
        }
        self.recent_keys.push_back((key, self.n_in));
        if self.recent_keys.len() > 16 {
            self.recent_keys.pop_front();
        }
        let before = self.ok;
        self.add_frame(c, rate_idx);
        if self.ok != before {
            self.ep_got = true;
        }
    }

    /// The burst has ended: the three demodulators run on the stored samples, then the sniffer on the bits of each.
    fn end_burst(&mut self) {
        self.in_b = false;
        let dur = self.last_above as f64 / self.fs;
        if dur >= 20e-6 {
            // 1 and 2 Mbit/s are the common ones
            for pi in [1usize, 2, 0] {
                let p = self.path[pi];
                self.demod(p);
                let pre = self.pre_raw / p.d;
                // the averages lag: the last bits are decided a little after the signal ends
                let active_end = (self.pre_raw + self.last_above as usize) / p.d + 1;
                let mut bits = Vec::new();
                let mut cand: Vec<Candidate> = Vec::new();
                for invert in [false, true] {
                    // the radio may give the spectrum mirrored: then the bits are inverted
                    let Some(mid) = self.slice(p, pre, active_end, invert, &mut bits) else {
                        continue;
                    };
                    let c = proto::sniff(&bits);
                    if c.iter().any(|x| !x.weak) {
                        self.last_cfo = mid;
                    }
                    cand.extend(c);
                }
                self.burst_snr = self.snr;
                for c in &cand {
                    // the burst must be as long as the frame the candidate claims, at this path's rate
                    let f = &c.frame;
                    let bits_total = 8.0
                        + 8.0 * f.address.len() as f64
                        + 9.0
                        + 8.0 * f.payload.len() as f64
                        + f.crc_bits as f64;
                    let expect = bits_total / RATES[pi].bps;
                    let tol = 0.2 * expect + 3.0 * self.tau + 6e-6;
                    if (dur - expect).abs() > tol {
                        continue;
                    }
                    if c.weak {
                        self.ep_weak.push((c.clone(), pi));
                        continue;
                    }
                    self.take_frame(c, pi);
                    self.ep_strong = true;
                }
                if self.ep_strong {
                    break; // a CRC-16 frame explains the burst: the other rates are not tried
                }
            }
        }
        self.burst_raw.clear();
        if self.ep_active {
            self.ep_active = false;
            if !self.ep_strong {
                // CRC-8 candidates count only when no CRC-16 frame explains the burst
                for (c, pi) in std::mem::take(&mut self.ep_weak) {
                    self.take_frame(&c, pi);
                }
            }
            self.ep_weak.clear();
            if !self.ep_got && dur >= 20e-6 {
                self.bad += 1;
                self.dirty = true;
            }
        }
    }

    fn sample(&mut self, m: Complex32) {
        self.pow_acc += m.norm_sqr() as f64;
        self.pow_n += 1;
        self.ring[self.rpos] = m;
        self.rpos = (self.rpos + 1) % self.ring.len();
        self.rfill = (self.rfill + 1).min(self.ring.len());
        let act = self.det.update(m, self.in_b);
        let snr_now = || 10.0 * (act - 1.0).max(1e-3).log10();
        if !self.in_b {
            if act > 6.0 {
                self.in_b = true;
                self.below = 0;
                self.b_samples = 0;
                self.peak = act;
                self.last_above = 0;
                self.snr = snr_now();
                if !self.ep_active {
                    self.ep_active = true;
                    self.ep_got = false;
                    self.ep_strong = false;
                    self.ep_weak.clear();
                    self.n_bursts += 1;
                }
                self.last_burst_sec = self.now_sec();
                // the pre-roll, oldest first (the newest sample is in it)
                self.burst_raw.clear();
                let nr = self.ring.len();
                let first = if self.rfill < nr { 0 } else { self.rpos };
                for k in 0..self.rfill {
                    self.burst_raw.push(self.ring[(first + k) % nr]);
                }
                self.pre_raw = self.burst_raw.len();
            }
        } else {
            self.b_samples += 1;
            if self.burst_raw.len() < self.max_raw + self.ring.len() {
                self.burst_raw.push(m);
            }
            if act > self.peak {
                self.peak = act;
            }
            if act > 0.5 * self.peak {
                self.last_above = self.b_samples;
            }
            self.last_burst_sec = self.now_sec();
            if self.b_samples & 255 == 0 {
                self.snr = 0.9 * self.snr + 0.1 * snr_now();
                self.snr_ema = self.snr;
            }
            if act < 3.0 {
                self.below += 1;
                if self.below >= self.hold {
                    self.end_burst();
                }
            } else {
                self.below = 0;
            }
        }
    }

    fn tables(&self) -> Vec<TableOut> {
        let frames = TableOut {
            key: "nrf24-frames".into(),
            title: "nRF24 frames (newest first)".into(),
            columns: [
                "time s", "address", "rate", "len", "PID", "no ACK", "CRC", "payload", "text",
                "SNR dB", "repeats",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .frames
                .iter()
                .take(50)
                .map(|e| {
                    vec![
                        format!("{:.3}", e.time_sec),
                        e.address.clone(),
                        format!("{} k", e.rate_kbps),
                        e.payload_len.to_string(),
                        e.pid.to_string(),
                        if e.no_ack { "yes" } else { "" }.into(),
                        format!("CRC-{}", e.crc_bits),
                        e.payload_hex.clone(),
                        e.text.clone(),
                        format!("{:.0}", e.snr_db),
                        e.repeats.to_string(),
                    ]
                })
                .collect(),
        };
        let devices = TableOut {
            key: "nrf24-devices".into(),
            title: "nRF24 addresses".into(),
            columns: [
                "address", "bytes", "rate", "CRC", "frames", "last len", "first s", "last s",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .devices
                .iter()
                .map(|d| {
                    vec![
                        d.address.clone(),
                        d.addr_len.to_string(),
                        format!("{} k", d.rate_kbps),
                        format!("CRC-{}", d.crc_bits),
                        d.count.to_string(),
                        d.last_payload_len.to_string(),
                        format!("{:.1}", d.first_sec),
                        format!("{:.1}", d.last_sec),
                    ]
                })
                .collect(),
        };
        vec![frames, devices]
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
