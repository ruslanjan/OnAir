// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Wi-SUN FAN monitor. Port of core/src/wisun/wisun_rx.cpp.
//!
//! A polyphase filter bank cuts the input into bins of about 300 kHz (each at twice the bin rate). A burst detector per bin
//! (smoothed power against a slow floor) collects each burst with some look-back; at its end the burst is demodulated on every
//! band-plan channel of that bin, at every FSK mode the channel carries (fastest first): mixed to the channel, low-pass filtered,
//! FM-discriminated, the 0101 preamble and the start-of-frame delimiter searched at eight sample phases, then the PHR and the
//! PSDU sliced with a decision-directed level and timing. PN9 de-whitening, the FCS (a 4-octet FCS with up to 14 weak bits
//! flipped by syndrome search) and the MAC / Wi-SUN IE parser (rust/onair_wisun). One decode per frame; tables of frames, PANs,
//! nodes and links. Everything runs in input order (no worker thread), so any block split gives the same decodes.

use super::proto::*;
use crate::ieee154::mac::vendor_of_ext;
use crate::util::hex;
use onair_core::{
    Complex32, Decode, Error, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use onair_wisun::{mac, phy};
use rustfft::{Fft, FftPlanner};
use std::collections::HashMap;
use std::f64::consts::PI;
use std::sync::Arc;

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

fn role_rank(r: &str) -> i32 {
    match r {
        "node" => 0,
        "LFN" => 1,
        "joining" => 2,
        "router" => 3,
        "border router" => 4,
        _ => -1,
    }
}

fn set_role(n: &mut NodeRow, role: &str) {
    if role_rank(role) > role_rank(&n.role) {
        n.role = role.to_string();
    }
}

fn check32(p: &[u8]) -> u32 {
    let n = p.len();
    phy::crc32(&p[..n - 4]) ^ u32::from_le_bytes([p[n - 4], p[n - 3], p[n - 2], p[n - 1]])
}

/// Up to CHASE of the least reliable bits flipped: the combination whose CRC syndrome cancels the frame's.
fn chase(p: &mut [u8], rel: &[f32]) -> bool {
    if p.len() < 5 {
        return false;
    }
    let s0 = check32(p);
    let mut idx: Vec<usize> = (0..rel.len()).collect();
    idx.sort_by(|&a, &b| rel[a].total_cmp(&rel[b]));
    let k = CHASE.min(idx.len());
    let mut e = [0u32; CHASE];
    for j in 0..k {
        let q = idx[j];
        p[q >> 3] ^= 1 << (q & 7);
        e[j] = check32(p) ^ s0;
        p[q >> 3] ^= 1 << (q & 7);
    }
    let mut acc = s0;
    let mut mask = 0u32;
    for gc in 1u32..(1 << k) {
        let j = gc.trailing_zeros() as usize;
        acc ^= e[j];
        mask ^= 1 << j;
        if acc == 0 {
            for (i, &q) in idx.iter().enumerate().take(k) {
                if mask >> i & 1 != 0 {
                    p[q >> 3] ^= 1 << (q & 7);
                }
            }
            return true;
        }
    }
    false
}

fn at(g: &[f32], t: f64) -> f32 {
    if g.is_empty() {
        return 0.0;
    }
    if t < 0.0 {
        return g[0];
    }
    let i = t as usize;
    if i + 1 >= g.len() {
        return g[g.len() - 1];
    }
    let fr = (t - i as f64) as f32;
    g[i] * (1.0 - fr) + g[i + 1] * fr
}

/// g: f smoothed over L samples (trailing), from index `from` on.
fn smooth(f: &[f32], g: &mut Vec<f32>, l: usize, from: usize) {
    g.resize(f.len(), 0.0);
    for i in from..f.len() {
        let a = (i + 1).saturating_sub(l);
        let s: f64 = f[a..=i].iter().map(|&v| v as f64).sum();
        g[i] = (s / l as f64) as f32;
    }
}

fn extend(d: &mut Demod, r: &RateDef, buf: &[C32], to_out: usize) {
    let l = r.lp.len();
    while d.f.len() < to_out {
        let i = d.f.len() * r.decim;
        if i >= buf.len() {
            break;
        }
        while d.mixed.len() <= i {
            let x = buf[d.mixed.len()];
            let m = C64::new(x.re as f64, x.im as f64) * d.lo;
            d.mixed.push(C32::new(m.re as f32, m.im as f32));
            d.lo *= d.step;
            if d.mixed.len() & 1023 == 0 {
                d.lo /= d.lo.norm();
            }
        }
        let (mut re, mut im) = (0f32, 0f32);
        for k in 0..l.min(i + 1) {
            let x = d.mixed[i - k];
            re += r.lp[k] * x.re;
            im += r.lp[k] * x.im;
        }
        let z = C32::new(re, im);
        if d.have_prev {
            let w = z * d.z_prev.conj();
            d.f.push(w.im.atan2(w.re));
        } else {
            d.f.push(0.0);
        }
        d.z_prev = z;
        d.have_prev = true;
    }
}

fn popc(v: u32) -> u32 {
    v.count_ones()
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

    fn sig_sec(&self) -> f64 {
        if self.rate > 0.0 {
            self.n_in as f64 / self.rate
        } else {
            0.0
        }
    }

    // ---------------------------------------------------------------- channeliser

    fn pfb_frame(&mut self) {
        let m = self.m;
        for r in 0..m {
            let mut ur = 0f32;
            let mut ui = 0f32;
            for q in 0..TAPS_PER_BRANCH {
                let h = self.proto[q * m + r];
                ur += h * self.xr[self.x_pos + q * m + r];
                ui += h * self.xi[self.x_pos + q * m + r];
            }
            self.fb[r] = C32::new(ur, ui);
        }
        if let Some(f) = &self.fft {
            f.process_with_scratch(&mut self.fb, &mut self.scratch);
        }
        let odd = self.frame & 1 == 1;
        let slot = (self.frame as usize % LOOK) * m;
        let primed = self.frame > 64;
        let learn = self.frame > 65;
        for k in 0..m {
            let sgn = if odd && k & 1 == 1 { -1.0 } else { 1.0 };
            let y = self.fb[k] * sgn;
            self.ring[slot + k] = y;
            let p = y.norm_sqr();
            let pa = &mut self.h_pavg[k];
            *pa += (p - *pa) * (1.0 / 16.0);
            let pa = *pa;
            let fl = self.h_floor[k];
            let f0 = if learn {
                fl + (pa - fl) * if pa < fl { 1.0 / 512.0 } else { 1.0 / 65536.0 }
            } else {
                pa
            };
            if !self.h_act[k] {
                self.h_floor[k] = f0;
            }
            let flag = self.h_act[k] || (primed && pa > self.h_floor[k].max(FLOOR_MIN) * 5.0);
            if flag && self.bins[k].used {
                self.bin_sample(k, y);
            }
        }
        self.frame += 1;
    }

    fn bin_sample(&mut self, k: usize, y: C32) {
        let m = self.m;
        let frame = self.frame;
        if !self.bins[k].active {
            let mut buf = Vec::with_capacity(4096);
            for i in 0..LOOK as i64 {
                let idx = frame - (LOOK as i64 - 1) + i;
                if idx < 0 || idx <= self.bins[k].zero_up_to {
                    buf.push(C32::new(0.0, 0.0));
                } else {
                    buf.push(self.ring[(idx as usize % LOOK) * m + k]);
                }
            }
            let b = &mut self.bins[k];
            b.active = true;
            b.quiet = 0;
            b.buf = buf;
            b.start = frame - LOOK as i64 + 1;
            self.h_act[k] = true;
            return;
        }
        let quiet = self.h_pavg[k] < self.h_floor[k].max(FLOOR_MIN) * 2.5;
        let max_len = MAX_BURST_SEC * self.out_rate;
        let b = &mut self.bins[k];
        b.buf.push(y);
        if quiet {
            b.quiet += 1;
        } else {
            b.quiet = 0;
        }
        if b.quiet >= HANG || b.buf.len() as f64 > max_len {
            b.active = false;
            b.zero_up_to = frame;
            let job = Job {
                buf: std::mem::take(&mut b.buf),
                start: b.start,
                chans: b.chans.clone(),
            };
            self.h_act[k] = false;
            self.bursts += 1;
            self.decode(&job);
        }
    }

    // ---------------------------------------------------------------- demodulator

    fn decode(&mut self, b: &Job) {
        for &ci in &b.chans {
            let rates = self.chans[ci].rates.clone();
            for pr in rates {
                if (b.buf.len() as f64) < 120.0 * self.out_rate / pr.bit_rate as f64 {
                    continue;
                }
                let Some(ri) = self
                    .rate_defs
                    .iter()
                    .position(|x| x.br == pr.bit_rate && x.h == pr.mod_index)
                else {
                    continue;
                };
                let mut d = Demod {
                    ri,
                    mixed: Vec::new(),
                    f: Vec::new(),
                    z_prev: C32::new(0.0, 0.0),
                    have_prev: false,
                    lo: C64::new(1.0, 0.0),
                    step: C64::from_polar(1.0, -2.0 * PI * self.chans[ci].off_hz / self.out_rate),
                };
                if self.try_rate(&mut d, b, ci) {
                    return;
                }
            }
        }
    }

    fn try_rate(&mut self, d: &mut Demod, b: &Job, ci: usize) -> bool {
        let r = &self.rate_defs[d.ri];
        let sps = self.out_rate / r.decim as f64 / r.br as f64;
        extend(
            d,
            r,
            &b.buf,
            ((SEARCH_BITS + 40) as f64 * sps) as usize + r.lp.len() / r.decim + 1,
        );
        let l = (sps.floor() as usize).max(1);
        let mut g = Vec::new();
        smooth(&d.f, &mut g, l, 0);
        let mut best: Option<(f64, f64, bool)> = None;
        let win = 16.0 * sps;
        let mut cum = vec![0f64; g.len() + 1];
        for i in 0..g.len() {
            cum[i + 1] = cum[i] + g[i] as f64;
        }
        let mean_before = |t: f64| {
            let e = (t.max(0.0) as usize).min(g.len());
            let s = (t - win).max(0.0) as usize;
            if e > s {
                (cum[e] - cum[s]) / (e - s) as f64
            } else {
                0.0
            }
        };
        for ph in 0..PHASES {
            let mut reg = 0u64;
            let mut nb = 0;
            let mut t = (l as f64 - 1.0) / 2.0 + ph as f64 * sps / PHASES as f64;
            while t + 1.0 < g.len() as f64 && nb < SEARCH_BITS {
                let m = mean_before(t);
                reg = reg << 1 | (g[t as usize] as f64 > m) as u64;
                let this_t = t;
                t += sps;
                nb += 1;
                if nb <= 40 {
                    continue;
                }
                let pre = popc(((reg >> 16) & 0xFF_FFFF) as u32 ^ 0x55_5555) <= 1;
                if !pre {
                    continue;
                }
                let u = popc((reg & 0xFFFF) as u32 ^ SFD_UNCODED as u32) <= 1;
                let c = popc((reg & 0xFFFF) as u32 ^ SFD_CODED as u32) <= 1;
                if !u && !c {
                    continue;
                }
                let score: f64 = (0..32)
                    .map(|k| (at(&g, this_t - k as f64 * sps) as f64 - m).abs())
                    .sum();
                let better = match best {
                    None => true,
                    Some((bt, bs, _)) => {
                        this_t < bt - sps / 2.0 || ((this_t - bt).abs() <= sps / 2.0 && score > bs)
                    }
                };
                if better {
                    best = Some((this_t, score, c && !u));
                }
                break;
            }
        }
        let Some((t_sfd, _, coded)) = best else {
            return false;
        };
        if coded {
            self.fec += 1;
            return true;
        }
        self.frame_at(d, b, ci, g, sps, l, t_sfd)
    }

    #[allow(clippy::too_many_arguments)]
    fn frame_at(
        &mut self,
        d: &mut Demod,
        b: &Job,
        ci: usize,
        mut g: Vec<f32>,
        sps: f64,
        l: usize,
        t_sfd: f64,
    ) -> bool {
        let r = &self.rate_defs[d.ri];
        let br = r.br;
        let dec = r.decim;
        let mut off: f64 = (16..32)
            .map(|k| at(&g, t_sfd - k as f64 * sps) as f64)
            .sum::<f64>()
            / 16.0;
        let mut dev: f64 = (0..32)
            .map(|k| (at(&g, t_sfd - k as f64 * sps) as f64 - off).abs())
            .sum::<f64>()
            / 32.0;
        if dev <= 1e-6 || !dev.is_finite() {
            return false;
        }
        let more = |d: &mut Demod, g: &mut Vec<f32>, bits: usize, t: f64| {
            let to = (t + (bits + 4) as f64 * sps) as usize + r.lp.len() / dec + 1;
            if to <= g.len() {
                return;
            }
            let old = d.f.len();
            extend(d, r, &b.buf, to);
            smooth(&d.f, g, l, old);
        };
        let mut t = t_sfd;
        let mut prev = (SFD_UNCODED & 1) as i32;
        let mut err2 = 0.0;
        let mut nerr = 0;
        let mut read_bit = |g: &[f32], t: &mut f64, off: &mut f64, dev: &mut f64| -> (u8, f32) {
            *t += sps;
            let s = at(g, *t) as f64 - *off;
            let bit = (s > 0.0) as i32;
            if bit != prev {
                let mid = (at(g, *t - sps / 2.0) as f64 - *off) / *dev;
                let e = mid.clamp(-1.0, 1.0) * if bit == 1 { 1.0 } else { -1.0 };
                *t -= 0.12 * e * sps / 2.0;
            }
            let rr = s.abs() - *dev;
            err2 += rr * rr;
            nerr += 1;
            *off += 0.01 * (s - if bit == 1 { *dev } else { -*dev });
            *dev += 0.01 * (s.abs() - *dev);
            prev = bit;
            (bit as u8, (s.abs() / *dev) as f32)
        };
        more(d, &mut g, 16, t);
        let mut phr_bits = 0u16;
        for _ in 0..16 {
            phr_bits = phr_bits << 1 | read_bit(&g, &mut t, &mut off, &mut dev).0 as u16;
        }
        let phr = phy::parse_phr(phr_bits);
        let fcs2 = phr.fcs2 != 0;
        let fcs_len = if fcs2 { 2 } else { 4 };
        let ms = phr.mode_switch != 0;
        if phr.length < fcs_len + 3 {
            if ms {
                self.mode_switches += 1;
            }
            return ms;
        }
        let len = phr.length as usize;
        more(d, &mut g, len * 8, t);
        if (t + (len * 8 + 1) as f64 * sps) as usize > g.len() {
            if ms {
                self.mode_switches += 1;
            }
            return ms;
        }
        let mut psdu = vec![0u8; len];
        let mut rel = vec![0f32; len * 8];
        for k in 0..len * 8 {
            let (bit, rl) = read_bit(&g, &mut t, &mut off, &mut dev);
            psdu[k >> 3] |= bit << (k & 7);
            rel[k] = rl;
        }
        if phr.whitened != 0 {
            phy::whiten(&mut psdu);
        }
        if !phy::fcs_ok(&psdu, fcs2) {
            if fcs2 || !chase(&mut psdu, &rel) {
                if ms {
                    self.mode_switches += 1;
                    return true;
                }
                self.bad += 1;
                return false;
            }
            self.corrected += 1;
        }
        let i0 = (t_sfd - 48.0 * sps) * dec as f64;
        let i1 = t * dec as f64;
        let (mut pw, mut np) = (0.0, 0usize);
        let lo = i0.max(0.0) as usize;
        let hi = (i1.max(0.0) as usize).min(b.buf.len());
        for x in b.buf.iter().take(hi).skip(lo) {
            pw += x.norm_sqr() as f64;
            np += 1;
        }
        let rssi = (10.0 * (pw / np.max(1) as f64 + 1e-20).log10()) as f32;
        let snr = if nerr > 0 && err2 > 0.0 {
            10.0 * (dev * dev / (err2 / nerr as f64)).log10()
        } else {
            40.0
        };
        let cfo = off * self.out_rate / dec as f64 / (2.0 * PI);
        let sec = (b.start as f64 + i0) / self.out_rate;
        let crc = phy::crc32(&psdu);
        if self
            .recent
            .iter()
            .any(|&(s, c)| c == crc && (s - sec).abs() < 0.003)
        {
            return true;
        }
        self.recent.push((sec, crc));
        if self.recent.len() > 64 {
            self.recent.remove(0);
        }
        self.snr_avg = if self.ok == 0 {
            snr
        } else {
            0.8 * self.snr_avg + 0.2 * snr
        };
        self.accept(&psdu, fcs2, ci, br, rssi, snr as f32, sec, cfo);
        true
    }

    // ---------------------------------------------------------------- tables

    fn node(&mut self, eui: u64) -> &mut NodeRow {
        if !self.node_idx.contains_key(&eui) {
            if self.nodes.len() >= NODE_MAX
                && let Some(old) = (0..self.nodes.len())
                    .min_by(|&a, &b| self.nodes[a].last.total_cmp(&self.nodes[b].last))
            {
                self.nodes.remove(old);
                self.node_idx = self
                    .nodes
                    .iter()
                    .enumerate()
                    .map(|(i, n)| (n.eui, i))
                    .collect();
            }
            self.nodes.push(NodeRow {
                eui,
                ..NodeRow::default()
            });
            self.node_idx.insert(eui, self.nodes.len() - 1);
        }
        let i = self.node_idx[&eui];
        &mut self.nodes[i]
    }

    fn link(&mut self, a: u64, b: u64) -> &mut LinkRow {
        let i = match self.links.iter().position(|l| l.src == a && l.dst == b) {
            Some(i) => i,
            None => {
                if self.links.len() >= LINK_MAX
                    && let Some(old) = (0..self.links.len())
                        .min_by(|&x, &y| self.links[x].last.total_cmp(&self.links[y].last))
                {
                    self.links.remove(old);
                }
                self.links.push(LinkRow {
                    src: a,
                    dst: b,
                    ..LinkRow::default()
                });
                self.links.len() - 1
            }
        };
        &mut self.links[i]
    }

    #[allow(clippy::too_many_arguments)]
    fn accept(
        &mut self,
        psdu: &[u8],
        fcs2: bool,
        ci: usize,
        br: u32,
        rssi: f32,
        snr: f32,
        sec: f64,
        cfo: f64,
    ) {
        let mpdu = &psdu[..psdu.len() - if fcs2 { 2 } else { 4 }];
        let f: Box<Frame> = Box::new(mac::parse(mpdu));
        self.ok += 1;
        let encrypted = f.encrypted != 0;
        if encrypted {
            self.encrypted += 1;
        }
        let mhz = self.chans[ci].mhz;
        let mut ch_num = -1;
        let mut op_class = 0;
        for p in plans_of(&self.region) {
            if p.rates[0].bit_rate != br && p.rates[1].bit_rate != br {
                continue;
            }
            let c = channel_of(&p, mhz);
            if c >= 0 && (channel_mhz(&p, c) - mhz).abs() < 1e-6 {
                ch_num = c;
                op_class = p.op_class;
                break;
            }
        }
        let pan = if f.has_src_pan != 0 && f.src_pan != 0xFFFF {
            Some(f.src_pan)
        } else if f.has_dest_pan != 0 && f.dest_pan != 0xFFFF {
            Some(f.dest_pan)
        } else {
            None
        };
        let kind = if f.utt >= 0 {
            utt_name(f.utt)
        } else {
            frame_type_name(f.kind)
        }
        .to_string();
        let info = bytes_text(f.info.as_bytes());
        let ies = bytes_text(f.ies.as_bytes());
        let src = src_text(&f);
        let dst = dst_text(&f);
        let sec_now = self.sig_sec();
        // the decode
        let mut dcd = Decode::new(self.id, format!("{kind} {src} -> {dst}: {info}"))
            .field("type", &kind)
            .field("src", &src)
            .field("dst", &dst)
            .field("mhz", format!("{mhz:.3}"))
            .field("channel", ch_num)
            .field("op_class", op_class)
            .field("bit_rate", br)
            .field("length", psdu.len())
            .field("fcs", if fcs2 { "CRC-16" } else { "CRC-32" })
            .field("ies", &ies)
            .field("encrypted", encrypted)
            .field("rssi_dbfs", format!("{rssi:.1}"))
            .field("snr_db", format!("{snr:.1}"))
            .field("cfo_hz", format!("{cfo:.0}"))
            .field("time_s", format!("{sec:.4}"));
        if let Some(p) = pan {
            dcd = dcd.field("pan", format!("0x{p:04X}"));
        }
        if f.seq >= 0 {
            dcd = dcd.field("seq", f.seq);
        }
        if f.has_net_name != 0 {
            dcd = dcd.field("network_name", bytes_text(f.net_name.as_bytes()));
        }
        if f.secured != 0 {
            dcd = dcd
                .field("frame_counter", f.frame_counter)
                .field("key_index", f.key_index);
        }
        if f.has_pan_ie != 0 {
            dcd = dcd
                .field("pan_size", f.pan_size)
                .field("routing_cost", f.routing_cost);
        }
        if f.us.present != 0 {
            dcd = dcd.field("unicast_schedule", schedule_text(&f.us));
        }
        if f.bs.present != 0 {
            dcd = dcd.field("broadcast_schedule", schedule_text(&f.bs));
        }
        if f.rsl_dbm > -999 {
            dcd = dcd.field("rsl_dbm", f.rsl_dbm);
        }
        if f.ea_eui != 0 {
            dcd = dcd.field("authenticator", eui_text(f.ea_eui));
        }
        if f.src_mode == 3 {
            let v = vendor_of_ext(f.src_ext);
            if !v.is_empty() {
                dcd = dcd.field("vendor", v);
            }
        }
        dcd = dcd.field("hex", hex(mpdu, ""));
        self.pending.push(dcd);
        self.log.insert(
            0,
            LogRow {
                sec,
                mhz,
                channel: ch_num,
                br,
                kind: kind.clone(),
                src: src.clone(),
                dst,
                pan,
                len: psdu.len(),
                rssi,
                snr,
                ies,
                info: info.clone(),
            },
        );
        self.log.truncate(LOG_MAX);
        if f.ok == 0 {
            return;
        }
        let modes: Vec<String> = f
            .phy_modes
            .iter()
            .take(f.phy_mode_count.clamp(0, 2048) as usize)
            .map(|m| m.to_string())
            .collect();
        if let Some(pid) = pan {
            let i = match self.pans.iter().position(|p| p.pan == pid) {
                Some(i) => i,
                None => {
                    if self.pans.len() >= PAN_MAX
                        && let Some(old) = (0..self.pans.len())
                            .min_by(|&a, &b| self.pans[a].last.total_cmp(&self.pans[b].last))
                    {
                        self.pans.remove(old);
                    }
                    self.pans.push(PanRow {
                        pan: pid,
                        pan_size: -1,
                        pan_version: -1,
                        ..PanRow::default()
                    });
                    self.pans.len() - 1
                }
            };
            let p = &mut self.pans[i];
            p.packets += 1;
            p.rssi = rssi;
            p.last = sec_now;
            if f.has_net_name != 0 {
                p.net_name = bytes_text(f.net_name.as_bytes());
            }
            if f.pan_version >= 0 {
                p.pan_version = f.pan_version;
            }
            if f.has_pan_ie != 0 {
                p.pan_size = f.pan_size;
                if f.routing_cost == 0 && f.pan_size > 0 && f.src_mode == 3 {
                    p.border_router = eui_text(f.src_ext);
                }
            }
            if f.us.present != 0 && (f.utt == UTT_PA || p.unicast.is_empty()) {
                p.unicast = schedule_text(&f.us);
            }
            if f.bs.present != 0 {
                p.broadcast = schedule_text(&f.bs);
            }
            if !modes.is_empty() {
                p.phy_modes = modes.join(" ");
            }
        }
        if f.src_mode == 3 {
            let n = self.node(f.src_ext);
            n.packets += 1;
            n.rssi = rssi;
            n.snr = snr;
            n.last = sec_now;
            n.last_mhz = mhz;
            n.info = info.clone();
            if encrypted {
                n.encrypted += 1;
                n.frame_counter = f.frame_counter;
            }
            if pan.is_some() {
                n.pan = pan;
            }
            if f.us.present != 0 {
                n.unicast = schedule_text(&f.us);
            }
            if f.has_pan_ie != 0 {
                n.routing_cost = f.routing_cost;
            }
            let role = match f.utt {
                UTT_PA => {
                    if f.has_pan_ie != 0 && f.routing_cost == 0 && f.pan_size > 0 {
                        "border router"
                    } else {
                        "router"
                    }
                }
                UTT_PC | UTT_LPA | UTT_LPC => "router",
                UTT_PAS | UTT_PCS => "joining",
                UTT_LPAS | UTT_LPCS => "LFN",
                _ => "node",
            };
            set_role(n, role);
            if f.utt == UTT_EAPOL {
                if f.ea_eui != 0 {
                    n.authenticator = eui_text(f.ea_eui);
                }
                if n.role == "node" {
                    set_role(n, "joining");
                }
                n.eap = match info.find(", EAP") {
                    Some(c) => {
                        let rest = &info[c + 2..];
                        rest.split(',').next().unwrap_or("EAPOL").to_string()
                    }
                    None => "EAPOL".to_string(),
                };
            }
        }
        if f.src_mode == 3 && f.dest_mode == 3 {
            let ack = f.utt == UTT_ACK || f.kind == 2;
            let (a, b) = if ack {
                (f.dest_ext, f.src_ext)
            } else {
                (f.src_ext, f.dest_ext)
            };
            let l = self.link(a, b);
            if ack {
                l.acks += 1;
                if f.rsl_dbm > -999 {
                    l.rsl = Some(f.rsl_dbm);
                }
            } else {
                l.frames += 1;
                l.rssi = rssi;
            }
            l.last = sec_now;
            let peer = self.node(f.dest_ext);
            if peer.pan.is_none() {
                peer.pan = pan;
            }
            if peer.role.is_empty() {
                peer.role = "node".into();
            }
        }
    }

    fn tables(&self, out: &mut RxOutput) {
        let s = |v: &[&str]| v.iter().map(|x| x.to_string()).collect::<Vec<_>>();
        out.tables.push(TableOut {
            key: "frames".into(),
            title: "Frames".into(),
            columns: s(&[
                "Time s",
                "MHz",
                "Ch",
                "kbit/s",
                "Type",
                "Source",
                "Destination",
                "PAN",
                "Bytes",
                "RSSI dB",
                "SNR dB",
                "IEs",
                "Info",
            ]),
            rows: self
                .log
                .iter()
                .map(|r| {
                    vec![
                        format!("{:.3}", r.sec),
                        format!("{:.3}", r.mhz),
                        if r.channel >= 0 {
                            r.channel.to_string()
                        } else {
                            "-".into()
                        },
                        (r.br / 1000).to_string(),
                        r.kind.clone(),
                        r.src.clone(),
                        r.dst.clone(),
                        r.pan.map_or("-".into(), |p| format!("0x{p:04X}")),
                        r.len.to_string(),
                        format!("{:.1}", r.rssi),
                        format!("{:.1}", r.snr),
                        r.ies.clone(),
                        r.info.clone(),
                    ]
                })
                .collect(),
        });
        let mut pans: Vec<&PanRow> = self.pans.iter().collect();
        pans.sort_by(|a, b| b.last.total_cmp(&a.last));
        out.tables.push(TableOut {
            key: "pans".into(),
            title: "PANs".into(),
            columns: s(&[
                "PAN",
                "Network name",
                "Packets",
                "Nodes",
                "PAN size",
                "PAN version",
                "Border router",
                "Unicast",
                "Broadcast",
                "PHY modes",
                "RSSI dB",
            ]),
            rows: pans
                .iter()
                .map(|p| {
                    vec![
                        format!("0x{:04X}", p.pan),
                        p.net_name.clone(),
                        p.packets.to_string(),
                        self.nodes
                            .iter()
                            .filter(|n| n.pan == Some(p.pan))
                            .count()
                            .to_string(),
                        if p.pan_size >= 0 {
                            p.pan_size.to_string()
                        } else {
                            String::new()
                        },
                        if p.pan_version >= 0 {
                            p.pan_version.to_string()
                        } else {
                            String::new()
                        },
                        p.border_router.clone(),
                        p.unicast.clone(),
                        p.broadcast.clone(),
                        p.phy_modes.clone(),
                        format!("{:.1}", p.rssi),
                    ]
                })
                .collect(),
        });
        let mut nodes: Vec<&NodeRow> = self.nodes.iter().collect();
        nodes.sort_by(|a, b| b.last.total_cmp(&a.last));
        out.tables.push(TableOut {
            key: "nodes".into(),
            title: "Nodes".into(),
            columns: s(&[
                "EUI-64",
                "Vendor",
                "Role",
                "PAN",
                "Packets",
                "Encrypted",
                "Frame counter",
                "RSSI dB",
                "SNR dB",
                "Last MHz",
                "Routing cost",
                "Authenticator",
                "EAP",
                "Unicast",
                "Last",
            ]),
            rows: nodes
                .iter()
                .map(|n| {
                    vec![
                        eui_text(n.eui),
                        vendor_of_ext(n.eui).to_string(),
                        n.role.clone(),
                        n.pan.map_or(String::new(), |p| format!("0x{p:04X}")),
                        n.packets.to_string(),
                        n.encrypted.to_string(),
                        if n.encrypted > 0 {
                            n.frame_counter.to_string()
                        } else {
                            String::new()
                        },
                        format!("{:.1}", n.rssi),
                        format!("{:.1}", n.snr),
                        if n.last_mhz > 0.0 {
                            format!("{:.3}", n.last_mhz)
                        } else {
                            String::new()
                        },
                        if n.packets > 0 && n.routing_cost >= 0 && !n.unicast.is_empty() {
                            n.routing_cost.to_string()
                        } else {
                            String::new()
                        },
                        n.authenticator.clone(),
                        n.eap.clone(),
                        n.unicast.clone(),
                        n.info.clone(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "links".into(),
            title: "Links".into(),
            columns: s(&["From", "To", "Frames", "Acks", "RSL dBm", "RSSI dB"]),
            rows: self
                .links
                .iter()
                .map(|l| {
                    vec![
                        eui_text(l.src),
                        eui_text(l.dst),
                        l.frames.to_string(),
                        l.acks.to_string(),
                        l.rsl.map_or(String::new(), |v| v.to_string()),
                        if l.frames > 0 {
                            format!("{:.1}", l.rssi)
                        } else {
                            String::new()
                        },
                    ]
                })
                .collect(),
        });
    }
}

impl Receiver for WisunReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut pw = 0f64;
        for x in iq {
            if x.re.is_finite() && x.im.is_finite() {
                pw += (x.re as f64).powi(2) + (x.im as f64).powi(2);
            }
        }
        self.level = (10.0 * (pw / iq.len() as f64 + 1e-20).log10()) as f32;
        self.n_in += iq.len() as i64;
        if !self.running {
            return;
        }
        let before = self.ok;
        for x in iq {
            let (re, im) = if x.re.is_finite() && x.im.is_finite() {
                (x.re, x.im)
            } else {
                (0.0, 0.0)
            };
            self.xr.push(re);
            self.xi.push(im);
            if self.x_pos + self.n_taps <= self.xr.len() {
                self.pfb_frame();
                self.x_pos += self.dd;
            }
        }
        if self.x_pos > 65536 {
            self.xr.drain(..self.x_pos);
            self.xi.drain(..self.x_pos);
            self.x_pos = 0;
        }
        out.decodes.append(&mut self.pending);
        if self.ok != before {
            self.tables(out);
        }
    }

    fn status(&self) -> RxStatus {
        let text = if !self.running {
            "Wi-SUN needs 2 Msps or more".to_string()
        } else {
            format!(
                "{} ({}), {} channels; {} frames ({} encrypted, {} corrected, {} FCS bad, {} FEC, {} mode switch), {} PANs, {} nodes",
                self.band_name,
                self.region,
                self.chans.len(),
                self.ok,
                self.encrypted,
                self.corrected,
                self.bad,
                self.fec,
                self.mode_switches,
                self.pans.len(),
                self.nodes.len()
            )
        };
        RxStatus {
            locked: self.ok > 0,
            level_db: self.level,
            snr_db: (self.ok > 0).then_some(self.snr_avg as f32),
            text,
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.log.clear();
        self.pans.clear();
        self.nodes.clear();
        self.node_idx.clear();
        self.links.clear();
        self.pending.clear();
        self.ok = 0;
        self.bad = 0;
        self.fec = 0;
        self.corrected = 0;
        self.mode_switches = 0;
        self.bursts = 0;
        self.encrypted = 0;
        self.snr_avg = 0.0;
        self.setup();
    }

    fn params(&self) -> Vec<Param> {
        let mut choices: Vec<&str> = vec!["auto"];
        choices.extend(BAND_PLANS.iter().map(|b| b.id));
        let v = if self.region_set.is_empty() {
            "auto"
        } else {
            self.region_set.as_str()
        };
        vec![Param::choice("region", "Band plan", v, &choices)]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "region" => {
                let v = if value == "auto" {
                    String::new()
                } else {
                    value.to_string()
                };
                if !v.is_empty() && band_plan(&v).is_none() {
                    return Err(Error::Format(format!("\"{value}\": no such band plan")));
                }
                if v != self.region_set {
                    self.region_set = v;
                    self.setup();
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let c = center + offset;
        let c = if c.is_finite() { c } else { 0.0 };
        if c != self.centre {
            self.centre = c;
            self.setup();
        }
    }
}
