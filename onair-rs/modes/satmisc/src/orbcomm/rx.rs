// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Orbcomm subscriber downlink receiver (port of `core/src/orbcomm/orbcomm_rx.cpp`): decodes up to two downlinks in the
//! passband at once.
//!
//! A spectrum of the input (Hann, about 60 Hz bins, averaged, smoothed over 5 kHz) finds the downlinks: peaks 4 dB over
//! the median floor, narrower than 15 kHz (the APT weather satellites nearby are wider), inside 137.15 - 137.85 MHz when
//! the tuned frequency is known. Each downlink gets a decoder: mixed to 0 Hz, filtered and decimated in two steps to
//! about 50 kHz, the carrier from the square of the signal (SDPSK is a BPSK at +-1200 Hz: the square holds two lines
//! 4800 Hz apart), then a fine mixer steered by a frequency locked loop on the differential phase, AGC, the RRC matched
//! filter, a symbol clock with interpolation, differential detection, the sync word search in both polarities, 12-byte
//! packets with their Fletcher checksum, 600-byte frames. A decoder without frames for some seconds lets its downlink go.

use super::*;
use crate::common::{FwdFft, clean, db, hann};
use num_complex::Complex64;
use onair_core::{
    Complex32, Decode, Hz, ModeId, Param, Receiver, RxOutput, RxStatus, TableOut, TextOut,
};
use std::collections::{BTreeMap, VecDeque};
use std::f64::consts::PI;

pub const CHANNELS: usize = 2;
const HIST: usize = 256;
const ACQ_FFT: usize = 2048;
const ACQ_BLOCKS: usize = 4;
const ACQ_N: usize = ACQ_FFT * ACQ_BLOCKS;
const PUB_SEC: f64 = 0.5;
const HOUSE: u64 = 4096;
const ID: ModeId = ModeId("orbcomm");

fn ieee_rem(x: f64, y: f64) -> f64 {
    x - (x / y).round() * y
}

/// Windowed sinc (Blackman), cutoff as a fraction of the rate, unit gain at 0 Hz.
fn lowpass(n: usize, cut: f64) -> Vec<f32> {
    let m = (n - 1) / 2;
    let mut h: Vec<f64> = (0..n)
        .map(|i| {
            let k = i as f64 - m as f64;
            let sinc = if k == 0.0 {
                2.0 * cut
            } else {
                (2.0 * PI * cut * k).sin() / (PI * k)
            };
            let w = 0.42 - 0.5 * (2.0 * PI * i as f64 / (n - 1) as f64).cos()
                + 0.08 * (4.0 * PI * i as f64 / (n - 1) as f64).cos();
            sinc * w
        })
        .collect();
    let s: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= s);
    h.into_iter().map(|v| v as f32).collect()
}

/// Decimating FIR on a doubled ring.
#[derive(Clone, Default)]
struct Fir {
    h: Vec<f32>,
    buf: Vec<Complex32>,
    pos: usize,
    d: usize,
    ph: usize,
}

impl Fir {
    fn new(h: &[f32], d: usize) -> Fir {
        let n = h.len().max(1);
        Fir {
            h: h.to_vec(),
            buf: vec![Complex32::new(0.0, 0.0); 2 * n],
            pos: 0,
            d: d.max(1),
            ph: 0,
        }
    }
    fn push(&mut self, x: Complex32) -> Option<Complex32> {
        let n = self.h.len();
        if n == 0 {
            return Some(x);
        }
        self.buf[self.pos] = x;
        self.buf[self.pos + n] = x;
        self.pos = if self.pos + 1 == n { 0 } else { self.pos + 1 };
        self.ph += 1;
        if self.ph < self.d {
            return None;
        }
        self.ph = 0;
        let b = &self.buf[self.pos..self.pos + n];
        let (mut re, mut im) = (0f32, 0f32);
        for (v, &h) in b.iter().zip(&self.h) {
            re += v.re * h;
            im += v.im * h;
        }
        Some(Complex32::new(re, im))
    }
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug, Default)]
pub enum DecState {
    #[default]
    Free,
    Acquiring,
    Tracking,
    Locked,
}

#[derive(Clone)]
struct Dec {
    state: DecState,
    fc: f64,
    rot_a: Complex64,
    step_a: Complex64,
    rot_n: u32,
    fa: Option<Fir>,
    fb: Fir,
    rrc: Fir,
    fd: f64,
    ph_b: f64,
    acq: Vec<Complex32>,
    attempts: u32,
    tried: Vec<f64>,
    pw: f32,
    sym_pw: f32,
    hist: [Complex32; HIST],
    n_s: i64,
    t_next: f64,
    sps_adj: f64,
    sps_avg: f64,
    y_prev: Complex32,
    have_prev: bool,
    th_avg: f64,
    var: f64,
    win: VecDeque<u8>,
    locked: bool,
    pol: u8,
    pkt_idx: usize,
    bit_count: usize,
    missed: u32,
    bits: [u8; 96],
    sat: i32,
    start_track: f64,
    last_good: f64,
    frames: u64,
    pkt_ok: u64,
    pkt_bad: u64,
    sync_lost: u64,
    level_db: f32,
}

impl Default for Dec {
    fn default() -> Self {
        Dec {
            state: DecState::Free,
            fc: 0.0,
            rot_a: Complex64::new(1.0, 0.0),
            step_a: Complex64::new(1.0, 0.0),
            rot_n: 0,
            fa: None,
            fb: Fir::default(),
            rrc: Fir::default(),
            fd: 0.0,
            ph_b: 0.0,
            acq: Vec::new(),
            attempts: 0,
            tried: Vec::new(),
            pw: 1e-6,
            sym_pw: 1.0,
            hist: [Complex32::new(0.0, 0.0); HIST],
            n_s: 0,
            t_next: 0.0,
            sps_adj: 0.0,
            sps_avg: 0.0,
            y_prev: Complex32::new(0.0, 0.0),
            have_prev: false,
            th_avg: 0.0,
            var: 1.0,
            win: VecDeque::new(),
            locked: false,
            pol: 0,
            pkt_idx: 0,
            bit_count: 0,
            missed: 0,
            bits: [0; 96],
            sat: -1,
            start_track: 0.0,
            last_good: 0.0,
            frames: 0,
            pkt_ok: 0,
            pkt_bad: 0,
            sync_lost: 0,
            level_db: -120.0,
        }
    }
}

/// What is known about one satellite.
#[derive(Clone, Debug, Default)]
pub struct OrbcommSat {
    pub id: i32,
    pub chan: i32,
    pub freq_hz: f64,
    pub nominal_hz: f64,
    pub doppler_hz: f64,
    pub snr_db: f32,
    pub last_heard: f64,
    pub packets: u64,
    pub bad: u64,
    pub frames: u64,
    pub has_pos: bool,
    pub lat: f64,
    pub lon: f64,
    pub alt_km: f64,
    pub pos_time: f64,
    pub has_elements: bool,
    pub incl_deg: f32,
    pub raan_deg: f32,
    pub arg_lat_deg: f32,
    pub period_min: f32,
    pub downlinks_mhz: Vec<f64>,
    pub uplinks_mhz: Vec<f64>,
    last_pos_decode: f64,
}

/// A decoder's state as shown.
#[derive(Clone, Debug, Default)]
pub struct OrbcommChannel {
    pub state: DecState,
    pub offset_hz: f64,
    pub freq_hz: f64,
    pub doppler_hz: f64,
    pub snr_db: f32,
    pub sat: i32,
    pub clock_ppm: f64,
    pub pkt_ok: u64,
    pub pkt_bad: u64,
    pub frames: u64,
}

pub struct OrbcommRx {
    r: f64,
    center: f64,
    max_ch: usize,
    fs1: f64,
    sps: f64,
    d_a: usize,
    d_b: usize,
    taps_a: Vec<f32>,
    taps_b: Vec<f32>,
    taps_r: Vec<f32>,
    nd: usize,
    dec: [Dec; CHANNELS],
    n_in: u64,
    dbuf: Vec<Complex32>,
    dwork: Vec<Complex32>,
    psd: Vec<f32>,
    win: Vec<f32>,
    dpos: usize,
    dblocks: u64,
    dacc: u32,
    fft_d: FwdFft,
    fft_a: FwdFft,
    black: Vec<(f64, f64)>,
    sats: BTreeMap<i32, OrbcommSat>,
    type_count: [u64; TYPE_SLOTS],
    messages: u64,
    blocks_ok: u64,
    blocks_bad: u64,
    msg_parts: BTreeMap<i32, (String, u8)>,
    next_pub: u64,
    level: f64,
    // output gathered between process calls
    decodes: Vec<Decode>,
    log: String,
}

impl Default for OrbcommRx {
    fn default() -> Self {
        Self::new(1e6)
    }
}

impl OrbcommRx {
    pub fn new(rate: f64) -> OrbcommRx {
        let r = if rate.is_finite() && rate >= 60e3 {
            rate
        } else {
            1e6
        };
        let d_a = ((r / 200e3).floor() as usize).max(1);
        let fs_a = r / d_a as f64;
        let d_b = ((fs_a / 48e3).floor() as usize).max(1);
        let fs1 = fs_a / d_b as f64;
        let sps = fs1 / SYMBOL_RATE;
        let pass = 14e3;
        let taps_a = if d_a > 1 {
            let tr = (fs_a - 2.0 * pass).max(20e3);
            let n = ((5.5 * r / tr).ceil() as usize) | 1;
            lowpass(n.max(9), 0.5 * fs_a / r)
        } else {
            Vec::new()
        };
        let tr = (fs1 - 2.0 * pass).max(8e3);
        let n = ((5.5 * fs_a / tr).ceil() as usize) | 1;
        let taps_b = lowpass(n.max(9), (0.5 * fs1 / fs_a).min(0.45));
        let m = (4.0 * sps).round() as i64;
        let taps_r: Vec<f32> = (0..=2 * m)
            .map(|i| super::tx::rrc_at((i - m) as f64 / sps) as f32)
            .collect();
        let mut nd = 1usize;
        while (nd as f64) < r / 60.0 {
            nd <<= 1;
        }
        OrbcommRx {
            r,
            center: 137.5e6,
            max_ch: 2,
            fs1,
            sps,
            d_a,
            d_b,
            taps_a,
            taps_b,
            taps_r,
            nd,
            dec: [Dec::default(), Dec::default()],
            n_in: 0,
            dbuf: vec![Complex32::new(0.0, 0.0); nd],
            dwork: vec![Complex32::new(0.0, 0.0); nd],
            psd: vec![0.0; nd],
            win: hann(nd),
            dpos: 0,
            dblocks: 0,
            dacc: 0,
            fft_d: FwdFft::new(nd),
            fft_a: FwdFft::new(ACQ_FFT),
            black: Vec::new(),
            sats: BTreeMap::new(),
            type_count: [0; TYPE_SLOTS],
            messages: 0,
            blocks_ok: 0,
            blocks_bad: 0,
            msg_parts: BTreeMap::new(),
            next_pub: 0,
            level: 0.0,
            decodes: Vec::new(),
            log: String::new(),
        }
    }

    fn now(&self) -> f64 {
        self.n_in as f64 / self.r
    }

    pub fn set_max_channels(&mut self, n: usize) {
        self.max_ch = n.clamp(1, CHANNELS);
    }
    pub fn sats(&self) -> &BTreeMap<i32, OrbcommSat> {
        &self.sats
    }
    pub fn messages(&self) -> u64 {
        self.messages
    }
    pub fn blocks(&self) -> (u64, u64) {
        (self.blocks_ok, self.blocks_bad)
    }
    pub fn type_count(&self, t: PktType) -> u64 {
        self.type_count[t as usize]
    }

    fn abs_hz(&self, d: &Dec) -> f64 {
        self.center + d.fc + d.fd
    }
    fn nominal_hz(&self, a: f64) -> f64 {
        if self.center > 0.0 {
            raster_hz(a)
        } else {
            (a / RASTER_HZ).round() * RASTER_HZ
        }
    }

    pub fn channels(&self) -> Vec<OrbcommChannel> {
        self.dec
            .iter()
            .map(|d| {
                let f = self.abs_hz(d);
                OrbcommChannel {
                    state: d.state,
                    offset_hz: d.fc + d.fd,
                    freq_hz: f,
                    doppler_hz: f - self.nominal_hz(f),
                    snr_db: if d.state >= DecState::Tracking {
                        db(1.0 / d.var.max(1e-4)) as f32
                    } else {
                        0.0
                    },
                    sat: d.sat,
                    clock_ppm: d.sps_avg / self.sps * -1e6,
                    pkt_ok: d.pkt_ok,
                    pkt_bad: d.pkt_bad,
                    frames: d.frames,
                }
            })
            .collect()
    }

    fn start_dec(&mut self, i: usize, off: f64) {
        let now = self.now();
        let d = &mut self.dec[i];
        *d = Dec::default();
        d.state = DecState::Acquiring;
        d.fc = off;
        d.step_a = Complex64::from_polar(1.0, -2.0 * PI * off / self.r);
        d.fa = (self.d_a > 1).then(|| Fir::new(&self.taps_a, self.d_a));
        d.fb = Fir::new(&self.taps_b, self.d_b);
        d.rrc = Fir::new(&self.taps_r, 1);
        d.acq.reserve(ACQ_N);
        d.start_track = now;
        d.last_good = now;
    }

    fn release(&mut self, i: usize, blacklist: bool) {
        if blacklist {
            self.black.push((self.dec[i].fc, self.now() + 10.0));
        }
        for s in self.sats.values_mut() {
            if s.chan == i as i32 {
                s.chan = -1;
            }
        }
        self.dec[i].state = DecState::Free;
        self.dec[i].acq = Vec::new();
    }

    fn detect(&mut self) {
        let nmax = self.max_ch;
        if !self.dec[..nmax].iter().any(|d| d.state == DecState::Free) {
            return;
        }
        let nd = self.nd;
        let bin = self.r / nd as f64;
        let mut p: Vec<f32> = (0..nd).map(|i| self.psd[(i + nd / 2) % nd]).collect();
        // the DC spike of the radio
        let fill = p[(nd / 2 + 8).min(nd - 1)];
        for v in p.iter_mut().take((nd / 2 + 4).min(nd)).skip(nd / 2 - 3) {
            *v = fill;
        }
        let w = ((5e3 / bin).round() as usize).max(1);
        let mut cs = vec![0f64; nd + 1];
        for i in 0..nd {
            cs[i + 1] = cs[i] + f64::from(p[i]);
        }
        let sm: Vec<f32> = (0..nd)
            .map(|i| {
                let a = i.saturating_sub(w / 2);
                let b = (i + w / 2 + 1).min(nd);
                ((cs[b] - cs[a]) / (b - a) as f64) as f32
            })
            .collect();
        let mut tmp = sm.clone();
        let (_, fl, _) = tmp.select_nth_unstable_by(nd / 2, |a, b| a.total_cmp(b));
        let floor = fl.max(1e-30);
        let t = self.now();
        self.black.retain(|b| b.1 >= t);
        let mut cand: Vec<(f64, f32)> = Vec::new();
        let edge = self.r / 2.0 - 16e3;
        for i in 1..nd - 1 {
            if !(sm[i] >= sm[i - 1] && sm[i] > sm[i + 1]) || sm[i] < floor * 2.5 {
                continue;
            }
            let (mut a, mut b) = (i, i);
            while a > 0 && sm[a - 1] > sm[i] * 0.5 {
                a -= 1;
            }
            while b < nd - 1 && sm[b + 1] > sm[i] * 0.5 {
                b += 1;
            }
            if (b - a + 1) as f64 * bin > 15e3 {
                continue;
            }
            let (mut s, mut sw) = (0.0, 0.0);
            for k in a..=b {
                let wv = f64::from(sm[k] - floor);
                s += wv * (k as f64 - (nd / 2) as f64) * bin;
                sw += wv;
            }
            let off = if sw > 0.0 {
                s / sw
            } else {
                (i as f64 - (nd / 2) as f64) * bin
            };
            if off.abs() > edge {
                continue;
            }
            if self.center > 0.0 && (self.center + off < 137.15e6 || self.center + off > 137.85e6) {
                continue;
            }
            let skip = self
                .dec
                .iter()
                .any(|d| d.state != DecState::Free && (d.fc + d.fd - off).abs() < 9e3)
                || self.black.iter().any(|bl| (bl.0 - off).abs() < 3e3)
                || cand.iter().any(|c| (c.0 - off).abs() < 9e3);
            if !skip {
                cand.push((off, sm[i]));
            }
        }
        cand.sort_by(|x, y| y.1.total_cmp(&x.1));
        let mut k = 0;
        for i in 0..nmax {
            if k < cand.len() && self.dec[i].state == DecState::Free {
                self.start_dec(i, cand[k].0);
                k += 1;
            }
        }
    }

    fn detect_feed(&mut self, x: Complex32) {
        self.dbuf[self.dpos] = x;
        self.dpos += 1;
        if self.dpos < self.nd {
            return;
        }
        self.dpos = 0;
        self.dblocks += 1;
        if !(self.dblocks - 1).is_multiple_of(4) {
            return;
        }
        if !self.dec[..self.max_ch]
            .iter()
            .any(|d| d.state == DecState::Free)
        {
            self.dacc = 0;
            self.psd.iter_mut().for_each(|v| *v = 0.0);
            return;
        }
        for i in 0..self.nd {
            self.dwork[i] = self.dbuf[i] * self.win[i];
        }
        self.fft_d.run(&mut self.dwork);
        for i in 0..self.nd {
            self.psd[i] += self.dwork[i].norm_sqr();
        }
        self.dacc += 1;
        if self.dacc >= 8 {
            self.detect();
            self.dacc = 0;
            self.psd.iter_mut().for_each(|v| *v = 0.0);
        }
    }

    /// The carrier from the square: SDPSK is a BPSK at +-1200 Hz, so the square holds two lines of the same strength
    /// 4800 Hz apart around twice the offset. A decoder that found no frames on a carrier tries the next pair.
    fn acquire(&mut self, i: usize) {
        let mut pw = vec![0f64; ACQ_FFT];
        let mut v = vec![Complex32::new(0.0, 0.0); ACQ_FFT];
        for b in 0..ACQ_BLOCKS {
            for k in 0..ACQ_FFT {
                let a = self.dec[i].acq[b * ACQ_FFT + k];
                v[k] = a * a;
            }
            self.fft_a.run(&mut v);
            for k in 0..ACQ_FFT {
                pw[k] += f64::from(v[k].norm_sqr());
            }
        }
        self.dec[i].acq.clear();
        let n = ACQ_FFT as i64;
        let mean = pw.iter().sum::<f64>() / ACQ_FFT as f64;
        let bin = self.fs1 / ACQ_FFT as f64;
        let at = |k: i64| pw[k.rem_euclid(n) as usize];
        let peak = |k: i64| -> (f64, i64) {
            let mut w = k;
            for j in k - 1..=k + 1 {
                if at(j) > at(w) {
                    w = j;
                }
            }
            (at(w), w)
        };
        let fine = |k: i64| -> f64 {
            let (pm, p0, pp) = (at(k - 1), at(k), at(k + 1));
            let den = pm - 2.0 * p0 + pp;
            let mut kk = k as f64
                + if den != 0.0 {
                    (0.5 * (pm - pp) / den).clamp(-0.5, 0.5)
                } else {
                    0.0
                };
            kk = kk.rem_euclid(n as f64);
            if kk >= (n / 2) as f64 {
                kk -= n as f64;
            }
            kk * bin
        };
        let sep = (SYMBOL_RATE / bin).round() as i64;
        let (mut best_score, mut best_fd) = (0.0, 0.0);
        for k in 0..n {
            let (pa, wa) = peak(k);
            let (pb, wb) = peak(k + sep);
            if wa != k {
                continue;
            }
            let score = pa.min(pb);
            if score <= best_score {
                continue;
            }
            let (fa, fb) = (fine(wa), fine(wb));
            let mid = fa + ieee_rem(fb - fa, self.fs1) / 2.0;
            let fdc = ieee_rem(mid, self.fs1) / 2.0;
            if self.dec[i].tried.iter().any(|t| (t - fdc).abs() < 300.0) {
                continue;
            }
            best_score = score;
            best_fd = fdc;
        }
        if best_score < 5.0 * mean {
            self.dec[i].attempts += 1;
            if self.dec[i].attempts >= 4 {
                self.release(i, true);
            }
            return;
        }
        let now = self.now();
        let sps = self.sps;
        let d = &mut self.dec[i];
        d.fd = best_fd;
        if d.tried.len() < 16 {
            d.tried.push(best_fd);
        }
        d.ph_b = 0.0;
        d.state = DecState::Tracking;
        d.start_track = now;
        d.t_next = d.n_s as f64 + sps;
        d.have_prev = false;
        d.win.clear();
        d.locked = false;
    }

    fn frame_bit(&mut self, i: usize, bit: u8) {
        let d = &mut self.dec[i];
        if !d.locked {
            d.win.push_back(bit);
            if d.win.len() > 96 {
                d.win.pop_front();
            }
            if d.win.len() < 96 {
                return;
            }
            for pol in 0..2u8 {
                let mut p = [0u8; PKT_BYTES];
                for (k, &b) in d.win.iter().enumerate() {
                    p[k / 8] |= (b ^ pol) << (k % 8);
                }
                if p[..3] == SYNC && fletcher_ok(&p) {
                    d.locked = true;
                    d.pol = pol;
                    d.pkt_idx = 1;
                    d.bit_count = 0;
                    d.missed = 0;
                    d.state = DecState::Locked;
                    d.win.clear();
                    self.packet(i, &p);
                    return;
                }
            }
            return;
        }
        d.bits[d.bit_count] = bit ^ d.pol;
        d.bit_count += 1;
        if d.bit_count < 96 {
            return;
        }
        d.bit_count = 0;
        let mut p = [0u8; PKT_BYTES];
        for k in 0..96 {
            p[k / 8] |= d.bits[k] << (k % 8);
        }
        let idx = d.pkt_idx;
        d.pkt_idx = (d.pkt_idx + 1) % FRAME_PKTS;
        if idx == 0 {
            let sync = p[..3] == SYNC && fletcher_ok(&p);
            if !sync {
                d.missed += 1;
                if d.missed >= 2 {
                    d.locked = false;
                    d.state = DecState::Tracking;
                    d.start_track = self.n_in as f64 / self.r;
                    d.sync_lost += 1;
                    d.win.clear();
                    return;
                }
            } else {
                d.missed = 0;
            }
        }
        self.packet(i, &p);
    }

    fn sat_entry(&mut self, id: i32) -> &mut OrbcommSat {
        self.sats.entry(id).or_insert_with(|| OrbcommSat {
            id,
            chan: -1,
            last_pos_decode: -1e9,
            ..OrbcommSat::default()
        })
    }

    fn say(&mut self, s: &str) {
        if self.log.len() < 64 * 1024 {
            self.log += &format!("{:8.2} s  {s}\n", self.now());
        }
    }

    fn packet(&mut self, i: usize, p: &[u8; PKT_BYTES]) {
        let now = self.now();
        if !fletcher_ok(p) {
            self.dec[i].pkt_bad += 1;
            self.blocks_bad += 1;
            let s = self.dec[i].sat;
            if s >= 0 {
                self.sat_entry(s).bad += 1;
            }
            return;
        }
        self.dec[i].pkt_ok += 1;
        self.blocks_ok += 1;
        self.dec[i].last_good = now;
        let ty = type_of(p[0]);
        self.type_count[ty as usize] += 1;
        if ty == PktType::Sync {
            let id = i32::from(p[3]);
            if self.dec[i].sat != id {
                self.dec[i].sat = id;
                let f = self.abs_hz(&self.dec[i]);
                let dop = f - self.nominal_hz(f);
                let first = !self.sats.contains_key(&id);
                self.say(&format!(
                    "satellite {id} on {:.4} MHz (Doppler {dop:+.0} Hz)",
                    f / 1e6
                ));
                if first {
                    self.decodes.push(
                        Decode::new(
                            ID,
                            format!(
                                "Orbcomm satellite {id} on {:.4} MHz, Doppler {dop:+.0} Hz",
                                f / 1e6
                            ),
                        )
                        .field("satellite", id)
                        .field("mhz", format!("{:.5}", f / 1e6))
                        .field("doppler_hz", format!("{dop:.0}")),
                    );
                }
            }
            self.dec[i].frames += 1;
            let s = self.dec[i].sat;
            self.sat_entry(s).frames += 1;
        }
        let sat = self.dec[i].sat;
        if sat >= 0 {
            let f = self.abs_hz(&self.dec[i]);
            let nominal = self.nominal_hz(f);
            let snr = db(1.0 / self.dec[i].var.max(1e-4)) as f32;
            let s = self.sat_entry(sat);
            s.packets += 1;
            s.last_heard = now;
            s.chan = i as i32;
            s.freq_hz = f;
            s.nominal_hz = nominal;
            s.doppler_hz = f - nominal;
            s.snr_db = snr;
            let mut dec = None;
            match ty {
                PktType::Ephemeris => {
                    let (x, y, z, _) = unpack_ephemeris(p);
                    let (la, lo, h) = ecef_to_geo(x, y, z);
                    s.lat = la;
                    s.lon = lo;
                    s.alt_km = h;
                    s.has_pos = true;
                    s.pos_time = now;
                    if now - s.last_pos_decode >= 10.0 {
                        s.last_pos_decode = now;
                        dec = Some(
                            Decode::new(ID, format!("Orbcomm {sat}: {la:.2} {lo:.2}, {h:.0} km"))
                                .field("satellite", sat)
                                .field("altitude_km", format!("{h:.1}"))
                                .at(la, lo),
                        );
                    }
                }
                PktType::Elements => {
                    let first = !s.has_elements;
                    s.has_elements = true;
                    s.incl_deg = f32::from(u16_at(p, 2)) / 100.0;
                    s.raan_deg = f32::from(u16_at(p, 4)) / 100.0;
                    s.arg_lat_deg = f32::from(u16_at(p, 6)) / 100.0;
                    s.period_min = f32::from(u16_at(p, 8)) / 100.0;
                    if first {
                        dec = Some(
                            Decode::new(ID, format!("Orbcomm {sat}: {}", describe(p)))
                                .field("satellite", sat)
                                .field("inclination", s.incl_deg)
                                .field("raan", s.raan_deg)
                                .field("period_min", s.period_min),
                        );
                    }
                }
                PktType::Downlink | PktType::Uplink => {
                    let up = ty == PktType::Uplink;
                    let base = if up { 148.0 } else { 137.0 };
                    let v: Vec<f64> = (0..usize::from(p[1]).min(4))
                        .map(|k| base + f64::from(u16_at(p, 2 + 2 * k)) * 0.0025)
                        .collect();
                    let tgt = if up {
                        &mut s.uplinks_mhz
                    } else {
                        &mut s.downlinks_mhz
                    };
                    if *tgt != v {
                        *tgt = v;
                        dec = Some(
                            Decode::new(ID, format!("Orbcomm {sat}: {}", describe(p)))
                                .field("satellite", sat),
                        );
                    }
                }
                _ => {}
            }
            if let Some(d) = dec {
                self.decodes.push(d);
            }
        }
        if ty == PktType::Sync || ty == PktType::Fill {
            return;
        }
        let line = format!("sat {sat:3}  ch {i}  {}", describe(p));
        self.say(&line);
        if ty == PktType::Message {
            let key = ((sat & 0xFFFF) << 8) | i32::from(p[1]);
            // the parts must arrive in order: a message with a part missing (a bad checksum) is dropped
            let part = p[2] & 0x7F;
            if self.msg_parts.len() > 256 {
                self.msg_parts.clear();
            }
            let m = self
                .msg_parts
                .entry(key)
                .or_insert_with(|| (String::new(), u8::MAX));
            if part == 0 {
                *m = (String::new(), 0);
            }
            if m.1 != part {
                m.1 = u8::MAX;
                return;
            }
            m.1 = part.saturating_add(1);
            if m.0.len() < 1024 {
                m.0.extend(p[3..10].iter().map(|&c| {
                    if (32..127).contains(&c) {
                        c as char
                    } else {
                        '.'
                    }
                }));
            }
            if p[2] & 0x80 != 0 {
                let text = m.0.trim_end().to_owned();
                self.msg_parts.remove(&key);
                if self.msg_parts.len() > 64 {
                    self.msg_parts.clear();
                }
                self.messages += 1;
                self.say(&format!("message {} complete: {text}", p[1]));
                self.decodes.push(
                    Decode::new(ID, format!("Orbcomm {sat} message {}: {text}", p[1]))
                        .field("satellite", sat)
                        .field("message_id", p[1])
                        .field("text", text),
                );
            }
        }
    }

    fn interp(d: &Dec, t: f64) -> Complex32 {
        let i = t.floor() as i64;
        let fr = (t - i as f64) as f32;
        let a = d.hist[i.rem_euclid(HIST as i64) as usize];
        let b = d.hist[(i + 1).rem_euclid(HIST as i64) as usize];
        a + (b - a) * fr
    }

    fn symbol_out(&mut self, i: usize, y: Complex32, m: Complex32) {
        let sps = self.sps;
        let d = &mut self.dec[i];
        d.sym_pw = 0.99 * d.sym_pw + 0.01 * y.norm_sqr();
        if !d.have_prev {
            d.y_prev = y;
            d.have_prev = true;
            return;
        }
        let e = (((y - d.y_prev) * m.conj()).re / d.sym_pw.max(1e-9)).clamp(-1.0, 1.0);
        let e = f64::from(e);
        let (kp, ki) = (0.02 * sps, 2e-4 * sps);
        d.sps_adj = (d.sps_adj - ki * e).clamp(-0.01 * sps, 0.01 * sps);
        d.t_next += sps + d.sps_adj - kp * e;
        d.sps_avg += 0.002 * (d.sps_adj - d.sps_avg);
        let z = y * d.y_prev.conj();
        d.y_prev = y;
        let az = z.norm();
        if !(az > 1e-12) {
            return;
        }
        let zu = z / az;
        let th = 0.5 * f64::from((-(zu * zu)).arg());
        let kf = if d.locked { 0.008 } else { 0.02 };
        d.fd += kf * th * SYMBOL_RATE / (2.0 * PI);
        d.th_avg = 0.95 * d.th_avg + 0.05 * th;
        d.var = 0.995 * d.var + 0.005 * th * th;
        let zr = zu * Complex32::from_polar(1.0, -d.th_avg as f32);
        let bit = u8::from(zr.im > 0.0);
        self.frame_bit(i, bit);
    }

    fn dec_sample(&mut self, i: usize, s: Complex32) {
        {
            let d = &mut self.dec[i];
            d.level_db = 0.999 * d.level_db + 0.001 * (10.0 * (s.norm_sqr() + 1e-20).log10());
            if d.state == DecState::Acquiring {
                d.acq.push(s);
                if d.acq.len() >= ACQ_N {
                    self.acquire(i);
                }
                return;
            }
        }
        let sps = self.sps;
        let fs1 = self.fs1;
        let d = &mut self.dec[i];
        d.ph_b -= 2.0 * PI * d.fd / fs1;
        if d.ph_b.abs() > PI {
            d.ph_b = ieee_rem(d.ph_b, 2.0 * PI);
        }
        let mut s = s * Complex32::from_polar(1.0, d.ph_b as f32);
        d.pw = 0.995 * d.pw + 0.005 * s.norm_sqr();
        s /= d.pw.max(1e-20).sqrt();
        let r = d.rrc.push(s).unwrap_or_default();
        d.hist[(d.n_s.rem_euclid(HIST as i64)) as usize] = r;
        d.n_s += 1;
        let mut guard = 0;
        while self.dec[i].t_next <= self.dec[i].n_s as f64 - 2.0
            && self.dec[i].state >= DecState::Tracking
            && guard < 8
        {
            guard += 1;
            let t = self.dec[i].t_next;
            let y = Self::interp(&self.dec[i], t);
            let m = Self::interp(&self.dec[i], t - sps / 2.0);
            self.symbol_out(i, y, m);
            let d = &mut self.dec[i];
            if d.t_next <= t {
                d.t_next = t + sps;
            }
            // far behind (a stall): jump to now
            if d.t_next < d.n_s as f64 - HIST as f64 / 2.0 {
                d.t_next = d.n_s as f64;
            }
        }
        let tn = self.now();
        let d = &mut self.dec[i];
        if d.state == DecState::Tracking && tn - d.start_track > 3.5 {
            d.attempts += 1;
            if d.attempts >= 3 {
                self.release(i, true);
            } else {
                d.state = DecState::Acquiring;
                d.acq.clear();
            }
        } else if d.state == DecState::Locked && tn - d.last_good > 5.0 {
            d.locked = false;
            d.state = DecState::Tracking;
            d.start_track = tn;
            d.sync_lost += 1;
        }
        if self.dec[i].state >= DecState::Tracking && self.dec[i].fd.abs() > 11e3 {
            self.release(i, false);
        }
    }

    fn feed_one(&mut self, x: Complex32) {
        self.detect_feed(x);
        for i in 0..CHANNELS {
            if self.dec[i].state == DecState::Free {
                continue;
            }
            let d = &mut self.dec[i];
            let v = Complex64::new(f64::from(x.re), f64::from(x.im)) * d.rot_a;
            d.rot_a *= d.step_a;
            d.rot_n += 1;
            if d.rot_n >= 4096 {
                d.rot_a /= d.rot_a.norm();
                d.rot_n = 0;
            }
            let mut a = Complex32::new(v.re as f32, v.im as f32);
            if let Some(fa) = d.fa.as_mut() {
                match fa.push(a) {
                    Some(y) => a = y,
                    None => continue,
                }
            }
            let Some(b) = d.fb.push(a) else { continue };
            self.dec_sample(i, b);
        }
        self.n_in += 1;
    }

    fn dedupe(&mut self) {
        for i in 0..CHANNELS {
            for j in i + 1..CHANNELS {
                let (a, b) = (&self.dec[i], &self.dec[j]);
                if a.state < DecState::Tracking || b.state < DecState::Tracking {
                    continue;
                }
                if (a.fc + a.fd - b.fc - b.fd).abs() < 3e3 {
                    let k = if a.pkt_ok >= b.pkt_ok { j } else { i };
                    self.release(k, false);
                }
            }
        }
        for i in self.max_ch..CHANNELS {
            if self.dec[i].state != DecState::Free {
                self.release(i, false);
            }
        }
    }

    fn publish(&mut self, out: &mut RxOutput) {
        let now = self.now();
        let chans = self.channels();
        for (i, d) in self.dec.iter().enumerate() {
            for s in self.sats.values_mut() {
                if s.chan == i as i32 && (d.state == DecState::Free || d.sat != s.id) {
                    s.chan = -1;
                }
            }
        }
        let st = |s: DecState| match s {
            DecState::Free => "free",
            DecState::Acquiring => "acquiring",
            DecState::Tracking => "tracking",
            DecState::Locked => "frame lock",
        };
        out.tables.push(TableOut {
            key: "channels".into(),
            title: "Orbcomm decoders".into(),
            columns: [
                "Decoder",
                "State",
                "MHz",
                "Doppler Hz",
                "SNR dB",
                "Satellite",
                "Clock ppm",
                "Packets",
                "Bad",
                "Frames",
            ]
            .map(String::from)
            .to_vec(),
            rows: chans
                .iter()
                .enumerate()
                .filter(|(_, c)| c.state != DecState::Free)
                .map(|(i, c)| {
                    vec![
                        i.to_string(),
                        st(c.state).into(),
                        format!("{:.4}", c.freq_hz / 1e6),
                        format!("{:+.0}", c.doppler_hz),
                        format!("{:.1}", c.snr_db),
                        if c.sat >= 0 {
                            c.sat.to_string()
                        } else {
                            String::new()
                        },
                        format!("{:+.0}", c.clock_ppm),
                        c.pkt_ok.to_string(),
                        c.pkt_bad.to_string(),
                        c.frames.to_string(),
                    ]
                })
                .collect(),
        });
        let list = |v: &[f64]| {
            v.iter()
                .map(|f| format!("{f:.4}"))
                .collect::<Vec<_>>()
                .join(" ")
        };
        out.tables.push(TableOut {
            key: "satellites".into(),
            title: "Orbcomm satellites".into(),
            columns: [
                "Satellite",
                "MHz",
                "Doppler Hz",
                "SNR dB",
                "Lat",
                "Lon",
                "Alt km",
                "Incl",
                "Period min",
                "Packets",
                "Bad",
                "Frames",
                "Heard s ago",
                "Downlinks MHz",
                "Uplinks MHz",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .sats
                .values()
                .map(|s| {
                    vec![
                        s.id.to_string(),
                        format!("{:.4}", s.freq_hz / 1e6),
                        format!("{:+.0}", s.doppler_hz),
                        format!("{:.1}", s.snr_db),
                        if s.has_pos {
                            format!("{:.2}", s.lat)
                        } else {
                            String::new()
                        },
                        if s.has_pos {
                            format!("{:.2}", s.lon)
                        } else {
                            String::new()
                        },
                        if s.has_pos {
                            format!("{:.0}", s.alt_km)
                        } else {
                            String::new()
                        },
                        if s.has_elements {
                            format!("{:.2}", s.incl_deg)
                        } else {
                            String::new()
                        },
                        if s.has_elements {
                            format!("{:.2}", s.period_min)
                        } else {
                            String::new()
                        },
                        s.packets.to_string(),
                        s.bad.to_string(),
                        s.frames.to_string(),
                        format!("{:.0}", now - s.last_heard),
                        list(&s.downlinks_mhz),
                        list(&s.uplinks_mhz),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "types".into(),
            title: "Orbcomm packet types".into(),
            columns: vec!["Type".into(), "Count".into()],
            rows: (0..TYPE_SLOTS)
                .map(|k| {
                    let t = [
                        PktType::Sync,
                        PktType::Message,
                        PktType::Uplink,
                        PktType::Downlink,
                        PktType::Ephemeris,
                        PktType::Elements,
                        PktType::Network,
                        PktType::Fill,
                        PktType::Other,
                    ][k];
                    vec![type_label(t).into(), self.type_count[k].to_string()]
                })
                .collect(),
        });
    }

    fn flush(&mut self, out: &mut RxOutput) {
        out.decodes.append(&mut self.decodes);
        if !self.log.is_empty() {
            out.text.push(TextOut {
                channel: "packets".into(),
                text: std::mem::take(&mut self.log),
            });
        }
    }
}

impl Receiver for OrbcommRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let pub_n = (PUB_SEC * self.r) as u64;
        let mut p = 0.0f64;
        for &x in iq {
            let x = clean(x);
            p += f64::from(x.norm_sqr());
            self.feed_one(x);
            if self.n_in.is_multiple_of(HOUSE) {
                self.dedupe();
            }
            if self.n_in >= self.next_pub {
                self.next_pub = self.n_in + pub_n;
                self.publish(out);
            }
        }
        if !iq.is_empty() {
            self.level = 0.9 * self.level + 0.1 * p / iq.len() as f64;
        }
        self.flush(out);
    }

    fn status(&self) -> RxStatus {
        let ch = self.channels();
        let locked: Vec<&OrbcommChannel> =
            ch.iter().filter(|c| c.state == DecState::Locked).collect();
        let text = if locked.is_empty() {
            if ch.iter().any(|c| c.state != DecState::Free) {
                "downlink found, looking for frames".to_owned()
            } else {
                "searching 137.2 - 137.8 MHz for downlinks".to_owned()
            }
        } else {
            let s: Vec<String> = locked
                .iter()
                .map(|c| {
                    format!(
                        "sat {} {:.4} MHz {:+.0} Hz",
                        c.sat,
                        c.freq_hz / 1e6,
                        c.doppler_hz
                    )
                })
                .collect();
            format!("{}; {} messages", s.join(", "), self.messages)
        };
        RxStatus {
            locked: !locked.is_empty(),
            level_db: db(self.level) as f32,
            snr_db: ch
                .iter()
                .filter(|c| c.state >= DecState::Tracking)
                .map(|c| c.snr_db)
                .reduce(f32::max),
            text,
            decodes: self.blocks_ok,
        }
    }

    fn reset(&mut self) {
        let (c, m) = (self.center, self.max_ch);
        *self = OrbcommRx::new(self.r);
        self.center = c;
        self.max_ch = m;
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::int(
            "max_channels",
            "Downlinks at once",
            self.max_ch as i64,
            1,
            CHANNELS as i64,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> onair_core::Result<()> {
        match key {
            "max_channels" => match value.trim().parse::<usize>() {
                Ok(n @ 1..=CHANNELS) => {
                    self.max_ch = n;
                    Ok(())
                }
                _ => Err(onair_core::Error::Format(format!(
                    "max_channels: \"{value}\" is not 1 or 2"
                ))),
            },
            _ => Err(onair_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            ))),
        }
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let c = center + offset;
        self.center = if c.is_finite() && center > 0.0 {
            c
        } else {
            0.0
        };
    }
}
