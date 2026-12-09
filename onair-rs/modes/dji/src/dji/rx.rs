// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DJI drone receiver (port of `core/src/dji/dji_rx.cpp`). Receive only; the encrypted video link is never decoded.
//!
//! A power envelope in 10 us steps against a running noise floor cuts the input into bursts. Each burst's spectrum (1024-point
//! FFTs, the idle noise spectrum taken off) gives up to three signals 3 MHz or wider; each is mixed to the centre, resampled to
//! 15.36 Msps (30.72 for a wide one), its on-time measured and its cyclic-prefix correlation (OFDM-likeness at 15 kHz spacing)
//! taken. Bursts are gathered into tracks by frequency and width, and a track is classified from its width, burst period,
//! duty cycle and OFDM-likeness as OcuSync-like, Lightbridge-like or unknown wideband OFDM: a guess from the signal's shape,
//! with a confidence. A burst of DroneID's length and width is handed to the DroneID receiver (proto.rs): when its two
//! Zadoff-Chu symbols are found and the CRC-24 holds, the drone's serial number, position, home point and pilot position are
//! read as sent in the clear.

use super::dsp::{Fft, Resampler, mix_in_place};
use super::proto::{self, DroneId};
use super::{ID, RATE};
use crate::util::{clean, fmt_lat, fmt_lon};
use onair_core::{
    Complex32, Decode, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::VecDeque;

const BIN_SEC: f64 = 10e-6;
const PAD_SEC: f64 = 120e-6;
const MAX_BURST_SEC: f64 = 5e-3;
const PSD: usize = 1024;
const MIN_BW_MHZ: f64 = 3.0;
const TRACKS_MAX: usize = 24;
const DRONES_MAX: usize = 50;
const TABLE_SEC: f64 = 0.5;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Default)]
pub enum Class {
    #[default]
    Other,
    UnknownOfdm,
    Lightbridge,
    Ocusync,
    DroneId,
}

impl Class {
    pub fn name(self) -> &'static str {
        match self {
            Class::DroneId => "DJI DroneID",
            Class::Ocusync => "DJI OcuSync-like",
            Class::Lightbridge => "Lightbridge-like",
            Class::UnknownOfdm => "unknown wideband OFDM",
            Class::Other => "other wideband (not OFDM-like)",
        }
    }
}

/// A signal track: bursts at one frequency and width.
#[derive(Clone, Debug, Default)]
pub struct Track {
    pub id: u32,
    pub first_sec: f64,
    pub last_sec: f64,
    pub offset_hz: f64,
    pub bw_mhz: f64,
    pub clipped: bool,
    pub bursts: u64,
    pub level_db: f32,
    pub snr_db: f32,
    pub period_ms: f64,
    pub period_q: f32,
    pub duty: f32,
    pub dur_us: f64,
    pub ofdm: f32,
    pub cls: Class,
    pub conf: f32,
    pub zc: bool,
    pub decoded: u64,
    pub failed: u64,
    pub note: String,
    obs: VecDeque<(f64, f64, f32)>,
}

impl Track {
    fn allow_decode(&self) -> bool {
        self.zc || self.period_ms == 0.0 || self.period_ms > 50.0
    }
}

#[derive(Clone, Debug)]
struct Drone {
    last: DroneId,
    packets: u64,
    last_sec: f64,
    snr_db: f32,
    freq_mhz: f64,
}

fn db10(v: f64) -> f64 {
    10.0 * v.max(1e-20).log10()
}

fn median(mut v: Vec<f64>) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

/// The DroneID frequencies noted in the public write-ups (MHz).
fn near_drone_id_freq(mhz: f64) -> bool {
    [
        2399.5, 2414.5, 2429.5, 2444.5, 2459.5, 5756.5, 5776.5, 5796.5,
    ]
    .iter()
    .any(|v| (mhz - v).abs() < 3.0)
}

fn band_of(mhz: f64) -> &'static str {
    if (2400.0..=2483.5).contains(&mhz) {
        "2.4 GHz"
    } else if (5725.0..=5850.0).contains(&mhz) {
        "5.8 GHz"
    } else if (5150.0..=5350.0).contains(&mhz) {
        "5.2 GHz"
    } else {
        ""
    }
}

/// OFDM-likeness: the cyclic prefix repeats the end of every symbol, so the product of a sample and the one a symbol length
/// later, over the prefix, adds up over symbols at the right alignment whatever the carrier offset. 0 for noise, up to 1.
pub fn cp_metric(x: &[Complex32], nfft: usize, cp: usize) -> f32 {
    let p = nfft + cp;
    let n = x.len();
    if n < nfft + 4 * p {
        return 0.0;
    }
    let len = n - nfft;
    let mut pre = vec![Complex32::default(); len + 1];
    let mut en = vec![0f32; len + 1];
    for i in 0..len {
        pre[i + 1] = pre[i] + x[i] * x[i + nfft].conj();
        en[i + 1] = en[i] + 0.5 * (x[i].norm_sqr() + x[i + nfft].norm_sqr());
    }
    let mut best = 0.0f32;
    for tau in 0..2 * p {
        let (mut num, mut den, mut m) = (0.0f32, 0.0f32, 0);
        for i in 0..8 {
            let a = tau + i * p;
            if a + cp > len {
                break;
            }
            num += (pre[a + cp] - pre[a]).norm();
            den += en[a + cp] - en[a];
            m += 1;
        }
        if m >= 3 && den > 0.0 {
            best = best.max(num / den);
        }
    }
    best
}

pub struct DjiReceiver {
    fs: f64,
    center_hz: f64,
    decode_id: bool,
    bin_len: usize,
    ring: Vec<Complex32>,
    total: u64,
    bin_sum: f64,
    bin_n: usize,
    nf: f64,
    nf_ready: bool,
    warm: Vec<f64>,
    in_burst: bool,
    burst_start: u64,
    off_bins: u32,
    pending: VecDeque<(u64, u64)>,
    noise_psd: Vec<f64>,
    noise_blocks: u32,
    next_noise_at: u64,
    fft: Fft,
    hann: Vec<f32>,
    rs_narrow: Resampler,
    rs_wide: Resampler,
    tracks: Vec<Track>,
    next_track_id: u32,
    drones: Vec<Drone>,
    bursts_total: u64,
    bursts_ofdm: u64,
    ok: u64,
    bad: u64,
    last_id_sec: f64,
    last_snr: f32,
    next_table: f64,
    dirty: bool,
}

impl Default for DjiReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl DjiReceiver {
    pub fn new() -> Self {
        Self::with_rate(RATE)
    }

    /// A receiver for input at `rate` (16 Msps or more).
    pub fn with_rate(rate: f64) -> Self {
        let fs = rate.max(16e6);
        DjiReceiver {
            fs,
            center_hz: 0.0,
            decode_id: true,
            bin_len: ((fs * BIN_SEC).round() as usize).max(32),
            ring: vec![Complex32::default(); (0.012 * fs) as usize + 4096],
            total: 0,
            bin_sum: 0.0,
            bin_n: 0,
            nf: 0.0,
            nf_ready: false,
            warm: Vec::new(),
            in_burst: false,
            burst_start: 0,
            off_bins: 0,
            pending: VecDeque::new(),
            noise_psd: vec![0.0; PSD],
            noise_blocks: 0,
            next_noise_at: 0,
            fft: Fft::new(PSD),
            hann: (0..PSD)
                .map(|i| {
                    (0.5 - 0.5 * (std::f64::consts::TAU * (i as f64 + 0.5) / PSD as f64).cos())
                        as f32
                })
                .collect(),
            rs_narrow: Resampler::new(fs, proto::FS, 7.0e6),
            rs_wide: Resampler::new(fs, 2.0 * proto::FS, (0.46 * fs).min(14.0e6)),
            tracks: Vec::new(),
            next_track_id: 1,
            drones: Vec::new(),
            bursts_total: 0,
            bursts_ofdm: 0,
            ok: 0,
            bad: 0,
            last_id_sec: -1e9,
            last_snr: 0.0,
            next_table: TABLE_SEC,
            dirty: false,
        }
    }

    fn now(&self) -> f64 {
        self.total as f64 / self.fs
    }

    fn reset_detector(&mut self) {
        self.bin_sum = 0.0;
        self.bin_n = 0;
        self.nf = 0.0;
        self.nf_ready = false;
        self.warm.clear();
        self.in_burst = false;
        self.off_bins = 0;
        self.pending.clear();
        self.noise_psd = vec![0.0; PSD];
        self.noise_blocks = 0;
        self.next_noise_at = 0;
    }

    fn copy_out(&self, from: u64, n: usize) -> Vec<Complex32> {
        let r = self.ring.len() as u64;
        (0..n as u64)
            .map(|i| self.ring[((from + i) % r) as usize])
            .collect()
    }

    fn process_bin(&mut self, p: f64, end: u64) {
        if !self.nf_ready {
            self.warm.push(p);
            if self.warm.len() >= 64 {
                self.warm.sort_by(f64::total_cmp);
                let h = self.warm.len() / 2;
                self.nf = self.warm[..h].iter().sum::<f64>() / h as f64 * 1.1;
                self.nf_ready = true;
            }
            return;
        }
        let bl = self.bin_len as u64;
        if !self.in_burst {
            if p > self.nf * 2.5 {
                self.in_burst = true;
                self.off_bins = 0;
                self.burst_start = end.saturating_sub(bl);
            } else if p < self.nf * 0.6 {
                self.nf += 0.2 * (p - self.nf);
            } else if p < self.nf * 1.6 {
                self.nf += 0.01 * (p - self.nf);
            } else {
                self.nf += 1e-4 * (p - self.nf);
            }
        } else {
            if p < self.nf * 1.8 {
                self.off_bins += 1;
            } else {
                self.off_bins = 0;
            }
            if self.off_bins >= 3 {
                self.in_burst = false;
                let e = end.saturating_sub(3 * bl);
                if e > self.burst_start + 2 * bl {
                    self.pending.push_back((self.burst_start, e));
                }
            } else if (end - self.burst_start) as f64 > MAX_BURST_SEC * self.fs {
                // a continuous signal: close it, and take it for the floor from now on
                self.in_burst = false;
                self.pending.push_back((self.burst_start, end));
                self.nf = self.nf.max(p * 0.9);
            }
        }
        if self.nf <= 0.0 {
            self.nf = 1e-20;
        }
    }

    fn noise_block(&mut self) {
        if self.in_burst || !self.pending.is_empty() || !self.nf_ready {
            return;
        }
        if self.total < self.next_noise_at || self.total < PSD as u64 {
            return;
        }
        self.next_noise_at = self.total + (0.0005 * self.fs) as u64;
        let mut blk = self.copy_out(self.total - PSD as u64, PSD);
        let p: f64 = blk.iter().map(|v| f64::from(v.norm_sqr())).sum();
        if p / PSD as f64 > self.nf * 1.5 {
            return;
        }
        for (v, h) in blk.iter_mut().zip(&self.hann) {
            *v *= *h;
        }
        self.fft.forward(&mut blk);
        let a = if self.noise_blocks < 16 {
            1.0 / f64::from(self.noise_blocks + 1)
        } else {
            0.05
        };
        for (np, v) in self.noise_psd.iter_mut().zip(&blk) {
            *np += a * (f64::from(v.norm_sqr()) - *np);
        }
        self.noise_blocks += 1;
    }

    /// The signals in a burst's spectrum: (offset Hz, width Hz, clipped), up to three, strongest first.
    fn measure(&mut self, seg: &[Complex32], n0: usize, n1: usize) -> Vec<(f64, f64, bool)> {
        let mut out = Vec::new();
        if self.noise_blocks < 8 || seg.len() < PSD {
            return out;
        }
        let mut pw = vec![0f64; PSD];
        let mut nseg = 0;
        let (mut a, mut b) = (n0 as i64 + 8, n1 as i64 - 8);
        if b - a < PSD as i64 {
            let mid = (a + b) / 2;
            a = mid - PSD as i64 / 2;
            b = a + PSD as i64;
        }
        a = a.min(seg.len() as i64 - PSD as i64).max(0);
        b = (seg.len() as i64).min(b.max(a + PSD as i64));
        let mut s = a;
        while s + PSD as i64 <= b && nseg < 48 {
            let mut blk: Vec<Complex32> = (0..PSD)
                .map(|i| seg[s as usize + i] * self.hann[i])
                .collect();
            self.fft.forward(&mut blk);
            for (p, v) in pw.iter_mut().zip(&blk) {
                *p += f64::from(v.norm_sqr());
            }
            nseg += 1;
            s += PSD as i64 / 2;
        }
        if nseg == 0 {
            return out;
        }
        let e: Vec<f64> = (0..PSD)
            .map(|k| {
                let src = (k + PSD / 2) % PSD;
                (pw[src] / f64::from(nseg) - self.noise_psd[src]).max(0.0)
            })
            .collect();
        let hw = 8usize;
        let mut sm = vec![0f64; PSD];
        let mut run = 0.0;
        for k in 0..PSD + hw {
            if k < PSD {
                run += e[k];
            }
            if k > 2 * hw {
                run -= e[k - 2 * hw - 1];
            }
            if k >= hw && k - hw < PSD {
                sm[k - hw] = run / (2 * hw + 1) as f64;
            }
        }
        let mut sorted = sm.clone();
        sorted.sort_by(f64::total_cmp);
        let l = sorted[(PSD as f64 * 0.97) as usize];
        if l <= 0.0 {
            return out;
        }
        let thr = l * 0.1;
        // clusters of bins above the threshold, gaps of up to 24 bins bridged
        let mut cl: Vec<(usize, usize, f64)> = Vec::new();
        let mut cur: Option<(usize, usize, f64)> = None;
        for k in 0..PSD {
            if sm[k] > thr {
                if let Some(c) = cur
                    && k - c.1 > 24
                {
                    cl.push(c);
                    cur = None;
                }
                let c = cur.get_or_insert((k, k, 0.0));
                c.1 = k;
                c.2 += sm[k];
            }
        }
        if let Some(c) = cur {
            cl.push(c);
        }
        cl.sort_by(|x, y| y.2.total_cmp(&x.2));
        let bin_w = self.fs / PSD as f64;
        for (ca, cb, _) in cl {
            if out.len() >= 3 {
                break;
            }
            let bw = (cb - ca + 1) as f64 * bin_w;
            if bw < MIN_BW_MHZ * 1e6 {
                continue;
            }
            let off = ((ca + cb) as f64 / 2.0 - (PSD / 2) as f64) * bin_w;
            out.push((off, bw, ca <= 6 || cb >= PSD - 7));
        }
        out
    }

    fn associate(&mut self, off: f64, bw: f64, t: f64) -> usize {
        let mut best = None;
        let mut bd = 1e18;
        for (i, k) in self.tracks.iter().enumerate() {
            let r = bw / (k.bw_mhz * 1e6).max(1.0);
            let d = (k.offset_hz - off).abs();
            if d < 1.5e6 && r > 0.7 && r < 1.43 && d < bd {
                bd = d;
                best = Some(i);
            }
        }
        if let Some(i) = best {
            return i;
        }
        if self.tracks.len() >= TRACKS_MAX
            && let Some(old) = self
                .tracks
                .iter()
                .enumerate()
                .min_by(|a, b| a.1.last_sec.total_cmp(&b.1.last_sec))
                .map(|x| x.0)
        {
            self.tracks.remove(old);
        }
        self.tracks.push(Track {
            id: self.next_track_id,
            first_sec: t,
            ..Track::default()
        });
        self.next_track_id += 1;
        self.tracks.len() - 1
    }

    fn classify(k: &mut Track, center_hz: f64) {
        let n = k.obs.len();
        k.period_ms = 0.0;
        k.period_q = 0.0;
        k.duty = 0.0;
        k.dur_us = median(k.obs.iter().map(|o| o.1).collect()) * 1e6;
        k.ofdm = median(k.obs.iter().map(|o| f64::from(o.2)).collect()) as f32;
        if n >= 3 {
            let d: Vec<f64> = (1..n).map(|i| k.obs[i].0 - k.obs[i - 1].0).collect();
            let m = median(d.clone());
            let good = d
                .iter()
                .filter(|&&v| {
                    let mult = ((v / m).round() as i64).max(1);
                    m > 0.0 && mult <= 8 && (v / mult as f64 - m).abs() < 0.06 * m
                })
                .count();
            k.period_ms = m * 1e3;
            k.period_q = good as f32 / d.len() as f32;
            let on: f64 = k.obs.iter().map(|o| o.1).sum();
            let span = k.obs[n - 1].0 + k.obs[n - 1].1 - k.obs[0].0;
            k.duty = if span > 0.0 {
                (on / span).min(1.0) as f32
            } else {
                0.0
            };
        }
        let bw = k.bw_mhz;
        let bw10 = (8.0..=11.8).contains(&bw);
        let bw20 = (16.0..=21.5).contains(&bw);
        let wide = k.clipped && bw >= 14.0;
        let ofdm = k.ofdm >= if bw > 12.0 { 0.6 } else { 0.35 };
        let f_ofdm = ((f64::from(k.ofdm) - 0.2) / 0.4).clamp(0.0, 1.0) as f32;
        let f_n = (n as f32 / 10.0).min(1.0);
        let mut note: String;
        if k.zc {
            k.cls = Class::DroneId;
            k.conf = if k.decoded > 0 { 0.99 } else { 0.9 };
            note = if k.decoded > 0 {
                "DroneID packet decoded (the CRC-24 passed): an identification, not a guess".into()
            } else {
                "the two DroneID Zadoff-Chu symbols were found; the packet did not pass its CRC yet"
                    .into()
            };
        } else if n >= 3 && ofdm && (bw10 || bw20 || wide) && k.period_q >= 0.6 {
            let f_bw = if bw10 || bw20 { 1.0 } else { 0.6 };
            k.conf =
                (0.15 + 0.35 * f_ofdm + 0.25 * k.period_q + 0.15 * f_bw + 0.10 * f_n).min(0.95);
            if (k.period_ms - 1.0).abs() <= 0.06 {
                k.cls = Class::Lightbridge;
                note = "OFDM bursts every 1 ms, 10 or 20 MHz wide".into();
            } else if (0.3..=25.0).contains(&k.period_ms) {
                k.cls = Class::Ocusync;
                note = "periodic OFDM bursts, 10 or 20 MHz wide, 15 kHz-type spacing".into();
            } else {
                k.cls = Class::UnknownOfdm;
                k.conf = k.conf.min(0.4);
                note = "OFDM bursts with a period outside the OcuSync / Lightbridge range".into();
            }
        } else if n >= 2 && ofdm && bw >= 5.0 {
            k.cls = Class::UnknownOfdm;
            k.conf = (0.1 + 0.3 * f_ofdm * f_n + 0.1 * k.period_q).min(0.4);
            note = "wideband OFDM-like bursts, not regular enough to tell more".into();
        } else {
            k.cls = Class::Other;
            k.conf = 0.0;
            note = if n < 3 {
                "not enough bursts yet".into()
            } else {
                "wideband bursts that do not look like 15 / 30 kHz OFDM (Wi-Fi and the like)".into()
            };
        }
        let fmhz = if center_hz > 0.0 {
            (center_hz + k.offset_hz) / 1e6
        } else {
            0.0
        };
        if k.cls != Class::DroneId
            && center_hz > 0.0
            && (8.0..=11.8).contains(&bw)
            && near_drone_id_freq(fmhz)
            && k.cls >= Class::UnknownOfdm
        {
            note += "; near a frequency reported for DroneID";
        }
        k.note = note;
    }

    fn analyze(&mut self, start: u64, end: u64, out: &mut RxOutput) {
        let pad = (PAD_SEC * self.fs) as u64;
        let oldest = self.total.saturating_sub(self.ring.len() as u64);
        let s0 = oldest.max(start.saturating_sub(pad));
        let s1 = self.total.min(end + pad);
        if s1 <= s0 + 64 || start < oldest {
            return;
        }
        let seg = self.copy_out(s0, (s1 - s0) as usize);
        let specs = self.measure(&seg, (start - s0) as usize, (end - s0) as usize);
        for sp in specs {
            self.analyze_signal(&seg, s0, sp, out);
        }
    }

    fn analyze_signal(
        &mut self,
        seg: &[Complex32],
        s0: u64,
        (off_hz, bw_hz, clipped): (f64, f64, bool),
        out: &mut RxOutput,
    ) {
        // the signal alone: mixed to the centre and filtered, at a rate that gives a whole prefix length
        let narrow = bw_hz <= 12e6;
        let ro = if narrow { proto::FS } else { 2.0 * proto::FS };
        let mut mixed = seg.to_vec();
        mix_in_place(&mut mixed, -off_hz, self.fs, 0.0);
        let n_out = (mixed.len() as f64 * ro / self.fs) as usize;
        let r = if narrow {
            &self.rs_narrow
        } else {
            &self.rs_wide
        }
        .run(&mixed, 0.0, n_out);
        // its envelope in 10 us steps: where it is on
        let eb = ((ro * BIN_SEC).round() as usize).max(16);
        let ne = r.len() / eb;
        if ne < 8 {
            return;
        }
        let env: Vec<f64> = (0..ne)
            .map(|j| {
                r[j * eb..(j + 1) * eb]
                    .iter()
                    .map(|v| f64::from(v.norm_sqr()))
                    .sum::<f64>()
                    / eb as f64
            })
            .collect();
        let mut sorted = env.clone();
        sorted.sort_by(f64::total_cmp);
        let lo = sorted[ne / 6];
        let hi = sorted[ne * 2 / 3..].iter().sum::<f64>() / (ne - ne * 2 / 3) as f64;
        if hi < 2.0 * lo || hi <= 0.0 {
            return;
        }
        let thr = lo + 0.35 * (hi - lo);
        let (mut best_a, mut best_b, mut ca, mut gap) = (-1i64, -1i64, -1i64, 0);
        for j in 0..=ne as i64 {
            let on = (j as usize) < ne && env[j as usize] > thr;
            if on {
                if ca < 0 {
                    ca = j;
                }
                gap = 0;
                if best_a < 0 || j - ca > best_b - best_a {
                    best_a = ca;
                    best_b = j;
                }
            } else if ca >= 0 {
                gap += 1;
                if gap > 2 || j == ne as i64 {
                    ca = -1;
                    gap = 0;
                }
            }
        }
        if best_a < 0 || best_b - best_a < 1 {
            return;
        }
        let dur_s = (best_b - best_a + 1) as f64 * eb as f64 / ro;
        let t = s0 as f64 / self.fs + best_a as f64 * eb as f64 / ro;
        if dur_s < 20e-6 {
            return;
        }
        let pw = env[best_a as usize..=best_b as usize].iter().sum::<f64>()
            / (best_b - best_a + 1) as f64;
        let level_db = db10(pw);
        let snr_db = db10((pw - lo).max(lo * 1e-3) / lo.max(1e-30));
        self.bursts_total += 1;
        let (o0, o1) = (
            best_a as usize * eb,
            r.len().min((best_b as usize + 1) * eb),
        );
        let mut rho = 0.0f32;
        if o1 > o0 + 1000 {
            let a = o0.saturating_sub(400);
            let nfft = (ro / 15e3).round() as usize;
            let cp = (nfft as f64 * 72.0 / 1024.0).round() as usize;
            let lim = (o1 - a).min(14 * (nfft + cp) + 2 * (nfft + cp) + nfft);
            let xs = &r[a..a + lim];
            rho = cp_metric(xs, nfft, cp).max(cp_metric(xs, nfft / 2, (cp / 2).max(2)));
        }
        if rho >= if bw_hz > 12e6 { 0.6 } else { 0.35 } {
            self.bursts_ofdm += 1;
        }
        let ki = self.associate(off_hz, bw_hz, t);
        let center = self.center_hz;
        let k = &mut self.tracks[ki];
        let a = if k.bursts > 0 { 0.2 } else { 1.0 };
        k.offset_hz += a * (off_hz - k.offset_hz);
        k.bw_mhz += a * (bw_hz / 1e6 - k.bw_mhz);
        k.clipped = clipped;
        k.bursts += 1;
        k.level_db = level_db as f32;
        k.snr_db = snr_db as f32;
        k.last_sec = t;
        k.obs.push_back((t, dur_s, rho));
        if k.obs.len() > 64 {
            k.obs.pop_front();
        }
        self.last_snr = snr_db as f32;
        self.dirty = true;
        // DroneID: a burst of its length and width (longer when something else is on at the same time), on a signal that
        // is not a fast burst train
        let dur_us = dur_s * 1e6;
        if self.decode_id
            && narrow
            && (520.0..=1500.0).contains(&dur_us)
            && (6.5e6..=11.8e6).contains(&bw_hz)
            && k.allow_decode()
        {
            let br = proto::receive_burst(&r);
            if br.zc {
                k.zc = true;
                match br.id {
                    Some(id) => {
                        k.decoded += 1;
                        self.ok += 1;
                        self.last_id_sec = t;
                        let freq = if center > 0.0 {
                            (center + k.offset_hz) / 1e6
                        } else {
                            0.0
                        };
                        let track_id = k.id;
                        let cfo = br.cfo_hz + off_hz;
                        self.drone(id, t, br.snr_db, freq, track_id, cfo, out);
                    }
                    None => {
                        k.failed += 1;
                        self.bad += 1;
                    }
                }
            }
        }
        Self::classify(&mut self.tracks[ki], center);
    }

    fn drone(
        &mut self,
        id: DroneId,
        t: f64,
        snr: f32,
        freq_mhz: f64,
        track: u32,
        cfo: f64,
        out: &mut RxOutput,
    ) {
        let mut d = Decode::new(ID, "")
            .field("serial", &id.serial)
            .field("seq", id.seq)
            .field("state", format!("0x{:04X}", id.state))
            .field("altitude_m", format!("{:.2}", id.altitude_m()))
            .field("height_m", format!("{:.2}", id.height_m()))
            .field("v_north", id.v_north)
            .field("v_east", id.v_east)
            .field("v_up", id.v_up)
            .field("yaw", id.yaw)
            .field("gps_ms", id.gps_ms)
            .field("device_type", id.device_type)
            .field("version", id.version)
            .field("duml_crc_ok", id.crc16_ok)
            .field("snr_db", format!("{snr:.1}"))
            .field("offset_hz", format!("{cfo:.0}"))
            .field("track", track);
        if !id.uuid.is_empty() {
            d = d.field("uuid", &id.uuid);
        }
        if freq_mhz > 0.0 {
            d = d
                .field("freq_mhz", format!("{freq_mhz:.2}"))
                .field("band", band_of(freq_mhz));
        }
        let mut s = format!("DroneID {}", id.serial);
        if proto::sane(id.lat(), id.lon()) {
            s += &format!(
                " {} {} alt {:.1} m height {:.1} m",
                fmt_lat(id.lat()),
                fmt_lon(id.lon()),
                id.altitude_m(),
                id.height_m()
            );
            d = d
                .field("lat", format!("{:.6}", id.lat()))
                .field("lon", format!("{:.6}", id.lon()))
                .at(id.lat(), id.lon());
        } else {
            s += " (no position)";
        }
        if proto::sane(id.home_lat(), id.home_lon()) {
            d = d
                .field("home_lat", format!("{:.6}", id.home_lat()))
                .field("home_lon", format!("{:.6}", id.home_lon()));
            s += &format!(
                ", home {} {}",
                fmt_lat(id.home_lat()),
                fmt_lon(id.home_lon())
            );
        }
        if proto::sane(id.app_lat(), id.app_lon()) {
            d = d
                .field("pilot_lat", format!("{:.6}", id.app_lat()))
                .field("pilot_lon", format!("{:.6}", id.app_lon()));
            s += &format!(
                ", pilot {} {}",
                fmt_lat(id.app_lat()),
                fmt_lon(id.app_lon())
            );
        }
        d.summary = s;
        out.decodes.push(d);
        match self.drones.iter_mut().find(|x| x.last.serial == id.serial) {
            Some(x) => {
                x.last = id;
                x.packets += 1;
                x.last_sec = t;
                x.snr_db = snr;
                x.freq_mhz = freq_mhz;
            }
            None => {
                if self.drones.len() >= DRONES_MAX
                    && let Some(old) = self
                        .drones
                        .iter()
                        .enumerate()
                        .min_by(|a, b| a.1.last_sec.total_cmp(&b.1.last_sec))
                        .map(|x| x.0)
                {
                    self.drones.remove(old);
                }
                self.drones.push(Drone {
                    last: id,
                    packets: 1,
                    last_sec: t,
                    snr_db: snr,
                    freq_mhz,
                });
            }
        }
    }

    fn tables(&mut self, out: &mut RxOutput) {
        if !self.dirty {
            return;
        }
        self.dirty = false;
        let tn = self.now();
        let mut tr: Vec<&Track> = self.tracks.iter().collect();
        tr.sort_by(|a, b| b.last_sec.total_cmp(&a.last_sec).then(a.id.cmp(&b.id)));
        let s = |v: &[&str]| v.iter().map(|x| x.to_string()).collect::<Vec<_>>();
        out.tables.push(TableOut {
            key: "dji_signals".into(),
            title: "Wideband signals (classified by shape: a guess unless DroneID was decoded)"
                .into(),
            columns: s(&[
                "Track",
                "Class",
                "Conf %",
                "MHz",
                "Offset MHz",
                "Width MHz",
                "Period ms",
                "Regular %",
                "Burst us",
                "Duty %",
                "OFDM",
                "Bursts",
                "DroneID ok",
                "SNR dB",
                "Age s",
                "Note",
            ]),
            rows: tr
                .iter()
                .map(|k| {
                    let f = if self.center_hz > 0.0 {
                        (self.center_hz + k.offset_hz) / 1e6
                    } else {
                        0.0
                    };
                    vec![
                        k.id.to_string(),
                        k.cls.name().into(),
                        format!("{:.0}", k.conf * 100.0),
                        if f > 0.0 {
                            format!("{f:.2}")
                        } else {
                            String::new()
                        },
                        format!("{:+.2}", k.offset_hz / 1e6),
                        format!("{:.1}", k.bw_mhz),
                        if k.period_ms > 0.0 {
                            format!("{:.2}", k.period_ms)
                        } else {
                            String::new()
                        },
                        format!("{:.0}", k.period_q * 100.0),
                        format!("{:.0}", k.dur_us),
                        format!("{:.0}", k.duty * 100.0),
                        format!("{:.2}", k.ofdm),
                        k.bursts.to_string(),
                        k.decoded.to_string(),
                        format!("{:.1}", k.snr_db),
                        format!("{:.1}", tn - k.last_sec),
                        k.note.clone(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "dji_drones".into(),
            title: "DJI DroneID".into(),
            columns: s(&[
                "Serial",
                "Lat",
                "Lon",
                "Alt m",
                "Height m",
                "Home lat",
                "Home lon",
                "Pilot lat",
                "Pilot lon",
                "Packets",
                "MHz",
                "SNR dB",
                "Age s",
            ]),
            rows: self
                .drones
                .iter()
                .map(|d| {
                    let id = &d.last;
                    let p = |ok: bool, v: f64| if ok { format!("{v:.6}") } else { String::new() };
                    let (a, h, ap) = (
                        proto::sane(id.lat(), id.lon()),
                        proto::sane(id.home_lat(), id.home_lon()),
                        proto::sane(id.app_lat(), id.app_lon()),
                    );
                    vec![
                        id.serial.clone(),
                        p(a, id.lat()),
                        p(a, id.lon()),
                        format!("{:.1}", id.altitude_m()),
                        format!("{:.1}", id.height_m()),
                        p(h, id.home_lat()),
                        p(h, id.home_lon()),
                        p(ap, id.app_lat()),
                        p(ap, id.app_lon()),
                        d.packets.to_string(),
                        if d.freq_mhz > 0.0 {
                            format!("{:.2}", d.freq_mhz)
                        } else {
                            String::new()
                        },
                        format!("{:.1}", d.snr_db),
                        format!("{:.1}", tn - d.last_sec),
                    ]
                })
                .collect(),
        });
    }

    /// The tracks (for the tests and the UI).
    pub fn tracks(&self) -> &[Track] {
        &self.tracks
    }
}

impl Receiver for DjiReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let rl = self.ring.len() as u64;
        for &v in iq {
            let v = clean(v);
            self.ring[(self.total % rl) as usize] = v;
            self.bin_sum += f64::from(v.norm_sqr());
            self.bin_n += 1;
            self.total += 1;
            if self.bin_n >= self.bin_len {
                let p = self.bin_sum / self.bin_n as f64;
                self.bin_sum = 0.0;
                self.bin_n = 0;
                self.process_bin(p, self.total);
                self.noise_block();
                let pad = (PAD_SEC * self.fs) as u64;
                while let Some(&(s, e)) = self.pending.front() {
                    if self.total < e + pad {
                        break;
                    }
                    self.pending.pop_front();
                    self.analyze(s, e, out);
                }
                if self.now() >= self.next_table {
                    self.next_table += TABLE_SEC;
                    self.tables(out);
                }
            }
        }
    }

    fn status(&self) -> RxStatus {
        let t = self.now();
        let top = self
            .tracks
            .iter()
            .filter(|k| t - k.last_sec < 10.0 && k.cls >= Class::UnknownOfdm)
            .max_by(|a, b| a.cls.cmp(&b.cls).then(a.conf.total_cmp(&b.conf)));
        let text = if !self.drones.is_empty() {
            format!(
                "{} DroneID packets from {} drones; {} wideband bursts",
                self.ok,
                self.drones.len(),
                self.bursts_total
            )
        } else if let Some(k) = top {
            format!(
                "{}, {:.0} MHz wide, {:.0}% (a guess from the signal shape)",
                k.cls.name(),
                k.bw_mhz,
                k.conf * 100.0
            )
        } else if self.bursts_total > 0 {
            format!(
                "{} wideband bursts, nothing DJI-like yet",
                self.bursts_total
            )
        } else {
            "listening".into()
        };
        RxStatus {
            locked: t - self.last_id_sec < 30.0,
            level_db: db10(self.nf) as f32,
            snr_db: (self.bursts_total > 0).then_some(self.last_snr),
            text,
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.reset_detector();
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::bool(
            "decode_droneid",
            "Decode DroneID",
            self.decode_id,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "decode_droneid" => {
                self.decode_id = match value.trim() {
                    "true" | "1" | "on" => true,
                    "false" | "0" | "off" => false,
                    _ => {
                        return Err(onair_core::Error::Format(format!(
                            "not a yes / no value: \"{value}\""
                        )));
                    }
                };
                Ok(())
            }
            _ => Err(onair_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            ))),
        }
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let c = center + offset;
        self.center_hz = if c.is_finite() && c > 0.0 { c } else { 0.0 };
    }
}
