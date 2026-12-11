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
use rusty_air_sdr_core::{
    Complex32, Decode, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::VecDeque;

mod analysis;
mod detect;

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
                        return Err(rusty_air_sdr_core::Error::Format(format!(
                            "not a yes / no value: \"{value}\""
                        )));
                    }
                };
                Ok(())
            }
            _ => Err(rusty_air_sdr_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            ))),
        }
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let c = center + offset;
        self.center_hz = if c.is_finite() && c > 0.0 { c } else { 0.0 };
    }
}
