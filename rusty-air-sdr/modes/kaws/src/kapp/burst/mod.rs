// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAPP burst receiver, ported from `core/src/kapp/kapp_rx.cpp` (at 4 samples per symbol instead of 8).
//!
//! Matched RRC filter -> preamble search (each Zadoff-Chu half correlated on its own, so a carrier offset does not move the peak; beyond the +-315 Hz
//! one half tolerates, blocks of 8 symbols whose powers are added find it up to +-5 kHz) -> timing by interpolation -> carrier offset from the two
//! halves -> header (4 repeats combined, Viterbi, CRC-16, a few trial offsets) -> fine offset, phase, gain and SNR from the 942 known symbols ->
//! pilot tracking of the residual frequency, phase and gain -> per block soft demapping, LDPC, CRC-16.

use super::frame::{
    self, BLOCK_N, HDR_CODED, HDR_INFO, HDR_SYMS, PILOT_GROUP, PILOT_PERIOD, PRE_SYMS, SPS,
    SYM_RATE, ZC_LEN,
};
use num_complex::{Complex32, Complex64};
use rusty_air_sdr_mode_kaal::kris::{self, Demapper};
use std::f64::consts::PI;

type Cd = Complex64;

#[derive(Clone, Debug, Default)]
pub struct RxBurst {
    pub callsign: String,
    pub profile: usize,
    pub seq: u32,
    pub flags: u32,
    pub n_blocks: usize,
    pub block_ok: Vec<bool>,
    pub payload: Vec<u8>,
    pub snr_db: f32,
    pub cfo_hz: f32,
    pub symbols: Vec<Complex32>,
}

impl RxBurst {
    pub fn is_ack(&self) -> bool {
        self.flags & frame::FLAG_ACK != 0
    }
    pub fn blocks_ok(&self) -> usize {
        self.block_ok.iter().filter(|&&b| b).count()
    }
}

#[derive(Clone, Debug, Default)]
pub struct Stats {
    pub detections: u64,
    pub header_ok: u64,
    pub header_fail: u64,
    pub bursts: u64,
    pub blocks_ok: u64,
    pub blocks_bad: u64,
}

const DETECT_TH: f32 = 0.16;
const BLK: usize = 8;
const NBLK: usize = PRE_SYMS / BLK; // 31
const HALF_BLK: usize = ZC_LEN / BLK; // 15
/// Longest wait for a payload (a 1 s burst) plus margin, in samples: beyond it the buffer is not allowed to grow.
const MAX_BUF: usize = (1.3 * frame::RATE) as usize;

pub struct BurstRx {
    taps: Vec<f32>,
    zc: [Vec<Complex32>; 2],
    zc_e: [f64; 2],
    raw: Vec<Complex32>,
    mf: Vec<Complex32>,
    cs: Vec<f64>,
    scan: usize,
    have_peak: bool,
    peak: usize,
    frac: f64,
    wh: f64,
    need_mf: usize,
    pub stats: Stats,
}

impl Default for BurstRx {
    fn default() -> Self {
        Self::new()
    }
}

impl BurstRx {
    pub fn new() -> Self {
        let taps: Vec<f32> = frame::rrc_shape().iter().map(|v| v / SPS as f32).collect();
        let zc = [kris::zadoff_chu(41, ZC_LEN), kris::zadoff_chu(86, ZC_LEN)];
        let e = |z: &Vec<Complex32>| z.iter().map(|v| f64::from(v.norm_sqr())).sum::<f64>();
        let zc_e = [e(&zc[0]), e(&zc[1])];
        BurstRx {
            taps,
            zc,
            zc_e,
            raw: Vec::new(),
            mf: Vec::new(),
            cs: Vec::new(),
            scan: 0,
            have_peak: false,
            peak: 0,
            frac: 0.0,
            wh: 0.0,
            need_mf: 0,
            stats: Stats::default(),
        }
    }

    pub fn reset(&mut self) {
        *self = BurstRx::new();
    }

    /// Samples at frame::RATE; decoded bursts are appended to `out`.
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<RxBurst>) {
        self.raw.extend(x.iter().map(|v| {
            if v.re.is_finite() && v.im.is_finite() {
                *v
            } else {
                Complex32::new(0.0, 0.0)
            }
        }));
        self.extend_filter();
        loop {
            if !self.have_peak && !self.scan_for_peak() {
                break;
            }
            if self.mf.len() < self.need_mf {
                if self.raw.len() > MAX_BUF + self.scan {
                    // never complete: give the peak up
                    self.have_peak = false;
                    self.scan = self.peak + 10;
                    continue;
                }
                break;
            }
            if let Some(b) = self.decode_at_peak() {
                out.push(b);
            }
            if !self.have_peak {
                self.trim();
            }
        }
        self.trim();
    }

    fn trim(&mut self) {
        let l = self.taps.len();
        let keep = self.scan.saturating_sub(2 * l);
        if keep < 65536 || self.have_peak {
            return;
        }
        let keep = keep.min(self.mf.len());
        self.raw.drain(..keep);
        self.mf.drain(..keep);
        self.cs.drain(..keep);
        self.scan -= keep;
    }
}

fn c64(v: Complex32) -> Cd {
    Cd::new(f64::from(v.re), f64::from(v.im))
}

mod decode;
mod search;
