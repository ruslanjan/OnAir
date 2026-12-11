// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DCR, Japan's digital convenience radio (ARIB STD-T98 volume 3), port of `core/src/x40/x40_dcr.cpp` and `dcr_plan.h`. The
//! physical layer is NXDN48's (2400 symbols/s 4-level FSK, sync 0xCDF59, PN9, the K = 5 code and CRCs, see `nxdn.rs`) at
//! ±315 / ±945 Hz; above it the 8-symbol RICH, the SACCH message (user code, manufacturer, call type), the PICH call sign
//! and the TCH data blocks. The channel is filtered, FM-demodulated, resampled to 48 kHz, matched-filtered and the sync
//! word found by correlation. When the span holds two or more channels of the 351 MHz plan and the tuning is known, every
//! channel is watched for energy and a decoder is started on each active one (scan). Receive only; voice is counted, not played.

use crate::common::*;
use crate::nxdn::{self, Ch, FRAME_SYM, FSW, FSW_SYM, PAYLOAD_SYM};
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::sync::OnceLock;

pub const ID: ModeId = ModeId("dcr");
pub const RATE: f64 = 250_000.0;

const KFS: f64 = 48_000.0;
const YMASK: i64 = 32767;
const UNIT_HZ: f64 = 315.0;
const SPS: i64 = 20;
const SD: i64 = 2 * SPS;

// ---- helpers ----

fn pearson(v: &[f32], s: &[i32]) -> f32 {
    let n = v.len() as f64;
    let mv = v.iter().map(|&x| x as f64).sum::<f64>() / n;
    let ms = s.iter().map(|&x| x as f64).sum::<f64>() / n;
    let (mut c, mut a, mut b) = (0.0, 0.0, 0.0);
    for (x, y) in v.iter().zip(s) {
        let (x, y) = (*x as f64 - mv, *y as f64 - ms);
        c += x * y;
        a += x * x;
        b += y * y;
    }
    if a > 0.0 && b > 0.0 {
        (c / (a * b).sqrt()) as f32
    } else {
        0.0
    }
}

/// v = g * s + d
fn ls_fit(v: &[f32], s: &[i32]) -> (f64, f64) {
    let n = v.len() as f64;
    let mv = v.iter().map(|&x| x as f64).sum::<f64>() / n;
    let ms = s.iter().map(|&x| x as f64).sum::<f64>() / n;
    let (mut c, mut a) = (0.0, 0.0);
    for (x, y) in v.iter().zip(s) {
        c += (*y as f64 - ms) * (*x as f64 - mv);
        a += (*y as f64 - ms).powi(2);
    }
    let g = if a > 0.0 { c / a } else { 0.0 };
    (g, mv - g * ms)
}

fn nearest_level(v: f64) -> i32 {
    if v >= 2.0 {
        3
    } else if v >= 0.0 {
        1
    } else if v >= -2.0 {
        -1
    } else {
        -3
    }
}

fn hex_of(bits: &[u8]) -> String {
    bits.chunks(8)
        .map(|c| {
            let v = (0..8).fold(0u8, |v, k| v << 1 | c.get(k).copied().unwrap_or(0));
            format!("{v:02X}")
        })
        .collect()
}

// ---- one channel ----

#[derive(Clone, Copy, Default)]
pub struct Stats {
    frames: u64,
    sacch_ok: u64,
    sacch_bad: u64,
    rich_bad: u64,
    pich_ok: u64,
    data_ok: u64,
    data_bad: u64,
    voice_frames: u64,
    calls: u64,
    syncs: u64,
    bursts: u64,
    ber_pct: f64,
    snr_db: f64,
    cfo_hz: f64,
    dev_hz: f64,
    inverted: bool,
}

#[derive(Clone, Default)]
struct Call {
    active: bool,
    uc: u32,
    mfr: u32,
    comm: u32,
    start: f64,
    last: f64,
    frames: u32,
    voice: u32,
    err_bits: f64,
    all_bits: f64,
    csm: String,
}

#[derive(PartialEq, Clone, Copy)]
enum Mode {
    Search,
    Track,
}

struct Chain {
    y: Vec<f32>,
    yn: i64,
    mode: Mode,
    cand_n: i64,
    cand_r: f32,
    fs: i64,
    decoded: bool,
    g: f64,
    d: f64,
    miss: u32,
    bad: u32,
    sh: Vec<f32>,
    shist: Vec<f32>,
    sh_pos: usize,
}

impl Chain {
    fn new() -> Self {
        let n = (2 * SD + 1) as usize;
        let lpf = 0.625 * 2400.0;
        let mut sh = vec![0f32; n];
        let mut sum = 0.0;
        for (k, v) in sh.iter_mut().enumerate() {
            let t = k as f64 - SD as f64;
            let x = 2.0 * lpf / KFS * t;
            let sc = if t == 0.0 {
                1.0
            } else {
                (PI * x).sin() / (PI * x)
            };
            let w = 0.42
                + 0.5 * (PI * t / (SD + 1) as f64).cos()
                + 0.08 * (2.0 * PI * t / (SD + 1) as f64).cos();
            *v = (sc * w) as f32;
            sum += *v as f64;
        }
        sh.iter_mut().for_each(|v| *v /= sum as f32);
        Chain {
            y: vec![0.0; (YMASK + 1) as usize],
            yn: 0,
            mode: Mode::Search,
            cand_n: -1,
            cand_r: 0.0,
            fs: 0,
            decoded: false,
            g: 1.0,
            d: 0.0,
            miss: 0,
            bad: 0,
            sh,
            shist: vec![0.0; 2 * n],
            sh_pos: 0,
        }
    }
    fn init(&mut self) {
        self.shist.fill(0.0);
        self.sh_pos = 0;
        self.y.fill(0.0);
        self.yn = 0;
        self.mode = Mode::Search;
        self.cand_n = -1;
        self.cand_r = 0.0;
        self.miss = 0;
        self.bad = 0;
        self.decoded = false;
    }
    fn push(&mut self, f: f32) {
        let n = self.sh.len();
        self.shist[self.sh_pos] = f;
        self.shist[self.sh_pos + n] = f;
        self.sh_pos = (self.sh_pos + 1) % n;
        let x = &self.shist[self.sh_pos..self.sh_pos + n];
        let acc: f32 = x.iter().zip(self.sh.iter().rev()).map(|(a, b)| a * b).sum();
        self.y[(self.yn & YMASK) as usize] = acc;
        self.yn += 1;
    }
    fn at(&self, i: i64) -> f32 {
        self.y[((i + SD) & YMASK) as usize]
    }
    fn fsw_at(&self, e: i64) -> [f32; FSW_SYM] {
        let mut v = [0f32; FSW_SYM];
        for (k, x) in v.iter_mut().enumerate() {
            *x = self.at(e - (FSW_SYM - 1 - k) as i64 * SPS);
        }
        v
    }
}

struct DcrChan {
    tag: String,
    fs: f64,
    off: f64,
    ph: f64,
    fd: f64,
    step: f64,
    t0: f64,
    nd: u64,
    dec: Decimator,
    nh: Vec<f32>,
    nhist: Vec<C32>,
    n_pos: usize,
    afc_hz: f64,
    rot: (f64, f64),
    rot_step: (f64, f64),
    rot_n: u32,
    prev_z: C32,
    have_f: bool,
    f_prev: f32,
    in_idx: i64,
    pos: f64,
    lvl: f64,
    chain: Chain,
    st: Stats,
    last_good: f64,
    err_bits: f64,
    all_bits: f64,
    rich: u8,
    have_rich: bool,
    asm_bits: [u8; 72],
    asm_type: u32,
    asm_got: usize,
    asm_rem: u32,
    asm_on: bool,
    call: Call,
    last_uc: i64,
    last_csm: String,
    pending_csm: String,
    shown_csm: String,
    last_mfr_key: String,
    last_data: String,
    conf_key: String,
    conf_sec: f64,
    shown_csm_sec: f64,
    last_idle_sec: f64,
    last_mfr_sec: f64,
    last_data_sec: f64,
}

mod chan;
mod dec;
mod frame;
mod generator;
mod plan;
pub use dec::*;
pub use generator::*;
pub use plan::*;

#[cfg(test)]
mod tests;
