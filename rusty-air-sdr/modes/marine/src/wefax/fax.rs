// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Weather fax (radiofax) on USB audio: the decoder, the synthetic test chart and the test transmission. Port of
//! core/src/marine/marine_fax.cpp.
//!
//! Facts used (fldigi src/wefax/wefax.cxx, which follows HAMFAX and ITU-T T.3 / WMO No. 386):
//!  - image width = IOC x pi cut to an integer: 576 -> 1809, 288 -> 904
//!  - start tone 300 Hz (IOC 576) or 675 Hz (IOC 288), stop tone 450 Hz (5 s), then 10 s of black
//!  - black 1500 Hz, white 2300 Hz, carrier 1900 Hz, deviation +-400 Hz
//!  - phasing line: white for the first and the last 2.5 % of the line, black in between, then one white line
//!
//! The decoder: an FM discriminator around 1900 Hz (narrow and wide low pass), running sums of the frequency so the
//! mean over any fractional interval costs two look-ups; a tone detector (start / stop tones, 10 Hz bins 200..800
//! Hz); a pulse detector that locks the line start and the line period on the phasing lines (least squares, the slant
//! comes from it); the picture lines; without start tone and phasing the line period is found by correlating the
//! signal with itself one line later and the picture is rolled to its frame.

use std::collections::VecDeque;
use std::f64::consts::PI;

mod chart;
mod free;
mod lines;
mod sync;

pub use chart::*;

pub const BLACK_HZ: f64 = 1500.0;
pub const WHITE_HZ: f64 = 2300.0;
const CENTRE_HZ: f64 = 1900.0;
const WIDE_SNR_DB: f64 = 22.0;
const LPM_CHOICES: [i32; 6] = [60, 90, 100, 120, 180, 240];
const BINS: usize = 61;
const REF_K: i64 = 8;
const REF_R: i64 = 8;

/// Image width for an index of cooperation: IOC x pi, cut to a whole number (576 -> 1809, 288 -> 904).
pub fn image_width(ioc: i32) -> usize {
    if ioc > 0 {
        (f64::from(ioc) * PI) as usize
    } else {
        0
    }
}

fn bessel0(x: f64) -> f64 {
    let (mut s, mut t) = (1.0, 1.0);
    for k in 1..40 {
        let q = x / (2.0 * f64::from(k));
        t *= q * q;
        s += t;
        if t < 1e-12 * s {
            break;
        }
    }
    s
}

/// Decoder state: 0 waiting for the start tone, 1 phasing, 2 receiving, 3 stopped.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FaxStatus {
    pub state: i32,
    pub ioc: i32,
    pub lpm: i32,
    pub lines: usize,
    pub slant_ppm: f64,
    pub tone_hz: f64,
    pub snr_db: f64,
    pub black_hz: f64,
    pub phasing_lines: i32,
    pub width: usize,
}

#[derive(Debug, Clone, Copy)]
struct Pulse {
    c: f64,
    w: f64,
}

type Cplx = num_complex::Complex<f64>;

pub struct FaxDecoder {
    // settings
    pub lpm_set: i32,
    pub ioc_set: i32,
    pub max_lines: usize,
    manual_ppm: f64,
    pub auto_slant: bool,
    pub noise_filter: bool,

    pub st: FaxStatus,
    /// The picture: grey, row-major, 0 black .. 255 white; `width` x `height`.
    pub pix: Vec<u8>,
    pub width: usize,
    pub height: usize,
    /// Changes with every change of the picture.
    pub seq: u64,

    fs: f64,
    taps: Vec<f64>,
    taps_w: Vec<f64>,
    dl: Vec<Cplx>,
    dl_pos: usize,
    osc: Cplx,
    rot: Cplx,
    osc_count: u32,
    dc_x: f64,
    dc_y: f64,
    dc_r: f64,
    z_prev: Cplx,
    z_prev_w: Cplx,
    avg_pow: f64,
    alpha_pow: f64,
    prev_f: f64,
    avg_pow_w: f64,
    prev_fw: f64,

    cum: Vec<f64>,
    cum2: Vec<f64>,
    cum_w: Vec<f64>,
    base: i64,
    n_aud: i64,

    sm_l: usize,
    sm: Vec<f64>,
    sm_i: usize,
    sm_sum: f64,
    prev_sm: f64,
    prev_pos: f64,
    hi: bool,
    up_x: f64,
    dn_x: f64,
    rise_t: f64,
    d_hat: f64,
    d_tone: f64,
    tone_seen: bool,
    pulses: VecDeque<Pulse>,
    chain: Vec<Pulse>,

    nw: usize,
    hop: usize,
    aring: Vec<f32>,
    a_pos: usize,
    hann: Vec<f32>,
    ctab: Vec<f32>,
    stab: Vec<f32>,
    xw: Vec<f32>,
    hann_sum: f64,
    tone_kind: i32,
    tone_run: i32,
    tone_miss: i32,
    tone_fired: i32,
    tone_none: i32,
    tone_onset: i64,
    tone_fsum: f64,
    tone_ref_f: f64,

    locked: bool,
    fit_i: Vec<f64>,
    fit_c: Vec<f64>,
    fit_a: f64,
    fit_p: f64,
    ph_idx: i32,
    fail_count: i32,
    first_fail: i32,
    phasing_pass: i32,
    fb_avg: f64,
    fw_avg: f64,
    levels_seen: bool,
    snr_avg: f64,
    img_w: usize,
    img_start: f64,
    p_nom: f64,
    p_use: f64,
    est_ppm: f64,
    applied_manual: f64,
    fb_use: f64,
    fw_use: f64,
    row_idx: usize,

    free_from: i64,
    free_next: i64,
    free_hits: i32,
    free_lpm: i32,
    free_run: bool,
    ref_lag: i64,
    ref_acc: [f64; (2 * REF_R + 1) as usize],
    ref_rows: i32,
    period_dirty: bool,
    sm_d: i64,

    fr: Vec<f64>,
    ff: Vec<f64>,
    dd: Vec<f64>,
    nv_avg: f64,
}

impl FaxDecoder {
    pub fn new(rate: f64) -> FaxDecoder {
        let mut d = FaxDecoder {
            lpm_set: 0,
            ioc_set: 0,
            max_lines: 8000,
            manual_ppm: 0.0,
            auto_slant: true,
            noise_filter: true,
            st: FaxStatus::default(),
            pix: Vec::new(),
            width: 0,
            height: 0,
            seq: 0,
            fs: 12000.0,
            taps: Vec::new(),
            taps_w: Vec::new(),
            dl: Vec::new(),
            dl_pos: 0,
            osc: Cplx::new(1.0, 0.0),
            rot: Cplx::new(1.0, 0.0),
            osc_count: 0,
            dc_x: 0.0,
            dc_y: 0.0,
            dc_r: 0.99,
            z_prev: Cplx::default(),
            z_prev_w: Cplx::default(),
            avg_pow: 0.0,
            alpha_pow: 0.0,
            prev_f: CENTRE_HZ,
            avg_pow_w: 0.0,
            prev_fw: CENTRE_HZ,
            cum: vec![0.0],
            cum2: vec![0.0],
            cum_w: vec![0.0],
            base: 0,
            n_aud: 0,
            sm_l: 48,
            sm: Vec::new(),
            sm_i: 0,
            sm_sum: 0.0,
            prev_sm: 0.0,
            prev_pos: 0.0,
            hi: false,
            up_x: f64::NAN,
            dn_x: f64::NAN,
            rise_t: f64::NAN,
            d_hat: 0.0,
            d_tone: 0.0,
            tone_seen: false,
            pulses: VecDeque::new(),
            chain: Vec::new(),
            nw: 1200,
            hop: 600,
            aring: Vec::new(),
            a_pos: 0,
            hann: Vec::new(),
            ctab: Vec::new(),
            stab: Vec::new(),
            xw: Vec::new(),
            hann_sum: 0.0,
            tone_kind: 0,
            tone_run: 0,
            tone_miss: 0,
            tone_fired: 0,
            tone_none: 0,
            tone_onset: 0,
            tone_fsum: 0.0,
            tone_ref_f: 0.0,
            locked: false,
            fit_i: Vec::new(),
            fit_c: Vec::new(),
            fit_a: 0.0,
            fit_p: 0.0,
            ph_idx: 0,
            fail_count: 0,
            first_fail: 0,
            phasing_pass: 0,
            fb_avg: BLACK_HZ,
            fw_avg: WHITE_HZ,
            levels_seen: false,
            snr_avg: 0.0,
            img_w: 0,
            img_start: 0.0,
            p_nom: 6000.0,
            p_use: 6000.0,
            est_ppm: 0.0,
            applied_manual: 0.0,
            fb_use: BLACK_HZ,
            fw_use: WHITE_HZ,
            row_idx: 0,
            free_from: 0,
            free_next: 0,
            free_hits: 0,
            free_lpm: 0,
            free_run: false,
            ref_lag: 0,
            ref_acc: [0.0; (2 * REF_R + 1) as usize],
            ref_rows: 0,
            period_dirty: false,
            sm_d: 8,
            fr: Vec::new(),
            ff: Vec::new(),
            dd: Vec::new(),
            nv_avg: -1.0,
        };
        d.configure(rate);
        d
    }

    fn configure(&mut self, rate: f64) {
        self.fs = if rate.is_finite() {
            rate.max(4000.0)
        } else {
            12000.0
        };
        let fs = self.fs;
        let n = ((3.62 * fs / 600.0).ceil() as usize) | 1;
        let design = |cut: f64| -> Vec<f64> {
            let fc = cut / fs;
            let beta = 5.65;
            let mut h: Vec<f64> = (0..n)
                .map(|i| {
                    let m = i as f64 - (n - 1) as f64 / 2.0;
                    let sinc = if m == 0.0 {
                        2.0 * fc
                    } else {
                        (2.0 * PI * fc * m).sin() / (PI * m)
                    };
                    let r = 2.0 * i as f64 / (n - 1) as f64 - 1.0;
                    sinc * bessel0(beta * (1.0 - r * r).max(0.0).sqrt()) / bessel0(beta)
                })
                .collect();
            let s: f64 = h.iter().sum();
            for t in h.iter_mut() {
                *t /= s;
            }
            h
        };
        self.taps = design(1300.0);
        self.taps_w = design(2000.0);
        self.dl = vec![Cplx::default(); n];
        self.rot = Cplx::from_polar(1.0, -2.0 * PI * CENTRE_HZ / fs);
        self.alpha_pow = 1.0 / (0.05 * fs);
        self.dc_r = 1.0 - 2.0 * PI * 20.0 / fs;
        self.sm_l = ((0.004 * fs).round() as usize).max(3);
        self.nw = ((0.1 * fs).round() as usize).max(64) & !1;
        self.hop = self.nw / 2;
        self.aring = vec![0.0; self.nw];
        self.hann = (0..self.nw)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / self.nw as f64).cos()) as f32)
            .collect();
        self.hann_sum = self.hann.iter().map(|&v| f64::from(v)).sum();
        self.ctab = vec![0.0; BINS * self.nw];
        self.stab = vec![0.0; BINS * self.nw];
        for b in 0..BINS {
            let w = 2.0 * PI * (200.0 + 10.0 * b as f64) / fs;
            for i in 0..self.nw {
                self.ctab[b * self.nw + i] = (w * i as f64).cos() as f32;
                self.stab[b * self.nw + i] = (w * i as f64).sin() as f32;
            }
        }
        self.xw = vec![0.0; self.nw];
        self.reset();
    }

    pub fn set_slant_ppm(&mut self, ppm: f64) {
        if ppm.is_finite() {
            self.manual_ppm = ppm.clamp(-2000.0, 2000.0);
        }
    }
    pub fn slant_ppm(&self) -> f64 {
        self.manual_ppm
    }

    pub fn reset(&mut self) {
        self.dl.iter_mut().for_each(|v| *v = Cplx::default());
        self.dl_pos = 0;
        self.osc = Cplx::new(1.0, 0.0);
        self.osc_count = 0;
        self.z_prev = Cplx::default();
        self.z_prev_w = Cplx::default();
        self.dc_x = 0.0;
        self.dc_y = 0.0;
        self.avg_pow = 0.0;
        self.avg_pow_w = 0.0;
        self.prev_f = CENTRE_HZ;
        self.prev_fw = CENTRE_HZ;
        self.cum = vec![0.0];
        self.cum2 = vec![0.0];
        self.cum_w = vec![0.0];
        self.base = 0;
        self.n_aud = 0;
        self.sm = vec![0.0; self.sm_l];
        self.sm_i = 0;
        self.sm_sum = 0.0;
        self.prev_sm = 0.0;
        self.prev_pos = 0.0;
        self.hi = false;
        self.up_x = f64::NAN;
        self.dn_x = f64::NAN;
        self.rise_t = f64::NAN;
        self.d_hat = 0.0;
        self.d_tone = 0.0;
        self.tone_seen = false;
        self.pulses.clear();
        self.chain.clear();
        self.aring.iter_mut().for_each(|v| *v = 0.0);
        self.a_pos = 0;
        self.tone_kind = 0;
        self.tone_run = 0;
        self.tone_miss = 0;
        self.tone_fired = 0;
        self.tone_none = 0;
        self.locked = false;
        self.fit_i.clear();
        self.fit_c.clear();
        self.ph_idx = 0;
        self.fail_count = 0;
        self.first_fail = 0;
        self.phasing_pass = 0;
        self.levels_seen = false;
        self.fb_avg = BLACK_HZ;
        self.fw_avg = WHITE_HZ;
        self.snr_avg = 0.0;
        self.row_idx = 0;
        self.img_w = 0;
        self.free_from = 0;
        self.free_next = 0;
        self.free_hits = 0;
        self.free_lpm = 0;
        self.free_run = false;
        self.ref_rows = 0;
        self.period_dirty = false;
        let ioc = if self.ioc_set > 0 { self.ioc_set } else { 576 };
        self.st = FaxStatus {
            ioc,
            lpm: if self.lpm_set > 0 { self.lpm_set } else { 120 },
            black_hz: BLACK_HZ,
            ..FaxStatus::default()
        };
        self.pix.clear();
        self.width = 0;
        self.height = 0;
        self.seq += 1;
    }

    /// Audio at the configured rate (real USB audio: black 1500 Hz, white 2300 Hz).
    pub fn push(&mut self, audio: &[f32]) {
        let mut i = 0;
        while i < audio.len() {
            // sub-blocks end on the tone detector's hops, so the result does not depend on the block size
            let to_go = self.hop - (self.n_aud as usize % self.hop);
            let take = (audio.len() - i).min(to_go);
            self.block(&audio[i..i + take]);
            i += take;
            if (self.n_aud as usize).is_multiple_of(self.hop) && self.n_aud >= self.nw as i64 {
                self.tone_block();
            }
            self.line_step();
        }
    }
}
