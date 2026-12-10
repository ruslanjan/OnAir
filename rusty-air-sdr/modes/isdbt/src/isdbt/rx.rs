// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The ISDB-T / ISDB-TSB receiver front end (port of `core/src/isdbt/isdbt_rx.cpp`): resampling to the IFFT rate
//! (with the clock tracking in its step), blind detection of the mode and guard interval from the cyclic prefix,
//! symbol timing and fractional carrier tracking, the TMCC search (whole-carrier offset, frame start and the layer
//! parameters, checked over every segment), the TMCC check of every frame, and the demodulator core.
use super::core::*;
use super::demod::{Demod, LayerPacket, LayerStats};
use super::resample::TrackingResampler;
use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

type Cd = (f64, f64);

fn cmul_conj(a: Complex32, b: Complex32) -> Cd {
    let (ar, ai, br, bi) = (a.re as f64, a.im as f64, b.re as f64, b.im as f64);
    (ar * br + ai * bi, ai * br - ar * bi)
}

fn wrap(v: f64) -> f64 {
    if !v.is_finite() {
        return 0.0;
    }
    v - v.round()
}

/// Search state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Searching,
    Hunting,
    Locked,
}

/// The receiver.
pub struct IsdbtRx {
    in_rate: f64,
    bw_set: u32,
    bw: u32,
    fs: f64,
    tsb: u8,
    tsb_auto: bool,
    want_tsb: u8,
    tried3: bool,
    resampler: TrackingResampler,
    rate_ok: bool,
    buf: Vec<Complex32>,
    base: i64,
    rs_out: Vec<Complex32>,
    searched_since: i64,
    width_fails: u32,
    state: State,
    gi: u8,
    mode: u8,
    n: usize,
    g: usize,
    k: usize,
    kc: usize,
    sym_start: f64,
    timing_acc: f64,
    eps_frac: f64,
    cum_step: i64,
    clock_mark_sym: u64,
    clock_mark_tau: f64,
    sro_ppm: f64,
    cfo_phase: f64,
    cfo_phase_w: i64,
    cfo_phase_valid: bool,
    int_shift: i64,
    back: usize,
    fft: Option<Arc<dyn Fft<f32>>>,
    scratch: Vec<Complex32>,
    fbuf: Vec<Complex32>,
    agree: (u32, u8, u8),
    abs_sym: u64,
    symbols: u64,
    r: i64,
    spec: Vec<Vec<Complex32>>,
    spec_base: u64,
    hunt_fails: u32,
    since_hunt: u32,
    tmcc_ok: bool,
    prm: Params,
    tmcc: Tmcc,
    tmcc_k: Vec<usize>,
    frame_start_abs: u64,
    prev_tmcc: Vec<Complex32>,
    tmcc_soft: Vec<f32>,
    tmcc_failures: u32,
    demod: Demod,
    y: Vec<Complex32>,
    /// Decoded packets (all layers, merged), taken by the caller.
    pub packets: Vec<LayerPacket>,
    /// Stream time covered by the symbols processed since the last `take_time`.
    stream_secs: f64,
    pub detect: u8,
    pub lock_events: u64,
}

impl IsdbtRx {
    fn try_decode(&mut self, b: &[f32], s: i64, pos: usize, diff: bool) -> bool {
        let h = b.len();
        for f in 0..SYMBOLS_PER_FRAME {
            if f + SYMBOLS_PER_FRAME > h {
                break;
            }
            let (mut c, mut mag) = (0.0f64, 0.0f64);
            for i in 0..16 {
                let v = b[f + 1 + i] as f64;
                c += v * if TMCC_SYNC0[i] != 0 { 1.0 } else { -1.0 };
                mag += v.abs();
            }
            if mag < 1e-6 || c.abs() / mag < 0.55 {
                continue;
            }
            let even = c > 0.0;
            let ty: f32 = b[f + 17..f + 20].iter().sum();
            if (ty > 0.0) != diff {
                continue;
            }
            let mut w = [0u8; 184];
            let mut rel = [0f32; 184];
            for i in 0..184 {
                let v = b[f + 20 + i];
                w[i] = (v > 0.0) as u8;
                rel[i] = v.abs();
            }
            if !tmcc_correct(&mut w, &rel) {
                continue;
            }
            let t = tmcc_unpack(&w[..TMCC_INFO_BITS]);
            let Some(q) = params_from_tmcc(&t, &self.base_params()) else {
                continue;
            };
            if self.tsb_auto
                && self.tsb == 1
                && !self.tried3
                && t.sys_id == 1
                && self.in_rate >= occupied_hz(3, self.bw) * 1.05
            {
                let total: u32 = t
                    .cur
                    .iter()
                    .filter(|l| (1..=13).contains(&l.segments))
                    .map(|l| l.segments as u32)
                    .sum();
                if total == 3 {
                    self.want_tsb = 3;
                    return false;
                }
            }
            let mut info = [0u8; TMCC_INFO_BITS];
            info.copy_from_slice(&w[..TMCC_INFO_BITS]);
            if !self.all_segments_agree(s, f, &info, even, &q) {
                continue;
            }
            self.int_shift = s;
            self.tmcc_k = tmcc_carriers(self.mode, pos, diff);
            self.tmcc = t;
            self.prm = q;
            self.tmcc_ok = true;
            self.frame_start_abs = self.spec_base + f as u64;
            self.tmcc_failures = 0;
            self.demod.configure(&q);
            self.demod
                .set_delay_centre(self.back as f64 + self.g as f64 / 2.0);
            self.demod.set_tmcc_info(&info);
            self.prev_tmcc.clear();
            self.tmcc_soft.clear();
            self.detect = 2;
            return true;
        }
        false
    }

    // ---- locked
    fn process_locked(&mut self) {
        self.y.clear();
        self.y.resize(self.k, Complex32::new(0.0, 0.0));
        let (k0, k1) = if self.tsb != 0 {
            (
                first_position(self.tsb) * carriers_per_segment(self.mode),
                edge_carrier(self.mode, self.tsb),
            )
        } else {
            (0, self.k - 1)
        };
        for k in k0..=k1.min(self.k - 1) {
            self.y[k] = self.fbuf[self.bin_of(k as i64)];
        }
        let sym = ((self.abs_sym - self.frame_start_abs) % SYMBOLS_PER_FRAME as u64) as usize;
        let y = std::mem::take(&mut self.y);
        self.demod.push_symbol(&y, sym);
        self.y = y;
        let yc = self.demod.corrected();
        let mut soft = 0f32;
        if !self.prev_tmcc.is_empty() && yc.len() == self.k {
            let (mut num, mut den) = (0.0f64, 0.0f64);
            for (j, &k) in self.tmcc_k.iter().enumerate() {
                let a = yc[k];
                let c = self.prev_tmcc[j];
                num += (a * c.conj()).re as f64;
                den += (a.norm() * c.norm()) as f64;
            }
            soft = if den > 0.0 { (-num / den) as f32 } else { 0.0 };
        }
        if yc.len() == self.k {
            self.prev_tmcc = self.tmcc_k.iter().map(|&k| yc[k]).collect();
        }
        if sym == 0 {
            self.tmcc_soft.clear();
        }
        self.tmcc_soft.push(soft);
        self.stream_secs += (self.n + self.g) as f64 / self.fs;
        let before = self.packets.len();
        self.demod.take_merged(&mut self.packets);
        if self.packets.len() > before {
            self.detect = 3;
        }
        if self.packets.len() > 200_000 {
            let cut = self.packets.len() - 100_000;
            self.packets.drain(..cut);
        }
        if sym == SYMBOLS_PER_FRAME - 1 {
            self.verify_frame();
        }
    }

    fn verify_frame(&mut self) {
        if self.tmcc_soft.len() != SYMBOLS_PER_FRAME {
            return;
        }
        let b = &self.tmcc_soft;
        let (mut c, mut mag) = (0.0f64, 0.0f64);
        for i in 0..16 {
            let v = b[1 + i] as f64;
            c += v * if TMCC_SYNC0[i] != 0 { 1.0 } else { -1.0 };
            mag += v.abs();
        }
        let mut ok = false;
        if mag > 1e-6 && c.abs() / mag > 0.4 {
            let mut w = [0u8; 184];
            let mut rel = [0f32; 184];
            for i in 0..184 {
                let v = b[20 + i];
                w[i] = (v > 0.0) as u8;
                rel[i] = v.abs();
            }
            if tmcc_correct(&mut w, &rel) {
                let t = tmcc_unpack(&w[..TMCC_INFO_BITS]);
                if let Some(q) = params_from_tmcc(&t, &self.base_params()) {
                    ok = true;
                    self.tmcc = t;
                    if !q.same(&self.prm) {
                        self.prm = q;
                        self.demod.configure(&q);
                        self.demod
                            .set_delay_centre(self.back as f64 + self.g as f64 / 2.0);
                    }
                    let mut info = [0u8; TMCC_INFO_BITS];
                    info.copy_from_slice(&w[..TMCC_INFO_BITS]);
                    self.demod.set_tmcc_info(&info);
                }
            }
        }
        if ok {
            self.tmcc_failures = 0;
        } else {
            self.tmcc_failures += 1;
            if self.tmcc_failures >= 4 {
                self.state = State::Searching;
                self.detect = 1;
                self.agree = (0, 0, 0);
                self.tmcc_ok = false;
            }
        }
    }
}

mod acquire;
mod new;
