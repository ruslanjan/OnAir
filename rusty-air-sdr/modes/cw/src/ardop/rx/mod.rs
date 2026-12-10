// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ARDOP frame receiver (port of core/src/ardop/ardop_rx.cpp), monitor only, on 8 kHz complex audio (USB at positive
//! frequencies). A 1200 .. 1800 Hz band-pass keeps the 200 Hz channel every frame header uses. Every millisecond the
//! last 20 ms are measured at the two leader tones (1475 and 1525 Hz, at seven trial tuning errors -45 .. +45 Hz): a
//! leader is a run of two-tone energy ending in the dip of the sync symbol, which places the first frame type symbol.
//! The tuning error is refined from the leader and the timing from the ten type symbols (4FSK at 50 baud); the type is
//! the table entry nearest in soft distance, and its hard symbols must agree with the type and its parity. Frames with
//! a body (ID, connect request, ping, their acknowledges, 4FSK data at 50 and 100 baud) are read to the end and checked
//! (Reed-Solomon, CRC-16, repetition); PSK, QAM and 600 baud frames are listed by their header only.

use super::proto::{self, FrameDef, Kind};
use rusty_air_sdr_core::Complex32;
use rustfft::num_complex::Complex64;
use std::f64::consts::PI;

pub const FS: f64 = 8000.0;
const WIN: usize = 160;
const HOP_N: i64 = 8;
const RING_N: usize = 1 << 16;
const MASK: i64 = RING_N as i64 - 1;
const NUM_HYP: usize = 7;
const HYP_STEP: f64 = 15.0;
const BP_TAPS: usize = 191;
const HIST: usize = 128;
const HEADER_SYMS: usize = 10;
const HEADER_SAMPLES: i64 = (HEADER_SYMS * WIN) as i64;
const LEAD1: f64 = 1475.0;
const LEAD2: f64 = 1525.0;
const MAX_DIST: f64 = 0.45;

/// One frame read.
#[derive(Debug, Clone, Default)]
pub struct FrameLog {
    pub code: u8,
    pub sid: u8,
    pub def: FrameDef,
    pub body_read: bool,
    pub body_ok: bool,
    pub rs_fixed: usize,
    pub from: String,
    pub to: String,
    pub locator: String,
    pub leader_ms: Option<i32>,
    pub snr_db: Option<i32>,
    pub quality: Option<i32>,
    pub payload: Vec<u8>,
    pub offset_hz: f64,
    pub tone_snr_db: f64,
    pub time_sec: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum St {
    Search,
    Dip,
    HeaderWait,
    BodyWait,
}

fn kaiser_lowpass(n: usize, fc: f64, beta: f64) -> Vec<f64> {
    fn i0(x: f64) -> f64 {
        let (mut s, mut t) = (1.0, 1.0);
        for k in 1..40 {
            t *= (x / (2.0 * k as f64)).powi(2);
            s += t;
        }
        s
    }
    let m = (n - 1) as f64 / 2.0;
    let i0b = i0(beta);
    let h: Vec<f64> = (0..n)
        .map(|i| {
            let x = i as f64 - m;
            let sinc = if x == 0.0 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * x).sin() / (PI * x)
            };
            let r = x / m;
            sinc * i0(beta * (1.0 - r * r).max(0.0).sqrt()) / i0b
        })
        .collect();
    let s: f64 = h.iter().sum();
    h.into_iter().map(|v| v / s).collect()
}

pub struct ArdopRx {
    bp: Vec<Complex32>,
    bp_hist: Vec<Complex32>,
    bp_pos: usize,
    ring: Vec<Complex32>,
    na: i64,
    sumsq: f64,
    tone_t: Vec<Complex32>,
    f2: [[f32; HIST]; NUM_HYP],
    hop_count: i64,
    st: St,
    d_star: usize,
    trig_na: i64,
    dip_peak_at: i64,
    dip_peak: f32,
    s: i64,
    skip_until: i64,
    end_need: i64,
    d_hz: f64,
    ref_pow: f64,
    low_run: u32,
    body_len: usize,
    sym_len: usize,
    cur: FrameLog,
    pub frames: Vec<FrameLog>,
    pub leaders: u64,
    pub headers_ok: u64,
    pub headers_bad: u64,
}

impl Default for ArdopRx {
    fn default() -> Self {
        Self::new()
    }
}

mod ardop_rx;
