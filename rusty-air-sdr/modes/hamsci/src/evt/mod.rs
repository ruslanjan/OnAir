// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Ham science event monitors: Schumann resonances, whistlers and tweeks, the Moon echo (EME) test, Radio Jove,
//! e-CALLISTO style solar bursts and the aurora / sporadic-E / TEP beacon event log. One monitor, constructed with the
//! kind; each kind turns the samples into a spectrogram, timed events and a trend. Port of
//! core/src/hamsci/hamsci_evt.cpp (written for RustyAirSDR from public descriptions; tested on simulated signals only).

use crate::util::{Cd, PI, db10, fft, median};
use rusty_air_sdr_core::Complex32;
use std::collections::VecDeque;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EvtKind {
    Schumann,
    Whistler,
    Eme,
    Jove,
    Callisto,
    Aurora,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct EvtEvent {
    /// Signal time of the start, s.
    pub time_sec: f64,
    pub dur_sec: f64,
    pub kind: String,
    pub freq_hz: f64,
    pub peak_db: f64,
    /// Kind specific: whistler dispersion / echo delay and spread / burst drift and bandwidth / opening width and
    /// flutter.
    pub aux1: f64,
    pub aux2: f64,
    pub note: String,
}

#[derive(Clone, Debug, Default)]
pub struct EvtState {
    pub time_sec: f64,
    pub level_db: f32,
    /// Spectrogram rows (newest last), dB over the background.
    pub rows: VecDeque<Vec<f32>>,
    pub row_sec: f64,
    pub bin_hz: f64,
    pub f0_hz: f64,
    /// One value per minute.
    pub trend: Vec<f32>,
    pub trend2: Vec<f32>,
    pub trend_name: &'static str,
    pub trend2_name: &'static str,
    /// Schumann: the five resonances found (0 where none).
    pub peak_hz: Vec<f32>,
    pub peak_db: Vec<f32>,
    pub peak_q: Vec<f32>,
    pub avg_spec: Vec<f32>,
    pub avg_f0_hz: f64,
    pub avg_bin_hz: f64,
    pub events_total: usize,
    pub tx_freq_hz: f64,
    pub tx_pulses: usize,
    pub info: Vec<String>,
}

struct Pulse {
    r0: u64,
    r1: u64,
    k0: i64,
    tx_p: f64,
    done: bool,
}

pub struct EvtMonitor {
    pub kind: EvtKind,
    rate: f64,
    offset_hz: f64,
    /// Detection threshold over the background, dB (<= 0: the kind's default).
    pub thr_db: f64,
    dec: usize,
    fs: f64,
    nco: f64,
    acc: Cd,
    acc_n: usize,
    real_only: bool,
    y: Vec<Cd>,
    out_n: u64,
    pub st: EvtState,
    fresh: Vec<EvtEvent>,
    next_trend: f64,
    trend_cnt1: usize,
    trend_max: f64,
    trend_sum: f64,
    trend_n: usize,
    // spectra
    n: usize,
    hop: usize,
    win: Vec<f64>,
    wp: f64,
    buf: Vec<Cd>,
    p: Vec<f64>,
    frame: Vec<Cd>,
    row_no: u64,
    row_end: f64,
    // Schumann
    avg: Vec<f64>,
    avg_count: usize,
    hp: f64,
    lp1: f64,
    lp2: f64,
    prev_x: f64,
    blk_e: f64,
    blk_n: usize,
    blk_hist: VecDeque<f64>,
    t_on: bool,
    t_start: f64,
    t_peak: f64,
    t_rows: usize,
    // whistler
    ring: VecDeque<Vec<f32>>,
    floor_p: Vec<f64>,
    ring_base: u64,
    last_whistler_t: f64,
    last_tweek_t: f64,
    next_check: u64,
    bb_hist: VecDeque<f32>,
    sferic_count: usize,
    disp_acc_n: usize,
    disp_acc: Vec<f32>,
    // EME
    pring: VecDeque<Vec<f32>>,
    g_noise: f64,
    g_noise_n: usize,
    pulses: Vec<Pulse>,
    tx_on: bool,
    tx_start: u64,
    tx_bins: Vec<i64>,
    tx_psum: f64,
    tx_pn: usize,
    off_rows: usize,
    // bursts
    bg: Vec<f64>,
    var: Vec<f64>,
    row_pow: Vec<f64>,
    fr: usize,
    row_frames: usize,
    ev_on: bool,
    ev_inactive: usize,
    ev_start: f64,
    ev_peak: f64,
    ev_bw: f64,
    ev_t: Vec<f64>,
    ev_c: Vec<f64>,
    bg_rows: usize,
    minute_level_sum: f64,
    minute_level_n: usize,
    level0: Option<f64>,
    // aurora
    a_on: bool,
    a_hits: usize,
    a_miss: usize,
    a_start: f64,
    a_peak: f64,
    a_snr: Vec<f64>,
    a_width: Vec<f64>,
    a_dop: Vec<f64>,
}

/// Rows kept for the picture.
const SHOW_ROWS: usize = 150;

mod monitor;
mod monitor_schumann_frame;
mod monitor_score_at;
